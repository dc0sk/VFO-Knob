/* The IC-7200 over the knob's USB-C port: the ESP32-S3 as USB host, and
 * Espressif's CP210x driver (usb_host_cp210x_vcp) on the radio's CI-V port.
 *
 * NOT YET RUN ON A RADIO, NOR BUILT: this host has no ESP-IDF. It is
 * qmx_usb.c's twin -- the same host start, PHY hand-back and ring buffer --
 * with the three differences a CP210x makes:
 *   - the device is a vendor-class bridge (Silicon Labs, 10c4:ea60), not a CDC
 *     one: it is taken by VID and PID, and opened with cp210x_vcp_open(), which
 *     hands back the same cdc_acm_dev_hdl_t the read, write and close calls use.
 *     The port is interface 0 (the chip has one UART);
 *   - the baud rate is the radio's own menu setting, and is given at open;
 *   - DTR and RTS are held LOW. Icom's USB radios can key the transmitter
 *     from those two lines (the IC-7300's menu has "USB SEND" and "USB Keying
 *     (CW)"; the IC-7200's menu was NOT checked), so a driver that asserts them
 *     -- qmx_usb.c asserts both, as a terminal program does -- may key the radio
 *     the moment the port opens. Low is safe whichever way the menu is set.
 *
 * Not taken from qmx_usb.c, which has been to a radio: the PHY hand-back
 * (release_phy, otg_stop) and the reasons for HOST_DELAY_MS are copied from it,
 * and their explanation is there. A change to either belongs in both.
 */
#include "ic7200_link.h"

#include <string.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "netlog.h"
#include "usb/cdc_acm_host.h"
#include "usb/usb_host.h"
#include "usb/vcp_cp210x.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include "soc/system_reg.h"

static const char *TAG = "ic7200-usb";

#define HOST_DELAY_MS 20000
#define RX_BYTES      2048

static RingbufHandle_t     s_rx;
static SemaphoreHandle_t   s_wlock;
static cdc_acm_dev_hdl_t   s_dev;
static volatile bool       s_started, s_attached, s_gone, s_open, s_overflow;
static volatile uint16_t   s_vid, s_pid;

/* See qmx_usb.c: the mux that hands the internal PHY to the OTG controller is
 * in the RTC domain and survives a CPU reset, so every start, and every restart
 * the firmware chooses, points it back at USB-Serial-JTAG -- or the ROM's serial
 * port, and with it the flash window, never comes back. */
static void release_phy(void)
{
    REG_SET_BIT(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_HW_USB_PHY_SEL);
    REG_CLR_BIT(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_USB_PHY_SEL);
}

static void otg_stop(void)
{
    SET_PERI_REG_MASK(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_USB_RST);
    CLEAR_PERI_REG_MASK(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_USB_RST);
    release_phy();
}

__attribute__((constructor)) static void otg_stop_at_boot(void)
{
    otg_stop();
}

static void on_reboot(void)
{
    otg_stop();
}

static void event_cb(const cdc_acm_host_dev_event_data_t *e, void *ctx)
{
    (void)ctx;
    if (e->type == CDC_ACM_HOST_DEVICE_DISCONNECTED) {
        ESP_LOGW(TAG, "the IC-7200 was unplugged");
        s_gone = true;
        s_attached = false;
    } else if (e->type == CDC_ACM_HOST_ERROR) {
        ESP_LOGW(TAG, "serial port error %d", e->data.error);
    }
}

static bool data_cb(const uint8_t *d, size_t n, void *ctx)
{
    (void)ctx;
    if (s_rx && xRingbufferSend(s_rx, d, n, 0) != pdTRUE) {
        /* A chunk gone could join the head of one frame to the tail of another:
         * the port is let go and opened afresh, as the QMX's is. */
        ESP_LOGW(TAG, "%u bytes from the radio dropped: the port will be reopened", (unsigned)n);
        s_overflow = true;
    }
    return true;
}

/* A CP210x bridge, whatever is behind it -- the IC-7200's is one, but so is a
 * great deal else, and nothing here can tell the radio from a GPS puck. It is
 * the CI-V check that does (the client's first frame must be answered), and the
 * log says what was found. Only the single-port PID is taken: the 7200's chip
 * has one UART. */
static void new_dev_cb(usb_device_handle_t dev)
{
    const usb_device_desc_t *dd;
    if (usb_host_get_device_descriptor(dev, &dd) != ESP_OK) return;
    if (dd->idVendor != SILICON_LABS_VID || dd->idProduct != CP210X_PID) {
        ESP_LOGW(TAG, "a USB device (%04x:%04x) that is not a CP210x bridge: left alone", dd->idVendor, dd->idProduct);
        return;
    }
    s_vid = dd->idVendor;
    s_pid = dd->idProduct;
    ESP_LOGI(TAG, "a CP210x bridge is attached (%04x:%04x): the IC-7200's CI-V port, if it is a 7200", s_vid, s_pid);
    s_gone = false;
    s_overflow = false;
    s_attached = true;
}

static void lib_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t fl;
        usb_host_lib_handle_events(portMAX_DELAY, &fl);
    }
}

static void start_task(void *arg)
{
    (void)arg;
    const int64_t t0 = esp_timer_get_time() / 1000;
    if (t0 < HOST_DELAY_MS) {
        ESP_LOGW(TAG, "the USB host starts in %d s: the serial flash window is open", (int)((HOST_DELAY_MS - t0) / 1000));
        vTaskDelay(pdMS_TO_TICKS(HOST_DELAY_MS - t0));
    }
    /* Low/medium priority: with the display, touch, jack and WiFi up no level-1
     * interrupt input is left (qmx_usb.c has the measurement). */
    const usb_host_config_t hc = { .skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LOWMED };
    const esp_err_t he = usb_host_install(&hc);
    if (he != ESP_OK) { ESP_LOGE(TAG, "USB host: not installed (%s)", esp_err_to_name(he)); vTaskDelete(NULL); }
    xTaskCreate(lib_task, "usb_lib", 4096, NULL, 10, NULL);
    /* The CP210x driver sits on the CDC-ACM host's machinery: it is installed all
     * the same, and its new-device callback is the one that sees the bridge. */
    const cdc_acm_host_driver_config_t cc = {
        .driver_task_stack_size = 4096, .driver_task_priority = 11, .xCoreID = 0, .new_dev_cb = new_dev_cb,
    };
    const esp_err_t ce = cdc_acm_host_install(&cc);
    if (ce != ESP_OK) { ESP_LOGE(TAG, "CDC-ACM host: not installed (%s)", esp_err_to_name(ce)); vTaskDelete(NULL); }
    ESP_LOGW(TAG, "USB host running: the cable's serial port is gone, the log is on WiFi");
    s_started = true;
    vTaskDelete(NULL);
}

void ic7200_link_start(void)
{
    s_rx = xRingbufferCreate(RX_BYTES, RINGBUF_TYPE_BYTEBUF);
    s_wlock = xSemaphoreCreateMutex();
    if (!s_rx || !s_wlock) { ESP_LOGE(TAG, "no memory for the port's buffers"); return; }
    netlog_on_reboot(on_reboot);
    esp_register_shutdown_handler(on_reboot);
    xTaskCreate(start_task, "ic7200_usb", 3072, NULL, 5, NULL);
}

bool ic7200_link_present(void)
{
    return s_started && s_attached && !s_gone;
}

bool ic7200_link_open(uint32_t baud)
{
    if (!ic7200_link_present() || s_open) return false;
    const cdc_acm_host_device_config_t dc = {
        .connection_timeout_ms = 2000, .out_buffer_size = 64, .in_buffer_size = 256,
        .event_cb = event_cb, .data_cb = data_cb, .user_arg = NULL,
    };
    cdc_acm_dev_hdl_t h;
    if (cp210x_vcp_open(s_pid, 0, &dc, &h) != ESP_OK) {
        ESP_LOGW(TAG, "the CP210x's serial port would not open");
        return false;
    }
    /* Lines first, then the rate: the port is never open with a line high. */
    if (cdc_acm_host_set_control_line_state(h, false, false) != ESP_OK) {
        ESP_LOGW(TAG, "DTR and RTS could not be held low: the port is let go (a high line may key the radio)");
        cdc_acm_host_close(h);
        return false;
    }
    cdc_acm_line_coding_t lc = { .dwDTERate = baud, .bCharFormat = 0, .bParityType = 0, .bDataBits = 8 };
    if (cdc_acm_host_line_coding_set(h, &lc) != ESP_OK) {
        ESP_LOGW(TAG, "the CP210x would not take %u baud", (unsigned)baud);
        cdc_acm_host_close(h);
        return false;
    }
    size_t n;
    void *stale;
    while ((stale = xRingbufferReceiveUpTo(s_rx, &n, 0, RX_BYTES)) != NULL) vRingbufferReturnItem(s_rx, stale);
    s_dev = h;
    s_open = true;
    return true;
}

int ic7200_link_read(uint8_t *buf, size_t n, uint32_t ms)
{
    if (!s_open || !s_rx || s_overflow) return -1;
    size_t got = 0;
    void *p = xRingbufferReceiveUpTo(s_rx, &got, pdMS_TO_TICKS(ms), n);
    if (p) {
        memcpy(buf, p, got);
        vRingbufferReturnItem(s_rx, p);
        return (int)got;
    }
    return s_gone ? -1 : 0;
}

bool ic7200_link_write(const uint8_t *buf, size_t n)
{
    if (!s_open || s_gone || !s_wlock) return false;
    if (xSemaphoreTake(s_wlock, pdMS_TO_TICKS(1500)) != pdTRUE) return false;
    bool ok = true;
    while (n > 0 && ok) {
        const size_t k = n > 64 ? 64 : n;
        ok = cdc_acm_host_data_tx_blocking(s_dev, buf, k, 500) == ESP_OK;
        buf += k;
        n -= k;
    }
    xSemaphoreGive(s_wlock);
    return ok;
}

void ic7200_link_close(void)
{
    if (!s_open) return;
    s_open = false;
    s_overflow = false;
    if (s_dev) cdc_acm_host_close(s_dev);
    s_dev = NULL;
}
