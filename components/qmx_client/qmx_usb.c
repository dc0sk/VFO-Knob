/* The QMX over the knob's USB-C port: the ESP32-S3 as USB host, and the CDC-ACM
 * class driver on the QMX's first serial port. Tried on a QMX with
 * tools/usbprobe: it connects on a plain USB-C cable at full speed (0483:a34c,
 * "QRP Labs"), and its descriptor is 268 bytes -- which is why sdkconfig.qmx
 * raises USB_HOST_CONTROL_TRANSFER_MAX_SIZE above its 256 default.
 *
 * KEEPING THE DEVICE FLASHABLE. The host stack takes the USB PHY from
 * USB-Serial-JTAG, so the cable's serial port goes away -- and the only strap to
 * the ROM's download mode is a button inside the case. The ROM puts the serial
 * port up on every reset and keeps it until the PHY is taken, so the host starts
 * a while after boot (HOST_DELAY_MS), as the USB-networking firmwares do: esptool
 * always has a window -- after a reset. The log is on WiFi, and its "reboot" is
 * refused there (netlog allows it over the USB network only, which this firmware
 * has none of): the ways to a reset are the configuration page's restart, an
 * update, or a power cycle. Only a QRP Labs device is taken: anything else on the
 * port is left alone.
 */
#include "qmx_link.h"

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
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"
#include "soc/system_reg.h"

static const char *TAG = "qmx-usb";

#define HOST_DELAY_MS 20000
#define RX_BYTES      2048
#define MAX_PORTS     8

static RingbufHandle_t     s_rx;
static SemaphoreHandle_t   s_wlock;
static cdc_acm_dev_hdl_t   s_dev;
static volatile bool       s_started, s_attached, s_gone, s_open, s_overflow;
static volatile int        s_itf = -1;
static volatile uint16_t   s_vid, s_pid;

/* Point the internal USB PHY back at USB-Serial-JTAG. The mux that hands it to
 * the OTG controller is in the RTC domain, which SURVIVES A CPU RESET: after any
 * reset short of pulling the cable, the ROM's serial port never appears -- and
 * with it the flash window. So this runs at every start, and before every
 * restart the firmware chooses (components/usb_net has the measurement, for its
 * own firmwares: it is compiled out of this one). Bit 19 clear routes the
 * internal PHY to USB-Serial-JTAG, bit 20 keeps that under software control. */
static void release_phy(void)
{
    REG_SET_BIT(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_HW_USB_PHY_SEL);
    REG_CLR_BIT(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_USB_PHY_SEL);
}

/* The OTG controller too: it runs DMA, and a software reset resets the CPUs and
 * GDMA but not it, so an armed transfer would finish into the next image. Reset
 * it first, then hand the PHY back. */
static void otg_stop(void)
{
    SET_PERI_REG_MASK(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_USB_RST);
    CLEAR_PERI_REG_MASK(SYSTEM_PERIP_RST_EN0_REG, SYSTEM_USB_RST);
    release_phy();
}

/* A panic or watchdog reset runs no shutdown handler, so the controller may be
 * armed, and the PHY the host's, when the next image starts: put both right as
 * early as an application gets, before app_main and the scheduler. */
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
        ESP_LOGW(TAG, "the QMX was unplugged");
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
        /* A chunk gone could join the head of one reply to the tail of another and
         * make a reply the radio never sent: the port is let go and opened afresh. */
        ESP_LOGW(TAG, "%u bytes from the QMX dropped: the port will be reopened", (unsigned)n);
        s_overflow = true;
    }
    return true;
}

/* The first CDC communication interface of the configuration: a QMX offers
 * one to three serial ports, and the first is the one a program finds first. */
static int first_cdc_interface(const usb_config_desc_t *cfg)
{
    const uint8_t *p = (const uint8_t *)cfg, *end = p + cfg->wTotalLength;
    while (p + 9 <= end && p[0]) {
        if (p[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE && p[0] >= 9 && p[5] == 2 && p[6] == 2 && p[3] == 0)
            return p[2];
        p += p[0];
    }
    return -1;
}

static bool is_qrp(const usb_device_info_t *info)
{
    if (!info->str_desc_manufacturer) return false;
    char s[16] = "";
    const int n = (info->str_desc_manufacturer->bLength - 2) / 2;
    for (int i = 0; i < n && i < (int)sizeof s - 1; i++) s[i] = (char)info->str_desc_manufacturer->wData[i];
    return !strncmp(s, "QRP Labs", 8);
}

static void new_dev_cb(usb_device_handle_t dev)
{
    usb_device_info_t info;
    const usb_device_desc_t *dd;
    const usb_config_desc_t *cd;
    if (usb_host_device_info(dev, &info) != ESP_OK) return;
    if (usb_host_get_device_descriptor(dev, &dd) != ESP_OK) return;
    if (!is_qrp(&info)) {
        ESP_LOGW(TAG, "a USB device that is not a QRP Labs one: left alone");
        return;
    }
    if (usb_host_get_active_config_descriptor(dev, &cd) != ESP_OK) return;
    s_itf = first_cdc_interface(cd);
    if (s_itf < 0) {
        ESP_LOGW(TAG, "a QRP Labs device with no serial port");
        return;
    }
    s_vid = dd->idVendor;
    s_pid = dd->idProduct;
    ESP_LOGI(TAG, "a QMX is attached (%04x:%04x): its serial port is interface %d", s_vid, s_pid, s_itf);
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
    /* Any of the levels C can handle, not the default's level 1 alone: with the
     * display, the touch, the jack and WiFi up, no level-1 interrupt input is left
     * ("No free interrupt inputs for USB interrupt"), and the probe -- which had
     * little else running -- found one. */
    const usb_host_config_t hc = { .skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LOWMED };
    const esp_err_t he = usb_host_install(&hc);
    if (he != ESP_OK) { ESP_LOGE(TAG, "USB host: not installed (%s)", esp_err_to_name(he)); vTaskDelete(NULL); }
    xTaskCreate(lib_task, "usb_lib", 4096, NULL, 10, NULL);
    const cdc_acm_host_driver_config_t cc = {
        .driver_task_stack_size = 4096, .driver_task_priority = 11, .xCoreID = 0, .new_dev_cb = new_dev_cb,
    };
    const esp_err_t ce = cdc_acm_host_install(&cc);
    if (ce != ESP_OK) { ESP_LOGE(TAG, "CDC-ACM: not installed (%s)", esp_err_to_name(ce)); vTaskDelete(NULL); }
    ESP_LOGW(TAG, "USB host running: the cable's serial port is gone, the log is on WiFi");
    s_started = true;
    vTaskDelete(NULL);
}

void qmx_link_start(void)
{
    s_rx = xRingbufferCreate(RX_BYTES, RINGBUF_TYPE_BYTEBUF);
    s_wlock = xSemaphoreCreateMutex();
    if (!s_rx || !s_wlock) { ESP_LOGE(TAG, "no memory for the port's buffers"); return; }
    netlog_on_reboot(on_reboot);
    esp_register_shutdown_handler(on_reboot);
    xTaskCreate(start_task, "qmx_usb", 3072, NULL, 5, NULL);
}

bool qmx_link_present(void)
{
    return s_started && s_attached && !s_gone;
}

bool qmx_link_open(void)
{
    if (!qmx_link_present() || s_open) return false;
    const cdc_acm_host_device_config_t dc = {
        .connection_timeout_ms = 2000, .out_buffer_size = 64, .in_buffer_size = 256,
        .event_cb = event_cb, .data_cb = data_cb, .user_arg = NULL,
    };
    cdc_acm_dev_hdl_t h;
    if (cdc_acm_host_open(s_vid, s_pid, s_itf, &dc, &h) != ESP_OK) {
        ESP_LOGW(TAG, "the QMX's serial port would not open");
        return false;
    }
    cdc_acm_line_coding_t lc = { .dwDTERate = 115200, .bCharFormat = 0, .bParityType = 0, .bDataBits = 8 };
    cdc_acm_host_line_coding_set(h, &lc);
    cdc_acm_host_set_control_line_state(h, true, true);
    /* Whatever was left from before. */
    size_t n;
    void *stale;
    while ((stale = xRingbufferReceiveUpTo(s_rx, &n, 0, RX_BYTES)) != NULL) vRingbufferReturnItem(s_rx, stale);
    s_dev = h;
    s_open = true;
    return true;
}

int qmx_link_read(uint8_t *buf, size_t n, uint32_t ms)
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

bool qmx_link_write(const uint8_t *buf, size_t n)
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

void qmx_link_close(void)
{
    if (!s_open) return;
    s_open = false;
    s_overflow = false;
    if (s_dev) cdc_acm_host_close(s_dev);
    s_dev = NULL;
}
