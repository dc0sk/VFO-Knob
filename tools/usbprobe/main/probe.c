/* USB host probe for the Waveshare ESP32-S3 knob.
 *
 * Question it answers: can this board's USB-C port act as a USB host, and does a
 * QRP Labs QMX enumerate on it? It transmits nothing and keys nothing: the only
 * bytes it sends the radio are read commands (ID; FA; MD; IF;).
 *
 * Output goes over WiFi, because the host stack takes the USB PHY away from
 * USB-Serial-JTAG: `nc <knob-ip> 3333`. The ring of recent lines is replayed to
 * whoever connects, so plug the radio in first and read afterwards. Sending the
 * line "reboot" hands the PHY back and restarts -- the way back into the flash
 * window, as this board has no usable button.
 *
 * The host stack starts only after CONFIG_PROBE_HOST_DELAY_S, while the console
 * is still on USB-Serial-JTAG: that is the window to flash again in.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "soc/rtc_cntl_reg.h"
#include "usb/cdc_acm_host.h"
#include "usb/usb_host.h"

static const char *TAG = "probe";

/* ---- log ring over TCP ---------------------------------------------------- */
#define RING 16384
static char s_ring[RING];
static size_t s_head;              /* total bytes ever written */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_old_vprintf;

static int ring_vprintf(const char *fmt, va_list ap)
{
    char line[256];
    va_list ap2;
    va_copy(ap2, ap);
    int n = vsnprintf(line, sizeof line, fmt, ap2);
    va_end(ap2);
    if (n > 0) {
        if (n >= (int)sizeof line) n = sizeof line - 1;
        portENTER_CRITICAL(&s_mux);
        for (int i = 0; i < n; i++) s_ring[(s_head + i) % RING] = line[i];
        s_head += n;
        portEXIT_CRITICAL(&s_mux);
    }
    return s_old_vprintf ? s_old_vprintf(fmt, ap) : n;
}

/* Hand the PHY back to USB-Serial-JTAG: the mux survives a CPU reset, so without
 * this a reboot leaves the knob with no serial port. Same as components/usb_net. */
static void release_phy(void)
{
    REG_SET_BIT(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_HW_USB_PHY_SEL);
    REG_CLR_BIT(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_USB_PHY_SEL);
}

static void server_task(void *arg)
{
    (void)arg;
    int ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(3333) };
    if (bind(ls, (struct sockaddr *)&a, sizeof a) || listen(ls, 1)) {
        ESP_LOGE(TAG, "log server: bind/listen failed");
        vTaskDelete(NULL);
    }
    for (;;) {
        int c = accept(ls, NULL, NULL);
        if (c < 0) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }
        size_t sent;
        portENTER_CRITICAL(&s_mux);
        sent = s_head > RING ? s_head - RING : 0;
        portEXIT_CRITICAL(&s_mux);
        struct timeval tv = { .tv_sec = 0, .tv_usec = 100000 };
        setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        char rx[32]; int rn = 0;
        for (;;) {
            char buf[256]; size_t n = 0, head;
            portENTER_CRITICAL(&s_mux);
            head = s_head;
            if (head > RING && sent < head - RING) sent = head - RING;
            while (sent < head && n < sizeof buf) buf[n++] = s_ring[sent++ % RING];
            portEXIT_CRITICAL(&s_mux);
            if (n && send(c, buf, n, 0) < 0) break;
            char b[8];
            int r = recv(c, b, sizeof b, 0);
            if (r == 0) break;
            if (r > 0) {
                for (int i = 0; i < r; i++) {
                    if (b[i] == '\n' || b[i] == '\r') {
                        rx[rn] = 0;
                        if (!strcmp(rx, "reboot")) {
                            ESP_LOGW(TAG, "reboot asked for");
                            vTaskDelay(pdMS_TO_TICKS(300));
                            release_phy();
                            esp_restart();
                        }
                        rn = 0;
                    } else if (rn < (int)sizeof rx - 1) rx[rn++] = b[i];
                }
            }
        }
        close(c);
    }
}

/* ---- WiFi: the knob's saved network, else Kconfig ------------------------- */
static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *d)
{
    (void)arg; (void)d;
    if (base == WIFI_EVENT && (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_DISCONNECTED))
        esp_wifi_connect();
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = d;
        ESP_LOGI(TAG, "WiFi up, " IPSTR " -- nc this on port 3333", IP2STR(&e->ip_info.ip));
    }
}

static void wifi_start(void)
{
    char ssid[33] = "", pass[65] = "";
    nvs_handle_t h;
    if (nvs_open("vfo", NVS_READONLY, &h) == ESP_OK) {      /* never written here */
        size_t l = sizeof ssid; nvs_get_str(h, "ssid", ssid, &l);
        l = sizeof pass;        nvs_get_str(h, "pass", pass, &l);
        nvs_close(h);
    }
    if (!ssid[0]) {
        strlcpy(ssid, CONFIG_PROBE_WIFI_SSID, sizeof ssid);
        strlcpy(pass, CONFIG_PROBE_WIFI_PASS, sizeof pass);
    }
    ESP_LOGI(TAG, "WiFi network \"%s\"", ssid);
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&ic);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL);
    wifi_config_t wc = { 0 };
    strlcpy((char *)wc.sta.ssid, ssid, sizeof wc.sta.ssid);
    strlcpy((char *)wc.sta.password, pass, sizeof wc.sta.password);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    esp_wifi_start();
}

/* ---- USB ------------------------------------------------------------------ */
#define MAX_CDC 8
static volatile int s_cdc_if[MAX_CDC];
static volatile int s_cdc_n;
static volatile bool s_new_dev;
static volatile uint16_t s_vid, s_pid;

static void hexdump(const char *what, const uint8_t *p, size_t n)
{
    ESP_LOGI(TAG, "%s (%u bytes)", what, (unsigned)n);
    for (size_t i = 0; i < n; i += 24) {
        char l[24 * 3 + 1]; int k = 0;
        for (size_t j = i; j < n && j < i + 24; j++) k += sprintf(l + k, "%02x ", p[j]);
        ESP_LOGI(TAG, "  %04x: %s", (unsigned)i, l);
    }
}

/* What the device offers: every interface with its class, and the endpoints. */
static void walk_config(const usb_config_desc_t *cfg)
{
    const uint8_t *p = (const uint8_t *)cfg, *end = p + cfg->wTotalLength;
    int cur = -1, cur_cls = -1;
    s_cdc_n = 0;
    ESP_LOGI(TAG, "configuration %u: %u interface(s), bus power %u mA, %s",
             cfg->bConfigurationValue, cfg->bNumInterfaces, cfg->bMaxPower * 2,
             (cfg->bmAttributes & 0x40) ? "self-powered" : "bus-powered");
    while (p + 2 <= end && p[0]) {
        if (p[1] == USB_B_DESCRIPTOR_TYPE_INTERFACE && p[0] >= 9) {
            cur = p[2]; cur_cls = p[5];
            const char *cn = cur_cls == 1 ? "AUDIO" : cur_cls == 2 ? "CDC-comm" : cur_cls == 10 ? "CDC-data"
                           : cur_cls == 3 ? "HID" : cur_cls == 8 ? "storage" : cur_cls == 0xff ? "vendor" : "other";
            ESP_LOGI(TAG, "  interface %u alt %u: class 0x%02x/%02x/%02x (%s), %u endpoint(s)",
                     p[2], p[3], p[5], p[6], p[7], cn, p[4]);
            if (cur_cls == 2 && p[6] == 2 && p[3] == 0 && s_cdc_n < MAX_CDC) s_cdc_if[s_cdc_n++] = cur;
        } else if (p[1] == USB_B_DESCRIPTOR_TYPE_ENDPOINT && p[0] >= 7) {
            ESP_LOGI(TAG, "    endpoint 0x%02x %s max %u interval %u", p[2],
                     (p[3] & 3) == 0 ? "ctrl" : (p[3] & 3) == 1 ? "ISOC" : (p[3] & 3) == 2 ? "bulk" : "intr",
                     p[4] | (p[5] << 8), p[6]);
        }
        (void)cur;
        p += p[0];
    }
}

static void new_dev_cb(usb_device_handle_t dev)
{
    usb_device_info_t info;
    const usb_device_desc_t *dd;
    const usb_config_desc_t *cd;
    if (usb_host_device_info(dev, &info) == ESP_OK)
        ESP_LOGI(TAG, "device attached: address %u, %s speed", info.dev_addr,
                 info.speed == USB_SPEED_FULL ? "full" : info.speed == USB_SPEED_LOW ? "low" : "high");
    if (usb_host_get_device_descriptor(dev, &dd) == ESP_OK) {
        ESP_LOGI(TAG, "device %04x:%04x, class 0x%02x/%02x/%02x, USB %x.%02x, %u configuration(s)",
                 dd->idVendor, dd->idProduct, dd->bDeviceClass, dd->bDeviceSubClass, dd->bDeviceProtocol,
                 dd->bcdUSB >> 8, dd->bcdUSB & 0xff, dd->bNumConfigurations);
        s_vid = dd->idVendor; s_pid = dd->idProduct;
    }
    if (usb_host_get_active_config_descriptor(dev, &cd) == ESP_OK) {
        walk_config(cd);
        hexdump("configuration descriptor", (const uint8_t *)cd, cd->wTotalLength);
    }
    if (usb_host_get_device_descriptor(dev, &dd) == ESP_OK)
        ESP_LOGI(TAG, "strings follow in the next lines, if the device has any");
    if (info.str_desc_manufacturer) { char s[64]; int k = 0;
        for (int i = 0; i < (info.str_desc_manufacturer->bLength - 2) / 2 && k < 62; i++) s[k++] = (char)info.str_desc_manufacturer->wData[i];
        s[k] = 0; ESP_LOGI(TAG, "manufacturer: %s", s); }
    if (info.str_desc_product) { char s[64]; int k = 0;
        for (int i = 0; i < (info.str_desc_product->bLength - 2) / 2 && k < 62; i++) s[k++] = (char)info.str_desc_product->wData[i];
        s[k] = 0; ESP_LOGI(TAG, "product: %s", s); }
    s_new_dev = true;
}

static void rx_cb_print(const uint8_t *d, size_t n, int itf)
{
    char l[160]; size_t k = 0;
    for (size_t i = 0; i < n && k < sizeof l - 6; i++) {
        uint8_t c = d[i];
        if (c >= 32 && c < 127) l[k++] = (char)c; else k += sprintf(l + k, "<%02x>", c);
    }
    l[k] = 0;
    ESP_LOGI(TAG, "  port %d replied: %s", itf, l);
}

static bool data_cb(const uint8_t *d, size_t n, void *ctx)
{
    rx_cb_print(d, n, (int)(intptr_t)ctx);
    return true;
}

static void event_cb(const cdc_acm_host_dev_event_data_t *e, void *ctx)
{
    (void)ctx;
    if (e->type == CDC_ACM_HOST_DEVICE_DISCONNECTED) ESP_LOGW(TAG, "serial port gone (unplugged)");
    else if (e->type == CDC_ACM_HOST_ERROR) ESP_LOGW(TAG, "serial port error %d", e->data.error);
}

static void lib_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t fl;
        usb_host_lib_handle_events(portMAX_DELAY, &fl);
        if (fl & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) ESP_LOGI(TAG, "USB: no clients");
        if (fl & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) ESP_LOGI(TAG, "USB: all devices free (unplugged)");
    }
}

static void try_port(int itf)
{
    ESP_LOGI(TAG, "opening CDC interface %d", itf);
    const cdc_acm_host_device_config_t dc = {
        .connection_timeout_ms = 2000, .out_buffer_size = 64, .in_buffer_size = 256,
        .event_cb = event_cb, .data_cb = data_cb, .user_arg = (void *)(intptr_t)itf,
    };
    cdc_acm_dev_hdl_t h;
    esp_err_t e = cdc_acm_host_open(CDC_HOST_ANY_VID, CDC_HOST_ANY_PID, itf, &dc, &h);
    if (e != ESP_OK) { ESP_LOGW(TAG, "  open failed: %s", esp_err_to_name(e)); return; }
    cdc_acm_line_coding_t lc = { .dwDTERate = 115200, .bCharFormat = 0, .bParityType = 0, .bDataBits = 8 };
    cdc_acm_host_line_coding_set(h, &lc);
    /* DTR and RTS low: on a radio they may key the transmitter. */
    cdc_acm_host_set_control_line_state(h, false, false);
    /* Reads only: identity, frequency, mode, the TS-480 status string. */
    static const char *const q[] = { "ID;", "FA;", "MD;", "IF;" };
    for (size_t i = 0; i < sizeof q / sizeof *q; i++) {
        ESP_LOGI(TAG, "  -> %s", q[i]);
        if (cdc_acm_host_data_tx_blocking(h, (const uint8_t *)q[i], strlen(q[i]), 1000) != ESP_OK)
            ESP_LOGW(TAG, "  send failed");
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    cdc_acm_host_close(h);
}

static void usb_task(void *arg)
{
    (void)arg;
    for (int s = CONFIG_PROBE_HOST_DELAY_S; s > 0; s -= 5) {
        ESP_LOGI(TAG, "USB host starts in %d s (flash window: the console is still on the cable)", s);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    ESP_LOGW(TAG, "starting the USB host: the cable's serial port goes away now; logs are on WiFi");
    const usb_host_config_t hc = { .skip_phy_setup = false, .intr_flags = ESP_INTR_FLAG_LEVEL1 };
    ESP_ERROR_CHECK(usb_host_install(&hc));
    xTaskCreate(lib_task, "usb_lib", 4096, NULL, 10, NULL);
    const cdc_acm_host_driver_config_t cc = {
        .driver_task_stack_size = 4096, .driver_task_priority = 11, .xCoreID = 0, .new_dev_cb = new_dev_cb,
    };
    ESP_ERROR_CHECK(cdc_acm_host_install(&cc));
    ESP_LOGI(TAG, "host running. Plug the radio in -- through the adapter, and power it, see README");
    int waited = 0;
    for (;;) {
        if (s_new_dev) {
            s_new_dev = false;
            vTaskDelay(pdMS_TO_TICKS(500));
            if (s_cdc_n == 0) ESP_LOGW(TAG, "no CDC-comm interface in this device");
            for (int i = 0; i < s_cdc_n; i++) try_port(s_cdc_if[i]);
            ESP_LOGI(TAG, "probe done for this device. Unplug and re-plug to run it again");
            waited = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (++waited % 30 == 0) ESP_LOGI(TAG, "still no device after %d s", waited);
    }
}

void app_main(void)
{
    s_old_vprintf = esp_log_set_vprintf(ring_vprintf);
    esp_err_t e = nvs_flash_init();      /* never erased: the knob's WiFi lives there */
    if (e != ESP_OK) ESP_LOGW(TAG, "nvs: %s -- using the Kconfig network", esp_err_to_name(e));
    release_phy();                       /* console on the cable until the host starts */
    wifi_start();
    xTaskCreate(server_task, "logsrv", 4096, NULL, 4, NULL);
    xTaskCreate(usb_task, "usb_probe", 6144, NULL, 5, NULL);
}
