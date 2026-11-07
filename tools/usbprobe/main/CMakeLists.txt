idf_component_register(SRCS "probe.c" INCLUDE_DIRS "."
    REQUIRES esp_wifi esp_netif esp_event nvs_flash usb driver esp_timer soc)
