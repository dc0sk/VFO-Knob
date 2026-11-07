# A QRP Labs QMX over its USB-C port: the qmx firmware's implementation of
# radio.h (VFO_RADIO=qmx). qmx_parse.c is pure C, the host tests' too
# (test/host); qmx_usb.c is the knob's USB host, and the one file the host
# harness (tools/qmxhost) replaces.
idf_component_register(
    SRCS "qmx_client.c" "qmx_parse.c" "qmx_usb.c"
    INCLUDE_DIRS "."
    REQUIRES radio vfo_core esp_timer esp_system netlog
    PRIV_REQUIRES usb espressif__usb_host_cdc_acm esp_ringbuf
)
