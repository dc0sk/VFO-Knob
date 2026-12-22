# An Icom IC-7200 over its USB port: the ic7200 firmware's implementation of
# radio.h. So far only the link (ic7200_usb.c, the knob's USB host with the
# CP210x driver); the client is not written, and VFO_RADIO=ic7200 is not yet
# in the top-level CMakeLists, so no firmware builds this.
idf_component_register(
    SRCS "ic7200_usb.c"
    INCLUDE_DIRS "."
    REQUIRES vfo_core esp_timer esp_system netlog
    PRIV_REQUIRES usb espressif__usb_host_cp210x_vcp espressif__usb_host_cdc_acm esp_ringbuf
)
