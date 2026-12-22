/* The IC-7200's CI-V port, as the client will see it: bytes in and out, a way
 * to tell the radio is there, and a way to tell it has gone. On the knob it is
 * the ESP32-S3's USB host and Espressif's CP210x driver (ic7200_usb.c): the
 * radio's USB port is a Silicon Labs CP210x USB-to-UART bridge, a vendor-class
 * device with no CDC interface, so qmx_usb.c's plain CDC-ACM open does not
 * find it. The bytes are CI-V frames (vfo_core's civ_link.h cuts them).
 *
 * Same shape as qmx_link.h on purpose, so a host harness can stand a socket in
 * its place the way tools/qmxhost does for the QMX.
 */
#ifndef IC7200_LINK_H
#define IC7200_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Brings the USB host up, a while after boot (the flash window: see
 * ic7200_usb.c). Returns at once. */
void ic7200_link_start(void);

/* Is a CP210x attached, ready to be opened? */
bool ic7200_link_present(void);

/* Opens the port at `baud`, 8N1, with DTR and RTS LOW. The radio's
 * "CI-V USB Baud Rate" menu item must name the same rate. False if there is
 * none, or it would not open. */
bool ic7200_link_open(uint32_t baud);

/* Up to n bytes, waiting at most `ms` for the first: how many came, 0 for
 * none, -1 once the port is gone and nothing is left to read. */
int ic7200_link_read(uint8_t *buf, size_t n, uint32_t ms);

/* All n bytes, or false. A write is never split between two callers. */
bool ic7200_link_write(const uint8_t *buf, size_t n);

/* Lets go of the port. Safe to call when it is not open. */
void ic7200_link_close(void);

#endif /* IC7200_LINK_H */
