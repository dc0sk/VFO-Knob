/* The QMX's serial port, as the client sees it: bytes in and out, a way to
 * tell the radio is there, and a way to tell it has gone. On the knob it is the
 * ESP32-S3's USB host and a CDC-ACM driver (qmx_usb.c); the host tests have a
 * socket in its place (tools/qmxhost), so the same client runs against a mock.
 */
#ifndef QMX_LINK_H
#define QMX_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Brings the USB host up, a few seconds after boot (the first ones are the
 * flash window: see qmx_usb.c). Returns at once. */
void qmx_link_start(void);

/* Is a QMX attached, ready to be opened? */
bool qmx_link_present(void);

/* Opens its CAT port. False if there is none, or it would not open. */
bool qmx_link_open(void);

/* Up to n bytes, waiting at most `ms` for the first: how many came, 0 for
 * none, -1 once the port is gone and nothing is left to read. */
int qmx_link_read(uint8_t *buf, size_t n, uint32_t ms);

/* All n bytes, or false. A write is never split between two callers. */
bool qmx_link_write(const uint8_t *buf, size_t n);

/* Lets go of the port. Safe to call when it is not open. */
void qmx_link_close(void);

#endif /* QMX_LINK_H */
