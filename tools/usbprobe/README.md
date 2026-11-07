# USB host probe

A throwaway firmware that answers one question: **can the knob's USB-C port act as a USB host, and does a
QRP Labs QMX enumerate on it?** Not a radio firmware; not part of `VFO_RADIO`.

It sends the radio only reads: `ID;` `FA;` `MD;` `IF;`. It keys nothing.

## Build and flash

    . ~/esp/esp-idf/export.sh
    idf.py -B ~/esp/build_usbprobe build
    idf.py -B ~/esp/build_usbprobe -p /dev/ttyACM0 flash

It keeps the knob's partition table and NVS, so it joins the WiFi the knob already knows, and any radio's
firmware can be flashed back over it.

## Run

1. Boot it. For 20 s the console is still on the cable (the flash window), then the USB host starts and
   the cable's serial port goes away.
2. `nc <knob-ip> 3333` -- the log is on WiFi, and the last 16 kB is replayed on connect.
3. Plug the QMX in. It prints the device and string descriptors, every interface (class, endpoints), a hex dump
   of the configuration descriptor, then opens each CDC port and asks `ID;` `FA;` `MD;` `IF;`.
4. Send the line `reboot` to the log port to restart and hand the PHY back.

## If nothing is attached

The log says "still no device". That alone does not say why. In order:

1. **VBUS**: does the QMX's USB-C port see 5 V? Measure it at the plug. The QMX is self-powered, but an STM32
   with VBUS sensing will not connect without it.
2. **CC**: measure each CC pin of the knob's socket against ground, nothing plugged in. About 0 V (Rd, 5.1 k to
   ground) means the board is a sink only and presents no host. About 1.7-2.4 V (Rp) means it can be one.
3. Try a powered adapter or hub that feeds VBUS to the radio and ties the CC pins to the right roles.
