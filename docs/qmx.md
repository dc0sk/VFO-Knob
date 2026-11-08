# The QRP Labs QMX firmware

`vfo-knob-qmx` makes the knob the dial and the key of a
[QRP Labs QMX](https://qrp-labs.com/qmx.html) (and the QMX+): a plain **USB-C
cable** from the knob to the radio, the knob its USB *host*, nothing in
between. The dial tunes, the slab keys, the S-meter and the transmit meters
(power, SWR) show what the radio measures. There is no audio: the knob sits at
the radio on its cable, so you talk into the **radio's own microphone** and hear
its speaker. A **beta**, and not yet run on a radio by this firmware: see
*What was tried*.

## Set the radio up

1. Firmware 1_04_004 or later (earlier ones were not read).
2. **Voice**: in the radio's menu, set the SSB transmit source to the
   microphone (the CAT command `SS2`), or a voice over carries no voice.
   The knob logs the radio's setting when it connects.
3. Connect the knob's USB-C port to the QMX's USB-C port with a plain USB-C
   cable, **in the orientation that reaches the knob's ESP32-S3**. The knob's
   USB-C socket is shared with a second chip (an ESP32-C6): one way round
   reaches the S3, the other that chip. If nothing happens, turn the plug over.
4. Power the QMX as usual (6-12 V on its barrel jack). The QMX is self-powered;
   a plain cable between the two was enough for it to enumerate with the probe
   (`tools/usbprobe`), and whether the knob supplies VBUS is not known.

Nothing else is set on the knob: there is no address, port or password. WiFi
still works (the configuration page, the log, the updates).

## The cable's serial port is gone, and the way back in

The USB host takes the USB port from the serial console, so with this firmware
the knob's log is on **WiFi** (`nc <the knob's address> 3333`) and there is no
serial port on the cable once the host is up. To reflash it:

- The host starts **20 seconds after any reset**. In that window the ROM's serial
  port is up and `esptool` can connect and reset the chip into download mode.
- A reset is a **restart from the configuration page**, an update, or a power
  cycle. (The log port's `reboot` is refused on WiFi, as on every firmware: it
  works only over the USB network, which this firmware does not have.)

## What it does

| | |
|---|---|
| **Dial** | tunes the radio (`FA`); the radio says what it took -- a frequency out of its bands is refused (`?`) and the dial returns to the radio's own |
| **Mode** | USB, LSB, CW, CW-R, AM, digu (FSK) and digl (FSK reverse). SWR-tune (`MD8`) is never sent: it transmits |
| **RIT** | set from the dial's editor (`RC`, then `RU` or `RD`, `RT`) |
| **S-meter** | `SM`, asked every 150 ms in receive. **The reply's format is a guess** -- the manual gives no example -- and the first replies are logged |
| **Power, SWR** | `PC` and `SW`, asked while keyed |
| **PTT** | `TX;` / `RX;`, with the safety below |

Not there: RF gain, AGC, filters, memories, the tuner, the antennas, a tune
carrier. The face is the other firmwares', in black, white and a blue of our own
choosing.

## The key, and what ends it

**Known limit: the radio's CAT timeout does not work (firmware 1_04_004).** The
knob sets it (`QB1`, `QC2`) and reads both back as set, as the manual describes
it: a radio that is transmitting and hears no command for 2 seconds should return
to receive. Measured on a QMX on 2026-11-08, it never does: a `TX;` followed by
silence stays on the air for as long as we waited (14 s), with every ordering and
timeout tried (`docs/qmx-bug-cat-timeout.md`, written for QRP Labs). So if the
cable is pulled or the knob dies **while keyed, the QMX keeps transmitting until
the operator stops it at the radio** -- the knob sits next to the radio for this
reason, and the front panel is the stop that always works. Keying stays on
because the cable is short and the operator is there; know that it is not
fail-safe. While keyed the knob still asks the radio something every 150 ms, so
the day the radio's timeout works, it will act as designed.

On top of that the knob's usual PTT machine runs, as on every firmware: a key
the radio never takes ends at the 1.5 s deadline and is unkeyed; a key it
refuses (`?`) ends at once with REFUSED on the face, **and the knob asks for
receive** -- a `?` does not say which command it answers, so it is never taken as
proof that the radio is not keying; only an answer to a `TQ;` asked together with
the `RX;` says the radio is back on receive; and a transmit that follows a key
the knob sent and never saw confirmed -- within 8 s of its `TX;` -- is the knob's
own, and is unkeyed. Every way out of an over says `RX;`. A lost link climbs the
teardown ladder, whose last rung on the other firmwares is a reboot. Here it is
not: a reboot cannot unkey a radio the knob can no longer reach, and it would
clear the face that has to say so. Instead the face shows **KEYED LOST** for as
long as there is no link, and the knob logs that the radio may still be
transmitting. When the link is back, the first thing the knob asks is `TQ;`: if
the radio is still on the air the key was the knob's own, and it sends `RX;`
(again every second) until a `TQ;` says receive.

The radio's CAT timeout is read again every 2 s while idle: if someone turns it
off, keying is no longer allowed. If the port ever echoes what it is sent (the
radio's terminal mode does), nothing it says can be believed, and keying is not
allowed either.

A transmission the knob did not start -- the radio's own key, a program on
another of its serial ports -- is shown and **never unkeyed unasked**. A tap on
the slab while the face shows TX does ask: it sends `RX;`. And a key is never
sent onto a radio that is transmitting already.

## What was tried

- **On a QMX** (`tools/usbprobe`, a throwaway firmware, 2026-11-07, DC0SK's
  Lo-band QMX): it enumerates on the knob's USB host over a plain USB-C cable
  at full speed (`0483:a34c`, manufacturer "QRP Labs"), offers one serial port
  and a USB sound card (24-bit stereo, 48 kHz), and answers `ID;` (`ID020;`),
  `FA;`, `MD;` and `IF;` as the manual says. Its configuration descriptor is 268
  bytes, which is why `sdkconfig.qmx` raises the host's control-transfer limit.
- **On a PC** (`tools/qmxhost`): the knob's own client against a mock QMX
  (`tools/mock_qmx.py`) -- basic (also with every reply a byte at a time), a
  refused key, a key the radio ignores, a key it takes late, a radio whose CAT
  timeout cannot be set (the mock honours the timeout, a real QMX does not), a cable pulled and put back while keyed, a five-second
  over, a front-panel retune and a radio that falls silent -- and a standing
  self-test (`tools/qmxhost/sabotage.py`) that removes four safety mechanisms in
  turn and checks the scenario meant to catch each then fails.
- **Not yet: this firmware on a radio.** The mock is built from the manual; what
  a real QMX does differently is what the first run will show. Please report it,
  with the knob's log (`nc <knob> 3333`).

## An idea for later: a spectrum scope

The QMX has an IQ mode (`Q9`) that streams its raw samples to the USB sound card.
A scope on the knob's glass could come of that. It needs a USB-audio *host* driver
that reads the radio's isochronous stream (48 kHz, 24-bit, stereo), which the
ESP32-S3's host stack may or may not manage. Nothing of it is tried.
