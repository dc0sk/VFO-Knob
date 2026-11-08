# QMX bug report: a CAT-initiated transmission is never ended by the CAT timeout (QB/QC)

For QRP Labs. Reproducible with any serial terminal or ten lines of Python.

## Summary

After `QC<n>;QB1;` the QMX accepts the settings and reads them back as set
(`QB1;QC2;`), but the CAT timeout never acts: a transmission started with `TX;`
(or `TX1;`) continues indefinitely when no further CAT command arrives. Tested
up to 14 s with a 10 s timeout, and 7–9 s with timeouts of 1 and 2 s.

The CAT programming manual describes the CAT timeout as returning the radio to
receive when it is transmitting and no CAT command has been received for the
set time. The behaviour below does not match that.

## Environment

- QMX transceiver, firmware **1_04_004** (reported by `VN;` as `1_04_004QMX`),
  band module: [Hi-band / Lo-band: fill in], serial no.: [fill in]
- USB: `0483:a34c` "QRP Labs QMX Transceiver"; CAT over its USB CDC serial port
  (`/dev/ttyACM0`, 38400 8N1; also seen from an ESP32-S3 USB host)
- Load: dummy load, minimum power
- Nothing else connected to the radio's other serial ports

## Steps to reproduce

1. Open the radio's CAT serial port. Send `RX;` then `TQ;` -> `TQ0;`.
2. Send `QC2;QB1;`, then `QB;QC;` -> `QB1;QC2;` (settings accepted).
3. Send `TX;`. The radio transmits (`TQ1;`).
4. Send **nothing** for 8 s.
5. Send `TQ;`.

Expected: `TQ0;`, the radio returned to receive after about 2 s.
Actual: **`TQ1;`**, still transmitting. It stays that way until `RX;` is sent or
the operator stops it at the radio.

```python
import serial, time
p = serial.Serial('/dev/ttyACM0', 38400, timeout=0.3)
def tx(s, wait=0.4):
    p.reset_input_buffer(); p.write(s.encode()); time.sleep(wait)
    return p.read(200).decode(errors='replace')
try:
    tx("RX;"); print(tx("QC2;QB1;"), tx("QB;QC;"))   # -> QB1;QC2;
    tx("TX;", 0.5)
    time.sleep(8)                                      # no commands at all
    print(tx("TQ;"))                                   # -> TQ1;  (expected TQ0;)
finally:
    tx("RX;")
```

## Variants tried, all the same result (still transmitting)

| Variant | Silence | `TQ;` after |
|---|---|---|
| `QC2;QB1;` then `TX;` | 8.8 s | `TQ1;` |
| `QC2;QB1;` then `TX1;` | 7 s | `TQ1;` |
| `TX;` first, then `QC2;QB1;` | 7 s | `TQ1;` |
| `QC1;QB1;` then `TX;` | 7 s | `TQ1;` |
| `QC10;QB1;` then `TX;` | 14 s | `TQ1;` |

## Real-world consequence

A program or controller that keys the radio over USB cannot rely on the CAT
timeout as a safety net. Observed case: a controller keyed the QMX, the USB
cable was pulled during the over, and the QMX **kept transmitting** until the
operator stopped it at the front panel. With the timeout working as documented,
the radio would have returned to receive about 2 s later.

## Questions

1. Is the timeout meant to apply to a transmission started by `TX;`? Is there a
   menu setting or a different command that enables it (the System menu's CAT
   entries)?
2. If it is a firmware bug: is a fix planned, and in which version?

## Related: the QMX stalls or reboots when the USB link drops while keyed

Reported by the operator after the test above: when the USB connection is lost
while the radio is keyed over CAT, the QMX appears to stall or reboot, and does
not enumerate again on replug until it is power-cycled. A controller that notices
the link loss and reconnects within about 10 s could not reach the radio again.
This fits the second observation below. Not isolated further; it may be the same
fault as the missing CAT timeout (a stuck CAT/USB state after the host vanishes
during a CAT-initiated transmission).

## Second observation (less certain)

After the USB cable is unplugged and replugged while the radio stays powered,
the radio did not re-enumerate on an ESP32-S3 USB host: the host got a short
device descriptor ("device response length 8, expected 16") twice in a row, also
at a cold start of the host with the radio attached. A **power cycle of the
radio** made it enumerate again at once. It enumerated fine on the same host
before the first unplug. Possibly the USB device gets stuck after a
cable pull during a transmission. This one is not isolated further.
