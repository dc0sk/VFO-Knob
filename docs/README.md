# VFO-Knob guides

One guide per firmware: what the knob shows and what your hand does, step by
step, with the knob's own screens. Written to be read here and pulled into the
website as they are — plain Markdown, and SVG pictures beside each page.

| Guide | Firmware |
|---|---|
| [Setup](setup.md) | `vfo-knob-setup` — what every knob ships with: WiFi from a phone, then the firmware for your radio |
| [Icom](icom.md) | `vfo-knob-icom` — the IC-705, the IC-7610, the IC-9700 and the IC-R8600 receiver, over the radio's own LAN |
| [QMX](qmx.md) | `vfo-knob-qmx` — a QRP Labs QMX on the knob's USB-C port, the knob its USB host; beta; runs on a QMX, PTT keys but the radio's CAT timeout does not work (see its known limit) |
| [FlexRadio](multiflex.md) | `vfo-knob-multiflex` — a MultiFlex station, on the LAN and through SmartLink |
| [Elecraft K4](k4.md) | `vfo-knob-k4` — a remote client of a K4: tune, mode, passband, DSP, PTT with audio both ways, over WiFi, tried on one K4; help wanted with testing |
| [OpenX6X00](openx6x00.md) | `vfo-knob-openx6x00` — a Xiegu X6100 running OpenX6X00, over the radio's own TCI on WiFi, found as x6100.local |
| [JupiterSDR](jupitersdr.md) | `vfo-knob-jupitersdr`, a beta — a client for Zeus SDR, over its TCI on WiFi; help wanted with testing |
| [AetherSDR](aethersdr.md) | `vfo-knob-aethersdr` — a dial for AetherSDR, over the USB cable or WiFi |
| [SVXConnect](svxconnect.md) | `vfo-knob-svxconnect` — a node on an SvxLink reflector, no radio needed |
| [Telephone](phone.md) | `vfo-knob-phone` — a telephone on one SIP account: favourites on the dial, a keypad, a call history, Google Contacts |
| [UberSDR](ubersdr.md) | `vfo-knob-ubersdr` — a dial for an UberSDR web receiver: its spots and voices, SSTV pictures, and a KiwiSDR beside it |
| [Kiwi888](kiwi.md) | `vfo-knob-kiwi` — a dial for KiwiSDR and Web-888 web receivers: up to four, another a swipe away, a second in the right ear, no radio needed |
| [EpiBeam](epibeam.md) | `vfo-knob-epibeam`, a beta — a phased array's beam switch: a 4-square or 8 directions, a direction a detent, counted out in clicks, for EpiCenter |
| [ADS-B Radar](adsb.md) | `vfo-knob-adsb` — a radar of the aircraft round you, from adsb.fi, adsb.lol, airplanes.live or your own receiver: the range on the dial, alerts, a tap for an aircraft's route |
| [Clock](clock.md) | `vfo-knob-clock` — a clock for the shack: local time on the hands, UTC on a 24-hour ring, four faces on the dial, ten alarms |
| [Weather](weather.md) | `vfo-knob-weather` — a weather station for one place, from Open-Meteo: now, the next 24 hours, the next 5 days |
| [WiFi Test](wifitest.md) | `vfo-knob-wifitest` — for a knob whose links drop: the WiFi network measured, its signal, every drop and why, pings to the router, the radio and the internet, the channels round it, and a report to paste |
| [TailChaser](tailchaser.md) | `vfo-knob-tailchaser` — a remote for TailChaser repeaters, over the LAN, the internet or your tailnet: who is talking and their signal, what the repeater transmits on the jack or a speaker, its receiver and transmitter blocked from the knob |
| [TailChaser Tag](tctag.md) | `vfo-knob-tctag` (beta) — who is talking on a TailChaser repeater played near the knob, read from the callsign tag under its audio through the knob's own microphone; the list of who was heard; optionally each new callsign said out loud |
| [The screensaver](screensaver.md) | every firmware's — Matrix rain, an analog or a digital clock, the frequency drifting — then dimmed, then dark, each after the minutes set |
| [A Bluetooth headset or speaker](headset.md) | the companion firmware on the knob's second chip — a headset as the knob's ear, microphone and PTT, or a speaker as its ear, on every firmware with sound — all but setup, EpiBeam, ADS-B Radar, Weather and WiFi Test; the Clock's alarms ring in it |

## The pictures

Each picture in `docs/<firmware>/` is drawn by `tools/mkdocs.py` from the
firmware's own texts, positions and colours — the same helpers that draw the
README's faces (`tools/mkdisplay.py`) — so they show what the knob shows.
When a screen changes in the firmware, change it there and run

```sh
python3 tools/mkdocs.py            # every guide's pictures
python3 tools/mkdocs.py setup      # one guide's
```

The pictures carry no scripts and no web fonts, and their ids are unique per
file, so they work as images and inline alike. A value in an editor's panel
is fitted as the knob fits it, with Montserrat's own widths read from LVGL's
font files (under `managed_components/`, fetched by the first
`idf.py build`), and a browser draws it that wide whatever font it has. The
frequency readout is the knob's Hack: each digit in the place `dig_place()`
gives it, named in Hack, then in the faces nearest it (DejaVu Sans Mono,
Menlo, Consolas) and last any monospace one, and drawn as wide as Hack's
advance in `components/ui/font_hack_46.c`.
