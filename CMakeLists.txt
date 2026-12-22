cmake_minimum_required(VERSION 3.16)

# ESP-IDF only picks up sdkconfig.defaults and sdkconfig.defaults.<target> on
# its own. sdkconfig.defaults.local (gitignored, holds the WiFi PSK and the
# AetherSDR host) has to be named explicitly or it is silently ignored -- which
# looks exactly like credentials that do not work.
set(_vfo_defaults "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults.local")
    list(APPEND _vfo_defaults "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults.local")
    message(STATUS "VFO: using sdkconfig.defaults.local")
endif()
# Honour a caller-supplied list (used by the USB-networking overlay) rather
# than clobbering it.
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "${_vfo_defaults}")
endif()

# Keep each build directory's configuration to itself. By default IDF writes
# sdkconfig next to the project, so `idf.py -B build_usbnet` and `idf.py -B
# build` share one file: whichever ran last wins, and SDKCONFIG_DEFAULTS is
# only consulted when that file does not yet exist. The failure is silent --
# a USB-networking build comes out with USB networking compiled out, reports
# success, flashes, and simply does nothing.
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()

# The radio this firmware is for: `idf.py -D VFO_RADIO=...`. There is one
# firmware per radio -- they share everything but the radio's client, and
# internal RAM has room for one -- and the image is named for it,
# vfo-knob-<radio>. That name is how a knob tells its own updates from another
# radio's firmware, and which update channel it follows (components/ota).
set(VFO_RADIO "aethersdr" CACHE STRING "The radio this firmware is built for")
set(_vfo_radios aethersdr icom icombt openx6x00 openx6bt jupitersdr svxconnect multiflex k4 qmx ubersdr kiwi owrx websdr setup phone epibeam adsb ais clock weather wifitest tailchaser tctag)
if(NOT VFO_RADIO IN_LIST _vfo_radios)
    message(FATAL_ERROR "VFO_RADIO=${VFO_RADIO}: there is firmware for ${_vfo_radios}")
endif()

# Each radio's client implements components/radio/include/radio.h, so exactly
# one may be built: two would be two definitions of everything in it.
# openx6x00 is an X6100 or X6200 running the OpenX6X00 firmware, whose own TCI
# server speaks what AetherSDR serves: the AetherSDR firmware's TCI client,
# over WiFi. openx6bt is the same radio and the same TCI over Bluetooth: an
# RFCOMM link from the knob's second chip, the WebSocket over it (ws_bt).
# icombt is the icom firmware's client for an IC-705 over Bluetooth: CI-V on
# the radio's serial port (SPP), through the second chip; the PTT keys the
# radio's own microphone (or the headset paired with it).
# jupitersdr is the same client for Zeus SDR, whose station engine
# serves TCI too, on a computer driving an OpenHPSDR radio or a FlexRadio.
# svxconnect is not a radio but an SvxLink reflector: its client speaks the
# reflector protocol, and the dial picks talkgroups instead of frequencies.
# multiflex speaks a FlexRadio's own API, with no computer in between: the
# knob is one of the radio's MultiFlex stations. k4 speaks an Elecraft K4's
# remote protocol (TCP 9205, CAT text and Opus audio in one envelope), the
# knob a remote client of the radio like K4remote. qmx is a QRP Labs QMX on the
# knob's USB-C port, the knob its USB host, speaking the radio's CAT. ubersdr is no radio either,
# but a web receiver -- an UberSDR, over its own protocol -- listened to and
# tuned, with nothing to transmit. kiwi is the same for a KiwiSDR or a
# Web-888, over KiwiSDR's protocol, with its receivers switched live; owrx
# for an OpenWebRX or an OpenWebRX+, over theirs; websdr for PA3FWM's WebSDR
# receivers (websdr.org), over its own. setup
# has no radio at all: it sets up the knob's WiFi from a phone and installs
# one of the others. phone is a telephone: a SIP account, called and answered
# on SVXConnect's face. epibeam is no radio either: it steers an array's beam
# -- a 4-square, or 8 directions -- through EpiCenter, the station's brain,
# its client the link to it. adsb is no radio either: a radar of the aircraft
# round the knob, from an ADS-B feed on the internet or a receiver of one's
# own, after Alex-developer's ADSB-Radar. ais is the same radar for ships:
# their AIS positions from Open Waters or an AIS-catcher of one's own. clock
# is a clock: its faces, the
# time from SNTP. weather is the weather: Open-Meteo's forecast for a place.
# wifitest is no radio either: it measures the WiFi network the knob is on --
# the signal, every drop and why, pings to the router, the radios' hosts and
# the internet -- for a knob whose links drop. tailchaser is no radio either:
# TailChaser repeaters watched and steered through their API, over the LAN,
# the internet or the owner's tailnet (Tailscale, components/microlink), on
# SVXConnect's face. tctag is no radio either: it listens, through the knob's
# own microphone, to a TailChaser repeater played in the room, and reads the
# callsign tag hidden under its audio -- who is talking, and who was.
if(VFO_RADIO MATCHES "^(aethersdr|openx6x00|openx6bt|jupitersdr)$")
    set(_vfo_client tci_client)
elseif(VFO_RADIO STREQUAL "svxconnect")
    set(_vfo_client svx_client)
elseif(VFO_RADIO STREQUAL "multiflex")
    set(_vfo_client flex_client)
elseif(VFO_RADIO STREQUAL "k4")
    set(_vfo_client k4_client)
elseif(VFO_RADIO STREQUAL "qmx")
    set(_vfo_client qmx_client)
elseif(VFO_RADIO STREQUAL "ubersdr")
    set(_vfo_client uber_client)
elseif(VFO_RADIO STREQUAL "kiwi")
    set(_vfo_client kiwi_client)
elseif(VFO_RADIO STREQUAL "owrx")
    set(_vfo_client owrx_client)
elseif(VFO_RADIO STREQUAL "websdr")
    set(_vfo_client wsdr_client)
elseif(VFO_RADIO STREQUAL "setup")
    set(_vfo_client setup_client)
elseif(VFO_RADIO STREQUAL "phone")
    set(_vfo_client phone_client)
elseif(VFO_RADIO STREQUAL "epibeam")
    set(_vfo_client epi_client)
elseif(VFO_RADIO STREQUAL "adsb")
    set(_vfo_client adsb_client)
elseif(VFO_RADIO STREQUAL "ais")
    set(_vfo_client ais_client)
elseif(VFO_RADIO STREQUAL "clock")
    set(_vfo_client clock_client)
elseif(VFO_RADIO STREQUAL "weather")
    set(_vfo_client weather_client)
elseif(VFO_RADIO STREQUAL "wifitest")
    set(_vfo_client wifitest_client)
elseif(VFO_RADIO STREQUAL "tailchaser")
    set(_vfo_client tailchaser_client)
elseif(VFO_RADIO STREQUAL "tctag")
    set(_vfo_client tctag_client)
else()
    set(_vfo_client icom_client)
endif()
foreach(_c tci_client icom_client svx_client flex_client k4_client qmx_client ic7200_client uber_client kiwi_client owrx_client wsdr_client
           setup_client phone_client epi_client adsb_client ais_client clock_client weather_client wifitest_client
           tailchaser_client tctag_client)
    if(NOT _c STREQUAL _vfo_client)
        list(APPEND EXCLUDE_COMPONENTS ${_c})
    endif()
endforeach()
# Tailscale (MicroLink) is the tailchaser firmware's alone.
if(NOT VFO_RADIO STREQUAL "tailchaser")
    list(APPEND EXCLUDE_COMPONENTS microlink)
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# The component manager records what it resolved in a lock file, and the two
# firmwares resolve different sets -- the icom one has no WebSocket client --
# so a shared file was rewritten by every build of the other radio, and a
# release refuses a tree that has changed. The AetherSDR firmware keeps
# dependencies.lock; any other radio's has its own.
if(NOT VFO_RADIO STREQUAL "aethersdr")
    idf_build_set_property(DEPENDENCIES_LOCK dependencies.${VFO_RADIO}.lock)
endif()
# For components that call the client (main, webcfg), and for code that looks
# different per radio: VFO_RADIO_AETHERSDR, VFO_RADIO_ICOM, VFO_RADIO_OPENX6X00,
# VFO_RADIO_JUPITERSDR, VFO_RADIO_SVXCONNECT, VFO_RADIO_MULTIFLEX, VFO_RADIO_K4, VFO_RADIO_QMX,
# VFO_RADIO_UBERSDR, VFO_RADIO_KIWI, VFO_RADIO_OWRX, VFO_RADIO_WEBSDR,
# VFO_RADIO_SETUP, VFO_RADIO_PHONE,
# VFO_RADIO_EPIBEAM, VFO_RADIO_ADSB, VFO_RADIO_AIS, VFO_RADIO_CLOCK, VFO_RADIO_WEATHER,
# VFO_RADIO_WIFITEST, VFO_RADIO_TAILCHASER or VFO_RADIO_TCTAG is defined as 1.
idf_build_set_property(VFO_RADIO_CLIENT ${_vfo_client})
string(TOUPPER "${VFO_RADIO}" _vfo_radio_uc)
idf_build_set_property(COMPILE_DEFINITIONS "VFO_RADIO_${_vfo_radio_uc}=1" APPEND)
# openx6bt is OpenX6X00's firmware in all but the link: VFO_RADIO_OPENX6X00 as
# well, and VFO_BT_RADIO for what is Bluetooth's -- the radio's link through
# the second chip, which then carries no headset.
if(VFO_RADIO STREQUAL "openx6bt")
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_RADIO_OPENX6X00=1" APPEND)
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_BT_RADIO=1" APPEND)
endif()
# icombt is the icom firmware in all but the link, as openx6bt is OpenX6X00's:
# VFO_RADIO_ICOM as well, and VFO_BT_RADIO -- CI-V over the IC-705's
# Bluetooth serial port, through the second chip, which then carries no
# headset. No audio crosses it: an over is the radio's own microphone's.
if(VFO_RADIO STREQUAL "icombt")
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_RADIO_ICOM=1" APPEND)
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_BT_RADIO=1" APPEND)
endif()
# Web SDRs as a second receiver (components/sdr_rx): for the radios with a
# receiver of their own to set one beside -- not a reflector, nor AetherSDR,
# which is an SDR already -- and beside an UberSDR, a KiwiSDR. The kiwi
# firmware's receivers are that same list: one in use in the left ear, and
# another of them in the right, an antenna against another.
if(VFO_RADIO MATCHES "^(icom|multiflex|ubersdr|kiwi)$")
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_HAS_SDR=1" APPEND)
endif()
# A firmware that only receives: no PTT, no microphone, no transmit face.
# The OpenWebRX one has no web SDR beside it (no VFO_HAS_SDR): a second
# receiver's session would double what WiFi carries, the waterfall in it;
# nor has the WebSDR one, for now.
if(VFO_RADIO MATCHES "^(ubersdr|kiwi|owrx|websdr)$")
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_RX_ONLY=1" APPEND)
endif()
# For trying the face's touch without a transmitter: -D VFO_PTT_DRY_RUN=1
# logs every PTT tap and sends none to the radio, and the slab says TEST.
# Never for a release.
if(VFO_PTT_DRY_RUN)
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_PTT_DRY_RUN=1" APPEND)
    message(WARNING "VFO_PTT_DRY_RUN: this build's PTT keys nothing")
endif()
# For the settings' bench tests (components/kvstore/kv_test.c): -D VFO_KV_TEST=1
# adds /api/kv and /api/kv/test -- a writer that never stops, for power cuts,
# and made-up card faults for the next start -- and a namespace of its own,
# "kvtest", on the card. Never for a release.
if(VFO_KV_TEST)
    idf_build_set_property(COMPILE_DEFINITIONS "VFO_KV_TEST=1" APPEND)
    message(WARNING "VFO_KV_TEST: this build has the settings' test endpoints")
endif()
project(vfo-knob-${VFO_RADIO})
