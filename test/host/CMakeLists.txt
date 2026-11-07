# Host-side tests for components/vfo_core, the FlexRadio API's parsing, the
# second chip's reading of a device's battery, the knob's own battery, the
# headset's mix and a Bluetooth headset's or speaker's level,
# components/kiwi_proto, components/owrx_proto, and the owners' limits -- the web SDR's and the kiwi
# firmware's receiver's -- against a mock receiver, in the clear and behind
# TLS; and the openwebrx firmware's pages (components/webcfg) in headless
# Chromium against its mock. No cross-compiler; of ESP-IDF only its mbedTLS
# sources, for the receivers' TLS, where its tree is (below).
#
#   cmake -B build_host -S test/host
#   cmake --build build_host
#   ctest --test-dir build_host --output-on-failure
#   ctest --test-dir build_host -L mock --output-on-failure    # the mock alone
#   ctest --test-dir build_host -L tls --output-on-failure     # ...every receiver behind TLS
#
# The tests against the mocks open sockets on 127.0.0.1 only; run them in a
# network namespace of their own to be sure of it:
#   unshare -rn sh -c 'ip link set lo up; ctest --test-dir build_host -j6'

cmake_minimum_required(VERSION 3.16)
project(vfo_core_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# mbedTLS, for the receivers' TLS (components/kiwi_proto/kiwi_tls.c): the
# knob's own, from ESP-IDF's tree -- not a TLS library of the PC's standing
# in for it -- built as the knob has it, TLS 1.2 (shim/mbedtls_cfg), and
# before the sanitizers below: its code is not what is tried here. Without an
# ESP-IDF tree ($IDF_PATH, ~/esp/esp-idf, or -D MBEDTLS_DIR=) the harnesses
# speak in the clear only, and their TLS runs are left out.
set(MBEDTLS_DIR "" CACHE PATH "mbedTLS's sources: ESP-IDF's components/mbedtls/mbedtls")
if(NOT MBEDTLS_DIR)
    foreach(_idf "$ENV{IDF_PATH}" "$ENV{HOME}/esp/esp-idf")
        if(_idf AND EXISTS "${_idf}/components/mbedtls/mbedtls/library/ssl_tls.c")
            set(MBEDTLS_DIR "${_idf}/components/mbedtls/mbedtls")
            break()
        endif()
    endforeach()
endif()
if(MBEDTLS_DIR)
    file(GLOB _mbedtls_srcs "${MBEDTLS_DIR}/library/*.c")
    add_library(mbedtls_host STATIC ${_mbedtls_srcs})
    target_include_directories(mbedtls_host PUBLIC "${MBEDTLS_DIR}/include"
                               "${CMAKE_CURRENT_SOURCE_DIR}/shim/mbedtls_cfg")
    target_include_directories(mbedtls_host PRIVATE "${MBEDTLS_DIR}/library")
    target_compile_definitions(mbedtls_host PUBLIC MBEDTLS_USER_CONFIG_FILE="kiwi_mbedtls_host.h")
    target_compile_options(mbedtls_host PRIVATE -O2 -w)
    set(KIWI_TLS ON)
    message(STATUS "TLS for the kiwi harnesses: mbedTLS from ${MBEDTLS_DIR}")
else()
    set(KIWI_TLS OFF)
    message(STATUS "TLS for the kiwi harnesses: none -- no mbedTLS sources found")
endif()

# The parser is fed arbitrary bytes off the network, so build the tests with
# sanitizers -- this is where a fuzzer earns its keep. Before the first
# target: add_compile_options() reaches only the targets made after it, and
# vfo_core -- the TCI parser, the PTT machine -- had been built without.
option(VFO_SANITIZE "Build host tests with ASan/UBSan" ON)
if(VFO_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -g)
    add_link_options(-fsanitize=address,undefined)
endif()

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../../components/vfo_core)

add_library(vfo_core STATIC
    ${CORE}/src/tci_parse.c
    ${CORE}/src/echo_ring.c
    ${CORE}/src/antiecho.c
    ${CORE}/src/vfo_tune.c
    ${CORE}/src/ptt_fsm.c
    ${CORE}/src/beam.c
    ${CORE}/src/adsb.c
    ${CORE}/src/ais.c
    ${CORE}/src/weather.c
    ${CORE}/src/alarm.c
    ${CORE}/src/wifitest.c
    ${CORE}/src/civ_link.c
    ${CORE}/src/icom_power.c
    ${CORE}/src/tag.c
    ${CORE}/src/tag_hist.c
)
target_include_directories(vfo_core PUBLIC ${CORE}/include)
target_compile_options(vfo_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(vfo_core PUBLIC m)

enable_testing()
# test_civ_link: the icombt firmware's CI-V off the IC-705's Bluetooth
# serial port (components/vfo_core/src/civ_link.c). test_icom_power: the icom
# firmware waking a radio in standby, and putting it back (icom_power.c).
foreach(t test_tci_parse test_echo_ring test_tune test_ptt_fsm fuzz_tci test_civ_link
          test_icom_power test_icom_pcm)
    add_executable(${t} src/${t}.c)
    target_link_libraries(${t} PRIVATE vfo_core)
    target_compile_options(${t} PRIVATE -Wall -Wextra)
    add_test(NAME ${t} COMMAND ${t})
endforeach()

# The FlexRadio API's parsing (components/flex_client/flex_parse.c): pure C,
# taken here as the knob takes it -- discovery packets and memory statuses
# come off the network. radio.h's list helper beside it, with esp_err.h's
# few names from stub/.
set(FLEX ${CMAKE_CURRENT_SOURCE_DIR}/../../components/flex_client)
add_library(flex_parse STATIC ${FLEX}/flex_parse.c)
target_include_directories(flex_parse PUBLIC ${FLEX} ${FLEX}/include)
target_compile_options(flex_parse PRIVATE -Wall -Wextra -Wpedantic -Werror)
foreach(t test_flex_parse test_radio_list)
    add_executable(${t} src/${t}.c)
    target_link_libraries(${t} PRIVATE flex_parse)
    target_include_directories(${t} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../../components/radio/include
        ${CMAKE_CURRENT_SOURCE_DIR}/stub)
    target_compile_options(${t} PRIVATE -Wall -Wextra)
    add_test(NAME ${t} COMMAND ${t})
endforeach()

# The Elecraft K4's remote protocol (components/k4_client/k4_parse.c): pure C,
# taken here as the knob takes it -- the envelope, the audio packet and the
# CAT text all come off the network.
set(K4 ${CMAKE_CURRENT_SOURCE_DIR}/../../components/k4_client)
add_library(k4_parse STATIC ${K4}/k4_parse.c)
target_include_directories(k4_parse PUBLIC ${K4})
target_compile_options(k4_parse PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_k4_parse src/test_k4_parse.c)
target_link_libraries(test_k4_parse PRIVATE k4_parse)
target_compile_options(test_k4_parse PRIVATE -Wall -Wextra)
add_test(NAME test_k4_parse COMMAND test_k4_parse)

# The QRP Labs QMX's CAT (components/qmx_client/qmx_parse.c): pure C, taken here
# as the knob takes it -- replies off a USB serial port, in pieces of any size.
set(QMX ${CMAKE_CURRENT_SOURCE_DIR}/../../components/qmx_client)
add_library(qmx_parse STATIC ${QMX}/qmx_parse.c)
target_include_directories(qmx_parse PUBLIC ${QMX})
target_compile_options(qmx_parse PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_qmx_parse src/test_qmx_parse.c)
target_link_libraries(test_qmx_parse PRIVATE qmx_parse)
target_compile_options(test_qmx_parse PRIVATE -Wall -Wextra)
add_test(NAME test_qmx_parse COMMAND test_qmx_parse)

# The settings' copies on the SD card and the merge of NVS into them
# (components/kvstore's kv_tlv.c and kv_merge.c): pure C, taken here as the
# knob takes it -- a copy is read off a card that may have lost power mid-write.
set(KVS ${CMAKE_CURRENT_SOURCE_DIR}/../../components/kvstore)
add_library(kv_pure STATIC ${KVS}/kv_tlv.c ${KVS}/kv_merge.c)
target_include_directories(kv_pure PUBLIC ${KVS})
target_compile_options(kv_pure PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_kv src/test_kv.c)
target_link_libraries(test_kv PRIVATE kv_pure)
target_compile_options(test_kv PRIVATE -Wall -Wextra)
add_test(NAME test_kv COMMAND test_kv)

# The second chip's reading of a device's battery (companion/main/batt.c):
# pure C, taken here as the chip takes it -- the AT commands a headset or a
# speaker sends come off the air.
set(COMPANION ${CMAKE_CURRENT_SOURCE_DIR}/../../companion/main)
add_library(batt STATIC ${COMPANION}/batt.c)
target_include_directories(batt PUBLIC ${COMPANION})
target_compile_options(batt PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_batt_at src/test_batt_at.c)
target_link_libraries(test_batt_at PRIVATE batt)
target_compile_options(test_batt_at PRIVATE -Wall -Wextra)
add_test(NAME test_batt_at COMMAND test_batt_at)

# The knob's own battery, from its 5 V rail (components/board/knob_batt.c):
# pure C, fed here the readings the battery knob gave, and a run-down.
set(BOARD ${CMAKE_CURRENT_SOURCE_DIR}/../../components/board)
add_library(knob_batt STATIC ${BOARD}/knob_batt.c)
target_include_directories(knob_batt PUBLIC ${BOARD}/include)
target_compile_options(knob_batt PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_knob_batt src/test_knob_batt.c)
target_link_libraries(test_knob_batt PRIVATE knob_batt m)
target_compile_options(test_knob_batt PRIVATE -Wall -Wextra)
add_test(NAME test_knob_batt COMMAND test_knob_batt)

# The mix a Bluetooth headset or speaker takes (components/audio/mix_tap.h),
# before the volume: a block past full scale brought down whole, not clipped.
add_executable(test_mix_tap src/test_mix_tap.c)
target_include_directories(test_mix_tap PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../components/audio)
target_link_libraries(test_mix_tap PRIVATE m)
target_compile_options(test_mix_tap PRIVATE -Wall -Wextra)
add_test(NAME test_mix_tap COMMAND test_mix_tap)

# A Bluetooth headset's or speaker's level (components/bt_link/bt_level.c):
# pure C -- its steps and gains, the defaults, the gain on top of the VOLUME,
# the gain turned down smoothly where a loud passage would pass full scale,
# and the devices it is kept for -- fed here the tap's own sums from before
# levels to match.
set(BTLINK ${CMAKE_CURRENT_SOURCE_DIR}/../../components/bt_link)
add_library(bt_level STATIC ${BTLINK}/bt_level.c)
target_include_directories(bt_level PUBLIC ${BTLINK}/include)
target_compile_options(bt_level PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_bt_level src/test_bt_level.c)
target_link_libraries(test_bt_level PRIVATE bt_level m)
target_compile_options(test_bt_level PRIVATE -Wall -Wextra)
add_test(NAME test_bt_level COMMAND test_bt_level)

# The Bluetooth devices this knob has connected (components/bt_link/bt_known.c):
# pure C -- the order, the eight at most, and what comes back from NVS.
add_library(bt_known STATIC ${BTLINK}/bt_known.c)
target_include_directories(bt_known PUBLIC ${BTLINK}/include)
target_compile_options(bt_known PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_bt_known src/test_bt_known.c)
target_link_libraries(test_bt_known PRIVATE bt_known)
target_compile_options(test_bt_known PRIVATE -Wall -Wextra)
add_test(NAME test_bt_known COMMAND test_bt_known)

# A speaker-mic's PTT keys (components/bt_link/bt_pttkeys.c, and the
# companion's half in bt_pttkeys.h; GitHub #54): pure C -- off until chosen,
# one device only, a press begun by its own key and never by a heartbeat,
# and every way one ends -- on made-up sequences of what others measured.
add_library(bt_pttkeys STATIC ${BTLINK}/bt_pttkeys.c)
target_include_directories(bt_pttkeys PUBLIC ${BTLINK}/include)
target_compile_options(bt_pttkeys PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_bt_pttkeys src/test_bt_pttkeys.c)
target_link_libraries(test_bt_pttkeys PRIVATE bt_pttkeys)
target_compile_options(test_bt_pttkeys PRIVATE -Wall -Wextra)
add_test(NAME test_bt_pttkeys COMMAND test_bt_pttkeys)

# A radio's byte stream between the two chips
# (components/bt_link/include/bt_link_stream.h, both chips' code): every byte
# once and in order through a wire that loses, doubles and delays frames,
# never past the receiver's room.
add_executable(test_bt_stream src/test_bt_stream.c)
target_include_directories(test_bt_stream PRIVATE ${BTLINK}/include)
target_compile_options(test_bt_stream PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME test_bt_stream COMMAND test_bt_stream)

# The jack's level (components/audio/jack_level.c): pure C -- its steps and
# gains, the block it holds back, and a loud passage turned down ahead of it
# rather than clipped, both ears alike.
add_library(jack_level STATIC ${CMAKE_CURRENT_SOURCE_DIR}/../../components/audio/jack_level.c)
target_include_directories(jack_level PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../../components/audio)
target_compile_options(jack_level PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_jack_level src/test_jack_level.c)
target_link_libraries(test_jack_level PRIVATE jack_level m)
target_compile_options(test_jack_level PRIVATE -Wall -Wextra)
add_test(NAME test_jack_level COMMAND test_jack_level)

# EpiBeam's directions (components/vfo_core/src/beam.c): their names and
# headings, the dial's steps round and round, a touch's direction, and a
# beam carried from one array to the other.
add_executable(test_beam src/test_beam.c)
target_link_libraries(test_beam PRIVATE vfo_core)
target_compile_options(test_beam PRIVATE -Wall -Wextra)
add_test(NAME test_beam COMMAND test_beam)

# ADS-B Radar's arithmetic (components/vfo_core/src/adsb.c): a feed's
# aircraft read without a tree, distance and bearing, the ranges and the
# dial, the bands, the filter and the alerts, adsbdb's route, and the map's
# committed tables (components/adsb_client/tables).
add_executable(test_adsb src/test_adsb.c)
target_link_libraries(test_adsb PRIVATE vfo_core)
target_compile_options(test_adsb PRIVATE -Wall -Wextra)
target_compile_definitions(test_adsb PRIVATE
    ADSB_TABLES="${CMAKE_CURRENT_SOURCE_DIR}/../../components/adsb_client/tables")
add_test(NAME test_adsb COMMAND test_adsb)

# The Weather firmware's arithmetic (components/vfo_core/src/weather.c):
# Open-Meteo's forecast read without a tree -- whole, cut short at every
# byte, with nulls and a unit's key of the same name -- the WMO codes, and
# the units.
add_executable(test_weather src/test_weather.c)
target_link_libraries(test_weather PRIVATE vfo_core)
target_compile_options(test_weather PRIVATE -Wall -Wextra)
add_test(NAME test_weather COMMAND test_weather)

# The WiFi Test firmware's arithmetic (components/vfo_core/src/wifitest.c):
# the pings' counts and their minute, the signal's, the events, the counts
# begun again, the reasons in words, and the verdict, the worst first.
add_executable(test_wifitest src/test_wifitest.c)
target_link_libraries(test_wifitest PRIVATE vfo_core)
target_compile_options(test_wifitest PRIVATE -Wall -Wextra)
add_test(NAME test_wifitest COMMAND test_wifitest)

# TailChaser's callsign tag (components/vfo_core/src/tag.c): the format against
# TailChaser's vectors.json (src/tag_vectors.h), and the decoder on tags made
# here and on noise alone. TailChaser's recordings are not in the repository:
# -D TAG_WAV_DIR=<their folder> reads them too.
set(TAG_WAV_DIR "" CACHE PATH "TailChaser's tag recordings (optional)")
add_executable(test_tag src/test_tag.c)
target_link_libraries(test_tag PRIVATE vfo_core)
target_compile_options(test_tag PRIVATE -Wall -Wextra -O2)
add_test(NAME test_tag COMMAND test_tag)
if(TAG_WAV_DIR)
    set_tests_properties(test_tag PROPERTIES ENVIRONMENT "TAG_WAV_DIR=${TAG_WAV_DIR}")
endif()
# ...and a tool that reads it in any WAV: tag_wav FILE... (-v: every reading).
add_executable(tag_wav src/tag_wav.c)
target_link_libraries(tag_wav PRIVATE vfo_core)
target_compile_options(tag_wav PRIVATE -Wall -Wextra -O2)

# The TailChaser firmware's API without the network
# (components/tailchaser_client/tc_proto.c): a node's status as TailChaser
# writes it -- a transmit site with its receive site inside, a simplex node,
# a receive site not answering -- the block, errors, the S-meter, HTTP
# answers whole and cut short, the addresses the page takes. cJSON is
# ESP-IDF's, as the knob has it.
set(TAILCHASER ${CMAKE_CURRENT_SOURCE_DIR}/../../components/tailchaser_client)
if(NOT CJSON_DIR)
    foreach(_idf "$ENV{IDF_PATH}" "$ENV{HOME}/esp/esp-idf")
        if(NOT CJSON_DIR AND _idf AND EXISTS "${_idf}/components/json/cJSON/cJSON.c")
            set(CJSON_DIR "${_idf}/components/json/cJSON")
        endif()
    endforeach()
endif()
if(CJSON_DIR)
    if(NOT TARGET cjson_host)
        add_library(cjson_host STATIC ${CJSON_DIR}/cJSON.c)
        target_include_directories(cjson_host PUBLIC ${CJSON_DIR})
    endif()
    add_library(tc_proto STATIC ${TAILCHASER}/tc_proto.c)
    target_include_directories(tc_proto PUBLIC ${TAILCHASER})
    target_link_libraries(tc_proto PUBLIC cjson_host m)
    target_compile_options(tc_proto PRIVATE -Wall -Wextra)
    add_executable(test_tc_proto src/test_tc_proto.c)
    target_link_libraries(test_tc_proto PRIVATE tc_proto)
    target_compile_options(test_tc_proto PRIVATE -Wall -Wextra)
    add_test(NAME test_tc_proto COMMAND test_tc_proto)

    # The client itself (tailchaser_client.c, tc_http.c, tc_web.c) on the PC
    # -- its task, its HTTP over the PC's sockets, a tailnet of shim_tc's,
    # its web endpoints on the shim's server -- against tools/
    # mock_tailchaser.py: repeaters set on the page, the status on the face,
    # the dial, blocks asked and done, refused keys, a node gone and back,
    # the tailnet, and no key in the log or on the page.
    add_executable(tailchaser_host
        src/tailchaser_host.c
        shim/shim.c
        shim/shim_httpd.c
        shim_tc/tc_ts_host.c
        ${TAILCHASER}/tailchaser_client.c
        ${TAILCHASER}/tc_http.c
        ${TAILCHASER}/tc_web.c
        ${TAILCHASER}/tc_audio.c)
    # shim_tc first, for its esp_netif.h and esp_mac.h.
    target_include_directories(tailchaser_host PRIVATE shim_tc shim ${TAILCHASER}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../../components/radio/include)
    target_compile_definitions(tailchaser_host PRIVATE _GNU_SOURCE VFO_RADIO_TAILCHASER=1)
    target_link_libraries(tailchaser_host PRIVATE tc_proto vfo_core Threads::Threads m)
    target_compile_options(tailchaser_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_FOUND)
        add_test(NAME tailchaser_client
                 COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_tailchaser_client.py
                         --host $<TARGET_FILE:tailchaser_host>
                         --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_tailchaser.py)
        set_tests_properties(tailchaser_client PROPERTIES TIMEOUT 300 LABELS mock)
    endif()
endif()

# The Clock firmware's alarms (components/vfo_core/src/alarm.c): due at
# their minute on their days, the next one over midnight and the week's end,
# the dial's days and the face's words.
add_executable(test_alarm src/test_alarm.c)
target_link_libraries(test_alarm PRIVATE vfo_core)
target_compile_options(test_alarm PRIVATE -Wall -Wextra)
add_test(NAME test_alarm COMMAND test_alarm)

# SVXConnect's talkgroups (components/svx_client/svx/tg/tgmanager.c): what is
# monitored, what moves the knob, and the quiet spell's drop (GitHub #21).
set(SVX ${CMAKE_CURRENT_SOURCE_DIR}/../../components/svx_client/svx)
add_executable(test_tgmanager src/test_tgmanager.c ${SVX}/tg/tgmanager.c ${SVX}/common/util.c)
target_include_directories(test_tgmanager PRIVATE ${SVX} ${SVX}/common ${SVX}/tg
                           ${CMAKE_CURRENT_SOURCE_DIR}/shim)
# util.c's logger, ESP_LOG's level calls: nothing to say here.
target_compile_definitions(test_tgmanager PRIVATE
                           ESP_LOG_ERROR=1 ESP_LOG_WARN=2 ESP_LOG_INFO=3 ESP_LOG_DEBUG=4)
target_compile_options(test_tgmanager PRIVATE -Wall -Wextra
                       "-DESP_LOG_LEVEL_LOCAL(l,t,...)=((void)(l),(void)(t))")
add_test(NAME test_tgmanager COMMAND test_tgmanager)

# SVXConnect's SvxLink protocol 2 (GitHub #27): the login's messages and
# datagrams (svx/common/proto.c), the password's HMAC-SHA1 (svx_auth.c, on
# the knob's mbedTLS) against RFC 2202 and a digest Python computes, and the
# plain audio channel (svx_udp.c) over the PC's loopback.
if(MBEDTLS_DIR)
    set(SVXC ${CMAKE_CURRENT_SOURCE_DIR}/../../components/svx_client)
    add_executable(test_svx_v2 src/test_svx_v2.c ${SVX}/common/proto.c ${SVX}/common/util.c
                   ${SVXC}/svx_auth.c ${SVXC}/svx_udp.c shim/shim.c)
    target_include_directories(test_svx_v2 PRIVATE ${SVX} ${SVX}/common ${SVXC}
                               ${CMAKE_CURRENT_SOURCE_DIR}/shim)
    target_link_libraries(test_svx_v2 PRIVATE mbedtls_host Threads::Threads m)
    target_compile_definitions(test_svx_v2 PRIVATE
                               ESP_LOG_ERROR=1 ESP_LOG_WARN=2 ESP_LOG_INFO=3 ESP_LOG_DEBUG=4)
    target_compile_options(test_svx_v2 PRIVATE -Wall -Wextra
                           "-DESP_LOG_LEVEL_LOCAL(l,t,...)=((void)(l),(void)(t))")
    add_test(NAME test_svx_v2 COMMAND test_svx_v2)
endif()

# KiwiSDR's protocol, the plain-C part (components/kiwi_proto/kiwi_proto.c).
set(KIWI ${CMAKE_CURRENT_SOURCE_DIR}/../../components/kiwi_proto)
add_library(kiwi_proto STATIC ${KIWI}/kiwi_proto.c)
target_include_directories(kiwi_proto PUBLIC ${KIWI}/include)
target_link_libraries(kiwi_proto PUBLIC m)          # the resampler's filters are designed at its rate
target_compile_options(kiwi_proto PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_kiwi_proto src/test_kiwi_proto.c)
target_link_libraries(test_kiwi_proto PRIVATE kiwi_proto m)
target_compile_options(test_kiwi_proto PRIVATE -Wall -Wextra)
add_test(NAME test_kiwi_proto COMMAND test_kiwi_proto)
# ...and the same fed a million rounds of what any address on the internet
# might send: random bytes, mutated messages, every truncation.
add_executable(fuzz_kiwi src/fuzz_kiwi.c)
target_link_libraries(fuzz_kiwi PRIVATE kiwi_proto)
target_compile_options(fuzz_kiwi PRIVATE -Wall -Wextra)
add_test(NAME fuzz_kiwi COMMAND fuzz_kiwi)
set_tests_properties(fuzz_kiwi PROPERTIES TIMEOUT 600 ENVIRONMENT "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1")

# OpenWebRX's protocol, the plain-C part (components/owrx_proto): its
# messages read in pieces broken at every byte, status.json and its join, the
# writers, the modes, the audio decoder...
set(OWRX ${CMAKE_CURRENT_SOURCE_DIR}/../../components/owrx_proto)
add_library(owrx_proto STATIC ${OWRX}/owrx_proto.c ${OWRX}/owrx_adpcm.c)
target_include_directories(owrx_proto PUBLIC ${OWRX}/include)
target_link_libraries(owrx_proto PUBLIC m)
target_compile_options(owrx_proto PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_owrx_proto src/test_owrx_proto.c)
target_link_libraries(test_owrx_proto PRIVATE owrx_proto m)
target_compile_options(test_owrx_proto PRIVATE -Wall -Wextra)
add_test(NAME test_owrx_proto COMMAND test_owrx_proto)
# ...the decoder against csdr's encoder, as tools/owrx_adpcm.py ports it
# (its check-csdr held it to csdr's own, byte for byte): 12 and 48 kHz, the
# stream in pieces of every size...
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    foreach(_rate 12000 48000)
        add_test(NAME owrx_adpcm_${_rate}
                 COMMAND sh -c "\"$1\" -I \"$2\" vectors \"$3.bin\" \"$3.pcm\" --rate ${_rate} && \"$4\" \"$3.bin\" \"$3.pcm\""
                         sh ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/owrx_adpcm.py
                         ${CMAKE_CURRENT_BINARY_DIR}/owrx_vectors_${_rate} $<TARGET_FILE:test_owrx_proto>)
    endforeach()
    # ...and as OpenWebRX 1.0 and 1.1 send it, without SYNCs...
    add_test(NAME owrx_adpcm_plain
             COMMAND sh -c "\"$1\" -I \"$2\" vectors \"$3.bin\" \"$3.pcm\" --plain && \"$4\" \"$3.bin\" \"$3.pcm\""
                     sh ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/owrx_adpcm.py
                     ${CMAKE_CURRENT_BINARY_DIR}/owrx_vectors_plain $<TARGET_FILE:test_owrx_proto>)
endif()
# ...the mock receiver (tools/mock_owrx.py) tried by a client shaped as the
# receivers' own page, through every case the knob must meet...
if(Python3_FOUND)
    add_test(NAME owrx_mock
             COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/owrx_mock.py
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_owrx.py)
    set_tests_properties(owrx_mock PROPERTIES TIMEOUT 600 LABELS mock)
endif()
# ...and the same fed a million rounds of what any address might send.
# By hand, for as long as it is let run: fuzz_owrx 0 [SEED].
add_executable(fuzz_owrx src/fuzz_owrx.c)
target_link_libraries(fuzz_owrx PRIVATE owrx_proto)
target_compile_options(fuzz_owrx PRIVATE -Wall -Wextra)
add_test(NAME fuzz_owrx COMMAND fuzz_owrx)
set_tests_properties(fuzz_owrx PROPERTIES TIMEOUT 900 ENVIRONMENT "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1")

# PA3FWM's WebSDR protocol, the plain-C part (components/wsdr_proto): its
# audio items against tools/wsdr_codec.py's encoder sample for sample,
# bandinfo.js read in pieces broken at every byte, the stream path, the
# tuning it is sent...
set(WSDR ${CMAKE_CURRENT_SOURCE_DIR}/../../components/wsdr_proto)
add_library(wsdr_proto STATIC ${WSDR}/wsdr_proto.c ${WSDR}/wsdr_codec.c)
target_include_directories(wsdr_proto PUBLIC ${WSDR}/include)
target_link_libraries(wsdr_proto PUBLIC m)
target_compile_options(wsdr_proto PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_executable(test_wsdr_proto src/test_wsdr_proto.c)
target_link_libraries(test_wsdr_proto PRIVATE wsdr_proto m)
target_compile_options(test_wsdr_proto PRIVATE -Wall -Wextra)
add_test(NAME test_wsdr_proto COMMAND test_wsdr_proto)
if(Python3_FOUND)
    foreach(_rate 7119 14238)
        add_test(NAME wsdr_codec_${_rate}
                 COMMAND sh -c "\"$1\" -I \"$2\" vectors \"$3.bin\" \"$3.pcm\" --rate ${_rate} && \"$4\" \"$3.bin\" \"$3.pcm\""
                         sh ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/wsdr_codec.py
                         ${CMAKE_CURRENT_BINARY_DIR}/wsdr_vectors_${_rate} $<TARGET_FILE:test_wsdr_proto>)
    endforeach()
    # ...the mock WebSDR (tools/mock_wsdr.py) tried by a client shaped as a
    # site's own page, through every case the knob must meet...
    add_test(NAME wsdr_mock
             COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/wsdr_mock.py
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_wsdr.py)
    set_tests_properties(wsdr_mock PROPERTIES TIMEOUT 600 LABELS mock)
endif()
# ...and fed a million rounds of what any address might send.
add_executable(fuzz_wsdr src/fuzz_wsdr.c)
target_link_libraries(fuzz_wsdr PRIVATE wsdr_proto)
target_compile_options(fuzz_wsdr PRIVATE -Wall -Wextra)
add_test(NAME fuzz_wsdr COMMAND fuzz_wsdr)
# UBSan only prints and goes on unless told: an overflow fails the run.
set_tests_properties(fuzz_wsdr PROPERTIES TIMEOUT 900 ENVIRONMENT "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1")

# The phone firmware's SIP (components/phone_client/sip.c) over loopback UDP:
# what anyone reaching its port may send, the mandatory headers left out.
# Its digest's MD5 is the ROM's, here mbedTLS's: with mbedTLS only.
if(KIWI_TLS)
    add_executable(test_sip src/test_sip.c shim/shim.c
                   ${CMAKE_CURRENT_SOURCE_DIR}/../../components/phone_client/sip.c)
    target_include_directories(test_sip PRIVATE shim src
                               ${CMAKE_CURRENT_SOURCE_DIR}/../../components/phone_client)
    target_compile_definitions(test_sip PRIVATE _GNU_SOURCE)
    target_link_libraries(test_sip PRIVATE mbedtls_host Threads::Threads)
    target_compile_options(test_sip PRIVATE -Wall -Wextra -Wno-unused-parameter)
    add_test(NAME test_sip COMMAND test_sip)
    set_tests_properties(test_sip PROPERTIES ENVIRONMENT "UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1")
endif()

# The web SDR beside a radio -- components/sdr_rx on the session in
# components/kiwi_proto, with its day-limit marks, as the firmware compiles
# them -- on the PC: shim/ stands in for ESP-IDF (NVS in a file, so a second
# run is a restart; audio_out's rings played by the PC's clock), and
# tools/mock_kiwi.py for the receiver. kiwi_limits.py boots it again and
# again and asks the mock how many logins it refused: never a real
# receiver's limits spent on a test.
set(SDR ${CMAKE_CURRENT_SOURCE_DIR}/../../components/sdr_rx)
find_package(Threads REQUIRED)
# Their TLS: kiwi_tls.c on mbedTLS, the certificate bundle the test's own CA
# (shim/shim_tls.c, KIWI_TEST_CA) -- or, with no mbedTLS, a stand-in that
# speaks none (shim/notls.c).
if(KIWI_TLS)
    set(KIWI_TLS_SRCS ${KIWI}/kiwi_tls.c shim/shim_tls.c)
    set(KIWI_TLS_LIBS mbedtls_host)
else()
    set(KIWI_TLS_SRCS shim/notls.c)
    set(KIWI_TLS_LIBS)
endif()
add_executable(sdr_host
    src/sdr_host.c
    shim/shim.c
    ${SDR}/sdr_rx.c
    ${KIWI}/kiwi_sess.c
    ${KIWI}/kiwi_mark.c
    ${KIWI_TLS_SRCS})
target_include_directories(sdr_host PRIVATE shim ${SDR}/include ${KIWI})
# As ESP-IDF builds; and RTC memory, which a crash leaves as it was, a file.
target_compile_definitions(sdr_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM)
target_link_libraries(sdr_host PRIVATE kiwi_proto ${KIWI_TLS_LIBS} Threads::Threads)
# The firmware's own warnings, as ESP-IDF sets them.
target_compile_options(sdr_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)
# ...and the kiwi firmware's receiver: components/kiwi_client on the session
# in components/kiwi_proto, with sdr_rx's list, the same way.
set(KC ${CMAKE_CURRENT_SOURCE_DIR}/../../components/kiwi_client)
add_executable(kiwi_host
    src/kiwi_host.c
    shim/shim.c
    ${KC}/kiwi_client.c
    ${KIWI}/kiwi_sess.c
    ${KIWI}/kiwi_mark.c
    ${SDR}/sdr_rx.c
    ${KIWI_TLS_SRCS})
target_include_directories(kiwi_host PRIVATE shim ${KC}/include ${SDR}/include ${KIWI}
                           ${CMAKE_CURRENT_SOURCE_DIR}/../../components/radio/include)
target_compile_definitions(kiwi_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM)
target_link_libraries(kiwi_host PRIVATE kiwi_proto vfo_core ${KIWI_TLS_LIBS} Threads::Threads)
target_compile_options(kiwi_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)

# OpenWebRX's session -- components/owrx_proto's owrx_sess.c on the web SDRs'
# link (components/websdr_link), as the firmware builds them -- on the PC
# against tools/mock_owrx.py, its audio into the shim's ring.
set(WSL ${CMAKE_CURRENT_SOURCE_DIR}/../../components/websdr_link)
add_executable(owrx_link_host
    src/owrx_link_host.c
    shim/shim.c
    ${WSL}/websdr_link.c
    ${WSL}/wl_flow.c
    ${OWRX}/owrx_sess.c
    ${KIWI_TLS_SRCS})
target_include_directories(owrx_link_host PRIVATE shim ${WSL}/include ${KIWI})
target_compile_definitions(owrx_link_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM)
target_link_libraries(owrx_link_host PRIVATE owrx_proto kiwi_proto ${KIWI_TLS_LIBS} Threads::Threads)
target_compile_options(owrx_link_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)

# A WebSDR session -- components/wsdr_proto's wsdr_sess.c on the same link,
# as the firmware builds it -- on the PC against tools/mock_wsdr.py. Its
# addresses are read as OpenWebRX's are (owrx_url).
add_executable(wsdr_link_host
    src/wsdr_link_host.c
    shim/shim.c
    ${WSL}/websdr_link.c
    ${WSL}/wl_flow.c
    ${WSDR}/wsdr_sess.c
    ${KIWI_TLS_SRCS})
target_include_directories(wsdr_link_host PRIVATE shim ${WSL}/include ${KIWI})
target_compile_definitions(wsdr_link_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM)
target_link_libraries(wsdr_link_host PRIVATE wsdr_proto owrx_proto kiwi_proto ${KIWI_TLS_LIBS} Threads::Threads)
target_compile_options(wsdr_link_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)

# ...and the openwebrx firmware's receiver: components/owrx_client on that
# session, with a radios' list of its own in the place of net_prov's.
set(OC ${CMAKE_CURRENT_SOURCE_DIR}/../../components/owrx_client)
add_executable(owrx_host
    src/owrx_host.c
    shim/shim.c
    ${OC}/owrx_client.c
    ${WSL}/websdr_link.c
    ${WSL}/wl_flow.c
    ${OWRX}/owrx_sess.c
    ${KIWI_TLS_SRCS})
target_include_directories(owrx_host PRIVATE shim ${OC}/include ${WSL}/include ${KIWI}
                           ${CMAKE_CURRENT_SOURCE_DIR}/../../components/net_prov/include
                           ${CMAKE_CURRENT_SOURCE_DIR}/../../components/radio/include)
target_compile_definitions(owrx_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM)
target_link_libraries(owrx_host PRIVATE owrx_proto kiwi_proto vfo_core ${KIWI_TLS_LIBS} Threads::Threads)
target_compile_options(owrx_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)

# ...and the websdr firmware's receiver: components/wsdr_client on its
# session, with a radios' list of its own in the place of net_prov's.
set(WC ${CMAKE_CURRENT_SOURCE_DIR}/../../components/wsdr_client)
add_executable(wsdr_host
    src/wsdr_host.c
    shim/shim.c
    ${WC}/wsdr_client.c
    ${WSL}/websdr_link.c
    ${WSL}/wl_flow.c
    ${WSDR}/wsdr_sess.c
    ${KIWI_TLS_SRCS})
target_include_directories(wsdr_host PRIVATE shim ${WC}/include ${WSL}/include ${KIWI}
                           ${CMAKE_CURRENT_SOURCE_DIR}/../../components/net_prov/include
                           ${CMAKE_CURRENT_SOURCE_DIR}/../../components/radio/include)
target_compile_definitions(wsdr_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM)
target_link_libraries(wsdr_host PRIVATE wsdr_proto owrx_proto kiwi_proto vfo_core ${KIWI_TLS_LIBS} Threads::Threads)
target_compile_options(wsdr_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)

# ...and with the knob's web server: components/webcfg as the openwebrx
# firmware compiles it, on shim/shim_httpd.c, with the knob's pages
# embedded as the firmware embeds them (a NUL after each) -- its configuration
# and radio pages driven in a browser against the mock (owrx_web.py). Needs
# mbedTLS for the page's login (base64) and webcfg's sha256.
if(KIWI_TLS)
    set(_www ${CMAKE_CURRENT_SOURCE_DIR}/../../components/webcfg/www)
    set(_pages ${CMAKE_CURRENT_BINARY_DIR}/web_pages.S)
    file(WRITE ${_pages} "")
    foreach(_p index radio portal)
        file(APPEND ${_pages} ".section .rodata\n.global _binary_${_p}_html_start\n.global _binary_${_p}_html_end\n"
                              "_binary_${_p}_html_start:\n.incbin \"${_www}/${_p}.html\"\n.byte 0\n"
                              "_binary_${_p}_html_end:\n")
    endforeach()
    file(APPEND ${_pages} ".section .rodata\n.global _binary_tz_txt_start\n.global _binary_tz_txt_end\n"
                          "_binary_tz_txt_start:\n.incbin \"${_www}/tz.txt\"\n.byte 0\n_binary_tz_txt_end:\n")
    file(APPEND ${_pages} ".section .note.GNU-stack,\"\",%progbits\n")
    set_source_files_properties(${_pages} PROPERTIES OBJECT_DEPENDS
                                "${_www}/index.html;${_www}/radio.html;${_www}/portal.html;${_www}/tz.txt")
    enable_language(ASM)
    set(CMP ${CMAKE_CURRENT_SOURCE_DIR}/../../components)
    add_executable(owrx_web_host
        src/owrx_host.c
        src/web_stubs.c
        shim/shim.c
        shim/shim_httpd.c
        ${_pages}
        ${CMP}/webcfg/webcfg.c
        ${CMP}/radio/radio_found.c
        ${OC}/owrx_client.c
        ${WSL}/websdr_link.c
        ${WSL}/wl_flow.c
        ${OWRX}/owrx_sess.c
        ${KIWI_TLS_SRCS})
    target_include_directories(owrx_web_host PRIVATE shim ${OC}/include ${WSL}/include ${KIWI}
                               ${CMP}/net_prov/include ${CMP}/radio/include ${CMP}/webcfg/include
                               ${CMP}/ota/include ${CMP}/bt_link/include ${CMP}/ui/include ${CMP}/usb_net/include
                               ${CMP}/audio/include ${CMP}/board/include ${CMP}/netlog/include
                               ${CMP}/wallclock/include)
    target_compile_definitions(owrx_web_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM OWRX_WEB=1
                               VFO_RADIO_OWRX=1 VFO_RX_ONLY=1)
    target_link_libraries(owrx_web_host PRIVATE owrx_proto kiwi_proto vfo_core ${KIWI_TLS_LIBS} Threads::Threads)
    # The firmware's own flags leave format-truncation out, as the PC's gcc does not.
    target_compile_options(owrx_web_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare
                           -Wno-format-truncation)
    # ...and the websdr firmware's, the same way (wsdr_web.py).
    add_executable(wsdr_web_host
        src/wsdr_host.c
        src/web_stubs.c
        shim/shim.c
        shim/shim_httpd.c
        ${_pages}
        ${CMP}/webcfg/webcfg.c
        ${CMP}/radio/radio_found.c
        ${WC}/wsdr_client.c
        ${WSL}/websdr_link.c
        ${WSL}/wl_flow.c
        ${WSDR}/wsdr_sess.c
        ${KIWI_TLS_SRCS})
    target_include_directories(wsdr_web_host PRIVATE shim ${WC}/include ${WSL}/include ${KIWI}
                               ${CMP}/net_prov/include ${CMP}/radio/include ${CMP}/webcfg/include
                               ${CMP}/ota/include ${CMP}/bt_link/include ${CMP}/ui/include ${CMP}/usb_net/include
                               ${CMP}/audio/include ${CMP}/board/include ${CMP}/netlog/include
                               ${CMP}/wallclock/include)
    target_compile_definitions(wsdr_web_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM WSDR_WEB=1
                               VFO_RADIO_WEBSDR=1 VFO_RX_ONLY=1)
    target_link_libraries(wsdr_web_host PRIVATE wsdr_proto owrx_proto kiwi_proto vfo_core ${KIWI_TLS_LIBS}
                          Threads::Threads)
    target_compile_options(wsdr_web_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare
                           -Wno-format-truncation)
    # ...and the multiflex firmware's, for the MIC profile name its page
    # keeps (flex_web.py): webcfg with components/flex_client's
    # flex_mic_web.c behind its login, and no radio (flex_web_host.c).
    add_executable(flex_web_host
        src/flex_web_host.c
        src/web_stubs.c
        shim/shim.c
        shim/shim_httpd.c
        ${_pages}
        ${CMP}/webcfg/webcfg.c
        ${CMP}/radio/radio_found.c
        ${CMP}/flex_client/flex_mic_web.c
        ${CMP}/flex_client/flex_parse.c
        ${KIWI_TLS_SRCS})
    target_include_directories(flex_web_host PRIVATE shim ${CMP}/flex_client ${CMP}/flex_client/include ${KIWI}
                               ${CMP}/net_prov/include ${CMP}/radio/include ${CMP}/webcfg/include
                               ${CMP}/ota/include ${CMP}/bt_link/include ${CMP}/ui/include ${CMP}/usb_net/include
                               ${CMP}/audio/include ${CMP}/board/include ${CMP}/netlog/include
                               ${CMP}/wallclock/include)
    target_compile_definitions(flex_web_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM VFO_RADIO_MULTIFLEX=1)
    target_link_libraries(flex_web_host PRIVATE kiwi_proto vfo_core ${KIWI_TLS_LIBS} Threads::Threads)
    target_compile_options(flex_web_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare
                           -Wno-format-truncation)
endif()

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    # Without TLS in the harnesses, their scenarios about it are left out.
    if(KIWI_TLS)
        set(_no_tls)
    else()
        set(_no_tls --no-tls)
    endif()
    add_test(NAME kiwi_limits
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/kiwi_limits.py
                     --host $<TARGET_FILE:sdr_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_kiwi.py ${_no_tls})
    set_tests_properties(kiwi_limits PROPERTIES TIMEOUT 900 LABELS mock)
    add_test(NAME kiwi_client_limits
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/kiwi_client_limits.py
                     --host $<TARGET_FILE:kiwi_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_kiwi.py ${_no_tls})
    set_tests_properties(kiwi_client_limits PROPERTIES TIMEOUT 900 LABELS mock)
    # Its audio: a backlog in one jump, the drift followed (5 minutes here;
    # T2's hour with --minutes 60 by hand), the target grown while the stream
    # keeps breaking up and eased back once calm, the 30 s report, rej=, saves.
    add_test(NAME kiwi_audio
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/kiwi_audio.py
                     --host $<TARGET_FILE:kiwi_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_kiwi.py)
    set_tests_properties(kiwi_audio PROPERTIES TIMEOUT 900 LABELS mock)
    # ...and its two ears: a second receiver in the right one, from the same
    # list, on the same dial -- never both ears on one receiver; and each ear
    # on an UberSDR's Kiwi input (tools/mock_ubersdr.py).
    add_test(NAME kiwi_two_ears
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/kiwi_two_ears.py
                     --host $<TARGET_FILE:kiwi_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_kiwi.py
                     --uber ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_ubersdr.py ${_no_tls})
    set_tests_properties(kiwi_two_ears PROPERTIES TIMEOUT 600 LABELS mock)
    # OpenWebRX's session against its mock: a minute's stream (T2's ten
    # minutes with --minutes 10 by hand), TLS behind a redirect, a squelch's
    # pauses, band changes, a stall, WFM, and every end.
    add_test(NAME owrx_link
             COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/owrx_link.py
                     --host $<TARGET_FILE:owrx_link_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_owrx.py ${_no_tls})
    set_tests_properties(owrx_link PROPERTIES TIMEOUT 900 LABELS mock)
    # A WebSDR session against its mock: Twente's shape a minute (--minutes
    # 10 by hand), Maasbree's bands and ?v=11, the dial turned fast, AM's
    # doubled rate, mute and the squelch, the idle timeout, a stall, TLS in
    # front, and every refusal.
    add_test(NAME wsdr_link
             COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/wsdr_link.py
                     --host $<TARGET_FILE:wsdr_link_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_wsdr.py ${_no_tls})
    set_tests_properties(wsdr_link PROPERTIES TIMEOUT 900 LABELS mock)
    # ...and the openwebrx firmware's receiver on it: its bands, the dial at
    # their edges, another band no sooner than 11 s after the last, another
    # listener's followed; the receivers handed over, one full or banned
    # waited for as its owner asks, another chosen live; what is kept
    # through a restart.
    add_test(NAME owrx_client
             COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/owrx_client.py
                     --host $<TARGET_FILE:owrx_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_owrx.py ${_no_tls})
    set_tests_properties(owrx_client PROPERTIES TIMEOUT 900 LABELS mock)
    # ...and the websdr firmware's receiver on its session: where a site
    # starts it, its bands and band plan, the dial over their gaps, hand-over,
    # busy, the idle timeout, mute, a restart, the Test.
    add_test(NAME wsdr_client
             COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/wsdr_client.py
                     --host $<TARGET_FILE:wsdr_host>
                     --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_wsdr.py)
    set_tests_properties(wsdr_client PROPERTIES TIMEOUT 900 LABELS mock)
    # ...and its pages, in headless Chromium: the receivers' list, Test,
    # Save and In use; the radio page's bands, mode, passband, squelch and
    # receivers -- what each click sends the receiver. Skipped (77) without
    # a Chromium.
    if(TARGET owrx_web_host)
        add_test(NAME owrx_web
                 COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/owrx_web.py
                         --host $<TARGET_FILE:owrx_web_host>
                         --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_owrx.py)
        set_tests_properties(owrx_web PROPERTIES TIMEOUT 600 LABELS mock SKIP_RETURN_CODE 77)
    endif()
    # ...and the websdr firmware's pages the same way: the receivers' list,
    # Test, the listener name; the radio page's bands or band plan, the
    # meter, mode, passband and squelch, the receivers.
    if(TARGET wsdr_web_host)
        add_test(NAME wsdr_web
                 COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/wsdr_web.py
                         --host $<TARGET_FILE:wsdr_web_host>
                         --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_wsdr.py)
        set_tests_properties(wsdr_web PROPERTIES TIMEOUT 600 LABELS mock SKIP_RETURN_CODE 77)
    endif()
    # ...and the multiflex firmware's MIC profile name (GitHub #31): its
    # endpoint behind the page's login, what it keeps and refuses, kept over
    # a restart; the page's section and its VOX warning, another firmware's
    # page without either -- and the radio called for none of it. Without a
    # Chromium, the endpoint alone.
    if(TARGET flex_web_host)
        add_test(NAME flex_web
                 COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/flex_web.py
                         --host $<TARGET_FILE:flex_web_host> --other-host $<TARGET_FILE:owrx_web_host>)
        set_tests_properties(flex_web PROPERTIES TIMEOUT 600 LABELS mock)
    endif()
    # ...and a speaker-mic's PTT keys (GitHub #54): /api/bt's ptt_keys and
    # do=pttkeys behind the login, what a firmware or second chip without
    # them refuses; the page's option, offered for a KST_ headset alone,
    # ticked and unticked -- with web_stubs.c's second chip standing in
    # (VFO_STUB_BT_NAME). Without a Chromium, the endpoint alone.
    if(TARGET flex_web_host AND TARGET owrx_web_host)
        add_test(NAME bt_web
                 COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/bt_web.py
                         --host $<TARGET_FILE:flex_web_host> --other-host $<TARGET_FILE:owrx_web_host>)
        set_tests_properties(bt_web PROPERTIES TIMEOUT 300 LABELS mock)
    endif()
    # ...and the three again with every receiver behind TLS, as one behind
    # the kiwisdr.com proxy or Cloudflare is reached: the owners' limits as
    # they are in the clear. A run that cannot be had (no openssl to make
    # the run's certificates) is skipped.
    if(KIWI_TLS)
        foreach(_t kiwi_limits kiwi_client_limits kiwi_two_ears)
            set(_bin $<TARGET_FILE:kiwi_host>)
            if(_t STREQUAL "kiwi_limits")
                set(_bin $<TARGET_FILE:sdr_host>)
            endif()
            add_test(NAME ${_t}_tls
                     COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/${_t}.py --tls
                             --host ${_bin}
                             --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_kiwi.py)
            set_tests_properties(${_t}_tls PROPERTIES TIMEOUT 900 LABELS "mock;tls" SKIP_RETURN_CODE 77)
        endforeach()
    endif()
endif()

# AIS Radar's arithmetic (components/vfo_core/src/ais.c): Open Waters'
# stream in aisstream.io's format, the token, the waits and their rate, a
# form field, an AIS-catcher's ship list, the kinds, the alerts, the ranges,
# and the harbours' committed table (components/ais_client/tables).
add_executable(test_ais src/test_ais.c)
target_link_libraries(test_ais PRIVATE vfo_core)
target_compile_options(test_ais PRIVATE -Wall -Wextra)
target_compile_definitions(test_ais PRIVATE
    AIS_TABLES="${CMAKE_CURRENT_SOURCE_DIR}/../../components/ais_client/tables")
add_test(NAME test_ais COMMAND test_ais)

# AIS Radar's settings (components/net_prov/net_ais.c) on the shim's store:
# the token kept whole, the AISStream key of v1.37.0 dropped at the first
# start and never read, the rest kept. Its output must never hold either.
set(NETP ${CMAKE_CURRENT_SOURCE_DIR}/../../components/net_prov)
add_executable(test_net_ais src/test_net_ais.c shim/shim.c ${NETP}/net_ais.c)
target_include_directories(test_net_ais PRIVATE shim ${NETP} ${NETP}/include)
target_compile_definitions(test_net_ais PRIVATE _GNU_SOURCE VFO_RADIO_AIS=1)
target_link_libraries(test_net_ais PRIVATE vfo_core Threads::Threads m)
target_compile_options(test_net_ais PRIVATE -Wall -Wextra -Wno-unused-parameter)
add_test(NAME test_net_ais COMMAND test_net_ais ${CMAKE_CURRENT_BINARY_DIR}/test_net_ais.store)
set_tests_properties(test_net_ais PROPERTIES FAIL_REGULAR_EXPRESSION "OLDKEY-c0ffee;TOKEN-SECRET")

# AIS Radar's settings API, the firmware's own (components/ais_client/
# ais_web.c over net_ais.c) on the shim's store and HTTP server, asked as the
# page asks it (ais_web.py): Open Waters' token in -- whole, or refused and
# nothing kept -- and never out, not in an answer, not in the log; the
# AISStream key of v1.37.0 dropped at the first start.
set(AISW ${CMAKE_CURRENT_SOURCE_DIR}/../../components/ais_client)
add_executable(ais_web_host src/ais_web_host.c shim/shim.c shim/shim_httpd.c ${AISW}/ais_web.c ${NETP}/net_ais.c)
target_include_directories(ais_web_host PRIVATE shim ${NETP} ${NETP}/include ${AISW}/include)
target_compile_definitions(ais_web_host PRIVATE _GNU_SOURCE VFO_RADIO_AIS=1)
target_link_libraries(ais_web_host PRIVATE vfo_core Threads::Threads m)
target_compile_options(ais_web_host PRIVATE -Wall -Wextra -Wno-unused-parameter)
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    add_test(NAME ais_web
             COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/ais_web.py
                     --host $<TARGET_FILE:ais_web_host>)
    set_tests_properties(ais_web PROPERTIES TIMEOUT 120
                         FAIL_REGULAR_EXPRESSION "OLDKEY-c0ffee;TOKEN-SECRET")
endif()

# AIS Radar's stream on the PC: components/ais_client/ais_ws.c -- its TLS
# kiwi_tls.c's, as above -- and vfo_core ais.c reading what comes, against
# tools/mock_aisstream.py (ais_stream, below), which answers as Open Waters'
# /v0/stream does. Never a real token: the stream itself is not asked here.
# zlib stands in for the S3 ROM's tinfl.
find_package(ZLIB)
if(ZLIB_FOUND)
    set(AISC ${CMAKE_CURRENT_SOURCE_DIR}/../../components/ais_client)
    add_executable(ais_host src/ais_host.c shim/shim.c ${AISC}/ais_ws.c ${KIWI_TLS_SRCS})
    target_include_directories(ais_host PRIVATE shim ${AISC}/include ${KIWI}/include)
    target_compile_definitions(ais_host PRIVATE _GNU_SOURCE KIWI_RTC_SHIM)
    target_link_libraries(ais_host PRIVATE vfo_core kiwi_proto ${KIWI_TLS_LIBS} ZLIB::ZLIB Threads::Threads m)
    target_compile_options(ais_host PRIVATE -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare)
    find_package(Python3 COMPONENTS Interpreter)
    if(Python3_FOUND)
        add_test(NAME ais_stream
                 COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/ais_stream.py
                         --host $<TARGET_FILE:ais_host>
                         --mock ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/mock_aisstream.py)
        set_tests_properties(ais_stream PROPERTIES TIMEOUT 180 LABELS mock)
    endif()
endif()
