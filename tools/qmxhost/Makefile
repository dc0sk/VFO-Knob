# The qmx firmware's QRP Labs QMX client on the PC, against tools/mock_qmx.py:
# the knob's own code -- components/qmx_client's qmx_client.c and qmx_parse.c,
# vfo_tune, the PTT state machine -- with ESP-IDF stood in for by stubs.c,
# stub/ and flexhost's and uberhost's stub/, and the QMX's USB serial port (the
# one file the knob has apart, qmx_usb.c) a TCP socket to the mock. Built with
# the sanitizers. No knob, no radio, nothing keyed: the mock refuses to
# transmit, and says when a radio would have.
#   make test                    every scenario, each with a mock of its own
#                                (logs in ./logs, or $QMXHOST_LOGS)
#   ./qmxhost basic 29300 log    one, against a mock already running
ROOT := ../..
C    := $(ROOT)/components
SRC  := main.c stubs.c \
        $(C)/qmx_client/qmx_client.c $(C)/qmx_client/qmx_parse.c \
        $(C)/vfo_core/src/vfo_tune.c $(C)/vfo_core/src/ptt_fsm.c
CFLAGS := -std=gnu11 -g -O1 -D_GNU_SOURCE -Wall -Wextra -Wno-unused-parameter \
          -fsanitize=address,undefined -fno-omit-frame-pointer \
          -Istub -I../flexhost/stub -I../uberhost/stub -I. -I$(C)/qmx_client \
          -I$(C)/radio/include -I$(C)/vfo_core/include
LDLIBS := -fsanitize=address,undefined -lpthread -lm
qmxhost: $(SRC) $(wildcard stub/*.h stub/*/*.h ../flexhost/stub/*/*.h ../uberhost/stub/*.h ../uberhost/stub/*/*.h) \
        $(wildcard $(C)/qmx_client/*.h)
	$(CC) $(CFLAGS) -o $@ $(SRC) $(LDLIBS)
test: qmxhost
	./run.sh
clean:
	rm -rf qmxhost logs
.PHONY: test clean
