#!/usr/bin/env bash
# Every scenario of qmxhost (see main.c), each against a mock QMX of its own
# (tools/mock_qmx.py) -- the radio's faults are the scenario's -- and a client of
# its own: radio_start() runs once in a firmware's life.
set -u
cd "$(dirname "$0")"
LOGS=${QMXHOST_LOGS:-logs}
mkdir -p "$LOGS"
port=${QMXHOST_PORT:-29300}
fails=0

run() {                                  # run <log name> <scenario> "<the mock's options>"
    local name=$1 scen=$2 opts=$3
    port=$((port + 1))
    # shellcheck disable=SC2086
    python3 ../mock_qmx.py --port $port $opts > "$LOGS/$name.mock.log" 2>&1 &
    local mock=$!
    for _ in $(seq 50); do
        (exec 3<>/dev/tcp/127.0.0.1/$port) 2>/dev/null && break
        sleep 0.1
    done
    if ASAN_OPTIONS=detect_leaks=0 timeout 60 ./qmxhost "$scen" $port "$LOGS/$name.mock.log" \
           > "$LOGS/$name.log" 2>&1; then
        echo "PASS  $name"
    else
        echo "FAIL  $name -- $LOGS/$name.log, $LOGS/$name.mock.log"
        grep '^FAIL' "$LOGS/$name.log" | sed 's/^/      /'
        fails=$((fails + 1))
    fi
    kill $mock 2>/dev/null
    wait $mock 2>/dev/null
}

run basic       basic      ""
run fragmented  basic      "--fragment"
run refuse      refuse     "--refuse-tx"
run ignored     ignored    "--ignore-tx"
run late        late       "--late-tx 2.5"
run nobackstop  nobackstop "--no-backstop"
run unplug      unplug     "--unplug-after-key 1.0"
run replug      replug     "--unplug-after-key 1.0 --replug-after 0.6"
run unplugdead  unplugdead "--unplug-after-key 1.0 --dead-backstop"
run replugdead  replugdead "--unplug-after-key 1.0 --replug-after 4 --dead-backstop"
run hold        hold       ""
run strayq      strayq     "--late-tx 0.9 --stray-q"
run foreign     foreign    "--keyed-at 3"
run change      change     "--change-after 4"
run silent      silent     "--mute"
echo "$fails scenario(s) failed"
exit $fails
