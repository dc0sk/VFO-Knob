#!/usr/bin/env python3
"""Mock QRP Labs QMX: its CAT over a TCP socket, in place of the USB serial port.

For the qmx firmware's client (components/qmx_client), without a radio: the
Kenwood TS-480 subset of QRP Labs' CAT manual (firmware 1_04_004), answered the
way the manual lays it out and the way a real QMX answered tools/usbprobe
(ID020; FA00007074000; MD6; IF00007074000     +00000000006000000 ;). It never
transmits: a key only moves this mock's own flag, and each one is logged, loudly.

    python3 tools/mock_qmx.py --port 29300

The radio's own backstop is modelled, because the client leans on it: with QB1,
a radio in transmit that has had no CAT command for QC seconds returns to
receive on its own ("CAT TIMEOUT: back on receive").

Faults, for the paths a real radio does not take every day:
    --refuse-tx         `TX;` is answered `?;` and nothing happens
    --ignore-tx         `TX;` is not answered and nothing happens
    --late-tx S         `TX;` takes effect S seconds later, and an `RX;` sent in the
                        meantime does nothing: the worst a slow radio could do
    --no-backstop       QB and QC cannot be set (`?;`) and read back QB0, QC0
    --dead-backstop     QB and QC are accepted and read back, but the timeout never
                        acts: what a real QMX (firmware 1_04_004) does
    --change-after S    S seconds in, the radio is retuned from its front panel:
                        7.100 MHz, LSB
    --mute              from the first IF; on, the radio answers nothing more
    --unplug-after-key S  S seconds after a key, the connection is closed -- the
                        cable pulled -- and the radio's own timeout ends the over
    --replug-after S    ...and the cable is back S seconds after it was pulled
                        (without: never, and a port opened meanwhile is closed)
    --stray-q           the first IF; asked while a key is pending (or the radio keyed)
                        is answered `?;` -- as a radio does to a command it does not
                        take, which the knob must not mistake for its key's refusal
    --keyed-at S        S seconds in, the radio keys itself: its own key, not ours
    --fragment          every reply is delivered a byte at a time

What this is NOT: a QMX. Its S-meter reply format is a guess (the manual gives no
example), and what it does with a command out of its bands is not modelled.
"""
import argparse
import random
import socket
import threading
import time

ARGS = None
LOCK = threading.Lock()
RADIO = {"f": 7074000, "mode": "6", "rit": 0, "rit_on": 0, "tx": 0, "qb": 0, "qc": 5,
         "ss": 2, "smeter": 21, "last_cmd": 0.0, "tx_at": None, "muted": False}
CONN = {"sock": None, "out_until": 0.0}


def log(msg):
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


def if_line():
    r = RADIO
    rit = r["rit"]
    return "IF%011d     %s%04d%d0000%d%s000000 " % (
        r["f"], "-" if rit < 0 else "+", abs(rit), r["rit_on"], r["tx"], r["mode"])


def send(sock, text):
    data = text.encode()
    try:
        if ARGS.fragment:
            for b in data:
                sock.sendall(bytes([b]))
                time.sleep(0.001)
        else:
            sock.sendall(data)
    except OSError:
        pass


def set_tx(on, why):
    if RADIO["tx"] != on:
        RADIO["tx"] = on
        log("would TRANSMIT (%s)" % why if on else "back on receive (%s)" % why)


def answer(cmd, sock):
    r = RADIO
    s = lambda t: send(sock, t) if not r["muted"] else None
    if cmd == "TX" or cmd == "TQ1":
        if ARGS.refuse_tx:
            log("TX refused"); s("?;"); return
        if ARGS.ignore_tx:
            log("TX ignored"); return
        if ARGS.late_tx and r["tx_at"] is None and not r["tx"]:
            r["tx_at"] = time.time() + ARGS.late_tx
            log("TX will take effect late (%.1f s)" % ARGS.late_tx); return
        if r["tx_at"] is None:
            set_tx(1, "voice")
            if ARGS.unplug_after_key:
                threading.Timer(ARGS.unplug_after_key, unplug).start()
    elif cmd == "RX" or cmd == "TQ0":
        if r["tx_at"] is not None:
            log("RX ignored: the key is still to take effect"); return
        set_tx(0, "RX")
    elif cmd == "TQ":
        s("TQ%d;" % r["tx"])
    elif cmd == "ID":
        s("ID020;")
    elif cmd == "OM":
        s("OMQC;")
    elif cmd == "VN":
        s("VN1_04_004QMX;")
    elif cmd == "IF" and ARGS.stray_q and not r.get("stray_done") and (r["tx_at"] is not None or r["tx"]):
        r["stray_done"] = True
        log("stray ? answered to IF while a key is pending")
        s("?;")
    elif cmd == "IF":
        r["muted"] = r["muted"] or ARGS.mute and r.get("ifs", 0) >= 2
        r["ifs"] = r.get("ifs", 0) + 1
        s(if_line() + ";")
    elif cmd == "FA":
        s("FA%011d;" % r["f"])
    elif cmd.startswith("FA") and cmd[2:].isdigit():
        r["f"] = int(cmd[2:])
        log(f"tuned to {r['f']}")
    elif cmd == "MD":
        s("MD%s;" % r["mode"])
    elif cmd.startswith("MD") and cmd[2:] in list("1235679"):
        r["mode"] = cmd[2:]
        log(f"mode MD{r['mode']}")
    elif cmd == "SM":
        r["smeter"] = max(0, min(60, r["smeter"] + random.choice((-2, -1, 0, 1, 2))))
        s("SM0%04d;" % r["smeter"])
    elif cmd == "PC":
        s("PC%d;" % (50 if r["tx"] else 0))
    elif cmd == "SW":
        s("SW%s;" % ("121" if r["tx"] else ""))
    elif cmd == "SS":
        s("SS%d;" % r["ss"])
    elif cmd == "SR":
        s("SR0;")
    elif cmd == "AI0":
        pass
    elif cmd == "QB":
        s("QB%d;" % r["qb"])
    elif cmd == "QC":
        s("QC%d;" % r["qc"])
    elif cmd.startswith("QB") and cmd[2:] in ("0", "1"):
        if ARGS.no_backstop:
            s("?;")
        else:
            r["qb"] = int(cmd[2:]); log(f"CAT timeout enabled: {r['qb']}")
    elif cmd.startswith("QC") and cmd[2:].isdigit():
        if ARGS.no_backstop:
            s("?;")
        else:
            r["qc"] = int(cmd[2:]); log(f"CAT timeout: {r['qc']} s")
    elif cmd == "RC":
        r["rit"] = 0; log("RIT cleared")
    elif cmd.startswith("RU") and cmd[2:].isdigit():
        r["rit"] = int(cmd[2:]); log(f"RIT offset {r['rit']}")
    elif cmd.startswith("RD") and cmd[2:].isdigit():
        r["rit"] = -int(cmd[2:]); log(f"RIT offset {r['rit']}")
    elif cmd.startswith("RT") and cmd[2:] in ("0", "1"):
        r["rit_on"] = int(cmd[2:]); log("RIT on" if r["rit_on"] else "RIT off")
    elif cmd == "RT":
        s("RT%d;" % r["rit_on"])
    else:
        log(f"unknown command {cmd!r}")
        s("?;")


def unplug():
    log("the cable is pulled")
    CONN["out_until"] = time.time() + (ARGS.replug_after if ARGS.replug_after else 1e9)
    sock = CONN["sock"]
    if sock:
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        sock.close()


def watcher():
    """The radio on its own: a late key taking effect, a front-panel retune, and the
    CAT timeout."""
    t0 = time.time()
    changed = False
    while True:
        time.sleep(0.05)
        with LOCK:
            r = RADIO
            now = time.time()
            if r["tx_at"] is not None and now >= r["tx_at"]:
                r["tx_at"] = None
                set_tx(1, "voice, late")
            if ARGS.keyed_at and not r.get("keyed_self") and now - t0 >= ARGS.keyed_at:
                r["keyed_self"] = True
                set_tx(1, "front panel key")
            if ARGS.change_after and not changed and now - t0 >= ARGS.change_after:
                changed = True
                r["f"], r["mode"] = 7100000, "1"
                log("front panel retunes: 7.100 MHz, LSB")
            if r["tx"] and r["qb"] and not ARGS.dead_backstop and now - r["last_cmd"] > r["qc"]:
                set_tx(0, "CAT TIMEOUT")


def serve(sock):
    CONN["sock"] = sock
    buf = ""
    with LOCK:
        RADIO["last_cmd"] = time.time()
    while True:
        try:
            data = sock.recv(256)
        except OSError:
            break
        if not data:
            break
        buf += data.decode(errors="replace")
        while ";" in buf:
            cmd, buf = buf.split(";", 1)
            with LOCK:
                RADIO["last_cmd"] = time.time()
                answer(cmd, sock)
    log("connection closed")
    sock.close()


def main():
    global ARGS
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=29300)
    ap.add_argument("--refuse-tx", action="store_true")
    ap.add_argument("--ignore-tx", action="store_true")
    ap.add_argument("--late-tx", type=float, default=0)
    ap.add_argument("--no-backstop", action="store_true")
    ap.add_argument("--dead-backstop", action="store_true")
    ap.add_argument("--change-after", type=float, default=0)
    ap.add_argument("--mute", action="store_true")
    ap.add_argument("--unplug-after-key", type=float, default=0)
    ap.add_argument("--replug-after", type=float, default=0)
    ap.add_argument("--stray-q", action="store_true")
    ap.add_argument("--keyed-at", type=float, default=0)
    ap.add_argument("--fragment", action="store_true")
    ARGS = ap.parse_args()
    ls = socket.socket()
    ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    ls.bind(("127.0.0.1", ARGS.port))
    ls.listen(1)
    log(f"mock QMX on 127.0.0.1:{ARGS.port}")
    threading.Thread(target=watcher, daemon=True).start()
    while True:
        c, _ = ls.accept()
        if time.time() < CONN["out_until"]:
            c.close()
            continue
        log("the radio's port is opened")
        threading.Thread(target=serve, args=(c,), daemon=True).start()


main()
