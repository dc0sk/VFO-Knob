# Standing self-test of the harness: each safety mechanism of the client removed in
# turn, and the scenario that is meant to catch it must then FAIL. Run from the
# repository root:  python3 -I tools/qmxhost/sabotage.py
# The edited file is put back, line for line, whatever happens.
import subprocess, sys, os
F='components/qmx_client/qmx_client.c'
CASES=[
 ("S1 key without confirmed CAT timeout", "    if (C.timeout_ok) p |= PERMIT_TX_ENABLE;", "    p |= PERMIT_TX_ENABLE;", "nobackstop"),
 ("S2 stop asking the radio while on air", "    if (t - C.t_if >= IF_MS) {\n        C.t_if = t;\n        cat(\"IF;\");\n    }\n    if (!on_air", "    if (!on_air && t - C.t_if >= IF_MS) {\n        C.t_if = t;\n        cat(\"IF;\");\n    }\n    if (!on_air", "hold"),
 ("S3 no unkey of a late key", "            cat(\"RX;TQ;\");\n            C.tq_sent++;\n        }\n    } else if (S.ptt.state == PTT_ON", "            C.tq_sent++;\n        }\n    } else if (S.ptt.state == PTT_ON", "late"),
 ("S4 a refused key waits for the deadline", "        if (S.ptt.state == PTT_REQ_ON && C.tx_asked) {", "        if (0 && S.ptt.state == PTT_REQ_ON && C.tx_asked) {", "refuse"),
 ("S5 a transmit after a key not confirmed is left alone", "        } else if (C.t_txsent && !C.key_confirmed && t - C.t_txsent < LATE_KEY_MS) {", "        } else if (0 && C.t_txsent && !C.key_confirmed && t - C.t_txsent < LATE_KEY_MS) {", "strayq"),
 ("S6 no unkey of a shown transmission on request", "        if (S.ptt.state == PTT_IDLE && S.tx && C.open) {", "        if (0 && S.ptt.state == PTT_IDLE && S.tx && C.open) {", "foreign"),
 ("S8 no RX; to a radio still on the air after the link was lost", "key the link was lost in: RX;\");\n        cat(\"RX;TQ;\");", "key the link was lost in: RX;\");\n        ;", "replugdead"),
 ("S9 the ladder's last rung reboots again", "    if (o->restart) ladder_gave_up();", "    if (o->restart) esp_restart();", "unplugdead"),
 ("S10 the face is never told a key was lost", "C.keyed_lost = true;", "C.keyed_lost = false;", "unplugdead"),
 ("S11 no TQ; asked after the link was lost", "(S.ptt.state != PTT_IDLE || C.keyed_lost) && C.open", "(S.ptt.state != PTT_IDLE) && C.open", "replug"),
 ("S12 on air is false once the ladder has given up", "|| C.keyed_lost; }", "; }", "unplugdead"),
 ("S7 a key sent onto a radio already transmitting", "        if (S.ptt.state == PTT_IDLE && S.tx) {\n            /* A key onto", "        if (0 && S.ptt.state == PTT_IDLE && S.tx) {\n            /* A key onto", "foreign"),
]
# a case whose pattern is not in the file must stop the run, not be skipped
assert len(set(c[0] for c in CASES)) == len(CASES)
bad=0
for name,a,b,scen in CASES:
    orig=open(F).read()
    assert a in orig, name
    open(F,'w').write(orig.replace(a,b,1))
    try:
        # S2 also stops the TQ keepalive
        if name.startswith("S2"):
            # three commands feed the radio's timeout while keyed: IF;, TQ; and PC;SW;
            # -- stopping one of them left the scenario passing
            o2=open(F).read()
            for a2 in ("if ((S.ptt.state != PTT_IDLE || C.keyed_lost) && C.open && t - C.t_tq >= TQ_MS) {",
                       "if (on_air && t - C.t_meters >= METERS_MS) {"):
                assert o2.count(a2) == 1, a2          # a pattern that stopped matching must stop the run
                o2=o2.replace(a2,"if (0 && "+a2[4:],1)
            open(F,'w').write(o2)
        if name.startswith("S10"):
            # two places set it (session_end and ladder_gave_up): both
            o3=open(F).read(); assert o3.count("C.keyed_lost = true;") == 1  # the first was replaced above
            open(F,'w').write(o3.replace("C.keyed_lost = true;","C.keyed_lost = false;"))
        subprocess.run(["make","-s","qmxhost"],cwd="tools/qmxhost",check=True,capture_output=True)
        port=str(29800+CASES.index((name,a,b,scen)))
        opts={"nobackstop":["--no-backstop"],"hold":[],"late":["--late-tx","2.5"],"refuse":["--refuse-tx"],"strayq":["--late-tx","0.9","--stray-q"],"foreign":["--keyed-at","3"],
              "unplugdead":["--unplug-after-key","1.0","--dead-backstop"],
              "replugdead":["--unplug-after-key","1.0","--replug-after","4","--dead-backstop"],
              "replug":["--unplug-after-key","1.0","--replug-after","0.6"]}[scen]
        mock=subprocess.Popen(["python3","tools/mock_qmx.py","--port",port]+opts,stdout=open(os.path.expanduser("~/esp/qmxlogs/sab.mock.log"),"w"),stderr=subprocess.STDOUT)
        import time; time.sleep(0.8)
        r=subprocess.run(["./qmxhost",scen,port,os.path.expanduser("~/esp/qmxlogs/sab.mock.log")],cwd="tools/qmxhost",capture_output=True,text=True,env={**os.environ,"ASAN_OPTIONS":"detect_leaks=0"},timeout=90)
        mock.kill(); mock.wait()
        fails=[l for l in r.stdout.splitlines() if l.startswith("FAIL")]
        bad += r.returncode == 0
        print(f"{name}: scenario {scen} -> {'FAILS (good)' if r.returncode!=0 else 'STILL PASSES (vacuous!)'} exit={r.returncode}")
        for l in fails[:3]: print("     ",l)
    finally:
        open(F,'w').write(orig)
sys.exit(1 if bad else 0)
