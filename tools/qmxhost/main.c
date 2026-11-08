/* The qmx firmware's QRP Labs QMX client on the PC, against tools/mock_qmx.py --
 * the knob's own code (qmx_client, qmx_parse, vfo_tune, ptt_fsm), ESP-IDF stood
 * in for by stubs.c. One scenario a run, as radio_start() runs once in a
 * firmware's life; run.sh starts a mock for each, and gives its log, where the
 * mock says what the knob sent and when the radio would have transmitted:
 *
 *   qmxhost basic      <port> <log>   the radio's state, tune, mode, RIT, the
 *                                     S-meter; the radio's CAT timeout set and
 *                                     read back; an over (power and SWR, the unkey)
 *                                     (--fragment: the replies a byte at a time)
 *   qmxhost refuse     <port> <log>   (--refuse-tx) a key the radio answers ? to:
 *                                     refused, nothing transmitted
 *   qmxhost ignored    <port> <log>   (--ignore-tx) a key the radio never takes:
 *                                     ends at the deadline, no reboot
 *   qmxhost late       <port> <log>   (--late-tx 2.5) a key taken after the
 *                                     deadline: unkeyed all the same
 *   qmxhost nobackstop <port> <log>   (--no-backstop) a radio whose CAT timeout
 *                                     cannot be set: never keyed
 *   qmxhost unplug     <port> <log>   (--unplug-after-key 1.0) the cable pulled
 *                                     while keyed: the radio's own timeout ends
 *                                     the over, the knob lets go
 *   qmxhost replug     <port> <log>   (--unplug-after-key 1.0 --replug-after 0.6)
 *   qmxhost unplugdead <port> <log>   (--unplug-after-key 1.0 --dead-backstop) a real QMX: its timeout never acts
 *   qmxhost replugdead <port> <log>   (--unplug-after-key 1.0 --replug-after 4 --dead-backstop)
 *                                     the cable back before the ladder's reboot:
 *                                     the reboot, then the radio's own timeout
 *   qmxhost hold       <port> <log>   a long over: kept, and never timed out
 *   qmxhost strayq     <port> <log>   (--late-tx 0.9 --stray-q) a ? to something that
 *                                     was not the key, and a radio that keys late
 *   qmxhost foreign    <port> <log>   (--keyed-at 3) the radio's own key: shown, not
 *                                     unkeyed unasked, not keyed onto, unkeyed on request
 *   qmxhost change     <port> <log>   (--change-after 4) retuned from the front panel
 *   qmxhost silent     <port> <log>   (--mute) a radio that stops answering
 *
 * Each check prints PASS or FAIL; the exit status counts the failures. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "ptt_fsm.h"
#include "radio.h"

bool fh_logged(const char *needle);
int  fh_restarts(void);
void qh_set_port(int port);
void qh_restart_ok(bool ok);
static int s_fails;

static void check(bool ok, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    char what[300];
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    fflush(stdout);
    if (!ok) s_fails++;
}

static char s_mocklog[256];
static char *mock_text(void)
{
    static char buf[1 << 20];
    FILE *f = fopen(s_mocklog, "r");
    if (!f) { buf[0] = 0; return buf; }
    const size_t n = fread(buf, 1, sizeof buf - 1, f);
    buf[n] = 0;
    fclose(f);
    return buf;
}
static bool mock_has(const char *needle) { return strstr(mock_text(), needle) != NULL; }
static void ms(int n) { usleep((useconds_t)n * 1000); }

static radio_status_t s;
static radio_status_t *st(void) { radio_get_status(&s); return &s; }

static bool wait_mock(const char *needle, int ms_max)
{
    for (int t = 0; t < ms_max; t += 25) { if (mock_has(needle)) return true; ms(25); }
    return false;
}
static bool wait_ptt(int state, int ms_max)
{
    for (int t = 0; t < ms_max; t += 25) { if (st()->ptt_state == state) return true; ms(25); }
    return false;
}
static bool wait_log(const char *needle, int ms_max)
{
    for (int t = 0; t < ms_max; t += 25) { if (fh_logged(needle)) return true; ms(25); }
    return false;
}

static void ready_up(void)
{
    int t = 0;
    while (st()->link != RADIO_LINK_READY && t < 8000) { ms(50); t += 50; }
    check(s.link == RADIO_LINK_READY, "link READY (%d ms)", t);
    ms(900);                 /* past the link's 500 ms, and the radio's CAT timeout read back */
}

static void scenario_basic(void)
{
    ready_up();
    st();
    check(s.f_display == 7074000, "the radio's frequency is the dial's: %lld", (long long)s.f_display);
    check(!strcmp(s.mode, "digu"), "MD6 is digu: '%s'", s.mode);
    check(!strcmp(s.model, "QMX"), "the radio says QMX: '%s'", s.model);
    check(s.rit_hz == 0, "no RIT: %d", (int)s.rit_hz);
    check(s.smeter_dbm > -127.0f && s.smeter_dbm < -50.0f, "the S-meter is polled and read: %.0f dBm", s.smeter_dbm);
    check(mock_has("CAT timeout enabled: 1") && mock_has("CAT timeout: 2 s"), "the radio's CAT timeout was set: on, 2 s");
    check(fh_logged("CAT timeout on, 2 s"), "...read back, and keying allowed");
    check(fh_logged("ready:"), "ready logged");
    check(fh_logged("QMX firmware 1_04_004QMX"), "the firmware is asked for and logged");
    check((st()->permit & PERMIT_ALL) == PERMIT_ALL, "every permit is set: 0x%x", (unsigned)s.permit);

    /* The dial. */
    radio_tune_by(5, 1, 100);
    check(st()->f_display == 7074500, "five detents of 100 Hz up: %lld", (long long)s.f_display);
    check(wait_mock("tuned to 7074500", 1500), "...and FA sent to the radio");
    radio_set_mode("usb");
    check(wait_mock("mode MD2", 1500), "mode usb: MD2 sent");
    ms(700);
    check(!strcmp(st()->mode, "usb"), "...and shown: '%s'", s.mode);
    radio_set_rit(100);
    check(wait_mock("RIT offset 100", 1500) && wait_mock("RIT on", 1500), "RIT +100: cleared, set, and on");
    ms(700);
    check(st()->rit_hz == 100, "...and shown: %d", (int)s.rit_hz);
    radio_set_rit(-50);
    check(wait_mock("RIT offset -50", 1500), "RIT -50: RD sent");
    radio_set_rit(0);
    check(wait_mock("RIT off", 1500), "RIT 0: RIT off");
    radio_set_mode("cwr");
    check(wait_mock("mode MD7", 1500), "mode cwr: MD7 sent");
    radio_set_mode("fm");
    ms(300);
    check(!mock_has("MD4"), "a mode the radio has not (fm) is not sent");

    /* An over. */
    radio_ptt_key();
    check(wait_ptt(PTT_ON, 3000), "PTT confirmed by the radio: state %d", s.ptt_state);
    check(mock_has("would TRANSMIT"), "the mock saw TX;");
    check(st()->tx, "the radio is on the air");
    ms(900);
    st();
    check(s.tx_fwd_w >= 4.9f && s.tx_fwd_w <= 5.1f, "forward power from PC, in watts: %.1f", s.tx_fwd_w);
    check(s.tx_swr > 1.2f && s.tx_swr < 1.22f, "SWR from SW: %.2f", s.tx_swr);
    check(st()->ptt_state == PTT_ON, "still keyed after a second -- the radio's timeout is being fed: state %d", s.ptt_state);
    radio_ptt_unkey();
    check(wait_ptt(PTT_IDLE, 3000), "unkeyed: state %d", s.ptt_state);
    check(wait_mock("back on receive (RX)", 1500), "the radio is back on receive");
    ms(300);
    check(!st()->tx, "...and shown");
    check(!mock_has("CAT TIMEOUT"), "the radio's own timeout was never needed");
}

static void scenario_refuse(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_mock("TX refused", 2000), "the radio was asked, and answered ?");
    check(wait_ptt(PTT_IDLE, 3000), "the key is no key: state %d", s.ptt_state);
    check(!strcmp(st()->tx_why, "REFUSED"), "the face says why: '%s'", s.tx_why);
    check(!mock_has("would TRANSMIT"), "nothing was transmitted");
    check(!fh_logged("*** TX ***"), "...and the knob never entered transmit");
    check(!st()->tx, "no transmit");
}

/* A key the radio never answers: the deadline calls it refused, the unkey is
 * sent, and the radio -- already on receive -- has nothing to report. That is the
 * end of it, not a climb up the teardown ladder to a reboot (esp_restart exits 3
 * here). */
static void scenario_ignored(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_mock("TX ignored", 2000), "the radio was asked, and said nothing");
    check(wait_ptt(PTT_IDLE, 3500), "the key ends on its own: state %d", s.ptt_state);
    ms(5000);                                  /* past every rung of the ladder */
    check(st()->ptt_state == PTT_IDLE, "...and stays ended: state %d", s.ptt_state);
    check(st()->link == RADIO_LINK_READY, "the link is still up: %d", (int)s.link);
}

/* The radio takes the key 2.5 s late, after the deadline has called it refused,
 * and ignores an RX; sent meanwhile. Whatever the knob concluded meanwhile -- and
 * a stale "receive" must not conclude it -- a radio that transmits must not be
 * left transmitting. */
static void scenario_late(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_mock("take effect late", 2000), "the radio was asked, and will do it late");
    check(wait_mock("would TRANSMIT", 6000), "the radio did take the key, late");
    check(wait_mock("back on receive", 8000), "...and was put back on receive");
    check(fh_logged("the radio took a key we had given up on"), "...by the knob, which knew the key was its own");
    check(!mock_has("CAT TIMEOUT"), "...and not by the radio's own timeout, which was not needed");
}

static void scenario_nobackstop(void)
{
    ready_up();
    check(st()->rejects >= 1, "the radio said ? to the CAT timeout: %u", (unsigned)s.rejects);
    check(!fh_logged("keying allowed"), "keying is not allowed");
    radio_ptt_key();
    ms(800);
    check(st()->ptt_state == PTT_IDLE, "a key is refused: state %d", s.ptt_state);
    check(s.ptt_refusals >= 1, "...and counted: %u", (unsigned)s.ptt_refusals);
    check(fh_logged("the radio's CAT timeout is not confirmed"), "...for the reason it is");
    check(!mock_has("would TRANSMIT"), "nothing was transmitted");
    check(!(s.permit & PERMIT_TX_ENABLE), "the permit says so: 0x%x", (unsigned)s.permit);
}

/* The cable pulled while keyed. The radio's own timeout is modelled as working
 * here (a real QMX's does not: unplugdead). Either way the knob does not reboot:
 * a reboot cannot unkey a radio it cannot reach, and it would wipe the face
 * that has to say the radio may still be transmitting (esp_restart exits 3). */
static void scenario_unplug(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_ptt(PTT_ON, 3000), "keyed: state %d", s.ptt_state);
    check(wait_mock("the cable is pulled", 3000), "the cable is pulled, a second in");
    check(wait_log("the radio was unplugged", 3000), "the knob sees the radio gone");
    check(wait_mock("CAT TIMEOUT", 6000), "the mock's model of the radio's own timeout ends the over, with nothing of ours running");
    check(fh_logged("session ended: the radio was unplugged"), "the session was ended, not left half open");
    check(wait_log("PTT ladder rung 4: the link is gone", 4000), "the ladder's last rung is told it has nothing to reboot for");
    check(fh_restarts() == 0, "...and the knob did not reboot");
    check(st()->ptt_state == PTT_IDLE, "the key machine is let go of: state %d", s.ptt_state);
    check(!strcmp(st()->link_why, "KEYED LOST"), "the face says a key was lost: '%s'", s.link_why);
}

/* What a real QMX does: QB and QC are accepted and read back, and the timeout
 * never acts. The radio stays on the air; the knob must say so, not reboot, and
 * not pretend it is idle. */
static void scenario_unplugdead(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_ptt(PTT_ON, 3000), "keyed: state %d", s.ptt_state);
    check(wait_mock("the cable is pulled", 3000), "the cable is pulled, a second in");
    check(wait_log("PTT ladder rung 4: the link is gone", 5000), "the ladder gives up, and says the radio may be transmitting");
    check(fh_logged("THE RADIO MAY STILL BE TRANSMITTING"), "...in those words");
    ms(4000);
    check(fh_restarts() == 0, "the knob did not reboot");
    check(!mock_has("CAT TIMEOUT") && !mock_has("back on receive"), "the radio is still on the air: its timeout never acts");
    check(!strcmp(st()->link_why, "KEYED LOST"), "the face still says a key was lost, seconds on: '%s'", s.link_why);
    check(st()->link == RADIO_LINK_DOWN, "no link: %d", (int)s.link);
    check(radio_on_air(), "the radio may be on the air, and the knob says so (no haptic click next to the microphone)");
}

/* The cable back at once (0.6 s), the radio's timeout working: the knob that
 * comes back must end the over itself -- RX; -- not leave it to the radio. */
static void scenario_replug(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_ptt(PTT_ON, 3000), "keyed: state %d", s.ptt_state);
    check(wait_mock("the cable is pulled", 3000), "the cable is pulled, and put back 0.6 s later");
    check(wait_log("the key lost with the link is over", 8000), "the new session found the radio on receive");
    check(fh_restarts() == 0, "the knob did not reboot");
    check(strcmp(st()->link_why, "KEYED LOST") != 0, "the face has nothing to warn of: '%s'", s.link_why);
}

/* A radio that never times out, the cable back after the ladder has given up:
 * the first TQ; of the new session finds it still transmitting, and the knob --
 * whose key it was -- sends RX; until a TQ; says receive. */
static void scenario_replugdead(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_ptt(PTT_ON, 3000), "keyed: state %d", s.ptt_state);
    check(wait_mock("the cable is pulled", 3000), "the cable is pulled");
    check(wait_log("PTT ladder rung 4: the link is gone", 5000), "the ladder gave up first");
    check(wait_log("the radio is still transmitting the key the link was lost in", 12000), "the cable is back: the knob finds the radio still on the air");
    check(wait_mock("back on receive", 4000), "...and puts it back on receive itself");
    check(!mock_has("CAT TIMEOUT"), "...not the radio's timeout, which does not act");
    check(wait_log("the key lost with the link is over", 4000), "...and says it is over, after a TQ; said receive");
    check(fh_restarts() == 0, "the knob did not reboot");
    check(!st()->tx, "no transmit shown: tx=%d", (int)s.tx);
    check(!radio_on_air(), "...and the knob no longer says the radio may be on the air");
}

/* An over of five seconds: the radio's timeout is 2 s, so a client that did not
 * keep asking would lose the key halfway. */
static void scenario_hold(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_ptt(PTT_ON, 3000), "keyed: state %d", s.ptt_state);
    ms(5000);
    check(st()->ptt_state == PTT_ON && st()->tx, "still keyed after five seconds: state %d", s.ptt_state);
    check(!mock_has("CAT TIMEOUT"), "the radio's CAT timeout never fired: the knob kept it fed");
    radio_ptt_unkey();
    check(wait_ptt(PTT_IDLE, 3000), "unkeyed: state %d", s.ptt_state);
}

/* A radio slow to key, and a ? to something that was not the key: the knob took
 * that ? for the key's refusal, went to idle and sent no RX;, and the radio then
 * keyed with the knob showing it as someone else's -- its own polling feeding the
 * radio's timeout. Now the ? is answered with RX;, and a transmit that follows a
 * key of ours not confirmed is the knob's to end. */
static void scenario_strayq(void)
{
    ready_up();
    radio_ptt_key();
    check(wait_mock("stray ? answered", 2500), "the radio answered a ? while the key was pending");
    check(wait_mock("would TRANSMIT", 4000), "the radio took the key after all, late");
    check(wait_mock("back on receive (RX)", 5000), "...and the knob put it back on receive");
    check(fh_logged("the radio took a key we had given up on"), "...knowing the key was its own");
    check(!mock_has("CAT TIMEOUT"), "...not the radio's own timeout");
    ms(500);
    check(st()->ptt_state == PTT_IDLE && !st()->tx, "idle, and receiving: state %d tx %d", s.ptt_state, (int)s.tx);
}

/* A transmission that is not the knob's: the radio's own key. It is shown, and
 * never unkeyed unasked; a key onto it is not sent; and an unkey the operator
 * asks for ends it. */
static void scenario_foreign(void)
{
    ready_up();
    check(wait_mock("would TRANSMIT (front panel key)", 6000), "the radio keys itself, from its front panel");
    for (int t = 0; t < 2000 && !st()->tx; t += 50) ms(50);
    check(st()->tx, "the knob shows it");
    ms(2500);
    check(!mock_has("back on receive"), "...and does not end it unasked");
    radio_ptt_key();
    ms(800);
    check(fh_logged("the radio is transmitting already: not keyed"), "a key onto it is not sent");
    check(st()->ptt_state == PTT_IDLE, "...and the knob stays idle: state %d", s.ptt_state);
    radio_ptt_unkey();
    check(wait_mock("back on receive (RX)", 2500), "an unkey the operator asks for ends it");
    ms(500);
    check(!st()->tx, "...and the knob shows receive");
}

static void scenario_change(void)
{
    ready_up();
    check(st()->f_display == 7074000, "starts on 7.074: %lld", (long long)s.f_display);
    check(wait_mock("front panel retunes", 6000), "the radio is retuned");
    ms(1500);
    check(st()->f_display == 7100000, "the dial follows: %lld", (long long)s.f_display);
    check(!strcmp(s.mode, "lsb"), "...and the mode: '%s'", s.mode);
    check(s.reconciles >= 1, "adopted as a reconcile: %u", (unsigned)s.reconciles);
    radio_tune_by(1, 1, 1000);
    check(st()->f_display == 7101000, "one 1 kHz detent from there: %lld", (long long)s.f_display);
}

static void scenario_silent(void)
{
    ready_up();
    check(wait_log("the radio stopped answering", 9000), "no reply for 4 s: the link is called dead");
    check(st()->closes >= 1, "closed: %u", (unsigned)s.closes);
    radio_ptt_key();
    ms(500);
    check(st()->ptt_state == PTT_IDLE && !mock_has("would TRANSMIT"), "a radio that does not answer is not keyed");
}

int main(int argc, char **argv)
{
    if (argc < 3) return 2;
    const char *sc = argv[1];
    const int port = atoi(argv[2]);
    snprintf(s_mocklog, sizeof s_mocklog, "%s", argc > 3 ? argv[3] : "logs/mock.log");
    qh_set_port(port);
    radio_start("", 0, "", "");
    if      (!strcmp(sc, "basic"))      scenario_basic();
    else if (!strcmp(sc, "refuse"))     scenario_refuse();
    else if (!strcmp(sc, "ignored"))    scenario_ignored();
    else if (!strcmp(sc, "late"))       scenario_late();
    else if (!strcmp(sc, "nobackstop")) scenario_nobackstop();
    else if (!strcmp(sc, "unplug"))     scenario_unplug();
    else if (!strcmp(sc, "replug"))     scenario_replug();
    else if (!strcmp(sc, "unplugdead")) scenario_unplugdead();
    else if (!strcmp(sc, "replugdead")) scenario_replugdead();
    else if (!strcmp(sc, "hold"))       scenario_hold();
    else if (!strcmp(sc, "strayq"))     scenario_strayq();
    else if (!strcmp(sc, "foreign"))    scenario_foreign();
    else if (!strcmp(sc, "change"))     scenario_change();
    else if (!strcmp(sc, "silent"))     scenario_silent();
    else { fprintf(stderr, "no scenario %s\n", sc); return 2; }
    printf("%d failure(s)\n", s_fails);
    return s_fails ? 1 : 0;
}
