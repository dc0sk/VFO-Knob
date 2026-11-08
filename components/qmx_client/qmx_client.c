/* QRP Labs QMX client: the qmx firmware's radio.h -- a QMX over its USB-C
 * port, the knob its USB host, with no computer in between and nothing sent but
 * the radio's own CAT (QRP Labs' CAT manual, firmware 1_04_004): a subset of
 * Kenwood's TS-480, every command ending in ';'.
 *
 * No audio. The knob sits at the radio on its cable, so the operator talks into
 * the QMX's own microphone (its SS setting: 2) and hears its speaker. What the
 * knob does is tune, change mode, set the RIT, show the meters, and key.
 *
 * The transmitter has its own backstop, which the knob insists on: the QMX's CAT
 * timeout (QB1, QC) returns it to receive when no command has come for a while
 * in transmit. While keyed the client asks TQ; every 150 ms, and that is the
 * "command" the radio is waiting for -- so a USB cable pulled, or this task
 * hanging, ends the over by itself in QC_S seconds, with nothing of ours left to
 * run. The client reads QB and QC back, and does not key before they say so.
 *
 * Not yet tried against a QMX: written from the manual and from what a QMX
 * answered tools/usbprobe, and run against tools/mock_qmx.py (tools/qmxhost).
 */
#include "radio.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>

#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "ptt_fsm.h"
#include "qmx_link.h"
#include "qmx_parse.h"
#include "vfo_tune.h"

static const char *TAG = "qmx";

#define LOOP_MS        5
#define SEND_MS        50            /* tune sets, while turning */
#define QUIET_MS       300           /* then a status may move the dial */
#define IF_MS          500           /* the status line, asked for: it also says the radio is there */
#define SM_MS          150           /* the S-meter, in receive */
#define METERS_MS      250           /* power and SWR, in transmit */
#define TQ_MS          150           /* while keyed: "are you transmitting?", and the CAT timeout's keep-alive */
#define SILENT_MS      4000          /* nothing parsed for so long: the radio is not there */
#define PONG_FRESH_MS  3000
#define UNKEY_SETTLE_MS 150          /* the radio's answers in flight when RX; went out */
#define LOST_EXPIRE_MS 300000       /* a key lost this long ago is no longer ours to end */
#define LOST_RX_MS     1000         /* RX; again, to a radio still on the air after the link was lost */
#define LATE_KEY_MS    8000          /* after our own TX;, an unconfirmed key of the radio's is still ours */
#define QBQC_MS        2000          /* the radio's CAT timeout, read again: someone may have turned it off */
#define QC_S           2             /* the radio's CAT timeout, seconds: > TQ_MS several times over */
#define F_MIN          1000000LL     /* the radio refuses (?) what is out of its bands, and the dial returns */
#define F_MAX          54000000LL

/* ----------------------------------------------------------------- state */

typedef struct {
    radio_link_t link;
    tune_t     tune;
    int64_t    f_committed, f_server;
    uint32_t   t_last_input_ms, t_last_send_ms, t_ready_ms;
    bool       have_freq, remote_pending;
    char       mode[8];
    int32_t    rit_hz;
    float      smeter_dbm;
    float      tx_fwd_w, tx_peak_w, tx_swr;
    uint32_t   t_peak;
    bool       tx;                   /* the radio is transmitting */
    char       tx_why[16];           /* why the radio would not key, in the face's words */
    uint32_t   connects, closes, reconciles, rejects, unknown_cmds, sends, echoes;
    char       last_close[48];
    char       link_why[16];
    char       model[16];
    ptt_fsm_t  ptt;
    uint32_t   pending_key, pending_unkey, pending_toggle;
    uint8_t    pending_abort;
    char       note[16];
    uint32_t   note_seq;
} state_t;

EXT_RAM_BSS_ATTR static state_t S;
static portMUX_TYPE S_LOCK = portMUX_INITIALIZER_UNLOCKED;

static struct {
    bool         open;               /* the port is open */
    qmx_stream_t rx;
    qmx_status_t st;                 /* what the radio has said, the latest reply */
    bool         got_any;
    bool         timeout_ok;         /* QB and QC read back as set: a key is allowed */
    bool         qb_on, qc_ok;       /* ...each as it last said */
    uint32_t     t_session, t_pong, t_retry, t_if, t_sm, t_meters, t_tq;
    uint32_t     backoff_ms;
    uint32_t     t_unkey;            /* when the last RX; went out */
    uint32_t     t_txsent;           /* when the last TX; went out */
    uint32_t     t_qbqc;
    bool         echo_seen;          /* the port echoes what it is sent: no reply can be believed */
    bool         key_confirmed;      /* the radio said it was keyed, for the key now or last out */
    uint32_t     tq_sent, tq_recv, tq_mark;
    bool         tx_asked;           /* a TX; sent and not yet answered either way */
    uint32_t     t_keyed;
    uint8_t      sm_logged;
    /* A key the link was lost in: the radio may still be on the air (its own CAT
     * timeout does not act, firmware 1_04_004), so this outlives the session.
     * Cleared only when a TQ; says the radio is on receive. */
    bool         keyed_lost;
    uint32_t     lost_mark, t_lost_rx, t_lost;
} C;

typedef enum { Q_MODE, Q_RIT } req_kind_t;
typedef struct { uint8_t kind; int32_t a; char s[8]; } req_t;
static QueueHandle_t s_req;

static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* Overridden by the application; see tci_client.c. */
__attribute__((weak)) void haptic_hook(uint8_t effect, uint8_t prio)
{
    (void)effect; (void)prio;
}

static void set_close_reason(const char *why)
{
    taskENTER_CRITICAL(&S_LOCK);
    strlcpy(S.last_close, why, sizeof S.last_close);
    taskEXIT_CRITICAL(&S_LOCK);
}

static void set_link_why(const char *why)
{
    taskENTER_CRITICAL(&S_LOCK);
    strlcpy(S.link_why, why, sizeof S.link_why);
    taskEXIT_CRITICAL(&S_LOCK);
}

static void session_end(const char *why, bool polite);
static void qmx_ptt_dispatch(const ptt_out_t *o);

/* ------------------------------------------------------------------ wire */

/* One command or more, with their ';' in the text. */
static bool cat(const char *fmt, ...)
{
    char c[96];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(c, sizeof c, fmt, ap);
    va_end(ap);
    if (n <= 0 || n >= (int)sizeof c || !C.open) return false;
    S.sends++;
    if (!qmx_link_write((const uint8_t *)c, (size_t)n)) {
        session_end("the radio stopped taking commands", false);
        return false;
    }
    return true;
}

/* ------------------------------------------------------------- the radio */

static void on_freq(int64_t f)
{
    taskENTER_CRITICAL(&S_LOCK);
    S.f_server = f;
    if (!S.have_freq) {
        /* Authoritative on every (re)connect. */
        tune_assign(&S.tune, f);
        S.f_committed = f;
        S.have_freq = true;
    } else if (f != S.f_committed) {
        S.remote_pending = true;                      /* adopted in tune_out */
    } else {
        S.echoes++;
    }
    taskEXIT_CRITICAL(&S_LOCK);
}

static void apply_status(void)
{
    const qmx_status_t *r = &C.st;
    taskENTER_CRITICAL(&S_LOCK);
    if (r->have_mode) strlcpy(S.mode, r->mode, sizeof S.mode);
    if (r->have_rit) S.rit_hz = r->rit_on ? r->rit_hz : 0;
    if (r->have_smeter) {
        /* The manual says "dB" and gives no example, and no QMX has been asked:
         * a negative number is taken as dBm, a plain one as dB above S0 (-127 dBm
         * on the knob's scale). The first replies are logged, for the day it is
         * known. */
        S.smeter_dbm = r->smeter_db < 0 ? (float)r->smeter_db : -127.0f + (float)r->smeter_db;
    }
    if (r->have_pc) {
        S.tx_fwd_w = (float)r->pc_dw / 10.0f;
        const uint32_t t = now_ms();
        if (S.tx_fwd_w >= S.tx_peak_w || t - S.t_peak > 1000) { S.tx_peak_w = S.tx_fwd_w; S.t_peak = t; }
    }
    if (r->have_sw) S.tx_swr = r->swr_x100 ? (float)r->swr_x100 / 100.0f : 0.0f;
    if (r->have_om || r->have_id) strlcpy(S.model, "QMX", sizeof S.model);
    taskEXIT_CRITICAL(&S_LOCK);
}

/* The ladder's last rung, which on every other firmware is a reboot. Here the
 * link is already gone and the radio's own timeout does not act, so a reboot
 * would unkey nothing and would clear the face that must say the radio may
 * still be transmitting. The state machine is let go of; keyed_lost carries on
 * until the radio is on receive (lost_key_step). */
static void ladder_gave_up(void)
{
    ESP_LOGE(TAG, "PTT ladder rung 4: the link is gone and a reboot cannot unkey the radio: not rebooting. "
                  "THE RADIO MAY STILL BE TRANSMITTING: stop it at the radio");
    C.keyed_lost = true;
    C.t_lost = now_ms();
    C.lost_mark = C.tq_sent;
    C.t_lost_rx = 0;
    taskENTER_CRITICAL(&S_LOCK);
    const uint32_t refusals = S.ptt.refusals;
    ptt_fsm_init(&S.ptt);
    S.ptt.refusals = refusals;
    taskEXIT_CRITICAL(&S_LOCK);
}

/* After a key was lost with the link: the first thing a new session learns is
 * whether the radio is still transmitting. If it is, the key was ours, and ours
 * to end -- RX; again every LOST_RX_MS until a TQ; asked after it says receive. */
static void lost_key_step(bool tx, uint32_t t, bool tq_reply)
{
    if (!C.keyed_lost) return;
    /* A key of the operator's own, made since, is the knob's business again. */
    if (S.ptt.state != PTT_IDLE) return;
    if (!tx) {
        /* The ordinal check says the answer is to a TQ; asked after the last RX;;
         * a reply that never came or never parsed must not hold the flag forever,
         * so a TQ; reply a second after the last RX; counts as well. */
        const bool late = C.t_lost_rx && t - C.t_lost_rx >= LOST_RX_MS;
        if (tq_reply && (late || (C.tq_recv >= C.lost_mark && (!C.t_lost_rx || t - C.t_lost_rx >= UNKEY_SETTLE_MS)))) {
            C.keyed_lost = false;
            ESP_LOGI(TAG, "the radio is on receive: the key lost with the link is over");
        }
        return;
    }
    if (!C.t_lost_rx || t - C.t_lost_rx >= LOST_RX_MS) {
        ESP_LOGW(TAG, "the radio is still transmitting the key the link was lost in: RX;");
        cat("RX;TQ;");
        C.tq_sent++;
        C.lost_mark = C.tq_sent;
        C.t_lost_rx = t;
    }
}

/* A status that moved the transmit state is the radio's word on the key. */
static void tx_report(bool tx, uint32_t t, bool tq_reply)
{
    ptt_out_t o;
    lost_key_step(tx, t, tq_reply);
    if (tx == S.tx) {
        /* A key the radio never took -- the deadline called it refused -- has no
         * change to report when it is unkeyed: the radio was on receive all
         * along, and the ladder would climb to a reboot waiting for one. But a
         * status that merely says "receive" proves nothing: it may have been
         * made before the radio had our RX; (a late key is then still to come).
         * Only the answer to a TQ; asked together with the RX; counts -- the
         * radio answers in order -- and not before its answers in flight have
         * had their time. */
        if (!tx && tq_reply && S.ptt.state == PTT_RELEASING && C.t_unkey && C.tq_recv >= C.tq_mark &&
            t - C.t_unkey >= UNKEY_SETTLE_MS) {
            ptt_fsm_event(&S.ptt, PTT_EV_CONFIRM_FALSE, t, 0, &o);
            qmx_ptt_dispatch(&o);
        }
        return;
    }
    ESP_LOGI(TAG, "radio %s", tx ? "transmitting" : "receiving");
    S.tx = tx;
    C.tx_asked = false;
    if (tx) {
        /* On the air with nothing of ours keyed -- the radio's own key, or a
         * CAT program on another of its ports -- is shown, and never unkeyed
         * from here. */
        if (S.ptt.state != PTT_IDLE) {
            C.key_confirmed = true;
            ptt_fsm_event(&S.ptt, PTT_EV_CONFIRM_TRUE, t, 0, &o);
            qmx_ptt_dispatch(&o);
        } else if (C.t_txsent && !C.key_confirmed && t - C.t_txsent < LATE_KEY_MS) {
            /* Our own key, taken after we had given up on it -- by the deadline, or
             * by a ? that was taken for its refusal -- is ours to end. The window
             * runs from our TX;, not from our RX;, which may never have gone. */
            ESP_LOGW(TAG, "the radio took a key we had given up on: unkeying");
            cat("RX;TQ;");
            C.tq_sent++;
        }
    } else if (S.ptt.state == PTT_ON || S.ptt.state == PTT_RELEASING) {
        /* Every way out of a key says RX; -- the radio's own timeout, or its
         * hardware, may have ended this over, and a radio that takes the key
         * again must find us already having asked for receive. */
        if (S.ptt.state == PTT_ON) { cat("RX;TQ;"); C.tq_sent++; }
        ptt_fsm_event(&S.ptt, PTT_EV_CONFIRM_FALSE, t, 0, &o);
        qmx_ptt_dispatch(&o);
    }
}

/* What the radio says that the knob does not read: the first of each kind, in
 * full. */
static void log_unknown(const char *cmd)
{
    EXT_RAM_BSS_ATTR static char seen[32][3];
    EXT_RAM_BSS_ATTR static uint8_t n_seen;
    char kind[3] = { cmd[0], cmd[0] ? cmd[1] : 0, 0 };
    for (uint8_t i = 0; i < n_seen; i++) if (!strcmp(seen[i], kind)) return;
    if (n_seen < 32) {
        memcpy(seen[n_seen++], kind, sizeof seen[0]);
        ESP_LOGI(TAG, "a new kind of reply from the radio: %.60s", cmd);
    }
}

static void check_timeout(void)
{
    const qmx_status_t *r = &C.st;
    /* QB and QC come in separate replies: keep what each said. */
    if (r->have_qb) C.qb_on = r->qb_on;
    if (r->have_qc) C.qc_ok = r->qc_s == QC_S;
    if (!r->have_qb && !r->have_qc) return;
    const bool ok = C.qb_on && C.qc_ok && !C.echo_seen;
    if (ok && !C.timeout_ok) ESP_LOGI(TAG, "the radio reports its CAT timeout on, %d s (firmware 1_04_004 does not act on it: a cable lost while keyed leaves it transmitting): keying allowed", QC_S);
    if (!ok && C.timeout_ok) ESP_LOGW(TAG, "the radio's CAT timeout is no longer confirmed: keying not allowed");
    C.timeout_ok = ok;
}

static void on_cmd(const char *cmd, uint32_t t)
{
    qmx_status_t *r = &C.st;
    /* Each reply is taken alone, so that a field is "heard" only once. */
    const int errors = r->errors;
    r->have_f = r->have_fb = r->have_mode = r->have_if = r->have_rit = r->have_tx = r->have_vfo =
        r->have_split = r->have_smeter = r->have_pc = r->have_sw = r->have_rg = r->have_ss =
        r->have_qb = r->have_qc = r->have_sr = r->have_id = r->have_om = r->have_vn = false;
    const bool cmd_is_tq = cmd[0] == 'T' && cmd[1] == 'Q';
    if (!qmx_apply(r, cmd)) {
        /* AI0 has no reply: seeing it come back means the port echoes, and then
         * the QB and QC the knob just wrote would read back as set. */
        if (!strcmp(cmd, "AI0") || !strcmp(cmd, "TX") || !strcmp(cmd, "RX")) {
            if (!C.echo_seen) ESP_LOGE(TAG, "the radio's port echoes what it is sent: keying is not allowed");
            C.echo_seen = true;
            C.timeout_ok = false;
        }
        S.unknown_cmds++;
        log_unknown(cmd);
        return;
    }
    if (r->errors > errors) {
        /* "?": the radio did not take something -- a frequency out of its
         * bands, or a key. Replies come in order but do not say which command
         * they answer: while a key is out only TX; can have failed, and a
         * refused key is no key (the deadline would take 1.5 s to say so). */
        S.rejects++;
        ESP_LOGW(TAG, "the radio answered ?");
        if (S.ptt.state == PTT_REQ_ON && C.tx_asked) {
            taskENTER_CRITICAL(&S_LOCK);
            strlcpy(S.tx_why, "REFUSED", sizeof S.tx_why);
            taskEXIT_CRITICAL(&S_LOCK);
            ptt_out_t o;
            ptt_fsm_event(&S.ptt, PTT_EV_CONFIRM_FALSE, t, 0, &o);
            qmx_ptt_dispatch(&o);
            C.tx_asked = false;
            /* The ? may not have been the key's at all (it could be a mode or a
             * RIT sent after it) and a radio slow to key keys anyway: ask for
             * receive, and a transmit seen later is unkeyed (tx_report). */
            cat("RX;TQ;");
            C.tq_sent++;
        } else if (S.ptt.state == PTT_IDLE) {
            C.t_if = t - IF_MS + 100;   /* the frequency it did not take: the radio's own, soon */
        }
        return;
    }
    C.t_pong = t;               /* a reply the radio could only make by being there: a ? is not one */
    C.got_any = true;
    if (r->have_vn) ESP_LOGI(TAG, "QMX firmware %s", r->version);
    if (r->have_ss && r->ss != 2)
        ESP_LOGW(TAG, "the radio's SSB source is %u, not the microphone (2): a voice over would carry no voice", r->ss);
    if (r->have_smeter && C.sm_logged < 5) {
        C.sm_logged++;
        ESP_LOGI(TAG, "S-meter reply: %s", cmd);
    }
    if (r->have_f) on_freq(r->f_hz);
    check_timeout();
    const bool tq_reply = cmd_is_tq;
    if (tq_reply) C.tq_recv++;
    apply_status();
    if (r->have_tx) tx_report(r->tx, t, tq_reply);
}

static void on_cmd_cb(void *ctx, const char *cmd)
{
    (void)ctx;
    if (!C.open) return;           /* a write in the last reply ended the session: the rest is stale */
    on_cmd(cmd, now_ms());
}

/* ------------------------------------------------------------------- PTT */

static void log_refusal(uint32_t missing)
{
    ESP_LOGW(TAG, "PTT refused: missing permits 0x%lx (%s)", (unsigned long)missing,
             missing & PERMIT_LINK ? "link not ready" :
             missing & PERMIT_PONG_FRESH ? "radio not answering" :
             missing & PERMIT_TX_ENABLE ? "the radio's CAT timeout is not confirmed" : "other");
}

static void qmx_ptt_dispatch(const ptt_out_t *o)
{
    if (o->send_key) {
        C.keyed_lost = false;                 /* a key of the operator's own, now */
        taskENTER_CRITICAL(&S_LOCK);
        S.tx_why[0] = 0;
        taskEXIT_CRITICAL(&S_LOCK);
        C.key_confirmed = false;
        C.tx_asked = true;
        C.t_txsent = now_ms();
        cat("TX;TQ;");
        C.tq_sent++;
        C.t_tq = now_ms();
    }
    if (o->send_unkey) {
        cat("RX;TQ;");
        C.tq_sent++;
        C.tq_mark = C.tq_sent;
        C.t_tq = C.t_unkey = now_ms();
    }
    /* Rungs 2 and 3: leaving. The radio's own CAT timeout ends a key we cannot
     * unkey; the RX; goes first where the port still takes it. */
    if (o->close_socket) {
        ESP_LOGW(TAG, "PTT ladder rung 2: leaving the radio");
        session_end("PTT ladder", true);
    }
    if (o->destroy_socket) {
        ESP_LOGE(TAG, "PTT ladder rung 3: letting go of the port");
        session_end("PTT ladder", false);
    }
    if (o->restart) ladder_gave_up();
    if (o->entered_tx) {
        C.t_keyed = now_ms();
        ESP_LOGW(TAG, "*** TX ***");
    }
    if (o->left_tx) ESP_LOGI(TAG, "*** RX ***");
    if (o->refused) log_refusal(o->missing);
    if (o->haptic) haptic_hook(o->haptic, o->haptic_prio);
}

static uint32_t ptt_permit_now(uint32_t t)
{
    /* Band and mode are the radio's to refuse (a ? comes back); the rest are
     * ours to know -- and a key waits for the radio's CAT timeout to be read
     * back as on. */
    uint32_t p = PERMIT_MODE | PERMIT_NO_OVERLAY | PERMIT_NO_FAULT | PERMIT_BAND | PERMIT_TRX;
    if (C.timeout_ok) p |= PERMIT_TX_ENABLE;
    if (S.link == RADIO_LINK_READY && t - S.t_ready_ms >= 500) p |= PERMIT_LINK;
    if (C.open && t - C.t_pong < PONG_FRESH_MS) p |= PERMIT_PONG_FRESH;
    if (t - S.t_last_input_ms >= QUIET_MS) p |= PERMIT_NO_RECONCILE;
    return p;
}

static void ptt_step(uint32_t t)
{
    ptt_out_t o;
    if (C.keyed_lost && t - C.t_lost > LOST_EXPIRE_MS) {
        C.keyed_lost = false;
        ESP_LOGW(TAG, "a key lost with the link %d min ago: not the knob's to end any more", LOST_EXPIRE_MS / 60000);
    }
    const uint32_t permit = ptt_permit_now(t);
    if (S.pending_toggle) {
        S.pending_toggle = 0;
        S.pending_key = (S.ptt.state == PTT_IDLE && !S.tx);
        S.pending_unkey = !S.pending_key;
    }
    if (S.pending_key) {
        S.pending_key = 0;
        if (S.ptt.state == PTT_IDLE && S.tx) {
            /* A key onto a radio that is transmitting already could never be
             * confirmed, and would end in the ladder -- a reboot -- while someone
             * holds the radio's own key. */
            ESP_LOGW(TAG, "the radio is transmitting already: not keyed");
        } else {
            ptt_fsm_event(&S.ptt, PTT_EV_TAP_KEY, t, permit, &o);
            qmx_ptt_dispatch(&o);
        }
    }
    if (S.pending_unkey) {
        S.pending_unkey = 0;
        if (S.ptt.state == PTT_IDLE && S.tx && C.open) {
            /* The face shows TX and the operator says stop: a transmission the knob
             * did not start (or one it lost track of) is ended on request, and only
             * then. */
            ESP_LOGW(TAG, "unkey asked for, the radio is transmitting: RX;");
            cat("RX;TQ;");
            C.tq_sent++;
        } else {
            ptt_fsm_event(&S.ptt, PTT_EV_TAP_UNKEY, t, permit, &o);
            qmx_ptt_dispatch(&o);
        }
    }
    if (S.pending_abort) {
        const uint8_t r = S.pending_abort;
        S.pending_abort = 0;
        ptt_fsm_abort(&S.ptt, (ptt_abort_t)r, t, &o);
        qmx_ptt_dispatch(&o);
    }
    if (S.ptt.state == PTT_ON && C.open && t - C.t_pong > 3000) {
        ESP_LOGE(TAG, "radio silent for %lu ms while keyed", (unsigned long)(t - C.t_pong));
        ptt_fsm_abort(&S.ptt, PTT_AB_PONG_STALE, t, &o);
        qmx_ptt_dispatch(&o);
    }
    /* While a key is out, ask whether the radio has it: its own report may come
     * late and the deadline is short -- and this is the command its CAT
     * timeout counts. */
    if ((S.ptt.state != PTT_IDLE || C.keyed_lost) && C.open && t - C.t_tq >= TQ_MS) {
        C.t_tq = t;
        cat("TQ;");
        C.tq_sent++;
    }
    ptt_fsm_event(&S.ptt, PTT_EV_TICK, t, permit, &o);
    qmx_ptt_dispatch(&o);
}

/* --------------------------------------------------------------- session */

static void session_end(const char *why, bool polite)
{
    if (C.open) {
        ESP_LOGW(TAG, "session ending (%s): last reply %lu ms ago", why, (unsigned long)(now_ms() - C.t_pong));
        if (polite) qmx_link_write((const uint8_t *)"RX;", 3);   /* a key left behind: the radio's timeout is the backstop */
        C.open = false;
        qmx_link_close();
    }
    C.got_any = C.tx_asked = C.timeout_ok = C.qb_on = C.qc_ok = false;
    qmx_stream_init(&C.rx);
    memset(&C.st, 0, sizeof C.st);
    const uint32_t t = now_ms();
    if (S.ptt.state != PTT_IDLE) {
        C.keyed_lost = true;               /* the face says so from now on, whatever the ladder does */
        C.t_lost = t;
        ptt_out_t o;
        ptt_fsm_abort(&S.ptt, PTT_AB_LINK_DOWN, t, &o);
        if (o.restart) ladder_gave_up();
    }
    taskENTER_CRITICAL(&S_LOCK);
    if (S.link != RADIO_LINK_DOWN) S.closes++;
    S.link = RADIO_LINK_DOWN;
    S.have_freq = false;
    S.tx = false;
    taskEXIT_CRITICAL(&S_LOCK);
    set_close_reason(why);
    C.t_retry = t + C.backoff_ms;
    C.backoff_ms = MIN(C.backoff_ms * 2, 4000);
    ESP_LOGW(TAG, "session ended: %s (retry in %lu ms)", why, (unsigned long)C.backoff_ms);
}

/* The questions that fill the state in, each answered with the radio's own
 * reply, taken like any other. QB and QC are set first and read back last. */
static void seed(void)
{
    char to[24];
    cat("AI0;");                                   /* no unasked IF; of its own */
    if (qmx_cmd_timeout(to, sizeof to, QC_S)) cat("%s", to);
    static const char *const Q[] = {
        "ID;", "OM;", "VN;", "IF;", "FA;", "MD;", "SS;", "SR;", "QB;", "QC;",
    };
    for (size_t i = 0; i < sizeof Q / sizeof Q[0] && C.open; i++) cat("%s", Q[i]);
    if (C.open) { cat("TQ;"); C.tq_sent++; }   /* counted: tq_recv counts its reply */
}

static bool session_begin(uint32_t t)
{
    if (!qmx_link_present()) {
        set_link_why("NO RADIO");
        taskENTER_CRITICAL(&S_LOCK);
        S.link = RADIO_LINK_DOWN;
        taskEXIT_CRITICAL(&S_LOCK);
        C.t_retry = t + 500;
        return false;
    }
    taskENTER_CRITICAL(&S_LOCK);
    S.link = RADIO_LINK_CONNECTING;
    taskEXIT_CRITICAL(&S_LOCK);
    if (!qmx_link_open()) {
        set_close_reason("the radio's port would not open");
        set_link_why("NO PORT");
        C.t_retry = t + C.backoff_ms;
        C.backoff_ms = MIN(C.backoff_ms * 2, 4000);
        return false;
    }
    C.open = true;
    qmx_stream_init(&C.rx);
    memset(&C.st, 0, sizeof C.st);
    C.got_any = C.timeout_ok = C.qb_on = C.qc_ok = C.echo_seen = false;
    C.tq_sent = C.tq_recv = C.tq_mark = 0;
    C.t_unkey = C.t_txsent = 0;
    C.lost_mark = C.t_lost_rx = 0;      /* keyed_lost itself is not forgotten */
    C.key_confirmed = false;
    C.t_qbqc = now_ms();
    C.t_session = C.t_pong = C.t_if = C.t_sm = C.t_meters = now_ms();
    taskENTER_CRITICAL(&S_LOCK);
    S.link = RADIO_LINK_GREETING;
    S.connects++;
    taskEXIT_CRITICAL(&S_LOCK);
    ESP_LOGI(TAG, "the QMX's port is open");
    seed();
    C.lost_mark = C.tq_sent;            /* only the reply to this session's own TQ; counts */
    return C.open;
}

/* ----------------------------------------------------------------- tasks */

static void take_requests(void)
{
    req_t r;
    char b[32];
    while (xQueueReceive(s_req, &r, 0) == pdTRUE) {
        switch (r.kind) {
        case Q_MODE: {
            const char d = qmx_mode_digit(r.s);
            if (d && qmx_cmd_mode(b, sizeof b, d)) {
                cat("%s", b);
                taskENTER_CRITICAL(&S_LOCK);
                strlcpy(S.mode, r.s, sizeof S.mode);
                taskEXIT_CRITICAL(&S_LOCK);
            }
            break;
        }
        case Q_RIT:
            /* RIT is on while it has an offset, and off at zero. */
            if (qmx_cmd_rit(b, sizeof b, r.a)) cat("%s", b);
            if (qmx_cmd_rit_on(b, sizeof b, r.a != 0)) cat("%s", b);
            S.rit_hz = r.a;
            break;
        }
    }
}

static void tune_out(uint32_t t)
{
    if (S.link != RADIO_LINK_READY || S.ptt.state != PTT_IDLE) return;
    bool fire = false;
    int64_t want = 0;
    taskENTER_CRITICAL(&S_LOCK);
    /* A change made elsewhere, adopted once the knob has been quiet. */
    if (S.remote_pending && t - S.t_last_input_ms >= QUIET_MS && t - S.t_last_send_ms >= QUIET_MS) {
        S.remote_pending = false;
        if (S.f_server != S.f_committed) {
            tune_assign(&S.tune, S.f_server);
            S.f_committed = S.f_server;
            S.reconciles++;
        }
    }
    if (S.have_freq && S.tune.f_display != S.f_committed && t - S.t_last_send_ms >= SEND_MS) {
        want = S.tune.f_display;
        S.f_committed = want;
        S.t_last_send_ms = t;
        fire = true;
    }
    taskEXIT_CRITICAL(&S_LOCK);
    if (fire) {
        char b[24];
        if (qmx_cmd_freq(b, sizeof b, want)) cat("%s", b);
    }
}

/* What the radio does not push on its own, asked for: the status line, the
 * S-meter while receiving, power and SWR while transmitting. */
static void poll_radio(uint32_t t)
{
    const bool on_air = S.tx || S.ptt.state != PTT_IDLE;
    if (t - C.t_if >= IF_MS) {
        C.t_if = t;
        cat("IF;");
    }
    if (!on_air && t - C.t_qbqc >= QBQC_MS) {
        C.t_qbqc = t;
        cat("QB;QC;");
    }
    if (!on_air && t - C.t_sm >= SM_MS) {
        C.t_sm = t;
        cat("SM;");
    }
    if (on_air && t - C.t_meters >= METERS_MS) {
        C.t_meters = t;
        cat("PC;SW;");
    }
}

static void qmx_task(void *arg)
{
    (void)arg;
    C.backoff_ms = 500;
    C.t_retry = now_ms();
    EXT_RAM_BSS_ATTR static uint8_t buf[256];
    for (;;) {
        uint32_t t = now_ms();
        if (!C.open) {
            if ((int32_t)(t - C.t_retry) >= 0) session_begin(t);
            ptt_step(t);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        const int n = qmx_link_read(buf, sizeof buf, LOOP_MS);
        if (n < 0) {
            session_end("the radio was unplugged", false);
            continue;
        }
        if (n > 0) qmx_stream_push(&C.rx, buf, (size_t)n, on_cmd_cb, NULL);
        if (!C.open) continue;
        t = now_ms();

        if (t - C.t_pong > SILENT_MS) {
            set_link_why("NO ANSWER");
            session_end(C.got_any ? "the radio stopped answering" : "no answer to the first questions", false);
            continue;
        }
        if (S.link != RADIO_LINK_READY && S.have_freq && S.mode[0]) {
            taskENTER_CRITICAL(&S_LOCK);
            S.link = RADIO_LINK_READY;
            S.t_ready_ms = t;
            S.link_why[0] = 0;
            taskEXIT_CRITICAL(&S_LOCK);
            C.backoff_ms = 500;
            ESP_LOGI(TAG, "ready: %lld Hz, %s", (long long)S.f_server, S.mode);
        }
        ptt_step(t);
        if (!C.open) continue;
        take_requests();
        if (S.link == RADIO_LINK_READY) {
            poll_radio(t);
            tune_out(t);
        } else {
            /* Before the first IF the radio may not have heard the questions. */
            if (t - C.t_if >= IF_MS) { C.t_if = t; cat("IF;"); }
        }
    }
}

static void on_restart(void)
{
    if (!C.open) return;
    session_end("restarting", true);
    vTaskDelay(pdMS_TO_TICKS(100));
}

/* ----------------------------------------------------------------- public */

const char *radio_link_name(void) { return "USB"; }

esp_err_t radio_start(const char *host, uint16_t port, const char *user, const char *pass)
{
    (void)host; (void)port; (void)user; (void)pass;       /* a cable has none of these */
    memset(&S, 0, sizeof S);
    tune_init(&S.tune, 7074000, 100);
    ptt_fsm_init(&S.ptt);
    S.smeter_dbm = -127.0f;

    s_req = xQueueCreate(16, sizeof(req_t));
    ESP_RETURN_ON_FALSE(s_req, ESP_ERR_NO_MEM, TAG, "buffers");

    /* The transport registers its handler -- which resets the USB controller --
     * and handlers run last-registered first, so the client's RX; goes out before
     * the port is reset, not into it. */
    qmx_link_start();
    const esp_err_t she = esp_register_shutdown_handler(on_restart);
    if (she != ESP_OK) ESP_LOGE(TAG, "the restart handler not registered: %s", esp_err_to_name(she));
    if (xTaskCreatePinnedToCore(qmx_task, "qmx", 6144, NULL, 6, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "no internal RAM for the qmx task (%u free, largest %u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        return ESP_ERR_NO_MEM;
    }
    S.link = RADIO_LINK_CONNECTING;
    return ESP_OK;
}

int64_t radio_tune_by(int32_t detents, uint8_t accel_mult, int32_t step_hz)
{
    const uint32_t t = now_ms();
    int64_t f;
    taskENTER_CRITICAL(&S_LOCK);
    if (detents) {
        if (S.tune.step_hz != step_hz) tune_set_step(&S.tune, step_hz);
        tune_apply(&S.tune, detents, accel_mult, LOOP_MS, F_MIN, F_MAX);
        S.t_last_input_ms = t;
    }
    f = S.tune.f_display;
    taskEXIT_CRITICAL(&S_LOCK);
    return f;
}

void radio_set_step(int32_t step_hz)
{
    taskENTER_CRITICAL(&S_LOCK);
    tune_set_step(&S.tune, step_hz);
    taskEXIT_CRITICAL(&S_LOCK);
}

void radio_audio_suspend(bool suspend) { (void)suspend; }

static void request(req_kind_t kind, int32_t a, const char *s)
{
    req_t r = { .kind = (uint8_t)kind, .a = a };
    if (s) strlcpy(r.s, s, sizeof r.s);
    if (!s_req || xQueueSend(s_req, &r, 0) != pdTRUE) ESP_LOGW(TAG, "request dropped: queue full");
}

void radio_set_mode(const char *mode)
{
    if (mode && qmx_mode_digit(mode)) request(Q_MODE, 0, mode);
}
void radio_set_filter(int32_t lo, int32_t hi) { (void)lo; (void)hi; }
void radio_select_filter(uint8_t n) { (void)n; }
void radio_set_agc(const char *agc) { (void)agc; }
void radio_set_gain(int8_t gain) { (void)gain; }
void radio_set_rit(int32_t hz) { request(Q_RIT, hz, NULL); }

void radio_goto_freq(int64_t hz)
{
    const uint32_t t = now_ms();
    taskENTER_CRITICAL(&S_LOCK);
    if (hz < F_MIN) hz = F_MIN;
    if (hz > F_MAX) hz = F_MAX;
    tune_assign(&S.tune, hz);
    S.t_last_input_ms = t;
    taskEXIT_CRITICAL(&S_LOCK);
}

void radio_tune(void)     {}
void radio_atu_tune(void) {}
void radio_atu_memories(bool on) { (void)on; }
void radio_set_rf_gain(uint8_t pct)  { (void)pct; }
void radio_set_rf_power(uint8_t pct) { (void)pct; }
void radio_set_tuner(bool on)        { (void)on; }
void radio_set_squelch(uint8_t pct)  { (void)pct; }
void radio_set_dsp(uint8_t which, bool on) { (void)which; (void)on; }

bool radio_get_choice(uint8_t i, char *title, size_t tn, char *name, size_t nn)
{
    (void)i;
    if (tn) title[0] = 0;
    if (nn) name[0] = 0;
    return false;
}
void radio_choose(uint8_t i) { (void)i; }

void radio_memory_mode(bool on)        { (void)on; }
void radio_memory_group(uint8_t group) { (void)group; }
void radio_select_rx(uint8_t rx) { (void)rx; }
void radio_set_antenna(uint8_t ant, bool rx_ant) { (void)ant; (void)rx_ant; }
void radio_set_tx_antenna(uint8_t ant) { (void)ant; }
void radio_tg_lock(bool locked) { (void)locked; }
void radio_mute(bool muted)     { (void)muted; }

void radio_ptt_key(void)    { S.pending_key = 1; }
void radio_ptt_unkey(void)  { S.pending_unkey = 1; }
void radio_ptt_toggle(void) { S.pending_toggle = 1; }
void radio_ptt_force_abort(uint8_t reason) { S.pending_abort = reason; }

bool radio_is_ready(void)
{
    return S.link == RADIO_LINK_READY || S.link == RADIO_LINK_DEGRADED;
}

bool radio_on_air(void) { return S.tx || S.ptt.state != PTT_IDLE || C.keyed_lost; }

void radio_get_status(radio_status_t *o)
{
    if (!o) return;
    memset(o, 0, sizeof *o);
    const uint32_t t = now_ms();
    taskENTER_CRITICAL(&S_LOCK);
    o->link       = S.link;
    o->f_display  = S.tune.f_display;
    o->f_server   = S.f_server;
    o->f_min      = F_MIN;
    o->f_max      = F_MAX;
    o->rit_hz     = S.rit_hz;
    o->smeter_dbm = S.smeter_dbm;
    o->tx_fwd_w   = S.tx_fwd_w;
    o->tx_peak_w  = S.tx_peak_w;
    o->tx_swr     = S.tx_swr;
    o->tx         = S.tx;
    o->n_trx      = 1;
    o->connects   = S.connects;
    o->closes     = S.closes;
    o->reconciles = S.reconciles;
    o->rejects    = S.rejects;
    o->unknown_cmds = S.unknown_cmds;
    o->sends      = S.sends;
    o->echoes     = S.echoes;
    o->ptt_state  = (uint8_t)S.ptt.state;
    o->ptt_rung   = S.ptt.rung;
    o->ptt_reason = (uint8_t)S.ptt.reason;
    o->ptt_refusals = S.ptt.refusals;
    o->permit     = ptt_permit_now(t);
    o->pong_age_ms = C.open ? (int32_t)(t - C.t_pong) : -1;
    strlcpy(o->tx_why, S.tx_why, sizeof o->tx_why);
    strlcpy(o->link_why, S.link_why, sizeof o->link_why);
    if (C.keyed_lost && S.link != RADIO_LINK_READY) strlcpy(o->link_why, "KEYED LOST", sizeof o->link_why);
    strlcpy(o->model, S.model, sizeof o->model);
    strlcpy(o->note, S.note, sizeof o->note);
    o->note_seq   = S.note_seq;
    strlcpy(o->mode, S.mode, sizeof o->mode);
    strlcpy(o->last_close, S.last_close, sizeof o->last_close);
    taskEXIT_CRITICAL(&S_LOCK);
}
