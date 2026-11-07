#include "qmx_parse.h"

#include <stdio.h>
#include <string.h>

/* --- reassembly --------------------------------------------------------- */

void qmx_stream_init(qmx_stream_t *s)
{
    memset(s, 0, sizeof *s);
}

void qmx_stream_push(qmx_stream_t *s, const uint8_t *data, size_t n, qmx_cmd_cb cb, void *ctx)
{
    for (size_t i = 0; i < n; i++) {
        uint8_t c = data[i];
        if (c == ';') {
            if (s->skipping) s->dropped++;
            else if (s->n) { s->buf[s->n] = 0; cb(ctx, s->buf); }
            s->n = 0;
            s->skipping = false;
        } else if (c == '\r' || c == '\n' || c < 0x20 || c > 0x7e) {
            /* No reply has a line end, and the terminal mode a stray one
             * switches the port to is not CAT: nothing here is part of one. */
            continue;
        } else if (!s->skipping) {
            if (s->n < QMX_CMD_MAX - 1) s->buf[s->n++] = (char)c;
            else { s->skipping = true; s->n = 0; }
        }
    }
}

/* --- numbers ------------------------------------------------------------ */

/* Exactly n decimal digits at p, or false. */
static bool digits(const char *p, size_t n, int64_t *v)
{
    int64_t r = 0;
    for (size_t i = 0; i < n; i++) {
        if (p[i] < '0' || p[i] > '9') return false;
        r = r * 10 + (p[i] - '0');
    }
    *v = r;
    return true;
}

/* A whole string of digits, with an optional sign, as an int; false if empty,
 * mixed with anything else, or longer than an int holds. */
static bool whole(const char *p, int *v)
{
    bool neg = false;
    if (*p == '-' || *p == '+') { neg = *p == '-'; p++; }
    size_t n = strlen(p);
    if (n == 0 || n > 9) return false;
    int64_t r;
    if (!digits(p, n, &r)) return false;
    *v = neg ? (int)-r : (int)r;
    return true;
}

/* --- modes -------------------------------------------------------------- */

const char *qmx_mode_name(char md)
{
    switch (md) {
    case '1': return "lsb";
    case '2': return "usb";
    case '3': return "cw";
    case '5': return "am";
    case '6': return "digu";     /* FSK: the digital mode, upper sideband */
    case '7': return "cwr";
    case '9': return "digl";     /* FSR: FSK reverse */
    default:  return NULL;       /* 8 is SWR tune: it transmits */
    }
}

char qmx_mode_digit(const char *name)
{
    static const struct { const char *n; char d; } t[] = {
        { "lsb", '1' }, { "usb", '2' }, { "cw", '3' }, { "am", '5' },
        { "digu", '6' }, { "cwr", '7' }, { "digl", '9' },
    };
    if (!name) return 0;
    for (size_t i = 0; i < sizeof t / sizeof *t; i++)
        if (!strcmp(name, t[i].n)) return t[i].d;
    return 0;
}

/* --- IF ----------------------------------------------------------------- */

/* IF, as TS-480 has it (the manual's list, and what a QMX sent the probe):
 *   0..10  frequency, 11 digits        11..15  five spaces
 *   16..20 RIT, sign and four digits   21      RIT on        22 XIT   23 bank
 *   24..25 channel   26 TX   27 mode   28 receive VFO   29 scan   30 split
 *   31 tone  32..33 tone number        34 a space
 * so 35 characters after "IF". */
#define IF_LEN 35

static bool apply_if(qmx_status_t *st, const char *p)
{
    if (strlen(p) < IF_LEN - 1) return false;       /* the last space may be cut */
    int64_t f, r;
    if (!digits(p, 11, &f) || !digits(p + 17, 4, &r)) return false;
    if (p[16] != '+' && p[16] != '-') return false;
    for (int i = 21; i <= 33; i++) {
        if (i == 27) continue;                      /* the mode's digit: below */
        if (p[i] < '0' || p[i] > '9') return false;
    }
    char md = p[27];
    st->have_f = true;  st->f_hz = f;
    st->have_rit = true; st->rit_hz = (int32_t)(p[16] == '-' ? -r : r); st->rit_on = p[21] == '1';
    st->have_tx = true; st->tx = p[26] == '1';
    st->have_vfo = true; st->rx_vfo = p[28] == '1';
    st->have_split = true; st->split = p[30] == '1';
    const char *m = qmx_mode_name(md);
    if (m) { st->have_mode = true; strcpy(st->mode, m); st->md = md; }
    st->have_if = true;
    return true;
}

/* --- the replies -------------------------------------------------------- */

bool qmx_apply(qmx_status_t *st, const char *cmd)
{
    if (!strcmp(cmd, "?")) { st->errors++; return true; }
    if (strlen(cmd) < 2) return false;
    const char *a = cmd + 2;
    int64_t v;
    int w;
    if (!strncmp(cmd, "FA", 2) || !strncmp(cmd, "FB", 2)) {
        if (!digits(a, 11, &v) || a[11]) return false;
        if (cmd[1] == 'A') { st->have_f = true; st->f_hz = v; }
        else               { st->have_fb = true; st->fb_hz = v; }
        return true;
    }
    if (!strncmp(cmd, "IF", 2)) return apply_if(st, a);
    if (!strncmp(cmd, "MD", 2)) {
        const char *m = a[0] && !a[1] ? qmx_mode_name(a[0]) : NULL;
        if (!m) return false;
        st->have_mode = true; strcpy(st->mode, m); st->md = a[0];
        return true;
    }
    if (!strncmp(cmd, "TQ", 2)) {
        if ((a[0] != '0' && a[0] != '1') || a[1]) return false;
        st->have_tx = true; st->tx = a[0] == '1';
        return true;
    }
    if (!strncmp(cmd, "ID", 2)) {
        if (strlen(a) != 3 || !digits(a, 3, &v)) return false;
        st->have_id = true; strcpy(st->id, a);
        return true;
    }
    if (!strncmp(cmd, "OM", 2)) {
        if (!*a || strlen(a) >= sizeof st->model) return false;
        st->have_om = true; strcpy(st->model, a);
        return true;
    }
    if (!strncmp(cmd, "VN", 2)) {
        if (!*a || strlen(a) >= sizeof st->version) return false;
        st->have_vn = true; strcpy(st->version, a);
        return true;
    }
    if (!strncmp(cmd, "PC", 2)) {
        if (!whole(a, &w) || w < 0 || w > 9999) return false;
        st->have_pc = true; st->pc_dw = (uint16_t)w;
        return true;
    }
    if (!strncmp(cmd, "SW", 2)) {
        if (!*a) { st->have_sw = true; st->swr_x100 = 0; return true; }   /* in receive */
        if (!whole(a, &w) || w < 0 || w > 9999) return false;
        st->have_sw = true; st->swr_x100 = (uint16_t)w;
        return true;
    }
    if (!strncmp(cmd, "RG", 2)) {
        if (!whole(a, &w)) return false;
        st->have_rg = true; st->rg_db = w;
        return true;
    }
    if (!strncmp(cmd, "SS", 2)) {
        if (a[0] < '0' || a[0] > '2' || a[1]) return false;
        st->have_ss = true; st->ss = (uint8_t)(a[0] - '0');
        return true;
    }
    if (!strncmp(cmd, "QB", 2)) {
        if ((a[0] != '0' && a[0] != '1') || a[1]) return false;
        st->have_qb = true; st->qb_on = a[0] == '1';
        return true;
    }
    if (!strncmp(cmd, "QC", 2)) {
        if (!whole(a, &w) || w < 0 || w > 65535) return false;
        st->have_qc = true; st->qc_s = (uint16_t)w;
        return true;
    }
    if (!strncmp(cmd, "SR", 2)) {
        if ((a[0] != '0' && a[0] != '1') || a[1]) return false;
        st->have_sr = true; st->sr_locked = a[0] == '1';
        return true;
    }
    if (!strncmp(cmd, "RT", 2)) {
        if ((a[0] != '0' && a[0] != '1') || a[1]) return false;
        st->have_rit = true; st->rit_on = a[0] == '1';
        return true;
    }
    if (!strncmp(cmd, "SM", 2)) {
        /* The manual says "the S-meter value in dB" and gives no example, and no
         * QMX has been asked: the TS-480 form, SM0nnnn, a meter number and four
         * digits, is read as the digits -- which a plain number is as well. */
        const char *p = a;
        if (strlen(p) == 5 && p[0] == '0') p++;
        if (!whole(p, &w)) return false;
        st->have_smeter = true; st->smeter_db = w;
        return true;
    }
    return false;
}

/* --- commands ----------------------------------------------------------- */

static size_t put(char *out, size_t cap, int n)
{
    if (n < 0 || (size_t)n >= cap) { if (cap) out[0] = 0; return 0; }
    return (size_t)n;
}

size_t qmx_cmd_freq(char *out, size_t cap, int64_t hz)
{
    if (hz < 0 || hz > 99999999999LL) { if (cap) out[0] = 0; return 0; }
    return put(out, cap, snprintf(out, cap, "FA%011lld;", (long long)hz));
}

size_t qmx_cmd_mode(char *out, size_t cap, char md)
{
    if (!qmx_mode_name(md)) { if (cap) out[0] = 0; return 0; }
    return put(out, cap, snprintf(out, cap, "MD%c;", md));
}

/* The radio reads RU and RD as absolute or as relative to what the RIT is, as
 * its System menu says ("CAT RU and RD"). RC first sets the RIT to zero, so
 * both readings of what follows come to the same number. */
size_t qmx_cmd_rit(char *out, size_t cap, int32_t hz)
{
    if (hz < -9999 || hz > 9999) { if (cap) out[0] = 0; return 0; }
    if (hz == 0) return put(out, cap, snprintf(out, cap, "RC;"));
    return put(out, cap, snprintf(out, cap, "RC;R%c%03d;", hz < 0 ? 'D' : 'U',
                                  (int)(hz < 0 ? -hz : hz)));
}

size_t qmx_cmd_rit_on(char *out, size_t cap, bool on)
{
    return put(out, cap, snprintf(out, cap, "RT%d;", on ? 1 : 0));
}

size_t qmx_cmd_rg(char *out, size_t cap, int db)
{
    if (db < 0 || db > 999) { if (cap) out[0] = 0; return 0; }
    return put(out, cap, snprintf(out, cap, "RG%d;", db));
}

size_t qmx_cmd_timeout(char *out, size_t cap, unsigned s)
{
    if (s < 1 || s > 999) { if (cap) out[0] = 0; return 0; }
    return put(out, cap, snprintf(out, cap, "QC%u;QB1;", s));
}
