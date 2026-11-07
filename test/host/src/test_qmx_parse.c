/* The QMX's CAT (components/qmx_client/qmx_parse.c). The replies marked REAL
 * are what a QMX answered the knob's USB probe (tools/usbprobe, QMX firmware
 * of 23-Jul-2026, on 7.074 MHz in FSK); the rest are written from QRP Labs'
 * CAT manual (1_04_004) and are not yet checked against a radio. */
#include "tiny.h"
#include "qmx_parse.h"

typedef struct { char c[16][QMX_CMD_MAX]; int n; } got_t;
static void collect(void *ctx, const char *cmd)
{
    got_t *g = ctx;
    if (g->n < 16) { strncpy(g->c[g->n], cmd, QMX_CMD_MAX - 1); g->c[g->n][QMX_CMD_MAX - 1] = 0; g->n++; }
}
static void push(qmx_stream_t *s, got_t *g, const char *bytes)
{
    qmx_stream_push(s, (const uint8_t *)bytes, strlen(bytes), collect, g);
}

static void test_stream(void)
{
    CASE("a reply split at every byte, as the probe's were");
    qmx_stream_t s; got_t g = { .n = 0 };
    qmx_stream_init(&s);
    const char *wire = "ID020;FA00007074000;MD6;";      /* REAL, joined */
    for (const char *p = wire; *p; p++) { char b[2] = { *p, 0 }; push(&s, &g, b); }
    CHECK_EQ(g.n, 3);
    CHECK_STR(g.c[0], "ID020");
    CHECK_STR(g.c[1], "FA00007074000");
    CHECK_STR(g.c[2], "MD6");

    CASE("the radio's error, and bytes that are not part of a reply");
    qmx_stream_init(&s); g.n = 0;
    push(&s, &g, "?;\r\n;;\x01" "TQ1;");
    CHECK_EQ(g.n, 2);
    CHECK_STR(g.c[0], "?");
    CHECK_STR(g.c[1], "TQ1");

    CASE("a reply too long to keep is dropped, and the next one is whole");
    qmx_stream_init(&s); g.n = 0;
    char big[300]; memset(big, 'x', sizeof big - 1); big[sizeof big - 1] = 0;
    push(&s, &g, big); push(&s, &g, ";FA00007074000;");
    CHECK_EQ(g.n, 1);
    CHECK_STR(g.c[0], "FA00007074000");
    CHECK_EQ(s.dropped, 1);
}

static void test_replies(void)
{
    qmx_status_t st; memset(&st, 0, sizeof st);

    CASE("REAL replies");
    CHECK(qmx_apply(&st, "ID020"));
    CHECK(st.have_id); CHECK_STR(st.id, "020");
    CHECK(qmx_apply(&st, "FA00007074000"));
    CHECK(st.have_f); CHECK_EQ(st.f_hz, 7074000);
    CHECK(qmx_apply(&st, "MD6"));
    CHECK(st.have_mode); CHECK_STR(st.mode, "digu"); CHECK_EQ(st.md, '6');
    CHECK(qmx_apply(&st, "IF00007074000     +00000000006000000 "));
    CHECK(st.have_if); CHECK_EQ(st.f_hz, 7074000);
    CHECK(st.have_rit); CHECK_EQ(st.rit_hz, 0); CHECK(!st.rit_on);
    CHECK(st.have_tx); CHECK(!st.tx);
    CHECK(st.have_vfo); CHECK_EQ(st.rx_vfo, 0);
    CHECK(st.have_split); CHECK(!st.split);
    CHECK_STR(st.mode, "digu");

    CASE("IF with the RIT on and a transmitter keyed, VFO B, split");
    memset(&st, 0, sizeof st);
    /* freq 14074000, RIT -0200 on, XIT 0, bank 0, ch 00, TX 1, mode USB 2, VFO B, scan 0, split 1 */
    CHECK(qmx_apply(&st, "IF00014074000     -02001000012101000 "));
    /* index: 21 '1' rit on, 22 '0', 23 '0', 24-25 '00', 26 '1' tx, 27 '2' usb, 28 '1' vfo B, 29 '0', 30 '1' split */
    CHECK_EQ(st.f_hz, 14074000);
    CHECK_EQ(st.rit_hz, -200); CHECK(st.rit_on);
    CHECK(st.tx); CHECK_STR(st.mode, "usb"); CHECK_EQ(st.rx_vfo, 1); CHECK(st.split);

    CASE("IF the radio sent short, or wrong");
    memset(&st, 0, sizeof st);
    CHECK(!qmx_apply(&st, "IF00007074000     +0000"));
    CHECK(!qmx_apply(&st, "IF0000707400x     +00000000006000000 "));
    CHECK(!qmx_apply(&st, "IF00007074000     *00000000006000000 "));
    CHECK(!st.have_if);

    CASE("the rest, from the manual");
    memset(&st, 0, sizeof st);
    CHECK(qmx_apply(&st, "TQ1")); CHECK(st.have_tx && st.tx);
    CHECK(qmx_apply(&st, "TQ0")); CHECK(!st.tx);
    CHECK(qmx_apply(&st, "OMQC")); CHECK_STR(st.model, "QC");
    CHECK(qmx_apply(&st, "VN1_04_004QMX")); CHECK_STR(st.version, "1_04_004QMX");
    CHECK(qmx_apply(&st, "PC45")); CHECK_EQ(st.pc_dw, 45);
    CHECK(qmx_apply(&st, "SW121")); CHECK_EQ(st.swr_x100, 121);
    CHECK(qmx_apply(&st, "SW")); CHECK(st.have_sw); CHECK_EQ(st.swr_x100, 0);
    CHECK(qmx_apply(&st, "RG063")); CHECK_EQ(st.rg_db, 63);
    CHECK(qmx_apply(&st, "SS2")); CHECK_EQ(st.ss, 2);
    CHECK(qmx_apply(&st, "QB1")); CHECK(st.qb_on);
    CHECK(qmx_apply(&st, "QC5")); CHECK_EQ(st.qc_s, 5);
    CHECK(qmx_apply(&st, "SR1")); CHECK(st.sr_locked);
    CHECK(qmx_apply(&st, "RT1")); CHECK(st.rit_on);
    CHECK(qmx_apply(&st, "SM0042")); CHECK_EQ(st.smeter_db, 42);   /* TS-480 form */
    CHECK(qmx_apply(&st, "SM-12")); CHECK_EQ(st.smeter_db, -12);
    CHECK(qmx_apply(&st, "?")); CHECK_EQ(st.errors, 1);

    CASE("what it must refuse");
    memset(&st, 0, sizeof st);
    CHECK(!qmx_apply(&st, "")); CHECK(!qmx_apply(&st, "F"));
    CHECK(!qmx_apply(&st, "FA123")); CHECK(!qmx_apply(&st, "FA00007074000x"));
    CHECK(!qmx_apply(&st, "MD8"));            /* SWR tune is not a mode the knob has */
    CHECK(!qmx_apply(&st, "MD66")); CHECK(!qmx_apply(&st, "TQ2"));
    CHECK(!qmx_apply(&st, "ID02")); CHECK(!qmx_apply(&st, "PC-1"));
    CHECK(!qmx_apply(&st, "ZZ12"));
    CHECK(!st.have_f && !st.have_mode && !st.have_tx && !st.have_id);
}

static void test_commands(void)
{
    char b[32];
    CASE("commands");
    CHECK_EQ(qmx_cmd_freq(b, sizeof b, 7074000), 14); CHECK_STR(b, "FA00007074000;");
    CHECK_EQ(qmx_cmd_freq(b, sizeof b, 144174000), 14); CHECK_STR(b, "FA00144174000;");
    CHECK_EQ(qmx_cmd_freq(b, sizeof b, -1), 0); CHECK_STR(b, "");
    CHECK_EQ(qmx_cmd_freq(b, 8, 7074000), 0);                      /* does not fit */
    CHECK_EQ(qmx_cmd_mode(b, sizeof b, '2'), 4); CHECK_STR(b, "MD2;");
    CHECK_EQ(qmx_cmd_mode(b, sizeof b, '8'), 0);                   /* SWR tune keys */
    CHECK_EQ(qmx_cmd_mode(b, sizeof b, 'x'), 0);
    CHECK_STR((qmx_cmd_rit(b, sizeof b, 150), b), "RC;RU150;");
    CHECK_STR((qmx_cmd_rit(b, sizeof b, -20), b), "RC;RD020;");
    CHECK_STR((qmx_cmd_rit(b, sizeof b, 0), b), "RC;");
    CHECK_EQ(qmx_cmd_rit(b, sizeof b, 10000), 0);
    CHECK_STR((qmx_cmd_rit_on(b, sizeof b, true), b), "RT1;");
    CHECK_STR((qmx_cmd_rg(b, sizeof b, 63), b), "RG63;");
    CHECK_EQ(qmx_cmd_rg(b, sizeof b, -1), 0);
    CHECK_STR((qmx_cmd_timeout(b, sizeof b, 5), b), "QC5;QB1;");
    CHECK_EQ(qmx_cmd_timeout(b, sizeof b, 0), 0);                  /* no timeout is no safety */

    CASE("mode names both ways");
    const char *names[] = { "lsb", "usb", "cw", "am", "digu", "cwr", "digl" };
    for (size_t i = 0; i < sizeof names / sizeof *names; i++) {
        char d = qmx_mode_digit(names[i]);
        CHECK(d != 0);
        CHECK(qmx_mode_name(d) && !strcmp(qmx_mode_name(d), names[i]));
    }
    CHECK_EQ(qmx_mode_digit("fm"), 0); CHECK_EQ(qmx_mode_digit(NULL), 0);
}

static void test_fuzz(void)
{
    CASE("any bytes in, no overrun and nothing left half-set");
    unsigned seed = 12345;
    qmx_stream_t s; qmx_stream_init(&s);
    qmx_status_t st; memset(&st, 0, sizeof st);
    for (int round = 0; round < 20000; round++) {
        uint8_t buf[64];
        size_t n = 1 + (seed = seed * 1103515245u + 12345u) % sizeof buf;
        for (size_t i = 0; i < n; i++) {
            seed = seed * 1103515245u + 12345u;
            /* mostly CAT-looking bytes, so the parsers are reached */
            static const char alpha[] = "FAMDIQSWRTCPGBO0123456789;;;+- ?";
            buf[i] = (seed >> 24) % 5 == 0 ? (uint8_t)(seed >> 16) : (uint8_t)alpha[(seed >> 16) % (sizeof alpha - 1)];
        }
        struct { qmx_status_t *st; } c = { &st };
        got_t g = { .n = 0 };
        qmx_stream_push(&s, buf, n, collect, &g);
        for (int i = 0; i < g.n; i++) (void)qmx_apply(c.st, g.c[i]);
    }
    CHECK(memchr(st.mode, 0, sizeof st.mode) && memchr(st.id, 0, sizeof st.id) &&
          memchr(st.model, 0, sizeof st.model) && memchr(st.version, 0, sizeof st.version));
}

T_MAIN({
    test_stream();
    test_replies();
    test_commands();
    test_fuzz();
})
