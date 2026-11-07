/* The QRP Labs QMX's CAT, pure C: what comes off the radio's serial port and
 * what goes on it, with nothing of ESP-IDF in it -- so test/host/ takes it as
 * the knob takes it, bytes off a USB serial port in pieces of any size.
 *
 * Written from QRP Labs' QMX CAT programming manual (firmware 1_04_004) and
 * from what a QMX answered the knob's USB probe (tools/usbprobe): a subset of
 * Kenwood's TS-480, every command ending in ';', no line ends. A reply may
 * arrive split at any byte ("I", "D0", "20;" for ID020;), so replies are put
 * back together here before anything reads them.
 */
#ifndef QMX_PARSE_H
#define QMX_PARSE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* --- reassembly --------------------------------------------------------- */

/* A reply longer than this is dropped, not kept: the menu commands (MM, ML)
 * answer with more than the knob ever asks for. */
#define QMX_CMD_MAX 96

typedef void (*qmx_cmd_cb)(void *ctx, const char *cmd);

typedef struct {
    char     buf[QMX_CMD_MAX];
    size_t   n;
    bool     skipping;        /* inside a reply too long to keep */
    uint32_t dropped;         /* replies too long to keep */
} qmx_stream_t;

void qmx_stream_init(qmx_stream_t *s);

/* Feed bytes as they come. cb is called once for each whole reply, without
 * its ';' (so "FA00007074000;" is "FA00007074000", and the radio's error,
 * "?;", is "?"). Control bytes and anything past a reply's end are ignored; it
 * never stops. */
void qmx_stream_push(qmx_stream_t *s, const uint8_t *data, size_t n, qmx_cmd_cb cb, void *ctx);

/* --- what the radio says ------------------------------------------------ */

/* A have_* flag says the field was set. */
typedef struct {
    bool     have_id;    char id[8];            /* ID: "020" is a TS-480, which a QMX claims */
    bool     have_om;    char model[8];         /* OM: "QC" */
    bool     have_vn;    char version[24];      /* VN: "1_04_004QMX" */
    bool     have_f;     int64_t f_hz;          /* FA: VFO A */
    bool     have_fb;    int64_t fb_hz;         /* FB: VFO B */
    bool     have_mode;  char mode[8];          /* the knob's names: "usb", "cwr", "digu" */
    char     md;                                /* ...and the radio's digit */
    bool     have_if;                           /* IF: the next ones, from its status string */
    bool     have_rit;   int32_t rit_hz; bool rit_on;
    bool     have_tx;    bool tx;               /* IF or TQ */
    bool     have_vfo;   uint8_t rx_vfo;        /* 0 A, 1 B */
    bool     have_split; bool split;
    bool     have_smeter; int smeter_db;        /* SM: the radio says dB */
    bool     have_pc;    uint16_t pc_dw;        /* PC: output power, tenths of a watt */
    bool     have_sw;    uint16_t swr_x100;     /* SW: 121 is 1.21:1; empty in receive */
    bool     have_rg;    int rg_db;             /* RG: RF gain, dB */
    bool     have_ss;    uint8_t ss;            /* SS: SSB source 0 USB, 1 two-tone, 2 microphone */
    bool     have_qb;    bool qb_on;            /* QB: CAT timeout enabled */
    bool     have_qc;    uint16_t qc_s;         /* QC: ...after so many seconds */
    bool     have_sr;    bool sr_locked;        /* SR: SWR protection has locked transmit */
    int      errors;     /* "?" replies, counted */
} qmx_status_t;

/* Take one reply (no ';') into st. True if it was one this knows. */
bool qmx_apply(qmx_status_t *st, const char *cmd);

/* The radio's MD digit <-> the knob's mode names. NULL / 0 for what the knob
 * does not offer (8 is the SWR tune mode, which keys the transmitter). */
const char *qmx_mode_name(char md);
char        qmx_mode_digit(const char *name);

/* --- what we say -------------------------------------------------------- */

/* Each into out, NUL-terminated; its length, or 0 if it does not fit or the
 * value is not one the radio takes. */
size_t qmx_cmd_freq(char *out, size_t cap, int64_t hz);        /* FA00007074000; */
size_t qmx_cmd_mode(char *out, size_t cap, char md);           /* MD2; */
size_t qmx_cmd_rit(char *out, size_t cap, int32_t hz);         /* RC;RU0150; or RC;RD0150; */
size_t qmx_cmd_rit_on(char *out, size_t cap, bool on);         /* RT1; */
size_t qmx_cmd_rg(char *out, size_t cap, int db);              /* RG063; */
size_t qmx_cmd_timeout(char *out, size_t cap, unsigned s);     /* QC5;QB1; */

#endif /* QMX_PARSE_H */
