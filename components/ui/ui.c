#include "ui.h"
#include "vu_band.h"
#include "fit_text.h"
#include "splash.h"
#include "board_pins.h"
#include "hal_touch.h"
#include "panel.h"
#include "net_prov.h"
#include "beam.h"
#include "saver.h"
#include "clockface.h"
#include "wallclock.h"
#include "vfo_tune.h"                         /* FM and AM's channel steps (GitHub #34) */
#if VFO_RADIO_ADSB || VFO_RADIO_AIS
#include "adsb.h"                            /* the radar's map and arithmetic, ships' too */
#endif
#if VFO_RADIO_AIS
#include "ais.h"
#endif
#if VFO_RADIO_ADSB || VFO_RADIO_AIS || VFO_RADIO_CLOCK
#include "src/core/lv_obj_event_private.h"   /* the radar's and the clock's canvas cover check */
#endif

#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lvgl_port.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <ctype.h>
#include <time.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <string.h>
#include <strings.h>

static const char *TAG = "ui";

/* A line to log, from the LVGL task's callbacks: written here and logged by
 * the ui task (ui_take_note), never by the LVGL task itself. Logging takes
 * mutexes; a higher-priority task waiting on one lends the LVGL task its
 * priority, and it keeps that until the whole render pass has given back the
 * LVGL lock -- the audio held up all that while (2026-10-01). One line at a
 * time; a second before the first is taken is dropped. */
static char         s_note[128];
static volatile bool s_note_due;

static void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void note(const char *fmt, ...)
{
    if (s_note_due) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s_note, sizeof s_note, fmt, ap);
    va_end(ap);
    s_note_due = true;
}

bool ui_take_note(char *out, size_t cap)
{
    if (!s_note_due) return false;
    strlcpy(out, s_note, cap);
    s_note_due = false;
    return true;
}

/* LVGL's symbol set has no microphone, so the mic-gain readout used the music
 * note. font_mic_14 carries the one glyph and falls back to Montserrat 14 for
 * everything else. U+F130 in UTF-8. */
LV_FONT_DECLARE(font_mic_14);
/* The telephone's mute: the knob's microphone, live or struck through, at
 * 28 px (font_btmic_28.c). */
LV_FONT_DECLARE(font_btmic_28);
/* The frequency readout's digits and separators: Hack, monospaced, at 46 px,
 * where its digits stand as tall as Montserrat 48's (font_hack_46.c). */
LV_FONT_DECLARE(font_hack_46);
#define SYM_MIC "\xEF\x84\xB0"
#define SYM_MIC_OFF "\xEF\x84\xB1"                  /* U+F131, struck through */

/* SVXConnect's look -- its palette, its level arc, the reflector's face --
 * for the svxconnect firmware, and the telephone and TailChaser that wear
 * it. */
#define SVX_LOOK (VFO_RADIO_SVXCONNECT || VFO_RADIO_PHONE || VFO_RADIO_TAILCHASER)

/* The knob's lock: LOCK on the address card. Then the glass and the dial do
 * nothing, and nothing keys -- on the air the slab still unkeys -- with a
 * padlock at the top of the arc, until UNLOCK on the card; a restart
 * unlocks too. Not on the setup firmware: its list is all it has. */
#define HAS_LOCK (!VFO_RADIO_SETUP)
#if HAS_LOCK
LV_FONT_DECLARE(font_svx_icons_24);
#define SYM_LOCK    "\xEF\x80\xA3"                  /* U+F023 */
#define SYM_UNLOCK  "\xEF\x8F\x81"                  /* U+F3C1 */
#endif

#if VFO_RADIO_ICOM
/* --- Icom palette ----------------------------------------------------------
 * The IC-705's own screen: black, white digits, the mode in Icom blue, the
 * S-meter blue up to S9 and red above it, power in blue, TX in Icom red. The
 * layout is the AetherSDR face's, unchanged; the colours say at a glance which
 * radio this knob is for. */
#define C_BG        lv_color_hex(0x000000)
#define C_BG1       lv_color_hex(0x141A24)   /* panels, the PTT slab    */
#define C_BG_TX     lv_color_hex(0x2A0508)   /* a red tint on the air   */
#define C_ACCENT    lv_color_hex(0x2F7BFF)   /* Icom blue               */
#define C_ACCENT_HI lv_color_hex(0x5A9BFF)
#define C_TEXT      lv_color_hex(0xFFFFFF)   /* white digits            */
#define C_TEXT2     lv_color_hex(0xC0C8D4)
#define C_LABEL     lv_color_hex(0x707884)
#define C_DISABLED  lv_color_hex(0x3A4048)
#define C_SUBTLE    lv_color_hex(0x181C24)
#define C_WARN      lv_color_hex(0xFFB000)
#define C_DANGER    lv_color_hex(0xFF3030)
#define C_TX_BORDER lv_color_hex(0xE60012)   /* Icom red                */
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xFFFFFF)
#define C_TX_RED    lv_color_hex(0xE60012)
#define C_GREEN     lv_color_hex(0x3FA9FF)   /* Icom's meters are blue  */
#define PWR_HEX     0x3FA9FF                 /* ...its Po meter too     */
#elif VFO_RADIO_MULTIFLEX
/* --- Maestro palette -------------------------------------------------------
 * FlexRadio's Maestro: black, white digits, the slice in Flex blue, meter
 * scales in blue that turn red over the top, power in green, and TX a red
 * badge. The layout is the other faces'; the colours say which radio this
 * knob is for. */
#define C_BG        lv_color_hex(0x000000)
#define C_BG1       lv_color_hex(0x0C1622)   /* panels, the PTT slab    */
#define C_BG_TX     lv_color_hex(0x2A0608)   /* a red tint on the air   */
#define C_ACCENT    lv_color_hex(0x2A9DF4)   /* the slice's blue        */
#define C_ACCENT_HI lv_color_hex(0x62BBFF)
#define C_TEXT      lv_color_hex(0xFFFFFF)   /* white digits            */
#define C_TEXT2     lv_color_hex(0xC9D2DC)
#define C_LABEL     lv_color_hex(0x7D8792)
#define C_DISABLED  lv_color_hex(0x3A424C)
#define C_SUBTLE    lv_color_hex(0x141C26)
#define C_WARN      lv_color_hex(0xFFB000)
#define C_DANGER    lv_color_hex(0xF0302C)
#define C_TX_BORDER lv_color_hex(0xE8262B)   /* the TX badge            */
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xFFFFFF)
#define C_TX_RED    lv_color_hex(0xE8262B)
#define C_GREEN     lv_color_hex(0x43B649)   /* multiFLEX green         */
#define PWR_HEX     0x43B649                 /* Po in green, as on the Maestro */
#elif VFO_RADIO_K4
/* --- Elecraft K4 palette ----------------------------------------------------
 * The K4's own screen, as Elecraft's pictures of it show it: white digits on
 * black; VFO A's cyan -- its A, its filter, its S-meter's segments, the bars
 * beside its keys -- the accent, as the knob tunes VFO A; the yellow of its
 * keys' second labels and its scales for the labels; its keys' slate for the
 * panels and the PTT slab; TX in its orange; VFO B's green for what is fine. */
#define C_BG        lv_color_hex(0x000000)
#define C_BG1       lv_color_hex(0x30383C)   /* the K4's keys, slate     */
#define C_BG_TX     lv_color_hex(0x2E1407)   /* an orange tint on the air */
#define C_ACCENT    lv_color_hex(0x88DEF5)   /* VFO A's cyan             */
#define C_ACCENT_HI lv_color_hex(0xBDEFFB)
#define C_TEXT      lv_color_hex(0xFFFFFF)   /* white digits             */
#define C_TEXT2     lv_color_hex(0xD3D9DC)
#define C_LABEL     lv_color_hex(0xDCC871)   /* its keys' yellow labels  */
#define C_DISABLED  lv_color_hex(0x4E585C)   /* its meters' unlit segments, dimmed */
#define C_SUBTLE    lv_color_hex(0x1B2124)
#define C_WARN      lv_color_hex(0xFE9A3C)
#define C_DANGER    lv_color_hex(0xF0483A)
#define C_TX_BORDER lv_color_hex(0xF26A2E)   /* TX, in the K4's orange   */
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xFFFFFF)
#define C_TX_RED    lv_color_hex(0xF26A2E)
#define C_GREEN     lv_color_hex(0x82C663)   /* VFO B's green: linked, fine */
#define PWR_HEX     0x88DEF5                 /* Po on VFO A's cyan bar   */
#elif VFO_RADIO_QMX
/* --- QRP Labs palette --------------------------------------------------------
 * Black, white digits and a blue accent, the meters green and red over S9.
 * Chosen by eye -- not taken from the QMX's own display or from QRP Labs' look.
 * The layout is the other faces', and the colours say which radio this knob is
 * for. */
#define C_BG        lv_color_hex(0x000000)
#define C_BG1       lv_color_hex(0x13161B)   /* panels, the PTT slab    */
#define C_BG_TX     lv_color_hex(0x2A0709)   /* a red tint on the air   */
#define C_ACCENT    lv_color_hex(0x2F80ED)   /* blue                    */
#define C_ACCENT_HI lv_color_hex(0x6AA8FF)
#define C_TEXT      lv_color_hex(0xFFFFFF)   /* white digits            */
#define C_TEXT2     lv_color_hex(0xC8CCD2)
#define C_LABEL     lv_color_hex(0x7C828C)
#define C_DISABLED  lv_color_hex(0x3A3E46)
#define C_SUBTLE    lv_color_hex(0x1A1D22)
#define C_WARN      lv_color_hex(0xFFB000)
#define C_DANGER    lv_color_hex(0xF03A2E)
#define C_TX_BORDER lv_color_hex(0xE8262B)   /* the TX badge            */
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xFFFFFF)
#define C_TX_RED    lv_color_hex(0xE8262B)
#define C_GREEN     lv_color_hex(0x3DBE5A)   /* the meters              */
#define PWR_HEX     0x3DBE5A                 /* Po in green             */
#elif VFO_RADIO_OPENX6X00
/* --- OpenX6X00 palette -----------------------------------------------------
 * The X6100's and X6200's own screen under the OpenX6X00 firmware: its
 * RF.Guru theme (OpenX6X00 src/theme.h) -- near-black surfaces, gold for
 * what is on, its text greys, the S-meter slate up to S9 and green to red
 * over it, its electric blue as the second accent, and TX in its own red.
 * The layout is the other faces'; the colours say which radio this knob is
 * for. */
#define C_BG        lv_color_hex(0x08090C)   /* bg                      */
#define C_BG1       lv_color_hex(0x13161D)   /* bar: the PTT slab       */
#define C_BG_TX     lv_color_hex(0x3A1414)   /* err_bg: a red tint on the air */
#define C_ACCENT    lv_color_hex(0xE5A823)   /* accent: gold            */
#define C_ACCENT_HI lv_color_hex(0xF2D886)   /* accent_soft             */
#define C_TEXT      lv_color_hex(0xF1F5F9)   /* text                    */
#define C_TEXT2     lv_color_hex(0xCBD5E1)   /* text_soft               */
#define C_LABEL     lv_color_hex(0x94A3B8)   /* text_dim                */
#define C_DISABLED  lv_color_hex(0x475569)   /* text_faint              */
#define C_SUBTLE    lv_color_hex(0x1B1F29)   /* btn: the tracks         */
#define C_WARN      lv_color_hex(0xFBBF24)   /* warn                    */
#define C_DANGER    lv_color_hex(0xF87171)   /* err                     */
#define C_TX_BORDER lv_color_hex(0xEF4444)   /* err_strong              */
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xF1F5F9)   /* meter_over              */
#define C_TX_RED    lv_color_hex(0xB91C1C)   /* tx_bg: its TX red       */
#define C_GREEN     lv_color_hex(0x34D399)   /* ok, meter_low           */
#define PWR_HEX     0x4F8BF5                 /* vfo, info: the electric blue */
#elif VFO_RADIO_JUPITERSDR
/* --- JupiterSDR palette ----------------------------------------------------
 * Zeus SDR's own screen, from its pictures on zeussdr.com: near-black panels
 * and buttons, its blue for what is selected, its S-meter's amber bar, and
 * TX in its red. The layout is the other faces'. */
#define C_BG        lv_color_hex(0x0E0E10)   /* its page                */
#define C_BG1       lv_color_hex(0x222124)   /* its buttons: the PTT slab */
#define C_BG_TX     lv_color_hex(0x2E1516)   /* a red tint on the air   */
#define C_ACCENT    lv_color_hex(0x5D88DB)   /* a selected button's blue */
#define C_ACCENT_HI lv_color_hex(0x8FAEEA)
#define C_TEXT      lv_color_hex(0xF4F8FA)   /* the frequency's white   */
#define C_TEXT2     lv_color_hex(0xC5C5C5)   /* its labels              */
#define C_LABEL     lv_color_hex(0x8A8A8E)
#define C_DISABLED  lv_color_hex(0x48484A)
#define C_SUBTLE    lv_color_hex(0x18181A)   /* a panel's header: the tracks */
#define C_WARN      lv_color_hex(0xE8A33D)
#define C_DANGER    lv_color_hex(0xDE5952)   /* its red                 */
#define C_TX_BORDER lv_color_hex(0xDE5952)
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xF4F8FA)
#define C_TX_RED    lv_color_hex(0xDE5952)
#define C_GREEN     lv_color_hex(0x6FA866)   /* its green               */
#define PWR_HEX     0xD2A76D                 /* Po in the S-meter's amber */
#elif VFO_RADIO_UBERSDR
/* --- UberSDR palette -------------------------------------------------------
 * UberSDR's own dark theme, from its v2 page: ink, its accent blue, its dim
 * and faint text, and the S-meter from red to green as UberSDR colours it.
 * A KiwiSDR beside it is in the theme's violet. It only receives: nothing
 * here is ever drawn in transmit. */
#define C_BG        lv_color_hex(0x090C12)   /* --bg                    */
#define C_BG1       lv_color_hex(0x141A25)   /* --surface-2: the slab   */
#define C_BG_TX     lv_color_hex(0x2A0C10)
#define C_ACCENT    lv_color_hex(0x08A2FB)   /* --accent                */
#define C_ACCENT_HI lv_color_hex(0x4DB4FF)   /* --ch                    */
#define C_TEXT      lv_color_hex(0xDFE5EE)   /* --text                  */
#define C_TEXT2     lv_color_hex(0x8D99AD)   /* --text-dim              */
#define C_LABEL     lv_color_hex(0x5C6779)   /* --text-faint            */
#define C_DISABLED  lv_color_hex(0x2F3B4E)   /* --border-strong         */
#define C_SUBTLE    lv_color_hex(0x1A2130)   /* --surface-3: the tracks */
#define C_WARN      lv_color_hex(0xF2B544)   /* --warn                  */
#define C_DANGER    lv_color_hex(0xF2646A)   /* --bad                   */
#define C_TX_BORDER lv_color_hex(0xF2646A)
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xDFE5EE)
#define C_TX_RED    lv_color_hex(0xF2646A)
#define C_GREEN     lv_color_hex(0x45D69A)   /* --good                  */
#define PWR_HEX     0x08A2FB
#define SDR_HEX     0x8B7CF8                 /* --violet: a KiwiSDR beside it */
#elif VFO_RADIO_KIWI
/* --- KiwiSDR / Web-888 palette ---------------------------------------------
 * The receivers' own web page, which both servers share: black as its
 * spectrum and waterfall, its grey buttons, its highlight yellow, and its
 * S-meter's lime bar. It only receives: nothing here is drawn in transmit,
 * though the colours have to exist. */
#define C_BG        lv_color_hex(0x000000)   /* its spectrum and waterfall */
#define C_BG1       lv_color_hex(0x373737)   /* its buttons: the slab      */
#define C_BG_TX     lv_color_hex(0x2A0C0C)   /* never shown                */
#define C_ACCENT    lv_color_hex(0xFFFF50)   /* its highlight yellow       */
#define C_ACCENT_HI lv_color_hex(0xFFFF80)
#define C_TEXT      lv_color_hex(0xFFFFFF)
#define C_TEXT2     lv_color_hex(0xD3D3D3)
#define C_LABEL     lv_color_hex(0x909090)   /* its dim text               */
#define C_DISABLED  lv_color_hex(0x575757)
#define C_SUBTLE    lv_color_hex(0x262626)   /* its panels                 */
#define C_WARN      lv_color_hex(0xFFA500)
#define C_DANGER    lv_color_hex(0xFF3030)
#define C_TX_BORDER lv_color_hex(0xFF3030)
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xFFFFFF)
#define C_TX_RED    lv_color_hex(0xFF3030)
#define C_GREEN     lv_color_hex(0x00FF00)   /* lime                       */
#define PWR_HEX     0x00FF00
#define SDR_HEX     0x99C9FF                 /* its page's link blue       */
#elif VFO_RADIO_OWRX
/* --- OpenWebRX palette -----------------------------------------------------
 * The receivers' own page, both forks': black under its grey panels
 * (#575757), its highlight yellow, white type and its dim #aaa, its links'
 * blue; and its S-meter as the page draws it -- green, yellow over 70 % of
 * its scale, red over 90 -- on its #373737 track. It only receives: nothing
 * here is drawn in transmit, though the colours have to exist. */
#define C_BG        lv_color_hex(0x000000)
#define C_BG1       lv_color_hex(0x575757)   /* its panels: the slab       */
#define C_BG_TX     lv_color_hex(0x2A0C0C)   /* never shown                */
#define C_ACCENT    lv_color_hex(0xFFFF50)   /* its highlight yellow       */
#define C_ACCENT_HI lv_color_hex(0xFFFF80)
#define C_TEXT      lv_color_hex(0xFFFFFF)
#define C_TEXT2     lv_color_hex(0xE0E0E0)
#define C_LABEL     lv_color_hex(0xC0C0C0)   /* its dim #aaa, lifted: on the grey slab */
#define C_DISABLED  lv_color_hex(0x6E6E6E)
#define C_SUBTLE    lv_color_hex(0x373737)   /* its S-meter's track        */
#define C_WARN      lv_color_hex(0xFFF720)   /* its meter's yellow         */
#define C_DANGER    lv_color_hex(0xFF5939)   /* ...and its red             */
#define C_TX_BORDER lv_color_hex(0xFF5939)
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xFFFFFF)
#define C_TX_RED    lv_color_hex(0xFF5939)
#define C_GREEN     lv_color_hex(0x22FF2F)   /* its meter's green          */
#define PWR_HEX     0x22FF2F
#define SDR_HEX     0x5CA8FF                 /* its links' blue            */
#elif SVX_LOOK || VFO_RADIO_SETUP || VFO_RADIO_EPIBEAM || VFO_RADIO_ADSB || VFO_RADIO_AIS || VFO_RADIO_TCTAG
/* --- SvxConnect palette -----------------------------------------------------
 * svxconnect.app's ink and gold, with the status colours the SvxConnect
 * clients use: green connected, amber (re)connecting, red transmitting.
 * The setup firmware, EpiBeam, ADS-B Radar and TailChaser Tag wear it too: the same ink and gold are the RF.Guru
 * site's, and its own WiFi page's (webcfg/www/portal.html). */
#define C_BG        lv_color_hex(0x08090C)   /* ink-950                 */
#define C_BG1       lv_color_hex(0x13161D)   /* ink-800: the PTT slab   */
#define C_BG_TX     lv_color_hex(0x2A0C0C)   /* a red tint on the air   */
#define C_ACCENT    lv_color_hex(0xE5A823)   /* gold-400                */
#define C_ACCENT_HI lv_color_hex(0xECC34A)   /* gold-300                */
#define C_TEXT      lv_color_hex(0xFFFFFF)
#define C_TEXT2     lv_color_hex(0xE2E8F0)   /* slate-200               */
#define C_LABEL     lv_color_hex(0x94A3B8)   /* slate-400               */
#define C_DISABLED  lv_color_hex(0x475569)   /* slate-600               */
#define C_SUBTLE    lv_color_hex(0x1B1F29)   /* ink-700                 */
#define C_WARN      lv_color_hex(0xD29922)   /* busy, reconnecting      */
#define C_DANGER    lv_color_hex(0xD13B3B)   /* transmit                */
#define C_TX_BORDER lv_color_hex(0xD13B3B)
#define C_TX_TEXT   lv_color_hex(0xFFFFFF)
#define C_PEAK      lv_color_hex(0xFFFFFF)
#define C_TX_RED    lv_color_hex(0xD13B3B)
#define C_GREEN     lv_color_hex(0x2EA043)   /* connected               */
#define PWR_HEX     0xE5A823
#else
/* --- AetherSDR "Default Dark" palette ------------------------------------
 * Taken from resources/themes/default-dark.json so the knob reads as an
 * extension of the desktop rather than a separate device. Note TX is AMBER
 * here, not red -- that is AetherSDR's convention and worth matching, since
 * the operator already reads amber as "on the air". */
#define C_BG        lv_color_hex(0x0F0F1A)   /* background.app   */
#define C_BG1       lv_color_hex(0x1A2A3A)   /* background.1     */
#define C_BG_TX     lv_color_hex(0x3A2A0E)   /* background.tx    */
#define C_ACCENT    lv_color_hex(0x00B4D8)   /* accent           */
#define C_ACCENT_HI lv_color_hex(0x00C8F0)   /* accent.bright    */
#define C_TEXT      lv_color_hex(0xC8D8E8)   /* text.primary     */
#define C_TEXT2     lv_color_hex(0x8EA8C0)   /* text.secondary   */
#define C_LABEL     lv_color_hex(0x506070)   /* text.label       */
#define C_DISABLED  lv_color_hex(0x3A4A5A)   /* text.disabled    */
#define C_SUBTLE    lv_color_hex(0x1A2330)   /* border.subtle    */
#define C_WARN      lv_color_hex(0xFFB84D)   /* accent.warning   */
#define C_DANGER    lv_color_hex(0xFF4D4D)   /* accent.danger    */
#define C_TX_BORDER lv_color_hex(0xD08020)   /* tx.mox.border    */
#define C_TX_TEXT   lv_color_hex(0xF0C890)   /* tx.mox.text      */
#define C_PEAK      lv_color_hex(0xE6F0FA)   /* meter.peak       */
/* AetherSDR's own TX tint is a muted amber. On a 45 mm face that is not
 * emphatic enough for "you are radiating", so the slab uses a saturated red
 * while the finer TX details keep the theme's amber. */
#define C_TX_RED    lv_color_hex(0xE01010)
#define C_GREEN     lv_color_hex(0x4DD87A)   /* accent.success */
/* Not from the theme: the power bar wears the RF.Guru logo's gold. */
#define PWR_HEX     RFG_GOLD_HEX
#endif
#define C_BRAND     lv_color_hex(PWR_HEX)
/* A Bluetooth headset's or speaker's battery: green from half its charge
 * up, yellow under that, red at a fifth and below -- in Apple's tenths, 50
 * to 100 % green, 30 and 40 yellow, 10 and 20 red. The face's own warning
 * and danger colours, and its green -- but on the Icoms' face, whose
 * "green" is its meters' blue, AetherSDR's.
 * The knob's own battery wears the same. */
#define BATT_HALF   50
#define BATT_LOW    20
#define BATT_W      25             /* Montserrat 20's battery, all its glyphs */
#if VFO_RADIO_ICOM
#define C_BATT_OK   lv_color_hex(0x4DD87A)
#else
#define C_BATT_OK   C_GREEN
#endif

/* The svxconnect firmware's face: a reflector's talkgroup where a radio's
 * frequency is, and the audio level on the arc. */
#if SVX_LOOK
#define REFLECTOR_FACE 1
#define SYM_MUTED   "\xEF\x9A\xA9"                  /* U+F6A9 */
#define SYM_SOUND   "\xEF\x80\xA8"                  /* U+F028 */
#else
#define REFLECTOR_FACE 0
#endif
/* The phone firmware's: SVXConnect's face, the favourites its talkgroups. */
#if VFO_RADIO_PHONE
#define PHONE_FACE 1
#else
#define PHONE_FACE 0
#endif
/* The tailchaser firmware's: SVXConnect's face on a TailChaser repeater --
 * its callsign where the talkgroup's name is, its output and shift under it,
 * the talkgroup its link is on. Where the lock and the mute are, RX and TX:
 * the receiver's and the transmitter's blocks, green open, red blocked, a
 * set from the menu held on the slab (tailchaser_client.c). The slab is the
 * repeater's transmitter. The arc is the receiver's S-meter, on the radios'
 * scale (S9 at 0.6) in SvxConnect's colours; the thin line outside it the
 * voice the repeater transmits, as the knob plays it. On the link's row,
 * the knob's volume and a speaker that mutes every repeater; no microphone. */
#if VFO_RADIO_TAILCHASER
#define TC_FACE 1
#else
#define TC_FACE 0
#endif
/* The epibeam firmware's: a compass for an array's beam, over a face it
 * leaves unseen (see "EpiBeam" below). */
#if VFO_RADIO_EPIBEAM
#define EPI_FACE 1
#else
#define EPI_FACE 0
#endif
/* The adsb firmware's: a radar of the aircraft round the knob, over a face it
 * leaves unseen too (see "ADS-B Radar" below). */
#if VFO_RADIO_ADSB
#define ADSB_FACE 1
#else
#define ADSB_FACE 0
#endif
/* The ais firmware's: the same radar, of the ships round the knob (see
 * "ADS-B Radar" below, which both wear: RADAR_FACE). */
#if VFO_RADIO_AIS
#define AIS_FACE 1
#else
#define AIS_FACE 0
#endif
#define RADAR_FACE (ADSB_FACE || AIS_FACE)
/* The clock firmware's: a clock, over a face it leaves unseen too (see
 * "Clock" below). */
#if VFO_RADIO_CLOCK
#define CLOCK_FACE 1
#else
#define CLOCK_FACE 0
#endif
/* The weather firmware's: the forecast, over a face it leaves unseen too
 * (see "Weather" below). */
#if VFO_RADIO_WEATHER
#define WEATHER_FACE 1
#else
#define WEATHER_FACE 0
#endif
/* The WiFi Test firmware's: what it finds of the network, over a face it
 * leaves unseen too (see "WiFi Test" below). */
#if VFO_RADIO_WIFITEST
#define WIFITEST_FACE 1
#else
#define WIFITEST_FACE 0
#endif
/* The TailChaser Tag firmware's: who was heard, over a face it leaves unseen
 * too (see "TailChaser Tag" below). */
#if VFO_RADIO_TCTAG
#define TAG_FACE 1
#else
#define TAG_FACE 0
#endif
/* A radio's readouts the reflector face has no use for. */
#define RADIO_ONLY __attribute__((unused))

/* A moment to time from with lv_tick_elaps: never 0, which says none, and
 * never ahead of now. `t | 1` was, by a millisecond when t was even, and
 * lv_tick_elaps took that for 2^32 ms gone by: a beam taken, or a slab's
 * waiting release keyed, without the wait. */
static inline uint32_t tick_mark(uint32_t t) { return t ? t : UINT32_MAX; }
/* A receiver's face (the ubersdr firmware): no PTT, no microphone, no RIT.
 * The slab holds the spots and voices on the band, the AGC's place the SNR,
 * the gain's the noise filter; a swipe from the right, the SSTV pictures. */
#if VFO_RX_ONLY
#define RX_FACE 1
#else
#define RX_FACE 0
#endif
/* ...and which receiver: the UberSDR's spots, SNR and SSTV, or a KiwiSDR's
 * slab with its name, an AGC to set, and its receivers a tap away. */
#if VFO_RADIO_UBERSDR
#define UBER_FACE 1
#else
#define UBER_FACE 0
#endif
#if VFO_RADIO_KIWI
#define KIWI_FACE 1
#else
#define KIWI_FACE 0
#endif
/* ...or an OpenWebRX's: Kiwi888's slab and meter, the meter in the
 * receiver's own dB on its page's scale, its listeners where the AGC is and
 * its squelch where the gain is, and its bands to choose from. */
#if VFO_RADIO_OWRX
#define OWRX_FACE 1
#else
#define OWRX_FACE 0
#endif
/* ...or a WebSDR's: Kiwi888's slab and S-meter (dBm, in S-units), its own
 * squelch -- on or off -- where the gain is, and its bands, or on a site of
 * one wide band its band plan, to choose from. */
#if VFO_RADIO_WEBSDR
#define WSDR_FACE 1
#else
#define WSDR_FACE 0
#endif
/* A receiver's own bands in BAND (ui_set_bands): OpenWebRX's, a WebSDR's. */
#define OWN_BANDS (OWRX_FACE || WSDR_FACE)
/* A receiver named on the slab, its others a swipe up: Kiwi888's,
 * OpenWebRX's, a WebSDR's. */
#define NAMED_RX (KIWI_FACE || OWRX_FACE || WSDR_FACE)
/* A web SDR beside the radio: blue -- the Icom's and the Maestro's own. */
#ifndef SDR_HEX
#if VFO_RADIO_ICOM
#define SDR_HEX     0x5A9BFF                 /* C_ACCENT_HI */
#elif VFO_RADIO_MULTIFLEX
#define SDR_HEX     0x62BBFF                 /* C_ACCENT_HI */
#else
#define SDR_HEX     0x4DA6FF
#endif
#endif
#define C_SDR       lv_color_hex(SDR_HEX)
#define SDR_R       176       /* its S-meter: a line just outside the radio's */

/* The theme's own meter.bar gradient runs green -> amber -> red but only
 * reaches red at 95% of full scale. On an S-meter that is roughly S9+53, so a
 * genuinely strong signal still read green. meter_color() below keeps the
 * theme's colours but moves the thresholds to where an operator expects them.
 */

#define CX 180
#define CY 180
#define ARC_R0   170      /* meter outer radius */
#define ARC_ROT  170      /* LVGL 0deg = 3 o'clock; 170..370 spans the top */
#define ARC_SPAN 200

/* In transmit the arc splits: SWR on the LEFT half, forward power on the
 * right, with the mic level as a thin inner ring. */
#define SWR_ROT  ARC_ROT
#define SWR_SPAN (ARC_SPAN / 2 - 3)
#define AUD_ROT  (ARC_ROT + ARC_SPAN / 2 + 3)
#define AUD_SPAN (ARC_SPAN / 2 - 3)

/* The PTT slab runs full width and all the way to the bottom edge; the round
 * glass clips it into a chord, which is the intended shape. Making it the
 * largest target on the face is deliberate -- with toggle PTT, stopping a
 * transmission must never require aim. */
#define PTT_TOP   248
/* The whole bottom slab is PTT. There was briefly a TUNE button in the left
 * corner; it was removed because it keys the transmitter and had none of the
 * safeguards the PTT path has -- no timeout, no drop on link loss. If tune
 * returns it needs all of that first. */
#define PTT_LEFT  0
#define PTT_RIGHT 360

/* The knob's own battery, while it runs on it: top centre, inside the arc,
 * over the S-units -- its 13 rows of ink from y 41 to 53, clear of the
 * ticks at the top of the telephone's arc above it, the S-units under it
 * and the setup firmware's title (knob_batt_show()). */
#define KNOB_BATT_X (CX - BATT_W / 2)
#if EPI_FACE
/* ...on EpiBeam inside its ring of directions, its ink from y 67 to 79, over
 * the caption: on the ring it sat on N, gold when N is the beam. */
#define KNOB_BATT_Y 63
#else
#define KNOB_BATT_Y 37
#endif

#define N_DIG 8
/* What a tap on each digit steps, its own place: from 1 MHz up the digits
 * under it stay as they are (vfo_tune.h, TUNE_KEEP_FROM_HZ). Every MHz digit
 * stepped 1 MHz once, and the 10 and 100 MHz ones were shown as "1 MHz"
 * (GitHub #28). */
static const int DIG_STEP[N_DIG] = {
    100000000, 10000000, 1000000, 100000, 10000, 1000, 100, 10,
};
/* From 1 GHz up (the IC-R8600's 3 GHz) the same eight digits read MMMM.kkk.h:
 * a MHz digit more, and the 10 Hz digit gone. */
static const int DIG_STEP_GHZ[N_DIG] = {
    1000000000, 100000000, 10000000, 1000000, 100000, 10000, 1000, 100,
};
/* ...and from 10 GHz (the IC-905's 3 cm, icom firmware) the first of them
 * reads "10": it steps 1 GHz, as from 1 GHz, and the 100 Hz digit QO-100's
 * SSB needs stays. */

static lv_obj_t *s_scr, *s_dig[N_DIG], *s_sep[2], *s_underline;
static lv_obj_t *s_band, *s_mode, *s_filt, *s_step_lbl, *s_srd;
static lv_obj_t *s_ring, *s_ptt, *s_ptt_lbl;
#if !NAMED_RX
static lv_obj_t *s_meter;            /* the S-meter's track; its zones are s_rx_zone */
#endif
/* What three dot-cut labels were last given (set_text_cut(), below): every
 * write to them goes through it, so these never go stale. In PSRAM; build()
 * starts each as "\x01", which nothing sets. */
EXT_RAM_BSS_ATTR static char s_ptt_lbl_shown[128], s_spot_sub_shown[128], s_spot_n_shown[64];
static void set_text_cut(lv_obj_t *o, char *shown, size_t cap, const char *s);
static lv_obj_t *s_hs_bt;      /* a headset connected: its logo, at the slab's right end; a speaker: a speaker */
static lv_obj_t *s_hs_batt;    /* ...its battery left of it, where it reports one */
static lv_obj_t *s_hs_raise;   /* ...the boom arm its PTT, and down: RAISE BOOM */
static lv_obj_t *s_knob_batt;  /* the knob's own battery, top centre, while it runs on it */
#if PHONE_FACE
/* The telephone's face: see phone_build(). */
/* The keypad's top row: the number, and the backspace right of it, both
 * kept inside the glass where it is narrow. */
#define KP_ROW_Y   43
#define KP_CLOSE_Y 28              /* above the number: the close, the whole strip */
#define KP_NUM_DX  (-16)
#define KP_NUM_W   168
#define KP_BS_DX   88
#define KP_TOP     66
#define KP_W       70
#define KP_H       42
#define KP_GAP_X   6
#define KP_GAP_Y   4

static lv_obj_t *s_kp, *s_kp_num, *s_kp_bs, *s_kp_x, *s_kp_key[12];
static bool      s_kp_open, s_kp_in_call;
static int       s_kp_flash = -1;
static uint32_t  s_kp_flash_at;
static char      s_kp_digits[24];
static portMUX_TYPE s_kp_mux = portMUX_INITIALIZER_UNLOCKED;
static char      s_dtmf_q[16];
static volatile uint8_t s_dtmf_w, s_dtmf_r, s_kp_clicks;
static char      s_dial_req[24];
static volatile bool s_dial_due;
static const char KP_KEYS[] = "123456789*0#";
static void phone_build(void);
static void keypad_show(bool on);
static void keypad_tap(lv_point_t p, uint32_t held);
/* A call ringing in: the slab in two halves without a headset, a hint under
 * DECLINE with one; and what a tap on it asked (ui_take_call_req). */
static lv_obj_t     *s_half[2], *s_half_lbl[2], *s_hs_hint;
static volatile uint8_t s_call_req;
/* The history (ED_CALLS), as ui_set_calls() last had it. */
EXT_RAM_BSS_ATTR static ui_call_t s_calls[UI_CALLS_MAX];
static uint8_t       s_ncalls;
static volatile bool s_calls_seen;
#endif
static lv_obj_t *s_warn_panel, *s_warn_net, *s_warn_name;
/* The warning's panel: tall enough for the card's five lines under the
 * warning -- and for a line more between them, the radio it is about, where
 * the client names one (warn_name), cut with dots where it is too long. */
#define WARN_W       268
#define WARN_H       134
#define WARN_H_NAMED 160
EXT_RAM_BSS_ATTR static char s_warn_name_shown[24];

/* "Update?" -- see ui_ask_update(). */
#define ASK_MS     10000
#define ASK_ARM_MS 800     /* a tap sooner than this was aimed at what is under it */
static lv_obj_t     *s_ask_panel, *s_ask_title, *s_ask_hint;
static bool          s_asking;
static uint32_t      s_ask_since;
static volatile int  s_ask_answer;       /* 1 yes, -1 no, 0 none */
static volatile bool s_ask_knob;         /* the knob turned while asking */
static volatile bool s_ask_turn;         /* ui_ask_turn(): a turn is the yes */
static bool          s_ask_restarts;     /* a yes restarts first: see ui.h */
static volatile uint32_t s_turned_at;    /* when a turn said that yes */
#define TURN_SPENT_MS 2000   /* ...and the turns after it tune nothing either */
static lv_obj_t *s_dbm, *s_rit, *s_vol, *s_mic, *s_warn;
#if VFO_HAS_SDR || TC_FACE
static lv_obj_t *s_sdr_arc;          /* TailChaser's: the voice it transmits */
#endif
#if TC_FACE
static lv_obj_t *s_tc_spk;           /* the speaker: every repeater muted, or not */
static bool      s_spk_want;         /* what a tap asked, shown till the status has it */
static uint32_t  s_spk_tapped;
#define SPK_SHOW_MS 1500
static void set_text(lv_obj_t *o, const char *s);
static void set_text_color(lv_obj_t *o, lv_color_t c);
/* The voice line's scale: -60 to 0 dBFS, as SVXConnect's arc. */
static float voice_frac(float db)
{
    if (db < -60.0f) db = -60.0f;
    if (db > 0.0f)   db = 0.0f;
    return (db + 60.0f) / 60.0f;
}
#endif
static lv_obj_t *s_agc_cap, *s_agc_val, *s_gain_cap, *s_gain_val;
/* A receiver's slab: the nearest spot or voice, what and where it is, and
 * how many there are; a guest's time left at its left end (left_slab()):
 * in Montserrat 14, its foot inside the glass, its digits level with the
 * device's logo at the other end, and the call kept clear of the widest it
 * can say as it says it now. */
static lv_obj_t *s_spot_sub, *s_spot_n, *s_left;
#define LEFT_X       44
#define LEFT_Y       (PTT_TOP + 15)
#define LEFT_W       52            /* "48 min" */
#define LEFT_W_HOURS 56            /* "48 h 48" */
#define LEFT_W_DIGIT 9             /* ...and each digit the hours have beyond two */
#define LEFT_W_SECS  32            /* "4:48": the last five minutes */
#define LEFT_W_IDLE  62            /* "idle 0:48" */
#if REFLECTOR_FACE
/* The reflector face's lock and mute, in the talkgroup's row. */
static lv_obj_t *s_lock_icon, *s_mute_icon;
#endif
static volatile bool s_lock_tap, s_mute_tap;

/* Memory mode: the channel in the frequency readout's place -- its name large,
 * and under it the channel number, frequency, shift and tone. */
static lv_obj_t *s_mem_big, *s_mem_small;
static bool      s_mem_face;

/* AGC and the front end's gain, either side of the S-unit readout: centred
 * AUX_DX from the middle, and tapped anywhere from AUX_IN to AUX_OUT out and
 * from AUX_TOP down to the band row. */
#define AUX_DX   72
#define AUX_IN   40
#define AUX_OUT  118
#define AUX_TOP  60
static lv_obj_t *s_pwr_arc, *s_rx_ticks, *s_tx_ticks;

/* Mic level on AetherSDR's own scale -- the P/CW applet's Level gauge: -40 to
 * +10 dB, amber from -10 and red from 0 -- so the knob and the desktop read
 * alike. It was auto-ranging, which always looked nearly full and so could
 * not say whether the drive was right. */
#define MIC_DB_MIN (-40.0f)
#define MIC_DB_MAX  (10.0f)
#define MIC_ZONES 3
static const struct { float from, to; uint32_t rgb; } MIC_ZONE[MIC_ZONES] = {
#if VFO_RADIO_ICOM
    { -40.0f, -10.0f, 0x3FA9FF },   /* blue  */
    { -10.0f,   0.0f, 0xFFB000 },   /* amber */
    {   0.0f,  10.0f, 0xFF3030 },   /* red   */
#elif VFO_RADIO_MULTIFLEX
    { -40.0f, -10.0f, 0x2A9DF4 },   /* blue  */
    { -10.0f,   0.0f, 0xFFB000 },   /* amber */
    {   0.0f,  10.0f, 0xF0302C },   /* red   */
#elif VFO_RADIO_K4
    { -40.0f, -10.0f, 0x88DEF5 },   /* cyan   */
    { -10.0f,   0.0f, 0xDCC871 },   /* yellow */
    {   0.0f,  10.0f, 0xF0483A },   /* red    */
#elif VFO_RADIO_QMX
    { -40.0f, -10.0f, 0x3DBE5A },   /* green */
    { -10.0f,   0.0f, 0xFFB000 },   /* amber */
    {   0.0f,  10.0f, 0xF03A2E },   /* red   */
#elif VFO_RADIO_OPENX6X00
    { -40.0f, -10.0f, 0x34D399 },   /* ok      */
    { -10.0f,   0.0f, 0xFBBF24 },   /* bar_mid */
    {   0.0f,  10.0f, 0xF87171 },   /* bar_high */
#elif VFO_RADIO_JUPITERSDR
    { -40.0f, -10.0f, 0xD2A76D },   /* amber */
    { -10.0f,   0.0f, 0xE8A33D },   /* warm  */
    {   0.0f,  10.0f, 0xDE5952 },   /* red   */
#elif SVX_LOOK
    { -40.0f, -10.0f, 0x35B35A },   /* SvxConnect's meter: green  */
    { -10.0f,   0.0f, 0xD8C43A },   /* yellow */
    {   0.0f,  10.0f, 0xD13B3B },   /* red    */
#else
    { -40.0f, -10.0f, 0x4DD87A },   /* green */
    { -10.0f,   0.0f, 0xFFB84D },   /* amber */
    {   0.0f,  10.0f, 0xFF4D4D },   /* red   */
#endif
};
static lv_obj_t *s_mic_zone[MIC_ZONES];
static float mic_frac(float db) { return (db - MIC_DB_MIN) / (MIC_DB_MAX - MIC_DB_MIN); }

/* Peak hold with decay for the transmit meters. In SSB the level is speech:
 * it jumps between syllables and pauses, and a meter that follows it sample by
 * sample is a flicker nobody can read. Hold each peak for a second, then let
 * it fall at a steady rate -- as the S-meter already does. */
#define PEAK_HOLD_MS 1000
typedef struct { float v; uint32_t t_peak, t_last; } peak_t;
static peak_t s_mic_pk, s_pwr_pk, s_swr_pk;
RADIO_ONLY static peak_t s_sig_pk = { .v = -127.0f };   /* the S-meter, from the floor */

static float peak_hold(peak_t *p, float x, float fall_per_s)
{
    const uint32_t now = lv_tick_get();
    const float    dt  = (float)(now - p->t_last) / 1000.0f;
    p->t_last = now;
    if (x >= p->v) {
        p->v      = x;
        p->t_peak = now;
    } else if (now - p->t_peak > PEAK_HOLD_MS) {
        p->v -= fall_per_s * dt;
        if (p->v < x) p->v = x;
    }
    return p->v;
}

static void peak_reset(peak_t *p, float v)
{
    p->v = v;
    p->t_peak = p->t_last = lv_tick_get();
}

/* The bars themselves follow the signal: up at once, most of the way back
 * down within a third of a second. The peak is shown separately, below. */
static float release(float *d, float x)
{
    if (x > *d) *d = x;
    else        *d += (x - *d) * 0.35f;
    return *d;
}

/* Peak LEDs: one block per meter that hangs at the recent peak while the bar
 * underneath goes down, then falls away to meet it, as on a VU meter.
 *
 * It moves only by changing its span. An arc invalidates just the span it
 * leaves and the one it enters, whereas a rotation or a style write redraws
 * the whole screen-sized object -- the mistake that once starved a core. So
 * its colour comes from one arc per zone, with all but the lit one collapsed
 * to nothing: an arc with no span draws nothing at all. */
#define LED_DEG 3
#define LED_MAX 8
typedef struct {
    lv_obj_t *arc[LED_MAX];
    int       n, lit, at;     /* zones; the lit one (-1: none); its start angle */
    int       span;           /* the meter's span, degrees */
    bool      reverse;        /* fills from the far end (the mic ring) */
} peak_led_t;
static peak_led_t s_swr_led, s_pwr_led, s_mic_led;
#if !NAMED_RX
static peak_led_t s_sig_led;         /* the S-meter's */
#endif
#if VFO_HAS_SDR || TC_FACE
static peak_led_t s_sdr_led;         /* the web SDR's, on its thin line */
#endif

static void led_build(peak_led_t *l, int rot, int span, int r, int width,
                      bool reverse, const uint32_t *rgb, int n)
{
    l->n = n; l->lit = -1; l->at = 0; l->span = span; l->reverse = reverse;
    for (int i = 0; i < n; i++) {
        lv_obj_t *a = lv_arc_create(s_scr);
        lv_obj_set_size(a, r * 2, r * 2);
        lv_obj_center(a);
        lv_arc_set_rotation(a, rot);
        lv_arc_set_bg_angles(a, 0, 0);
        lv_obj_remove_style(a, NULL, LV_PART_KNOB);
        lv_obj_remove_flag(a, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_arc_width(a, width, LV_PART_MAIN);
        lv_obj_set_style_arc_color(a, lv_color_hex(rgb[i]), LV_PART_MAIN);
        lv_obj_set_style_arc_rounded(a, false, LV_PART_MAIN);
        lv_obj_set_style_arc_opa(a, LV_OPA_TRANSP, LV_PART_INDICATOR);
        l->arc[i] = a;
    }
}

/* Light the block at fraction f of the scale, in zone z; f <= 0 puts it out. */
static void led_set(peak_led_t *l, float f, int z)
{
    if (!l->n) return;                      /* never built */
    int at = 0;
    if (f > 0.0f && z >= 0 && z < l->n) {
        if (f > 1.0f) f = 1.0f;
        const int pos = (int)((l->reverse ? 1.0f - f : f) * l->span + 0.5f);
        at = l->reverse ? pos : pos - LED_DEG;
        if (at < 0) at = 0;
        if (at > l->span - LED_DEG) at = l->span - LED_DEG;
    } else {
        z = -1;
    }
    if (z == l->lit && at == l->at) return;
    if (l->lit >= 0 && l->lit != z) lv_arc_set_bg_angles(l->arc[l->lit], 0, 0);
    if (z >= 0) lv_arc_set_bg_angles(l->arc[z], at, at + LED_DEG);
    l->lit = z;
    l->at  = at;
}

static void led_show(peak_led_t *l, bool on)
{
    for (int i = 0; i < l->n; i++) {
        if (on) lv_obj_remove_flag(l->arc[i], LV_OBJ_FLAG_HIDDEN);
        else    lv_obj_add_flag(l->arc[i], LV_OBJ_FLAG_HIDDEN);
    }
}
static float s_pwr_peak;
static int   s_pwr_range = -1;

/* Four ranges, each with the pegs an operator actually reads. The bar switches
 * between them and the printed pegs switch with it, so the scale is never
 * ambiguous. */
#define PWR_RANGES 4
#define PWR_PEGS   3
static const struct {
    float fs;
    float peg[PWR_PEGS];
    const char *lbl[PWR_PEGS];
} PWR[PWR_RANGES] = {
    {   10.0f, {    1,    5,   10 }, { "1",   "5",   "10"  } },
    {  100.0f, {   10,   50,  100 }, { "10",  "50",  "100" } },
    { 1000.0f, {  100,  500, 1000 }, { ".1k", ".5k", "1k"  } },
    { 2000.0f, { 1000, 1500, 2000 }, { "1k",  "1.5k","2k"  } },
};
static lv_obj_t *s_pwr_tick[PWR_PEGS];
static lv_obj_t *s_pwr_notch[PWR_PEGS];
static lv_point_precise_t s_pwr_npts[PWR_PEGS][2];

/* Defined with the other meter drawing further down; needed here because the
 * power pegs move with the auto-range and take their notches with them. */
static void      notch_points(float deg, lv_point_precise_t out[2]);
static lv_obj_t *mknotch(lv_obj_t *parent);
static lv_obj_t *s_pwr_lbl[PWR_PEGS];
static lv_point_precise_t s_pwr_pts[PWR_PEGS][2];

static void pwr_set_range(int r)
{
    if (r == s_pwr_range) return;
    s_pwr_range = r;
    for (int i = 0; i < PWR_PEGS; i++) {
        float frac = PWR[r].peg[i] / PWR[r].fs;
        float a = (AUD_ROT + frac * AUD_SPAN) * 3.14159265f / 180.0f;
        float c = cosf(a), sn = sinf(a);
        int r1 = ARC_R0 - 15, r0 = r1 - 9;
        s_pwr_pts[i][0].x = (lv_value_precise_t)(CX + r0 * c);
        s_pwr_pts[i][0].y = (lv_value_precise_t)(CY + r0 * sn);
        s_pwr_pts[i][1].x = (lv_value_precise_t)(CX + r1 * c);
        s_pwr_pts[i][1].y = (lv_value_precise_t)(CY + r1 * sn);
        lv_line_set_points(s_pwr_tick[i], s_pwr_pts[i], 2);
        /* The top peg sits at full scale, which is the end of the arc: a notch
         * there would cut nothing and only nibble the end cap. */
        if (s_pwr_notch[i]) {
            if (frac < 0.995f) {
                notch_points(AUD_ROT + frac * AUD_SPAN, s_pwr_npts[i]);
                lv_line_set_points(s_pwr_notch[i], s_pwr_npts[i], 2);
                lv_obj_remove_flag(s_pwr_notch[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(s_pwr_notch[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
        lv_label_set_text(s_pwr_lbl[i], PWR[r].lbl[i]);
        /* 128, not 139: the last peg sits at the very end of the arc and its
         * label ran off the edge of the round glass -- "10" lost its zero. */
        lv_obj_align(s_pwr_lbl[i], LV_ALIGN_CENTER,
                     (int)(128 * c), (int)(128 * sn));
    }
}
#define SWR_ZONES 3
static const struct { float from, to; uint32_t rgb; } ZONES[SWR_ZONES] = {
#if VFO_RADIO_ICOM
    { 1.0f, 2.0f, 0x3FA9FF },   /* blue  */
    { 2.0f, 2.5f, 0xFFB000 },   /* amber */
    { 2.5f, 3.0f, 0xFF3030 },   /* red   */
#elif VFO_RADIO_MULTIFLEX
    { 1.0f, 2.0f, 0x2A9DF4 },   /* blue  */
    { 2.0f, 2.5f, 0xFFB000 },   /* amber */
    { 2.5f, 3.0f, 0xF0302C },   /* red   */
#elif VFO_RADIO_K4
    { 1.0f, 2.0f, 0x88DEF5 },   /* cyan   */
    { 2.0f, 2.5f, 0xDCC871 },   /* yellow */
    { 2.5f, 3.0f, 0xF0483A },   /* red    */
#elif VFO_RADIO_QMX
    { 1.0f, 2.0f, 0x3DBE5A },   /* green */
    { 2.0f, 2.5f, 0xFFB000 },   /* amber */
    { 2.5f, 3.0f, 0xF03A2E },   /* red   */
#elif VFO_RADIO_OPENX6X00
    { 1.0f, 2.0f, 0x34D399 },   /* ok       */
    { 2.0f, 2.5f, 0xFBBF24 },   /* bar_mid  */
    { 2.5f, 3.0f, 0xF87171 },   /* bar_high */
#elif VFO_RADIO_JUPITERSDR
    { 1.0f, 2.0f, 0xD2A76D },   /* amber */
    { 2.0f, 2.5f, 0xE8A33D },   /* warm  */
    { 2.5f, 3.0f, 0xDE5952 },   /* red   */
#elif SVX_LOOK
    { 1.0f, 2.0f, 0x35B35A },
    { 2.0f, 2.5f, 0xD8C43A },
    { 2.5f, 3.0f, 0xD13B3B },
#else
    { 1.0f, 2.0f, 0x4DD87A },   /* green */
    { 2.0f, 2.5f, 0xFFB84D },   /* amber */
    { 2.5f, 3.0f, 0xFF4D4D },   /* red   */
#endif
};
static lv_obj_t *s_swr_zone[SWR_ZONES];

/* The receive meter gets the same treatment as SWR: bands laid end to end that
 * fill independently, so a strong signal is read as "how far into the red"
 * rather than by recognising a colour. S9 is -73 dBm and sits at 0.6 of the
 * arc, matching AetherSDR's own scale.
 *
 * The bar still sweeps the whole arc -- the bands only decide what colour each
 * part of that sweep is, so the fill is continuous and steps through the
 * palette as the signal climbs. */
/* Blocks, not a wash. The boundaries are the S-unit marks, and a notch in the
 * background colour is drawn across the band at each one -- so where the bar
 * has reached, the notches read as gaps cut into it, and where it has not they
 * vanish into the unfilled track. That is what separates the blocks; no
 * gradient is involved and the arcs are square-ended so the segments butt up
 * against each other cleanly. */
#define RX_ZONES 8
static const struct { float from, to; uint32_t rgb; } RXZONES[RX_ZONES] = {
#if VFO_RADIO_ICOM
    { -127.0f, -121.0f, 0x0D3B8C },   /* S0 to S1: blue, deepening  */
    { -121.0f, -109.0f, 0x1350B0 },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x1A68D4 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x2A86F2 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x46A8FF },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0xFF6A5A },   /* S9 to +20: red over S9, as on the radio */
    {  -53.0f,  -33.0f, 0xFF4040 },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0xE60012 },   /* +40 to +60 */
#elif VFO_RADIO_MULTIFLEX
    { -127.0f, -121.0f, 0x0A3563 },   /* S0 to S1: Flex blue, brightening */
    { -121.0f, -109.0f, 0x0F4C8A },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x1666B3 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x1F82D9 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x2A9DF4 },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0xF26A6A },   /* S9 to +20: red over S9, as on the Maestro */
    {  -53.0f,  -33.0f, 0xEE4444 },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0xE8262B },   /* +40 to +60 */
#elif VFO_RADIO_K4
    { -127.0f, -121.0f, 0x2E5A66 },   /* S0 to S1: VFO A's cyan, brightening */
    { -121.0f, -109.0f, 0x3F7C8C },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x559FB2 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x6CBFD4 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x88DEF5 },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0xA8E7F8 },   /* S9 to +20: the K4's bar stays cyan, towards white */
    {  -53.0f,  -33.0f, 0xC8F0FB },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0xE4F8FD },   /* +40 to +60 */
#elif VFO_RADIO_QMX
    { -127.0f, -121.0f, 0x16502A },   /* S0 to S1: green, brightening */
    { -121.0f, -109.0f, 0x1E7438 },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x279646 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x32B054 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x3DBE5A },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0xF26A4A },   /* S9 to +20: red over S9 */
    {  -53.0f,  -33.0f, 0xEE4430 },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0xE8262B },   /* +40 to +60 */
#elif VFO_RADIO_OPENX6X00
    { -127.0f, -121.0f, 0x94A3B8 },   /* S0 to S1: meter_weak, slate brightening */
    { -121.0f, -109.0f, 0xA2AFC3 },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0xB0BCCD },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0xBEC8D7 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0xCBD5E1 },   /* S7 to S9: meter_bar */
    {  -73.0f,  -53.0f, 0x34D399 },   /* S9 to +20: meter_low, green over S9 */
    {  -53.0f,  -33.0f, 0xFBBF24 },   /* +20 to +40: warn */
    {  -33.0f,  -13.0f, 0xF87171 },   /* +40 to +60: meter_high */
#elif VFO_RADIO_JUPITERSDR
    { -127.0f, -121.0f, 0x5A4630 },   /* S0 to S1: its bar's amber, brightening */
    { -121.0f, -109.0f, 0x7A6040 },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x9A7B52 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0xB89361 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0xD2A76D },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0xE8A33D },   /* S9 to +20: warmer, as its scale's +10 to +60 */
    {  -53.0f,  -33.0f, 0xEC8A36 },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0xDE5952 },   /* +40 to +60: its red */
#elif VFO_RADIO_UBERSDR
    /* UberSDR's own S-meter colours: hsl(0..120, 90%, 55%) from S1 to S9,
     * red through yellow to green, and green all the way up from there. */
    { -127.0f, -121.0f, 0xF42525 },   /* S0 to S1   */
    { -121.0f, -109.0f, 0xF48C25 },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0xF4F425 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x8CF425 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x25F425 },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0x25F425 },   /* S9 to +20  */
    {  -53.0f,  -33.0f, 0x25F425 },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0x25F425 },   /* +40 to +60 */
#elif VFO_RADIO_OWRX
    /* OpenWebRX's page's S-meter: green, yellow over 70 % of its scale and
     * red over 90 -- here on its usual scale, -108 to 0 dB, which only says
     * where on the arc each colour starts (smeter_frac). */
    { -108.0f,  -97.2f, 0x22FF2F },   /* 0 to 10 %  */
    {  -97.2f,  -75.6f, 0x22FF2F },   /* 10 to 30 % */
    {  -75.6f,  -54.0f, 0x22FF2F },   /* 30 to 50 % */
    {  -54.0f,  -32.4f, 0x22FF2F },   /* 50 to 70 % */
    {  -32.4f,  -21.6f, 0xFFF720 },   /* 70 to 80 % */
    {  -21.6f,  -10.8f, 0xFFF720 },   /* 80 to 90 % */
    {  -10.8f,   -5.4f, 0xFF5939 },   /* 90 to 95 % */
    {   -5.4f,    0.0f, 0xFF5939 },   /* 95 to 100 % */
#elif VFO_RADIO_KIWI
    /* The Kiwi page's S-meter: one lime bar, end to end. */
    { -127.0f, -121.0f, 0x00FF00 },   /* S0 to S1   */
    { -121.0f, -109.0f, 0x00FF00 },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x00FF00 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x00FF00 },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x00FF00 },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0x00FF00 },   /* S9 to +20  */
    {  -53.0f,  -33.0f, 0x00FF00 },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0x00FF00 },   /* +40 to +60 */
#elif TC_FACE
    /* TailChaser's receiver: an S-meter, the radios' scale, in SvxConnect's
     * meter colours -- green to S9, yellow over it, red past +40. */
    { -127.0f, -121.0f, 0x1B5E2E },   /* S0 to S1   */
    { -121.0f, -109.0f, 0x237A3B },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x2EA043 },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x35B35A },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x9DBD3B },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0xD8C43A },   /* S9 to +20  */
    {  -53.0f,  -33.0f, 0xE08C33 },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0xD13B3B },   /* +40 to +60 */
#elif SVX_LOOK
    /* Not an S-meter: the audio level, -60 to 0 dBFS, in SvxConnect's meter
     * colours -- green, then yellow from -12 dB, red in the last 3. */
    {  -60.0f,  -48.0f, 0x1B5E2E },
    {  -48.0f,  -36.0f, 0x237A3B },
    {  -36.0f,  -24.0f, 0x2EA043 },
    {  -24.0f,  -18.0f, 0x35B35A },
    {  -18.0f,  -12.0f, 0x9DBD3B },
    {  -12.0f,   -6.0f, 0xD8C43A },
    {   -6.0f,   -3.0f, 0xE08C33 },
    {   -3.0f,    0.0f, 0xD13B3B },
#else
    { -127.0f, -121.0f, 0x1A6B47 },   /* S0 to S1   */
    { -121.0f, -109.0f, 0x1F7A52 },   /* S1 to S3   */
    { -109.0f,  -97.0f, 0x2F9E6A },   /* S3 to S5   */
    {  -97.0f,  -85.0f, 0x4DD87A },   /* S5 to S7   */
    {  -85.0f,  -73.0f, 0x9BD94A },   /* S7 to S9   */
    {  -73.0f,  -53.0f, 0xFFD24D },   /* S9 to +20  */
    {  -53.0f,  -33.0f, 0xFF9A3C },   /* +20 to +40 */
    {  -33.0f,  -13.0f, 0xFF4D4D },   /* +40 to +60 */
#endif
};

/* Every boundary gets a notch, which means every printed tick gets one -- the
 * ends excepted, since they are the ends. */
#if SVX_LOOK && !TC_FACE
static const float RXNOTCH[] = { -48.0f, -36.0f, -24.0f, -18.0f, -12.0f,
                                  -6.0f, -3.0f };
#elif OWRX_FACE
static const float RXNOTCH[] = { -97.2f, -75.6f, -54.0f, -32.4f, -10.8f };
#else
static const float RXNOTCH[] = { -121.0f, -109.0f, -97.0f, -85.0f, -73.0f,
                                  -53.0f, -33.0f };
#endif


#if NAMED_RX
/* The kiwi face's S-meter: one object (vu_band.c) -- its track, the lime
 * bar, and the peak held a second, a red mark as on the receivers' own page
 * -- that redraws only the sectors that moved. In PSRAM: only ui_update and
 * the LVGL task read it, under the lock. An OpenWebRX's page marks no peak:
 * a white one here. */
EXT_RAM_BSS_ATTR static vu_band_t s_rx_band;
#if OWRX_FACE
#define KIWI_PEAK_HEX 0xFFFFFF
#else
#define KIWI_PEAK_HEX 0xFF0000
#endif
#else
static lv_obj_t *s_rx_zone[RX_ZONES];
static int16_t   s_rx_val[RX_ZONES];   /* last value written, to skip redraws */
#endif
static lv_obj_t *s_edit_panel, *s_edit_title, *s_edit_value, *s_edit_hint, *s_edit_stamp;

/* Tap the meter arc to see where the knob actually is on the network. The one
 * question a headless box cannot answer for itself, and the display is the
 * only channel that needs nothing else already working. */
static lv_obj_t *s_netinfo;
static char      s_netinfo_text[128] = "no network yet";
static uint32_t  s_netinfo_until;        /* lv_tick at which it hides again */
#define NETINFO_MS 10000

#if HAS_LOCK
/* The lock (HAS_LOCK): its pill -- LOCK, or UNLOCK -- over the S-meter while
 * the card is up, and while locked with a warning up in the card's place;
 * when it came up, for KLOCK_ARM_MS: the finger that held the card up may
 * still flicker on the glass there. The padlock at the top of the arc while
 * locked, red for a moment when a touch or a turn is refused. */
static volatile bool s_knob_locked;
static lv_obj_t *s_klock_btn, *s_klock_icon, *s_klock_txt, *s_klock_badge;
static uint32_t  s_klock_btn_at;
static volatile uint32_t s_klock_nudge_at;
#define KLOCK_BTN_W  204              /* the S-meter's row whole: AGC, S-units, gain */
#define KLOCK_BTN_H  44
#define KLOCK_BTN_Y  62               /* under the knob's battery, over the card */
#define KLOCK_BADGE_Y (KNOB_BATT_Y - 2) /* the knob's battery's row, its ink level with it */
#define KLOCK_ARM_MS 700
#define KLOCK_NUDGE_MS 800
#endif
/* STANDBY (the icom firmware's, over the network; never icombt's): beside
 * LOCK, on the card, while the radio says it may be put in standby
 * (has_standby) and the knob is not locked. The two share the S-meter's
 * row, each half of it; a tap asks the client, which asks the operator --
 * KEEP ON or STANDBY -- before the radio goes. */
#define HAS_STANDBY (HAS_LOCK && VFO_RADIO_ICOM && !VFO_BT_RADIO)
#if HAS_STANDBY
static lv_obj_t *s_sby_btn;
static uint32_t  s_sby_btn_at;
/* At the row's top edge (y 62) the glass's margin leaves 238 px: LOCK 100,
 * 8 apart, STANDBY 130 -- the word alone, as the glyph would not fit. */
#define SBY_LOCK_W  100
#define SBY_LOCK_DX (-69)             /* LOCK's centre from CX: x 61-160 */
#define SBY_BTN_W   130
#define SBY_DX      54                /* STANDBY's: x 169-298 */
#endif

typedef enum { ED_NONE = 0, ED_BAND, ED_MODE, ED_FILTER, ED_AGC, ED_GAIN,
               ED_GROUP, ED_RIT, ED_VOL, ED_MIC, ED_RX, ED_ANT, ED_MENU,
               ED_CHOICE, ED_RFGAIN, ED_POWER, ED_TUNER, ED_SQUELCH, ED_RXSRC,
               ED_BALANCE, ED_RADIO, ED_VM, ED_SPOT, ED_SSTV, ED_CALLS,
               ED_TXANT, ED_CHSTEP } edit_t;
static edit_t  s_edit;
static int     s_edit_idx;
static int     s_edit_from, s_edit_n;  /* where the receiver's opened; how many */
static bool    s_edit_moved;           /* the knob has turned since it opened */
/* The antennas' editors opened by a press held on the slab: the receive
 * antenna, then the transmit one, and nothing after them -- not the swipe
 * down's V/M. */
static bool    s_ant_slab;
/* The swipe menu (ED_MENU): its items, UI_ACT_*, as the radio offers them;
 * the lights of those that switch -- MEM, the DSP's -- and when one was last
 * tapped: until the radio agrees, the lights are the taps'. */
static uint8_t  s_menu[8], s_menu_n;
static uint16_t s_menu_lit;              /* 1 << UI_ACT_* */
static uint32_t s_menu_tapped;

const char *ui_act_name(uint8_t action)
{
    static const char *NAME[] = { "", "TUNE", "ATU", "MEM", "NB", "WNB", "NR", "ANF", "APF",
                                  "BLOCK RX", "BLOCK TX" };
    return action < sizeof NAME / sizeof NAME[0] ? NAME[action] : "";
}

/* The DSP's bit an item switches, or 0. */
static uint8_t act_dsp(uint8_t a)
{
    switch (a) {
    case UI_ACT_NB:  return UI_DSP_NB;
    case UI_ACT_WNB: return UI_DSP_WNB;
    case UI_ACT_NR:  return UI_DSP_NR;
    case UI_ACT_ANF: return UI_DSP_ANF;
    case UI_ACT_APF: return UI_DSP_APF;
    default:         return 0;
    }
}

static bool act_block(uint8_t a)  { return a == UI_ACT_BLOCK_RX || a == UI_ACT_BLOCK_TX; }
static bool act_switch(uint8_t a) { return a == UI_ACT_MEM || act_dsp(a) || act_block(a); }

/* The switches that are on, as the radio says. */
static uint16_t menu_lit(const ui_state_t *st)
{
    uint16_t m = st->atu_mem ? 1u << UI_ACT_MEM : 0;
    /* TailChaser's blocks: lit is blocked. */
    if (TC_FACE && st->tg_locked) m |= 1u << UI_ACT_BLOCK_RX;
    if (TC_FACE && st->muted)     m |= 1u << UI_ACT_BLOCK_TX;
    for (uint8_t a = UI_ACT_NB; a <= UI_ACT_APF; a++)
        if (st->dsp_on & act_dsp(a)) m |= (uint16_t)(1u << a);
    return m;
}

/* The menu's items, as the radio offers them: the tuner's, then the DSP in
 * SmartSDR's order -- the audio peak filter in CW only. How many. */
static int menu_build(const ui_state_t *st)
{
    static const uint8_t DSP[] = { UI_ACT_NB, UI_ACT_WNB, UI_ACT_NR, UI_ACT_ANF, UI_ACT_APF };
    const bool cw = st->mode && !strncasecmp(st->mode, "cw", 2);
    s_menu_n = 0;
    if (TC_FACE) {
        /* The repeater's receiver and transmitter, and nothing of a radio's. */
        s_menu[s_menu_n++] = UI_ACT_BLOCK_RX;
        s_menu[s_menu_n++] = UI_ACT_BLOCK_TX;
        return s_menu_n;
    }
    if (st->has_tune) s_menu[s_menu_n++] = UI_ACT_TUNE;
    if (st->has_atu)  s_menu[s_menu_n++] = UI_ACT_ATU;
    if (st->has_atu)  s_menu[s_menu_n++] = UI_ACT_MEM;
    for (size_t i = 0; i < sizeof DSP; i++)
        if ((st->dsp_has & act_dsp(DSP[i])) && (DSP[i] != UI_ACT_APF || cw))
            s_menu[s_menu_n++] = DSP[i];
    return s_menu_n;
}
/* The client's question (ED_CHOICE), and its answer until taken. The texts
 * in PSRAM, beside s_last. */
EXT_RAM_BSS_ATTR static char s_ch_title[UI_CHOICES][12], s_ch_name[UI_CHOICES][24];
EXT_RAM_BSS_ATTR static bool s_ch_beta[UI_CHOICES];
static volatile int s_ch_answer = -1;
/* The last state ui_update() saw, so the editors can open on the current
 * value. The touch callback runs on the LVGL task and cannot ask the client.
 * In PSRAM: it is most of a kilobyte, and internal RAM is the WiFi's. */
EXT_RAM_BSS_ATTR static ui_state_t s_last;
/* The spots on the band (ui_set_spots), and the chooser's own copy of them,
 * which holds still while it is open. */
EXT_RAM_BSS_ATTR static ui_spot_t s_spots[UI_SPOTS_MAX];
EXT_RAM_BSS_ATTR static ui_spot_t s_spot_snap[UI_SPOTS_MAX];
static uint8_t   s_nspots, s_nsnap;
#if OWN_BANDS
/* The band label's room, centred 76 px left of the middle: clear of the
 * mode beside it, "USB" at its widest. */
#define OWRX_BAND_ROOM 92
/* A receiver's bands (ui_set_bands), and the chooser's own copy of them,
 * which holds still while it is open. */
EXT_RAM_BSS_ATTR static ui_band_t s_obands[UI_BANDS_MAX];
EXT_RAM_BSS_ATTR static ui_band_t s_oband_snap[UI_BANDS_MAX];
static uint8_t   s_n_obands, s_n_osnap;
/* The band label, as last set (fit_text cuts it with dots). */
EXT_RAM_BSS_ATTR static char s_band_shown[24];
#endif
/* The SSTV viewer (a receiver's face): see sv_open(). */
static lv_obj_t      *s_sv, *s_sv_img, *s_sv_title, *s_sv_cap, *s_sv_wait;
static lv_image_dsc_t s_sv_dsc;
static bool           s_sv_open;
static uint32_t       s_sv_gen;      /* its request: one more each "fetching..." */
static int            s_sv_idx;
static void sv_title(void);
static void spot_lines(const ui_spot_t *sp, char *l1, size_t n1, char *l2, size_t n2);
static int32_t s_edit_rit;
static int8_t  s_edit_gain, s_edit_gmin, s_edit_gmax, s_edit_gstep;
static int     s_edit_pct;             /* RF GAIN and POWER, 0-100 */
static int     s_edit_bal;             /* BALANCE, -100..100 */
static bool    s_edit_lsb;   /* passband sits below the carrier */
static uint8_t s_volume = 40;
static uint8_t s_vol_drawn;            /* the VOLUME its editor shows */
static bool    s_meters_on = true;      /* the telephone's call meters drawn */
/* VOLUME's panel brought up by the dial alone (ui_volume_turn): it goes by
 * itself, and a tap is not spent on it. */
static bool     s_edit_auto;
static uint32_t s_edit_turned;
#define VOL_PANEL_MS 2000
static uint8_t s_micgain = 100;
static ui_commit_t s_commit;
static bool    s_have_commit;

/* Option lists. Modes come from AetherSDR's own modulations_list; the filter
 * widths are the common SSB/CW/digi set rather than a continuous range,
 * because a rotary picking from a short list is far quicker than one
 * scrubbing through hundreds of values. */
#if VFO_RADIO_ICOM
/* The IC-705's own modes (it has no synchronous AM or narrow FM of its own),
 * and its bands, which run on to 2 m and 70 cm. Its AGC is FAST, MID or SLOW,
 * and the gain beside the S-meter is its preamp. */
static const char *MODES[] = { "usb","lsb","cw","cwr","am","fm","rtty",
                               "digu","digl" };
/* The IC-R8600's: a receiver has no data modes, and has wide FM. */
static const char *MODES_RX[] = { "usb","lsb","cw","cwr","am","fm","wfm","rtty" };
static const char *AGCS[]  = { "fast","mid","slow" };
#define GAIN_CAPTION "P.AMP"
#elif VFO_RADIO_MULTIFLEX
/* The FLEX-6000's own modes and AGC, as its API names them. The gain beside
 * the S-meter is the panadapter's RF gain, which the API carries (TCI does
 * not: the AetherSDR firmware shows it greyed). */
static const char *MODES[] = { "usb","lsb","cw","am","sam","fm","nfm",
                               "digu","digl","rtty" };
static const char *AGCS[]  = { "fast","med","slow","off" };
#define GAIN_CAPTION "RF.G"
#elif VFO_RADIO_K4
/* The K4's own modes -- LSB, USB, CW and CW-R, AM, FM, and DATA either way up
 * (its DATA and DATA-R) -- and its AGC: off, slow or fast. The gain beside the
 * S-meter is its RF gain, an attenuation: 0 to -60 dB. */
static const char *MODES[] = { "usb","lsb","cw","cwr","am","fm","digu","digl" };
static const char *AGCS[]  = { "fast","slow","off" };
#elif VFO_RADIO_QMX
/* The QMX's modes: LSB, USB, CW and CW-R, AM, and its digital FSK either way up
 * (digu, digl). It has no AGC to choose and the knob sets no RF gain: the gain's
 * place stays empty. */
static const char *MODES[] = { "usb","lsb","cw","cwr","am","digu","digl" };
static const char *AGCS[]  = { "" };
#define GAIN_CAPTION "RF.G"
#elif VFO_RADIO_OPENX6X00
/* The modes and AGCs OpenX6X00's TCI server names (src/tci_server.c): an
 * X6200's, with synchronous AM and wide FM; an X6100's, without (its
 * modulations_list says which). TCI carries no RF gain: shown greyed, as on
 * AetherSDR. */
static const char *MODES[] = { "usb","lsb","cw","cwr","am","sam","nfm","wfm","digu","digl" };
static const char *MODES_NO_SAM[] = { "usb","lsb","cw","cwr","am","nfm","digu","digl" };
static const char *AGCS[]  = { "auto","fast","slow","off" };
#define GAIN_CAPTION "RF.G"
#elif VFO_RADIO_JUPITERSDR
/* The modes Zeus SDR's TCI server names (Tci/TciProtocol.cs), CW by its
 * sideband, and its AGCs -- MEDIUM as "med", which it takes too, to fit the
 * dial's word. TCI carries no RF gain: shown greyed, as on AetherSDR. */
static const char *MODES[] = { "usb","lsb","cwu","cwl","am","sam","dsb","fm","digu","digl" };
static const char *AGCS[]  = { "fast","med","slow","long","fixed" };
#define GAIN_CAPTION "RF.G"
#elif VFO_RADIO_UBERSDR
/* UberSDR's own modes, by its own names. It has no AGC to choose -- its SNR
 * is shown where the AGC is -- and the gain beside the S-meter is its noise
 * filter, by name (n_gain_names). */
static const char *MODES[] = { "usb","lsb","cwu","cwl","am","sam","fm","nfm" };
static const char *AGCS[]  = { "" };
#define GAIN_CAPTION "FIL"
#elif VFO_RADIO_OWRX
/* OpenWebRX's own modes, by its own names: SAM where it plays it -- on
 * OpenWebRX+ only -- and wide FM. No AGC to choose: its listeners are
 * shown in the AGC's place, and its squelch in the gain's. */
static const char *MODES[] = { "usb","lsb","cw","am","sam","nfm","wfm" };
static const char *MODES_NO_SAM[] = { "usb","lsb","cw","am","nfm","wfm" };
static const char *AGCS[]  = { "" };
#define GAIN_CAPTION "SQL"
#elif VFO_RADIO_WEBSDR
/* A WebSDR's demodulators: SAM (its AM sync) on Twente's server only. No
 * AGC to choose; its squelch, on or off, in the gain's place. */
static const char *MODES[] = { "usb","lsb","cw","am","sam","nfm" };
static const char *MODES_NO_SAM[] = { "usb","lsb","cw","am","nfm" };
static const char *AGCS[]  = { "" };
#define GAIN_CAPTION "SQL"
#elif VFO_RADIO_KIWI
/* A Kiwi's own modes, by its own names: AM's sidebands each alone (SAL,
 * SAU) beside synchronous AM. Its AGC by the decay of its page's presets;
 * the gain's place is its noise filter. */
static const char *MODES[] = { "usb","lsb","cw","am","sam","sal","sau","nbfm" };
static const char *AGCS[]  = { "fast","med","slow" };
#define GAIN_CAPTION "NR"
#elif SVX_LOOK
/* A reflector has no modes, AGC or gain; the tables stay for the editors'
 * sake, which the reflector face never opens. */
static const char *MODES[] = { "fm" };
static const char *AGCS[]  = { "fast" };
#define GAIN_CAPTION ""
#else
/* AetherSDR passes FlexRadio's AGC settings through by name, and the gain
 * beside the S-meter is the panadapter's RF gain. */
static const char *MODES[] = { "usb","lsb","cw","cwr","am","sam","fm","nfm",
                               "digu","digl","rtty" };
static const char *AGCS[]  = { "fast","med","slow","off" };
#define GAIN_CAPTION "RF.G"
#endif
#if VFO_RADIO_KIWI
/* Its passbands, by mode: around the dial in CW, AM and NBFM, one side of it
 * in a sideband -- 300 Hz off the carrier, as the Kiwi's own page has them
 * -- and AM's sidebands (SAL, SAU) from the carrier out. */
static const int32_t F_SSB[] = { 1800, 2100, 2400, 2700, 3000, 3600 };
static const int32_t F_CW[]  = { 60, 100, 200, 300, 400, 500, 800, 1000 };
static const int32_t F_AM[]  = { 5000, 6000, 8000, 9800, 12000 };
static const int32_t F_SA[]  = { 2500, 3000, 4000, 4900, 6000 };
static const int32_t F_FM[]  = { 6000, 8000, 10000, 12000 };
static const int32_t *FILTERS = F_SSB;
static int           N_FILTERS = (int)(sizeof F_SSB / sizeof F_SSB[0]);

static void filters_for(const char *m)
{
#define USE(a) do { FILTERS = a; N_FILTERS = (int)(sizeof a / sizeof a[0]); } while (0)
    if (m && !strncasecmp(m, "cw", 2))                              USE(F_CW);
    else if (m && (!strcasecmp(m, "am") || !strcasecmp(m, "sam")))  USE(F_AM);
    else if (m && (!strcasecmp(m, "sal") || !strcasecmp(m, "sau"))) USE(F_SA);
    else if (m && !strcasecmp(m, "nbfm"))                           USE(F_FM);
    else                                                             USE(F_SSB);
#undef USE
}

/* A passband on both sides of the dial, not one. */
static bool filter_centred(const char *m)
{
    return m && (!strncasecmp(m, "cw", 2) || !strcasecmp(m, "am") || !strcasecmp(m, "sam") ||
                 !strcasecmp(m, "nbfm"));
}
#elif VFO_RADIO_OWRX
/* Its passbands, by mode, within what the receivers take (+-6 kHz, wide FM
 * +-100 kHz): a sideband from OpenWebRX's own 300 Hz off the carrier --
 * OpenWebRX+'s 150 -- the rest around the dial. */
static const int32_t F_SSB[] = { 1800, 2100, 2400, 2600, 2700, 3000, 3600 };
static const int32_t F_CW[]  = { 100, 200, 300, 500, 800, 1000 };
static const int32_t F_AM[]  = { 5000, 6000, 8000, 10000, 12000 };
static const int32_t F_FM[]  = { 6000, 8000, 10000, 12000 };
static const int32_t F_WFM[] = { 120000, 150000, 180000, 200000 };
static const int32_t *FILTERS = F_SSB;
static int           N_FILTERS = (int)(sizeof F_SSB / sizeof F_SSB[0]);

static void filters_for(const char *m)
{
#define USE(a) do { FILTERS = a; N_FILTERS = (int)(sizeof a / sizeof a[0]); } while (0)
    if (m && !strcasecmp(m, "cw"))                                  USE(F_CW);
    else if (m && (!strcasecmp(m, "am") || !strcasecmp(m, "sam")))  USE(F_AM);
    else if (m && !strcasecmp(m, "nfm"))                            USE(F_FM);
    else if (m && !strcasecmp(m, "wfm"))                            USE(F_WFM);
    else                                                             USE(F_SSB);
#undef USE
}

/* A passband on both sides of the dial, not one. */
static bool filter_centred(const char *m)
{
    return m && (!strcasecmp(m, "cw") || !strcasecmp(m, "am") || !strcasecmp(m, "sam") ||
                 !strcasecmp(m, "nfm") || !strcasecmp(m, "wfm"));
}
#elif VFO_RADIO_WEBSDR
/* Its passbands, by mode, within what a site allows (no edge past 0.95 of
 * its maxlinbw, 7.1 kHz on Twente; FM +-15 kHz): a sideband from 300 Hz off
 * the carrier, as its page has it; CW around its 750 Hz tone; the rest
 * around the dial. */
static const int32_t F_SSB[] = { 1800, 2100, 2400, 2700, 3000, 3600, 4500, 6000 };
static const int32_t F_CW[]  = { 200, 300, 400, 500, 800, 1000 };
static const int32_t F_AM[]  = { 5000, 6000, 8000, 9000, 10000, 12000 };
static const int32_t F_FM[]  = { 8000, 10000, 12000, 16000 };
static const int32_t *FILTERS = F_SSB;
static int           N_FILTERS = (int)(sizeof F_SSB / sizeof F_SSB[0]);

static void filters_for(const char *m)
{
#define USE(a) do { FILTERS = a; N_FILTERS = (int)(sizeof a / sizeof a[0]); } while (0)
    if (m && !strcasecmp(m, "cw"))                                  USE(F_CW);
    else if (m && (!strcasecmp(m, "am") || !strcasecmp(m, "sam")))  USE(F_AM);
    else if (m && !strcasecmp(m, "nfm"))                            USE(F_FM);
    else                                                             USE(F_SSB);
#undef USE
}

/* A passband on both sides of the dial, not one: CW's is around its tone. */
static bool filter_centred(const char *m)
{
    return m && (!strcasecmp(m, "am") || !strcasecmp(m, "sam") || !strcasecmp(m, "nfm"));
}
#elif VFO_RADIO_UBERSDR
/* Its passbands, by mode: the widths UberSDR allows each (CW +-500 Hz, voice
 * up to 6 kHz, AM +-6 kHz, FM +-8 kHz). */
static const int32_t F_SSB[] = { 1800, 2100, 2400, 2700, 3000, 3600, 4200, 5000 };
static const int32_t F_CW[]  = { 100, 200, 300, 400, 500, 800, 1000 };
static const int32_t F_AM[]  = { 4000, 6000, 8000, 10000, 12000 };
static const int32_t F_FM[]  = { 10000, 12000, 16000 };
static const int32_t *FILTERS = F_SSB;
static int           N_FILTERS = (int)(sizeof F_SSB / sizeof F_SSB[0]);

static void filters_for(const char *m)
{
#define USE(a) do { FILTERS = a; N_FILTERS = (int)(sizeof a / sizeof a[0]); } while (0)
    if (m && !strncasecmp(m, "cw", 2))                          USE(F_CW);
    else if (m && (!strcasecmp(m, "am") || !strcasecmp(m, "sam"))) USE(F_AM);
    else if (m && (!strcasecmp(m, "fm") || !strcasecmp(m, "nfm"))) USE(F_FM);
    else                                                         USE(F_SSB);
#undef USE
}

/* A passband on both sides of the carrier, not one. */
static bool filter_centred(const char *m)
{
    return m && (!strncasecmp(m, "cw", 2) || !strcasecmp(m, "am") || !strcasecmp(m, "sam") ||
                 !strcasecmp(m, "fm") || !strcasecmp(m, "nfm"));
}
#else
static const int32_t FILTERS[] = { 250, 500, 700, 1000, 1500, 1800, 2100,
                                   2400, 2700, 3000, 3600, 6000 };
#define N_FILTERS ((int)(sizeof FILTERS / sizeof FILTERS[0]))
#endif
/* A radio with filter presets (the IC-705's FIL1-3) is offered those instead
 * of widths: its widths belong to each preset, set on the radio. */
#define N_PRESETS 3
static bool s_edit_presets;
#if !OWN_BANDS
/* An OpenWebRX's bands are its own (ui_set_bands). */
static const struct { const char *name; int64_t hz; } BANDS[] = {
    { "160m",  1840000 }, { "80m",   3700000 }, { "60m",   5355000 },
    { "40m",   7100000 }, { "30m",  10130000 }, { "20m",  14100000 },
    { "17m",  18120000 }, { "15m",  21200000 }, { "12m",  24940000 },
    { "10m",  28400000 },
#if !VFO_RADIO_UBERSDR
    { "6m",   50200000 },               /* an UberSDR stops at 30 MHz */
#endif
#if VFO_RADIO_OPENX6X00
    /* The X6200's, receive only, where OpenX6X00 opens them (its bands 112
     * and 113): FM broadcast in wide FM, the airband in AM. */
    { "FM",  100000000 }, { "AIR", 118000000 },
#endif
#if VFO_RADIO_ICOM
    { "4m",   70200000 },               /* the IC-7300MK2's */
    { "2m",  144300000 }, { "70cm", 432200000 },
    { "23cm", 1296200000 },             /* the IC-9700's and the IC-R8600's */
    /* The IC-905's: 2400.200 is in every version's 13 cm; 3 cm needs its
     * CX-10G, and without one the radio refuses it and the dial comes back. */
    { "13cm", 2400200000LL }, { "6cm", 5760200000LL }, { "3cm", 10368200000LL },
#endif
};
#endif
#define NELEM(a) ((int)(sizeof (a) / sizeof (a)[0]))

/* The multiflex firmware's: after its HF and 6 m, the radio's own bands
 * beyond (ui_set_xbands) -- and the chooser's own copy of them, which holds
 * still while it is open. On every other firmware the chooser is BANDS
 * alone, as ever. */
#if VFO_RADIO_MULTIFLEX
#define XBANDS 1
EXT_RAM_BSS_ATTR static ui_xband_t s_xbands[UI_XBANDS_MAX];
EXT_RAM_BSS_ATTR static ui_xband_t s_xsnap[UI_XBANDS_MAX];
static uint8_t s_n_xbands, s_n_xsnap;
#define N_BANDS      (NELEM(BANDS) + s_n_xsnap)
#define IS_XBAND(i)  ((i) >= NELEM(BANDS))
#define XBAND(i)     (&s_xsnap[(i) - NELEM(BANDS)])
#define BAND_HZ(i)   (IS_XBAND(i) ? XBAND(i)->hz : BANDS[i].hz)
#define BAND_NAME(i) (IS_XBAND(i) ? XBAND(i)->name : BANDS[i].name)
#else
#define XBANDS 0
#define N_BANDS      NELEM(BANDS)
#define BAND_HZ(i)   (BANDS[i].hz)
#define BAND_NAME(i) (BANDS[i].name)
#endif

/* The modes the radio in use has: a receiver's own, on the icom firmware. */
static const char *const *modes(int *n)
{
#if VFO_RADIO_ICOM
    if (s_last.rx_only) { *n = NELEM(MODES_RX); return MODES_RX; }
#endif
#if VFO_RADIO_OWRX || VFO_RADIO_WEBSDR || VFO_RADIO_OPENX6X00
    if (!s_last.has_sam) { *n = NELEM(MODES_NO_SAM); return MODES_NO_SAM; }
#endif
    *n = NELEM(MODES);
    return MODES;
}

static int   s_dig_x[N_DIG];
static int   s_active_dig = 5;
static int32_t s_step_req;
static bool    s_step_tap, s_step_took_tap;  /* a digit's tap, not the face's own */

/* The digits' places: MMM.kkk.hh -- or, from 1 GHz up, MMMM.kkk.h, the
 * separators one digit along -- or, from 10 GHz, the same with "10" in a
 * first place two digits wide. Hack is monospaced: every digit has the same
 * place, its font's own advance, and keeps its width as it turns over, so
 * the gaps beside it stay put and no two digits ever touch -- Montserrat's
 * ran from 13 px (a 1) to 31 (a 4), and two 4s in the old 28 px places
 * overlapped. The widest row, from 10 GHz, is 42-317 px: clear of the
 * S-meter's ticks and, in transmit, of the microphone's ring
 * (tools/lvhost: make readout-check). */
static uint8_t s_lay;                     /* 0; 1 from 1 GHz; 2 from 10 GHz */
static int  s_underline_dig = -1;
#define DIG_PITCH 28                      /* a digit's width: Hack 46's advance */
#define DIG_SEPW  12                      /* a separator's */
static void dig_place(uint8_t lay)
{
    const int sep_a = lay ? 3 : 2, sep_b = lay ? 6 : 5;
    const int first = lay == 2 ? 2 * DIG_PITCH : DIG_PITCH;
    const int total = first + (N_DIG - 1) * DIG_PITCH + 2 * DIG_SEPW;
    int x = CX - total / 2, sep = 0;
    for (int i = 0; i < N_DIG; i++) {
        const int w = i == 0 ? first : DIG_PITCH;
        s_dig_x[i] = x + w / 2;
        lv_obj_align(s_dig[i], LV_ALIGN_CENTER, s_dig_x[i] - CX, 170 - CY);
        x += w;
        if (i == sep_a || i == sep_b) {
            lv_obj_align(s_sep[sep++], LV_ALIGN_CENTER, x + DIG_SEPW / 2 - CX, 170 - CY);
            x += DIG_SEPW;
        }
    }
    s_lay = lay;
    s_underline_dig = -1;                 /* under the same step, somewhere new */
}

static const int *dig_steps(void) { return s_lay ? DIG_STEP_GHZ : DIG_STEP; }

static bool  s_ptt_tap, s_was_tx;
static bool  s_ptt_armed;            /* a press on the slab, in receive: see touch_cb */
/* A PTT press counts only once the finger has been up this long (touch_cb).
 * A flicker is a few tens of ms; a deliberate second tap is well over this. */
#define PTT_REARM_MS 150
static uint32_t s_released_at;       /* lv_tick of the last release */
/* Hold to transmit (net_prov_ptt_hold, the configuration page): the slab
 * keys once a press has stayed PTT_HOLD_KEY_MS in place -- a swipe begun on
 * it keys nothing -- and unkeys as the finger lifts. The glass loses a finger
 * now and then for a few tens of ms, so the unkey waits PTT_REARM_MS: back
 * sooner, in place, and the over goes on. Explicit key and unkey, never a
 * toggle: a lift can only ever stop a transmission. */
#define PTT_HOLD_KEY_MS 100
/* +1 key, -1 unkey: ui_take_ptt_hold(), on the ui task -- another task than
 * this one, so the hand-over is atomic: an unkey is never lost between its
 * read and its clearing. One slot, the latest wins: a key overwritten by an
 * unkey is no transmission, and an unkey overwritten by a key (the task
 * stalled past a lift and a new 100 ms hold) still leaves the radio as the
 * finger is -- on it. */
static _Atomic int8_t s_ptt_hold_req;
static bool     s_hold_arm;          /* a slab press, keying once it has stayed */
static bool     s_hold_down;         /* ...keyed, the finger still on the slab */
static uint32_t s_hold_up;           /* tick_mark of its lift, unkeying soon; 0 none */
/* A press held on the slab opens the antennas, where the radio has a choice
 * of them (pressing_cb): long enough to be no tap, short enough not to keep
 * the finger waiting -- and a press held that long keys nothing, whatever
 * comes of it. A tap is still the PTT. But the glass loses a finger now and
 * then, for 35 to 130 ms (the CST816, in the knob's logs), and the release
 * it makes then is like a tap's. So where a hold has the antennas, every
 * release on the slab waits: it keys once the finger has stayed off
 * PTT_REARM_MS (slab_cb), and a finger back sooner, in place, is the same
 * press going on (touch_cb) -- a hold must never key by accident. The price
 * is a tap keying that much after the lift, and two taps closer than that
 * being one press. A radio with no antennas to choose keys as the finger
 * lifts, as ever. */
#define ANT_HOLD_MS  500
static bool          s_press_ant;    /* this slab press may open the antennas */
static uint32_t      s_slab_at;      /* ...and when, and where, it began */
static lv_point_t    s_slab_pt;
static uint32_t      s_slab_wait;    /* a release, waiting to be a tap: when; 0 none */
static bool          s_slab_wait_key;/* ...and keying if it is */
static bool          s_slab_finger;  /* the antennas came up under a finger still down */
static bool          s_press_tcm;    /* TailChaser: a press on the slab, towards its menu */
static volatile bool s_slab_hold;    /* the antennas came up under it: the buzz is owed */
RADIO_ONLY static float s_meter_disp = -127.0f;
static lv_display_t *s_disp;
static bool screen_hidden(void);
static void saver_cb(lv_timer_t *t);
/* The panel is mounted upside down relative to the USB-C port: with the cable
 * at the top, the image needs 180 degrees. Software rotation, because this
 * panel honours MADCTL MX but not MY so the controller cannot do a full turn.
 * Applied through esp_lvgl_port, which rotates TOUCH with it. A mount with
 * the cable at the bottom (ui_set_turned, GitHub #15) needs none, and the
 * port then copies no flush to turn it. */
#define UI_ROT_DEFAULT 2               /* 2 = 180 degrees */
static uint8_t s_rot = UI_ROT_DEFAULT;
static const lv_display_rotation_t ROT[4] = {
    LV_DISPLAY_ROTATION_0,   LV_DISPLAY_ROTATION_90,
    LV_DISPLAY_ROTATION_180, LV_DISPLAY_ROTATION_270,
};

/* Green below S7, amber approaching S9, red at S9 and above.
 *
 * The theme's own bar gradient only reaches red at 95% of full scale, which on
 * an S-meter is about S9+53 -- so a genuinely strong signal still showed green.
 * An operator reads "over S9" as the meaningful threshold, so that is where the
 * colour changes. */
/* LVGL's built-in snprintf does NOT handle %f unless LV_SPRINTF_USE_FLOAT is
 * enabled, and silently emits a literal "f" instead -- which is exactly how
 * "SWR 11.5" reached the glass as "SWR f". Format fixed-point by hand rather
 * than depend on a config flag, and keep float printf out of the binary. */
static void fmt1(char *out, size_t n, const char *pre, float v, const char *suf)
{
    if (v < 0) v = 0;
    int t = (int)(v * 10.0f + 0.5f);
    snprintf(out, n, "%s%d.%d%s", pre, t / 10, t % 10, suf);
}

/* S0 = -127 dBm, S9 = -73, S9+60 = -13, and S9 sits at 60% of the scale --
 * matching AetherSDR's own s-meter-v1.json. A linear ring would look wrong
 * next to the desktop. */
#if OWRX_FACE
/* An OpenWebRX's meter: its own dB, on the scale its page draws it on -- its
 * waterfall's levels, 20 dB beyond each end (ui_state_t.meter_lo, _hi) --
 * evenly, as there. Built on the usual -108..0, which places each colour
 * and tick at its share of the arc; the bar follows the receiver's own. */
static float s_m_lo = -108.0f, s_m_hi = 0.0f;
#define OWRX_LO (-108.0f)
#define OWRX_SPAN 108.0f
#endif
static float smeter_frac(float dbm)
{
#if SVX_LOOK && !TC_FACE
    /* The reflector face's arc is the audio level: -60 to 0 dBFS, evenly. */
    if (dbm < -60.0f) dbm = -60.0f;
    if (dbm > 0.0f)   dbm = 0.0f;
    return (dbm + 60.0f) / 60.0f;
#elif OWRX_FACE
    const float f = (dbm - s_m_lo) / (s_m_hi - s_m_lo);
    return f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
#else
    if (dbm < -127.0f) dbm = -127.0f;
    if (dbm > -13.0f)  dbm = -13.0f;
    return (dbm <= -73.0f) ? 0.6f * (dbm + 127.0f) / 54.0f
                           : 0.6f + 0.4f * (dbm + 73.0f) / 60.0f;
#endif
}

RADIO_ONLY static void smeter_text(float dbm, char *out, size_t n)
{
    if (dbm >= -73.0f) snprintf(out, n, "S9+%d", (int)((dbm + 73.0f) / 10.0f) * 10);
    else {
        int s = (int)((dbm + 127.0f) / 6.0f);
        if (s < 0) s = 0;
        if (s > 9) s = 9;
        snprintf(out, n, "S%d", s);
    }
}

RADIO_ONLY static const char *band_of(int64_t hz)
{
    const int64_t m = hz / 1000;
    if (m >= 1810   && m <= 2000)   return "160m";
    if (m >= 3500   && m <= 3800)   return "80m";
    if (m >= 5351   && m <= 5367)   return "60m";
    if (m >= 7000   && m <= 7200)   return "40m";
    if (m >= 10100  && m <= 10150)  return "30m";
    if (m >= 14000  && m <= 14350)  return "20m";
    if (m >= 18068  && m <= 18168)  return "17m";
    if (m >= 21000  && m <= 21450)  return "15m";
    if (m >= 24890  && m <= 24990)  return "12m";
    if (m >= 28000  && m <= 29700)  return "10m";
    if (m >= 50000  && m <= 54000)  return "6m";
#if VFO_RADIO_ICOM
    if (m >= 70000  && m <= 70500)  return "4m";        /* the IC-7300MK2's */
#endif
    if (m >= 144000 && m <= 148000) return "2m";
    if (m >= 430000 && m <= 440000) return "70cm";
    if (m >= 1240000 && m <= 1300000) return "23cm";     /* the IC-R8600's */
    if (m >= 2300000 && m <= 2450000) return "13cm";
    if (m >= 5650000 && m <= 5925000) return "6cm";
    if (m >= 10000000 && m <= 10500000) return "3cm";
    return "--";
}

/* Upper case for the glass: modes and AGC settings arrive as "usb", "mid". */
static void upcase(const char *in, char *out, size_t n)
{
    size_t i = 0;
    for (; in && in[i] && i + 1 < n; i++)
        out[i] = (in[i] >= 'a' && in[i] <= 'z') ? (char)(in[i] - 32) : in[i];
    out[i] = 0;
}

/* The gain as the radio puts it: the IC-705's preamp is OFF, 1 or 2 -- or ON
 * where it has only the one -- and AetherSDR's RF gain is in dB. */
static void gain_text(int g, int gmax, char *out, size_t n)
{
#if VFO_RADIO_ICOM
    if (g <= 0)         snprintf(out, n, "OFF");
    else if (gmax <= 1) snprintf(out, n, "ON");
    else                snprintf(out, n, "%d", g);
#else
    (void)gmax;
    if (g) snprintf(out, n, "%+d dB", g);
    else   snprintf(out, n, "0 dB");
#endif
}

/* The gain's name where its steps have one (the ubersdr firmware's filter). */
static void gain_label(const ui_state_t *st, int g, char *out, size_t n)
{
    if (st->n_gain_names && g >= 0 && g < st->n_gain_names) snprintf(out, n, "%s", st->gain_names[g]);
    else                                                    gain_text(g, st->gain_max, out, n);
}

/* 145.6375, 438.625: MHz to the 100 Hz digit, which FM channels need and
 * nothing finer. */
static void mhz_text(int64_t hz, char *out, size_t n)
{
    if (hz < 0) hz = 0;
    const long mhz = (long)(hz / 1000000), khz = (long)(hz / 1000 % 1000);
    const int  d   = (int)(hz % 1000 / 100);
    if (d) snprintf(out, n, "%ld.%03ld%d", mhz, khz, d);
    else   snprintf(out, n, "%ld.%03ld", mhz, khz);
}

/* A repeater's shift as it is usually said: -0.6, +7.6, -1.25. */
static void shift_text(int8_t dup, int32_t hz, char *out, size_t n)
{
    if (!dup) { out[0] = 0; return; }
    const long khz = (long)(hz / 1000) % 100000;
    char frac[12];
    snprintf(frac, sizeof frac, "%03ld", khz % 1000);
    for (int i = 2; i > 0 && frac[i] == '0'; i--) frac[i] = 0;
    snprintf(out, n, "%c%ld.%s", dup < 0 ? '-' : '+', khz / 1000, frac);
}

/* What the memory face says: a channel, or why there is none yet. */
RADIO_ONLY static void mem_texts(const ui_state_t *st, char *big, size_t nb, char *small, size_t ns)
{
    /* The IC-9700's group is the band it is on: named so. A FlexRadio's
     * memories are one list, the radio's. */
    if (st->mem_state == UI_MEM_READING) {
        snprintf(big, nb, "MEMORIES");
        if (st->mem_all)       snprintf(small, ns, "reading them");
        else if (st->mem_band) snprintf(small, ns, "reading the %s ones", band_of(st->freq_hz));
        else                   snprintf(small, ns, "reading group %02u", (unsigned)st->mem_group);
        return;
    }
    if (st->mem_state == UI_MEM_EMPTY) {
        snprintf(big, nb, "NO MEMORIES");
        if (st->mem_all)       snprintf(small, ns, "on the radio");
        else if (st->mem_band) snprintf(small, ns, "on %s", band_of(st->freq_hz));
        else                   snprintf(small, ns, "in group %02u", (unsigned)st->mem_group);
        return;
    }
    char f[24], sh[32] = "", tn[16] = "", t[24];
    mhz_text(st->freq_hz, f, sizeof f);
    shift_text(st->mem_duplex, st->mem_offset_hz, t, sizeof t);
    if (t[0]) snprintf(sh, sizeof sh, "  %s", t);
    if (st->mem_tone_dhz)
        snprintf(tn, sizeof tn, "  T%u.%u", st->mem_tone_dhz / 10u, st->mem_tone_dhz % 10u);
    if (st->mem_name[0]) {
        snprintf(big, nb, "%s", st->mem_name);
        snprintf(small, ns, "M%02u  %s%s%s", (unsigned)st->mem_ch, f, sh, tn);
    } else {                          /* no name: the frequency is the headline */
        snprintf(big, nb, "%s", f);
        snprintf(small, ns, "M%02u%s%s", (unsigned)st->mem_ch, sh, tn);
    }
}

/* --- field editors -------------------------------------------------------- */

/* The antenna editor's choices: each antenna, then each again with the RX ANT
 * input -- ANT1, ANT2, ANT1+RX, ANT2+RX on an IC-7610. */
static int ant_choices(const ui_state_t *st)
{
    return st->n_ant * (st->has_rx_ant ? 2 : 1);
}

static int ant_index(const ui_state_t *st)
{
    return st->ant + (st->ant_rx ? st->n_ant : 0);
}

/* The `i`th name of a comma-separated list, as a radio that names its
 * antennas gives them ("ANT1,ANT2,RX_A"): false past its end. */
static bool list_item(const char *list, int i, char *out, size_t cap)
{
    out[0] = 0;
    for (const char *p = list; *p; ) {
        const size_t l = strcspn(p, ",");
        if (l && i-- == 0) {
            snprintf(out, cap, "%.*s", (int)l, p);
            return true;
        }
        p += l;
        if (*p) p++;
    }
    return false;
}

/* The antenna at `idx` in the editor: by the radio's own name -- the
 * FlexRadio's RX_A, XVTA -- or ANT1 to ANTn, each also with the RX ANT input
 * where the radio has one. */
static void ant_text(int idx, char *out, size_t cap)
{
    if (list_item(s_last.ant_names, idx, out, cap)) return;
    const int n = s_last.n_ant ? s_last.n_ant : 1;
    snprintf(out, cap, "ANT%d%s", idx % n + 1, idx >= n ? "+RX" : "");
}

#if PHONE_FACE
/* A call in the history, under its name: which way, how long, how long ago --
 * "in 2:47  -  3 h ago", "missed  -  12 min ago". */
static void call_line(const ui_call_t *c, char *out, size_t cap)
{
    static const char *KIND[] = { "out", "in", "missed", "declined" };
    if (!c) {
        snprintf(out, cap, "calls in and out land here");
        return;
    }
    char dur[12] = "", age[24] = "";    /* age: wide enough for the PC's 64-bit long too */
    if (c->secs) snprintf(dur, sizeof dur, " %u:%02u", (unsigned)(c->secs / 60), (unsigned)(c->secs % 60));
    const time_t now = time(NULL);
    if (c->when && now > 1700000000 && now >= (time_t)c->when) {
        const unsigned long d = (unsigned long)(now - (time_t)c->when);
        if (d < 60)         snprintf(age, sizeof age, "just now");
        else if (d < 3600)  snprintf(age, sizeof age, "%lu min ago", d / 60);
        else if (d < 86400) snprintf(age, sizeof age, "%lu h ago", d / 3600);
        else                snprintf(age, sizeof age, "%lu d ago", d / 86400);
    }
    snprintf(out, cap, "%s%s%s%s", KIND[c->kind & 3], dur, age[0] ? "  -  " : "", age);
}
#endif

/* On a Kiwi's face one receiver is never in both ears: in either ear's
 * chooser, the receiver the other ear has is shown dimmed and named so, and
 * a tap on it is refused (app_main's triple click). The right ear's choice
 * may be the left ear's own receiver -- a list saved under both: the left
 * ear plays it, and the right waits, so it is the left ear's, not dimmed in
 * its chooser. */
static bool other_ear(void)
{
    if (!KIWI_FACE) return false;
    if (s_edit == ED_RXSRC) return s_edit_idx > 0 && s_edit_idx - 1 == s_last.radio_sel;
    if (s_edit == ED_RADIO) return s_edit_idx == s_last.rxsrc && s_last.rxsrc != s_last.radio_sel;
    return false;
}

RADIO_ONLY static const char *step_name(int32_t hz);

/* Analog FM or AM (not DV, not WFM) from 27 MHz up, on a
 * frequency's own digits: where a channel step may be chosen (GitHub #34). */
RADIO_ONLY static bool chan_zone(const ui_state_t *st)
{
    return st->link_ok && st->mem_state == UI_MEM_OFF && tune_chan_mode(st->mode) &&
           st->freq_hz >= TUNE_CHAN_FROM_HZ;
}

static void edit_render(void)
{
    if (s_edit == ED_NONE) {
        lv_obj_add_flag(s_edit_panel, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_obj_remove_flag(s_edit_panel, LV_OBJ_FLAG_HIDDEN);

    char v[24];
    const char *title = "";
    lv_color_t vcolor = C_ACCENT_HI;
    switch (s_edit) {
    case ED_BAND:
        title = "BAND";
#if OWN_BANDS
        /* The receiver's own bands, by its names: one asked for too soon
         * after the last, or with no link, greyed. */
        if (!s_n_osnap) {
            snprintf(v, sizeof v, "NONE YET");
            vcolor = C_DISABLED;
            break;
        }
        {
            static char t[24];
            snprintf(t, sizeof t, "BAND %u / %u", (unsigned)(s_edit_idx + 1) % 100u, (unsigned)s_n_osnap);
            title = t;
        }
        snprintf(v, sizeof v, "%s", s_oband_snap[s_edit_idx].name);
        if (s_edit_idx != s_last.band_sel && (s_last.band_wait_s || !s_last.link_ok)) vcolor = C_DISABLED;
#else
        snprintf(v, sizeof v, "%s", BAND_NAME(s_edit_idx));
#endif
        break;
    case ED_MODE:
        title = "MODE";
        { int n; upcase(modes(&n)[s_edit_idx], v, 8); }
        break;
    case ED_FILTER:
        title = "FILTER";
        if (s_edit_presets) snprintf(v, sizeof v, "FIL%d", s_edit_idx + 1);
        else                snprintf(v, sizeof v, "%ld Hz", (long)FILTERS[s_edit_idx]);
        break;
    case ED_AGC:
        title = "AGC";
        upcase(AGCS[s_edit_idx], v, sizeof v);
        break;
    case ED_GAIN:
        title = s_last.n_gain_names ? "NOISE FILTER" : GAIN_CAPTION;
        gain_label(&s_last, s_edit_gain, v, sizeof v);
        break;
    case ED_GROUP:
        title = "MEMORY GROUP";
        snprintf(v, sizeof v, "%02d", s_edit_idx);
        break;
    case ED_RIT:
        title = "RIT";
        snprintf(v, sizeof v, "%+ld Hz", (long)s_edit_rit);
        break;
    case ED_VOL:
        title = "VOLUME";
        snprintf(v, sizeof v, "%d", s_volume);
        s_vol_drawn = s_volume;
        break;
    case ED_MIC:
        title = s_last.headset ? "HEADSET MIC" : "MIC GAIN";
        snprintf(v, sizeof v, "%d", s_micgain);
        break;
    case ED_RX:
        title = "VFO";
        snprintf(v, sizeof v, "%s", s_edit_idx ? "SUB" : "MAIN");
        break;
    case ED_MENU: {
        const uint8_t a = s_menu[s_edit_idx];
        title = act_dsp(a) ? "DSP" : "MENU";
        if (act_block(a)) {
            /* TailChaser: the repeater it is for, and how the block stands --
             * green open, red blocked, as the row's RX and TX. */
            const bool on = s_menu_lit >> a & 1;
            title = s_last.tg_name[0] ? s_last.tg_name : "REPEATER";
            snprintf(v, sizeof v, "%s %s", a == UI_ACT_BLOCK_RX ? "RX" : "TX", on ? "BLOCKED" : "OPEN");
            vcolor = on ? C_DANGER : C_GREEN;
            break;
        }
        /* The switches -- the tuner's memories, the DSP -- light when they
         * are on, as SmartSDR's buttons do, and are dimmed when off; a tap
         * turns them the other way. */
        snprintf(v, sizeof v, "%s", ui_act_name(a));
        vcolor = act_switch(a) && !(s_menu_lit >> a & 1) ? C_DISABLED : C_ACCENT_HI;
        break;
    }
    case ED_CHOICE:
        title = s_ch_title[s_edit_idx];
        snprintf(v, sizeof v, "%s", s_ch_name[s_edit_idx]);
        break;
    case ED_ANT:
        /* The receive antenna, where the transmit one is chosen apart (the
         * FlexRadio's slice); else the antenna, both ways (the Icoms). */
        title = s_last.n_tx_ant || s_last.ant_names[0] ? "RX ANT" : "ANTENNA";
        ant_text(s_edit_idx, v, sizeof v);
        break;
    case ED_TXANT:
        title = "TX ANT";
        if (!list_item(s_last.tx_ant_names, s_edit_idx, v, sizeof v)) snprintf(v, sizeof v, "--");
        break;
    case ED_CHSTEP:
        /* FM and AM's channel step (GitHub #34): OFF, the digits' decades
         * as in SSB; else the step, 5 kHz to 50. */
        title = "FM/AM STEP";
        if (!s_edit_idx) snprintf(v, sizeof v, "OFF");
        else             snprintf(v, sizeof v, "%s", step_name(TUNE_CHAN_STEPS[s_edit_idx - 1]));
        break;
    case ED_RFGAIN:
        title = "RF GAIN";
        snprintf(v, sizeof v, "%d%%", s_edit_pct);
        break;
    case ED_POWER:
        title = "POWER";
        /* In watts where the radio's full scale is known: the IC-7610's
         * 100 W, the IC-705's 10 W. */
        if (s_last.max_w) snprintf(v, sizeof v, "%d W", (s_edit_pct * s_last.max_w + 50) / 100);
        else              snprintf(v, sizeof v, "%d%%", s_edit_pct);
        break;
    case ED_TUNER:
        title = "TUNER";
        snprintf(v, sizeof v, "%s", s_edit_idx ? "ON" : "OFF");
        vcolor = s_edit_idx ? C_ACCENT_HI : C_DISABLED;
        break;
    case ED_SQUELCH:
        title = "SQUELCH";
#if OWRX_FACE
        /* On its meter's scale, in its dB, as its page's slider has it. */
        if (s_edit_pct) snprintf(v, sizeof v, "%d dB", (int)lroundf(s_m_lo + (s_m_hi - s_m_lo) * s_edit_pct / 100.0f));
#elif WSDR_FACE
        /* The site's own squelch: on its modulation, on or off. */
        if (s_edit_pct) snprintf(v, sizeof v, "ON");
#else
        if (s_edit_pct) snprintf(v, sizeof v, "%d%%", s_edit_pct);
#endif
        else            snprintf(v, sizeof v, "OPEN");
        break;
    case ED_RXSRC:
        /* A Kiwi's second receiver plays in the right ear: OFF, or one of
         * the same receivers -- the left ear's dimmed, its tap refused. */
        title = KIWI_FACE ? "RIGHT EAR" : "RX";
        snprintf(v, sizeof v, "%s", s_edit_idx ? s_last.sdr_name[s_edit_idx - 1] : KIWI_FACE ? "OFF" : "LOCAL");
        if (other_ear()) vcolor = C_DISABLED;
        break;
    case ED_RADIO:
        title = NAMED_RX ? "RECEIVER" : "RADIO";
        snprintf(v, sizeof v, "%s", s_last.radio_name[s_edit_idx]);
        if (other_ear()) vcolor = C_DISABLED;
        break;
    case ED_VM:
        /* Icom's own name for it: the V/M key. */
        title = "V/M";
        snprintf(v, sizeof v, "%s", s_edit_idx ? "MEMORY" : "VFO");
        break;
    case ED_BALANCE:
        title = "BALANCE";
        /* 0: the radio left and the SDR right; towards an end, that one alone
         * -- on a receiver's face, the UberSDR left and a KiwiSDR right; on
         * a Kiwi's, its two ears. */
        if (s_edit_bal <= -100)     snprintf(v, sizeof v, "%s", KIWI_FACE ? "LEFT" : UBER_FACE ? "UBER" : "RADIO");
        else if (s_edit_bal >= 100) snprintf(v, sizeof v, "%s", KIWI_FACE ? "RIGHT" : UBER_FACE ? "KIWI" : "SDR");
        else if (s_edit_bal == 0)   snprintf(v, sizeof v, "L | R");
        else if (s_edit_bal < 0)    snprintf(v, sizeof v, LV_SYMBOL_LEFT " %d", -s_edit_bal);
        else                        snprintf(v, sizeof v, "%d " LV_SYMBOL_RIGHT, s_edit_bal);
        break;
    case ED_SPOT: {
        static char t[24];
        char l2[56];
        snprintf(t, sizeof t, "SPOT %d / %d", s_edit_idx + 1, (int)s_nsnap);
        title = t;
        spot_lines(&s_spot_snap[s_edit_idx], v, sizeof v, l2, sizeof l2);
        break;
    }
    case ED_CALLS: {
#if PHONE_FACE
        static char t[32];
        if (!s_ncalls) {
            title = "CALLS";
            snprintf(v, sizeof v, "NONE YET");
            vcolor = C_DISABLED;
            break;
        }
        const ui_call_t *c = &s_calls[s_edit_idx];
        snprintf(t, sizeof t, "CALLS %d / %d", s_edit_idx + 1, (int)s_ncalls);
        title = t;
        snprintf(v, sizeof v, "%s", c->name[0] ? c->name : c->number);
        if (c->kind == UI_CALL_MISSED) vcolor = C_DANGER;
#endif
        break;
    }
    case ED_SSTV:
        title = "SSTV";
        if (s_last.n_sstv > 0) snprintf(v, sizeof v, "%d PICTURES", s_last.n_sstv);
        else                   snprintf(v, sizeof v, "NONE YET");
        vcolor = s_last.n_sstv > 0 ? C_ACCENT_HI : C_DISABLED;
        break;
    default: return;
    }
    lv_label_set_text(s_edit_title, title);
    if (s_edit == ED_CHOICE && s_ch_beta[s_edit_idx]) lv_obj_remove_flag(s_edit_stamp, LV_OBJ_FLAG_HIDDEN);
    else                                              lv_obj_add_flag(s_edit_stamp, LV_OBJ_FLAG_HIDDEN);
    /* A station's name wants more room than a mode or a width: a wider panel
     * for the lists of names, the same one all through a list, and a smaller
     * font -- and a name too long even so steps down again, or is cut with
     * dots, never at the panel's edge (fit_text.h). */
    const bool names = s_edit == ED_CHOICE || s_edit == ED_RADIO || s_edit == ED_RXSRC ||
                       s_edit == ED_SPOT || s_edit == ED_SSTV || s_edit == ED_CALLS ||
                       (OWN_BANDS && s_edit == ED_BAND);
    const int32_t pw = names ? EDIT_W_NAME : EDIT_W;
    lv_obj_set_width(s_edit_panel, pw);
    fit_text(s_edit_value, v,
             (names && !(s_edit == ED_RXSRC && !s_edit_idx)) || s_edit == ED_VM
             ? &lv_font_montserrat_28 : &lv_font_montserrat_48, EDIT_ROOM(pw));
    lv_obj_set_style_text_color(s_edit_value, vcolor, 0);
    /* The radio chooser says how each is reached: directly, or through a
     * service -- the same FlexRadio can be both. */
    if (s_edit == ED_RADIO) {
        char h[40];
        /* A receiver is reached however its address says: nothing to add --
         * a Kiwi's only one is chosen again. */
        if (other_ear()) snprintf(h, sizeof h, "in the right ear");
        else if (RX_FACE) snprintf(h, sizeof h, "%s", NAMED_RX && s_last.n_radios == 1 ? "tap to choose it again"
                                                                                       : "tap to switch");
        else              snprintf(h, sizeof h, "%s  -  tap to switch",
                                   s_edit_idx < s_last.n_radios_direct ? "LAN" : s_last.radio_via);
        lv_label_set_text(s_edit_hint, h);
    } else if (other_ear()) {
        lv_label_set_text(s_edit_hint, "in the left ear");
#if OWN_BANDS
    } else if (s_edit == ED_BAND) {
        /* Its SDR and where it is, then what a tap does: the one it is on;
         * not yet; every other listener moved too. */
        char h[80], tail[24];
        const ui_band_t *b = s_n_osnap ? &s_oband_snap[s_edit_idx] : NULL;
        const int more = s_last.users > 1 ? s_last.users - 1 : 0;
        if (!b)                                 snprintf(tail, sizeof tail, "it has said none");
        else if (s_edit_idx == s_last.band_sel) snprintf(tail, sizeof tail, "in use");
        else if (!s_last.link_ok)               snprintf(tail, sizeof tail, "not connected");
        else if (s_last.band_wait_s)            snprintf(tail, sizeof tail, "in %u s", (unsigned)s_last.band_wait_s);
        else if (more)                          snprintf(tail, sizeof tail, "moves %d more", more);
        else                                    snprintf(tail, sizeof tail, "tap to switch");
        /* Its SDR, its range and the tail, as many as the panel has room
         * for: the SDR goes first, then the range. */
        for (int k = 0; k < 3; k++) {
            const char *sdr = b && k == 0 ? b->sdr : "", *rng = b && k < 2 ? b->range : "";
            snprintf(h, sizeof h, "%s%s%s%s%s", sdr, sdr[0] && rng[0] ? "  " : "", rng,
                     sdr[0] || rng[0] ? "  -  " : "", tail);
            lv_point_t sz;
            lv_text_get_size(&sz, h, &lv_font_montserrat_14, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
            if (sz.x <= EDIT_ROOM(EDIT_W_NAME) - 8) break;
        }
        lv_label_set_text(s_edit_hint, h);
#endif
#if XBANDS
    } else if (s_edit == ED_BAND && IS_XBAND(s_edit_idx)) {
        /* Where it lands, and that the knob listens there only; one on the
         * frequency of another, that the radio picks between them -- as
         * long as the panel has room for. */
        const ui_xband_t *b = XBAND(s_edit_idx);
        char f[24], h[64];
        snprintf(f, sizeof f, "%lld.%03lld", (long long)(b->hz / 1000000), (long long)(b->hz / 1000 % 1000));
        for (int k = 0; k < 4; k++) {
            if (!(b->flags & UI_XBAND_SHARED))
                snprintf(h, sizeof h, k ? "%s  -  listen only" : "%s MHz  -  listen only", f);
            else if (k == 0) snprintf(h, sizeof h, "%s MHz  -  the radio picks, listen only", f);
            else if (k == 1) snprintf(h, sizeof h, "%s  -  the radio picks, listen only", f);
            else             snprintf(h, sizeof h, "%s  -  radio picks, listen only", f);
            lv_point_t sz;
            lv_text_get_size(&sz, h, &lv_font_montserrat_14, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
            if (sz.x <= EDIT_ROOM(EDIT_W) - 8) break;
        }
        lv_label_set_text(s_edit_hint, h);
#endif
    } else if (s_edit == ED_SPOT) {
        /* Where, in what, and what it is: 14.205.0 USB  DX 4m */
        char l1[24], h[56];
        spot_lines(&s_spot_snap[s_edit_idx], l1, sizeof l1, h, sizeof h);
        lv_label_set_text(s_edit_hint, h);
#if PHONE_FACE
    } else if (s_edit == ED_CALLS) {
        char h[56];
        call_line(s_ncalls ? &s_calls[s_edit_idx] : NULL, h, sizeof h);
        lv_label_set_text(s_edit_hint, h);
#endif
    } else if (s_edit == ED_SSTV) {
        lv_label_set_text(s_edit_hint, s_last.n_sstv > 0 ? "tap to look  -  the knob turns them"
                                                         : "the receiver's gallery is empty");
    } else if (strcmp(lv_label_get_text(s_edit_hint), "turn to choose  -  tap to accept")) {
        lv_label_set_text(s_edit_hint, "turn to choose  -  tap to accept");
    }
}

static int index_of_mode(const char *m)
{
    int n;
    const char *const *ms = modes(&n);
    for (int i = 0; i < n; i++)
        if (m && strcasecmp(ms[i], m) == 0) return i;
    return 0;
}

static int index_of_agc(const char *a)
{
    for (int i = 0; i < NELEM(AGCS); i++)
        if (a && strcasecmp(AGCS[i], a) == 0) return i;
    return 0;
}

static int nearest_filter(int32_t w)
{
    int best = 0;
    int32_t bd = 1 << 30;
    for (int i = 0; i < N_FILTERS; i++) {
        int32_t d = FILTERS[i] - w; if (d < 0) d = -d;
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

#if !OWN_BANDS
/* A band the radio tunes: all of them, until it has said where it tunes --
 * and on the multiflex firmware each the radio said it has. */
static bool band_ok(int i)
{
#if XBANDS
    if (IS_XBAND(i)) return true;
#endif
    const int64_t hz = BANDS[i].hz;
    /* 4 m for the IC-7300MK2, whose top is 74.8 MHz, and the bands from 2 GHz
     * for the IC-905, which reaches 10 GHz: the IC-705 and the IC-R8600 tune
     * there too, and their lists stay as they were. */
    if (hz > 60000000 && hz < 100000000 && !(s_last.f_max > 0 && s_last.f_max < 100000000))
        return false;
    if (hz >= 2000000000LL && !(s_last.f_max > 3000000000LL)) return false;
    return (!s_last.f_min || hz >= s_last.f_min) &&
           (!s_last.f_max || hz <= s_last.f_max);
}

static int nearest_band(int64_t hz)
{
    int best = 0;
    int64_t bd = (int64_t)1 << 62;
#if XBANDS
    /* On a transverter: its own entry, by name. On none: the nearest of
     * the radio's own bands -- never a transverter's. */
    const char *on = s_last.band_name;
    for (int i = NELEM(BANDS); on[0] && i < N_BANDS; i++)
        if (!strcmp(XBAND(i)->name, on)) return i;
#endif
    for (int i = 0; i < N_BANDS; i++) {
        if (!band_ok(i)) continue;
#if XBANDS
        if (IS_XBAND(i) && !s_last.band_name[0] && !(XBAND(i)->flags & UI_XBAND_OWN)) continue;
#endif
        int64_t d = BAND_HZ(i) - hz; if (d < 0) d = -d;
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}
#endif

static void netinfo_show(bool on);

static void edit_open(edit_t what, const ui_state_t *st)
{
    s_edit = what;
    s_edit_auto = false;
    /* The slab's antennas go on to the transmit antenna, and end there. */
    if (what != ED_TXANT) s_ant_slab = false;
    netinfo_show(false);                  /* it would peek out from behind */
    /* ...and a warning -- NO LINK, with the radio in use switched off --
     * would cover it: it waits until the editor closes. */
    if (s_warn_panel) lv_obj_add_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_edit_panel);
    switch (what) {
#if OWN_BANDS
    case ED_BAND:
        /* The receiver's bands, held still while the chooser is open, on
         * the one it is on. */
        memcpy(s_oband_snap, s_obands, sizeof s_obands[0] * s_n_obands);
        s_n_osnap  = s_n_obands;
        s_edit_n   = s_n_osnap;
        s_edit_idx = st->band_sel >= 0 && st->band_sel < s_n_osnap ? st->band_sel : 0;
        break;
#else
    case ED_BAND:
#if XBANDS
        memcpy(s_xsnap, s_xbands, sizeof s_xbands[0] * s_n_xbands);
        s_n_xsnap = s_n_xbands;
#endif
        s_edit_idx = nearest_band(st->freq_hz);
        break;
#endif
    case ED_MODE:   s_edit_idx = index_of_mode(st->mode);   break;
    case ED_FILTER:
#if VFO_RADIO_UBERSDR || VFO_RADIO_KIWI || VFO_RADIO_OWRX || VFO_RADIO_WEBSDR
        filters_for(st->mode);
#endif
        s_edit_presets = st->filter_no != 0;
        if (s_edit_presets) {
            s_edit_idx = st->filter_no - 1;
            break;
        }
        s_edit_idx = nearest_filter(st->filt_hi - st->filt_lo);
        /* Remember which side of the carrier this mode uses. Applying a
         * positive passband to LSB mutes the radio, which reads as a hardware
         * fault rather than a filter setting. */
        s_edit_lsb = (st->filt_hi <= 0) ||
                     (st->mode && (strcasecmp(st->mode, "lsb") == 0 ||
                                   strcasecmp(st->mode, "cwr") == 0 ||
                                   strcasecmp(st->mode, "digl") == 0));
        break;
    case ED_AGC:    s_edit_idx = index_of_agc(st->agc); break;
    case ED_GROUP:  s_edit_idx = st->mem_group; break;
    case ED_GAIN:
        s_edit_gain  = st->gain;
        s_edit_gmin  = st->gain_min;
        s_edit_gmax  = st->gain_max;
        s_edit_gstep = st->gain_step > 0 ? st->gain_step : 1;
        break;
    case ED_RIT:    s_edit_rit = st->rit_hz; break;
    case ED_RX:
        s_edit_idx = st->rx;
        s_edit_n   = st->n_rx;
        break;
    case ED_ANT:
        s_edit_idx = ant_index(st);
        s_edit_n   = ant_choices(st);
        break;
    case ED_TXANT:
        s_edit_idx = st->tx_ant;
        s_edit_n   = st->n_tx_ant;
        break;
    case ED_CHSTEP:
        /* OFF, then the steps: opened on the one chosen. */
        s_edit_n   = 1 + TUNE_CHAN_N;
        s_edit_idx = 0;
        for (int i = 0; i < TUNE_CHAN_N; i++)
            if (TUNE_CHAN_STEPS[i] == st->chan_step_hz) s_edit_idx = 1 + i;
        break;
    case ED_MENU:
        s_edit_n = menu_build(st);
        /* Opened on MEM, the tuner's one item that does not transmit: TUNE
         * and the tuner are a turn away, and then a tap on the panel; the
         * DSP a turn the other way. Without a tuner, on the DSP's first. */
        s_edit_idx = 0;
        for (int i = 0; i < s_menu_n; i++)
            if (s_menu[i] == UI_ACT_MEM) s_edit_idx = i;
        s_menu_lit    = menu_lit(st);
        s_menu_tapped = 0;
        break;
    case ED_RXSRC:
        s_edit_n   = 1 + st->n_sdr;
        s_edit_idx = st->rxsrc >= 0 && st->rxsrc < st->n_sdr ? st->rxsrc + 1 : 0;
        break;
    case ED_BALANCE: s_edit_bal = st->balance; break;
    case ED_SPOT: {
        /* Opened on the spot nearest the dial. */
        memcpy(s_spot_snap, s_spots, sizeof s_spots[0] * s_nspots);
        s_nsnap    = s_nspots;
        s_edit_n   = s_nsnap;
        s_edit_idx = 0;
        int64_t best = INT64_MAX;
        for (int i = 0; i < s_nsnap; i++) {
            const int64_t d = llabs((int64_t)s_spot_snap[i].hz - st->freq_hz);
            if (d < best) { best = d; s_edit_idx = i; }
        }
        break;
    }
    case ED_RADIO:
        s_edit_n   = st->n_radios;
        s_edit_idx = st->radio_sel >= 0 && st->radio_sel < st->n_radios ? st->radio_sel : 0;
        break;
#if PHONE_FACE
    case ED_CALLS:
        s_edit_n     = s_ncalls ? s_ncalls : 1;
        s_edit_idx   = 0;
        s_calls_seen = true;
        break;
#endif
    case ED_VM:
        s_edit_n   = 2;
        s_edit_idx = st->mem_state != UI_MEM_OFF;
        break;
    case ED_RFGAIN: s_edit_pct = st->rf_gain_pct;  break;
    case ED_SQUELCH: s_edit_pct = st->squelch_pct; break;
    case ED_POWER:  s_edit_pct = st->rf_power_pct; break;
    case ED_TUNER:
        s_edit_idx = st->tuner_on ? 1 : 0;
        s_edit_n   = 2;
        break;
    default: break;
    }
    s_edit_from  = s_edit_idx;
    s_edit_moved = false;
    edit_render();
}

/* Filter, AGC, gain and RIT go to the radio as the knob turns them, and a
 * tap only closes them; volume and mic gain are the knob's own and apply as
 * they change. The rest -- band, mode, group, VFO, antenna, the menu -- act
 * on a tap on their panel, and a tap anywhere else closes them untouched. */
static bool edit_live(edit_t e)
{
    return e == ED_FILTER || e == ED_AGC || e == ED_GAIN || e == ED_RIT ||
           e == ED_VOL || e == ED_MIC || e == ED_RFGAIN || e == ED_POWER ||
           e == ED_TUNER || e == ED_SQUELCH || e == ED_BALANCE;
}

/* What the open editor's value asks of the radio, into s_commit. */
static void edit_fill(void)
{
    memset(&s_commit, 0, sizeof s_commit);
    switch (s_edit) {
    case ED_BAND:
#if OWN_BANDS
        /* Asked for -- refused by the client, with the three clicks, too
         * soon after the last. The one it is on is no change. */
        s_commit.have_band = s_n_osnap > 0 && s_edit_idx != s_last.band_sel;
        s_commit.band      = (uint8_t)s_edit_idx;
#else
        s_commit.have_freq = true;
        s_commit.freq_hz   = BAND_HZ(s_edit_idx);
#endif
        break;
    case ED_MODE:
        s_commit.have_mode = true;
        { int n; strlcpy(s_commit.mode, modes(&n)[s_edit_idx], sizeof s_commit.mode); }
        break;
    case ED_FILTER: {
        if (s_edit_presets) {
            s_commit.have_filter_no = true;
            s_commit.filter_no = (uint8_t)(s_edit_idx + 1);
            break;
        }
        s_commit.have_filter = true;
        int32_t w = FILTERS[s_edit_idx];
#if VFO_RADIO_UBERSDR
        /* UberSDR's edges: 50 Hz off the carrier for a sideband, as its own
         * defaults are, and centred on it for everything else. */
        if (filter_centred(s_last.mode)) { s_commit.filt_lo = -w / 2; s_commit.filt_hi = w / 2; }
        else if (s_edit_lsb)             { s_commit.filt_lo = -w;     s_commit.filt_hi = -50; }
        else                             { s_commit.filt_lo = 50;     s_commit.filt_hi = w;   }
        break;
#elif VFO_RADIO_OWRX
        /* OpenWebRX's edges: a sideband from 300 Hz off the carrier --
         * OpenWebRX+'s 150 -- the rest around the dial. */
        {
            const int32_t off = s_last.has_sam ? 150 : 300;
            if (filter_centred(s_last.mode)) { s_commit.filt_lo = -w / 2;     s_commit.filt_hi = w / 2;  }
            else if (s_edit_lsb)             { s_commit.filt_lo = -(off + w); s_commit.filt_hi = -off;   }
            else                             { s_commit.filt_lo = off;        s_commit.filt_hi = off + w; }
        }
        break;
#elif VFO_RADIO_WEBSDR
        /* A WebSDR's edges, from the carrier it is sent: a sideband 300 Hz off
         * it, as its page's; CW around its 750 Hz tone below it; the rest
         * around it. */
        if (!strcasecmp(s_last.mode, "cw"))  { s_commit.filt_lo = -750 - w / 2; s_commit.filt_hi = -750 + w / 2; }
        else if (filter_centred(s_last.mode)) { s_commit.filt_lo = -w / 2;       s_commit.filt_hi = w / 2;        }
        else if (s_edit_lsb)                 { s_commit.filt_lo = -(300 + w);   s_commit.filt_hi = -300;         }
        else                                 { s_commit.filt_lo = 300;          s_commit.filt_hi = 300 + w;      }
        break;
#elif VFO_RADIO_KIWI
        /* The Kiwi's edges: a sideband 300 Hz off the carrier, AM's single
         * sidebands from it out, the rest around the dial. */
        if (filter_centred(s_last.mode))         { s_commit.filt_lo = -w / 2;      s_commit.filt_hi = w / 2; }
        else if (!strcasecmp(s_last.mode, "sal")) { s_commit.filt_lo = -w;          s_commit.filt_hi = 0;     }
        else if (!strcasecmp(s_last.mode, "sau")) { s_commit.filt_lo = 0;           s_commit.filt_hi = w;     }
        else if (s_edit_lsb)                     { s_commit.filt_lo = -(300 + w);  s_commit.filt_hi = -300;  }
        else                                     { s_commit.filt_lo = 300;         s_commit.filt_hi = 300 + w; }
        break;
#endif
        /* From 100 Hz off the carrier, the width chosen wide: 3000 set as
         * 100..3000 came back from the radio as 2900. */
        if (s_edit_lsb) { s_commit.filt_lo = -(100 + w); s_commit.filt_hi = -100;    }
        else            { s_commit.filt_lo = 100;        s_commit.filt_hi = 100 + w; }
        break;
    }
    case ED_AGC:
        s_commit.have_agc = true;
        strlcpy(s_commit.agc, AGCS[s_edit_idx], sizeof s_commit.agc);
        break;
    case ED_GAIN:
        s_commit.have_gain = true;
        s_commit.gain      = s_edit_gain;
        break;
    case ED_GROUP:
        s_commit.have_mem_group = true;
        s_commit.mem_group      = (uint8_t)s_edit_idx;
        break;
    case ED_RIT:
        s_commit.have_rit = true;
        s_commit.rit_hz   = s_edit_rit;
        break;
    case ED_RX:
        s_commit.have_rx = s_edit_idx != s_edit_from;
        s_commit.rx      = (uint8_t)s_edit_idx;
        break;
    case ED_MENU:
        s_commit.action = s_menu[s_edit_idx];
        break;
    case ED_RFGAIN:
        s_commit.have_rf_gain = true;
        s_commit.rf_gain_pct  = (uint8_t)s_edit_pct;
        break;
    case ED_POWER:
        s_commit.have_rf_power = true;
        s_commit.rf_power_pct  = (uint8_t)s_edit_pct;
        break;
    case ED_TUNER:
        s_commit.have_tuner = true;
        s_commit.tuner_on   = s_edit_idx == 1;
        break;
    case ED_SQUELCH:
        s_commit.have_squelch = true;
        s_commit.squelch_pct  = (uint8_t)s_edit_pct;
        break;
    case ED_RXSRC:
        s_commit.have_rxsrc = true;
        s_commit.rxsrc      = (int8_t)(s_edit_idx - 1);
        break;
    case ED_BALANCE:
        s_commit.have_balance = true;
        s_commit.balance      = (int8_t)s_edit_bal;
        break;
    case ED_RADIO:
        s_commit.have_radio = true;
        s_commit.radio      = (int8_t)s_edit_idx;
        break;
    case ED_VM:
        s_commit.have_vm = true;
        s_commit.vm_mem  = s_edit_idx == 1;
        break;
    case ED_SPOT:
        s_commit.have_spot = s_nsnap > 0;
        s_commit.spot_hz   = s_spot_snap[s_edit_idx].hz;
        strlcpy(s_commit.spot_mode, s_spot_snap[s_edit_idx].mode, sizeof s_commit.spot_mode);
        break;
    case ED_ANT: {
        /* Only when turned to: until then the editor follows the radio, and
         * a tap straight through leaves the antenna alone. */
        const int n = s_last.n_ant ? s_last.n_ant : 1;
        s_commit.have_ant = s_edit_moved;
        s_commit.ant      = (uint8_t)(s_edit_idx % n);
        s_commit.ant_rx   = s_edit_idx >= n;
        break;
    }
    case ED_TXANT:
        s_commit.have_tx_ant = s_edit_moved;
        s_commit.tx_ant      = (uint8_t)s_edit_idx;
        break;
    case ED_CHSTEP:
        /* Only when turned to: a tap straight through is no change. */
        s_commit.have_chan_step = s_edit_moved;
        s_commit.chan_step_hz   = s_edit_idx ? TUNE_CHAN_STEPS[s_edit_idx - 1] : 0;
        break;
    default: break;      /* volume and mic gain are the knob's own */
    }
}

static void edit_close(void)
{
    s_edit = ED_NONE;
    s_edit_auto = false;
    edit_render();
}

static void edit_commit(void)
{
    edit_fill();
    s_have_commit = s_edit != ED_NONE && s_edit != ED_VOL && s_edit != ED_MIC;
    edit_close();
}

/* A live editor's value, to the radio now. The ui task takes the newest
 * every 50 ms, so a fast turn is not a flood of commands. */
static void edit_publish(void)
{
    if (s_edit == ED_VOL || s_edit == ED_MIC) return;
    edit_fill();
    s_commit.live = true;
    s_have_commit = true;
}

bool ui_edit_active(void) { return s_edit != ED_NONE || s_sv_open; }

void ui_set_meters(bool on) { s_meters_on = on; }

static void edit_rotate_now(int32_t detents);

static void volume_turn_now(int32_t detents)
{
    if (!detents || !lvgl_port_lock(20)) return;
    if (s_edit == ED_NONE && !s_sv_open) {
        edit_open(ED_VOL, &s_last);
        s_edit_auto = true;
    }
    s_edit_turned = lv_tick_get();
    edit_rotate_now(detents);           /* the port lock is recursive */
    lvgl_port_unlock();
}

/* Detents from the knob's task (enc_input, priority 15), for the open editor
 * or the dial's VOLUME panel: counted here, and applied by an LVGL timer in
 * the LVGL task (detents_cb). The knob's task taking the LVGL lock itself
 * lent the LVGL task its priority 15 for up to 20 ms whenever a render was
 * under way, and the audio (priority 11, same core) waited: a 49 ms hold on
 * a turn of the volume (2026-10-02). */
static atomic_int s_edit_detents, s_vol_detents;

void ui_edit_rotate(int32_t detents)
{
    if (detents) atomic_fetch_add(&s_edit_detents, (int)detents);
}

void ui_volume_turn(int32_t detents)
{
    if (detents) atomic_fetch_add(&s_vol_detents, (int)detents);
}

#if EPI_FACE
static void beam_tick(void);
#endif
#if RADAR_FACE
static void radar_tick(void);
#endif

static void detents_cb(lv_timer_t *t)
{
    (void)t;
    const int v = atomic_exchange(&s_vol_detents, 0);
    if (v) volume_turn_now(v);
    const int e = atomic_exchange(&s_edit_detents, 0);
    if (e) edit_rotate_now(e);
#if EPI_FACE
    beam_tick();                        /* the beam's detents, and its settling */
#endif
#if RADAR_FACE
    radar_tick();                       /* the range's detents, and its settling */
#endif
}

static void edit_rotate_now(int32_t detents)
{
    if ((s_edit == ED_NONE && !s_sv_open) || !detents) return;
    if (!lvgl_port_lock(20)) return;
    if (s_edit_auto) s_edit_turned = lv_tick_get();   /* the dial's panel stays while it turns */
    /* The SSTV viewer: the next picture, or the one before. */
    if (s_sv_open) {
        int i = s_sv_idx + (detents > 0 ? 1 : -1);
        if (i >= s_last.n_sstv) i = s_last.n_sstv - 1;
        if (i < 0) i = 0;
        if (i != s_sv_idx) {
            s_sv_idx = i;
            sv_title();
        }
        lvgl_port_unlock();
        return;
    }
    switch (s_edit) {
#if OWN_BANDS
    case ED_BAND:
        s_edit_idx += detents;
        if (s_edit_idx >= s_edit_n) s_edit_idx = s_edit_n - 1;
        if (s_edit_idx < 0)         s_edit_idx = 0;
        break;
#else
    case ED_BAND:
        /* Over the bands the radio tunes, the others skipped. */
        for (int k = detents > 0 ? detents : -detents; k > 0; k--) {
            int j = s_edit_idx + (detents > 0 ? 1 : -1);
            while (j >= 0 && j < N_BANDS && !band_ok(j)) j += detents > 0 ? 1 : -1;
            if (j < 0 || j >= N_BANDS) break;
            s_edit_idx = j;
        }
        break;
#endif
    case ED_MODE:
        s_edit_idx += detents;
        if (s_edit_idx < 0) s_edit_idx = 0;
        { int n; modes(&n); if (s_edit_idx >= n) s_edit_idx = n - 1; }
        break;
    case ED_FILTER: {
        const int n = s_edit_presets ? N_PRESETS : N_FILTERS;
        s_edit_idx += detents;
        if (s_edit_idx < 0) s_edit_idx = 0;
        if (s_edit_idx >= n) s_edit_idx = n - 1;
        break;
    }
    case ED_AGC:
        s_edit_idx += detents;
        if (s_edit_idx < 0) s_edit_idx = 0;
        if (s_edit_idx >= NELEM(AGCS)) s_edit_idx = NELEM(AGCS) - 1;
        break;
    case ED_GROUP:
        s_edit_idx += detents;
        if (s_edit_idx < 0)  s_edit_idx = 0;
        if (s_edit_idx > 99) s_edit_idx = 99;
        break;
    case ED_RFGAIN:
    case ED_POWER:
    case ED_SQUELCH:
#if WSDR_FACE
        if (s_edit == ED_SQUELCH) {             /* on or off: a turn either way */
            s_edit_pct = detents > 0 ? 100 : 0;
            break;
        }
#endif
        s_edit_pct += detents;
        if (s_edit_pct < 0)   s_edit_pct = 0;
        if (s_edit_pct > 100) s_edit_pct = 100;
        break;
    case ED_BALANCE:
        s_edit_bal += detents * 10;
        if (s_edit_bal < -100) s_edit_bal = -100;
        if (s_edit_bal > 100)  s_edit_bal = 100;
        break;
    case ED_RXSRC:
    case ED_RADIO:
    case ED_VM:
    case ED_SPOT:
    case ED_CALLS:
    case ED_RX:
    case ED_ANT:
    case ED_TXANT:
    case ED_CHSTEP:
    case ED_MENU:
    case ED_CHOICE:
    case ED_TUNER:
        s_edit_idx += detents;
        if (s_edit_idx < 0)         s_edit_idx = 0;
        if (s_edit_idx >= s_edit_n) s_edit_idx = s_edit_n - 1;
        s_edit_moved = true;
        break;
    case ED_GAIN: {
        int g = s_edit_gain + detents * s_edit_gstep;
        if (g < s_edit_gmin) g = s_edit_gmin;
        if (g > s_edit_gmax) g = s_edit_gmax;
        s_edit_gain = (int8_t)g;
        break;
    }
    case ED_RIT:
        /* On the 10 Hz grid: a radio's own dial sets its RIT to the hertz,
         * and from -21 Hz steps of 10 went -11, -1, +9 and never reached 0
         * (GitHub #29). The first detent goes to the grid, that way. */
        if (s_edit_rit % 10 && detents) {
            const int32_t below = s_edit_rit - ((s_edit_rit % 10 + 10) % 10);
            s_edit_rit = detents > 0 ? below + 10 : below;
            detents += detents > 0 ? -1 : 1;
        }
        s_edit_rit += detents * 10;
        if (s_edit_rit >  9990) s_edit_rit =  9990;
        if (s_edit_rit < -9990) s_edit_rit = -9990;
        break;
    case ED_VOL: {
        int v = s_volume + detents * 2;
        if (v < 0)   v = 0;
        if (v > 100) v = 100;
        s_volume = (uint8_t)v;
        break;
    }
    case ED_MIC: {
        /* Up to 200%: the PDM element is quiet, and the alternative to gain
         * here is asking the operator to shout at a knob. */
        int v = s_micgain + detents * 5;
        if (v < 0)   v = 0;
        if (v > 200) v = 200;
        s_micgain = (uint8_t)v;
        break;
    }
    default: break;
    }
    /* The spots too, turned through: the receiver goes to each as the knob
     * reaches it, to be heard before it is chosen. A tap still closes the
     * list there, or goes to the one it opened on. */
    if (edit_live(s_edit) || s_edit == ED_SPOT) edit_publish();
    edit_render();
    lvgl_port_unlock();
}

void ui_ask_choice(const char titles[][12], const char names[][24], uint8_t n, uint8_t def)
{
    ui_ask_choice_beta(titles, names, NULL, n, def);
}

void ui_ask_choice_beta(const char titles[][12], const char names[][24], const bool beta[], uint8_t n, uint8_t def)
{
    if (!lvgl_port_lock(50)) return;
    if (!n || !titles || !names) {
        if (s_edit == ED_CHOICE) edit_close();
    } else {
        if (n > UI_CHOICES) n = UI_CHOICES;
        for (uint8_t i = 0; i < n; i++) {
            strlcpy(s_ch_title[i], titles[i], sizeof s_ch_title[i]);
            strlcpy(s_ch_name[i], names[i], sizeof s_ch_name[i]);
            s_ch_beta[i] = beta && beta[i];
        }
        /* The question comes first: over any editor, and over a warning
         * that would otherwise sit on top of it. */
        s_edit       = ED_CHOICE;
        s_edit_n     = n;
        s_edit_idx   = def < n ? def : 0;
        s_edit_moved = false;
        s_ch_answer  = -1;
        if (s_warn_panel) lv_obj_add_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
        netinfo_show(false);
        edit_render();
        lv_obj_move_foreground(s_edit_panel);
    }
    lvgl_port_unlock();
}

bool ui_choice_active(void) { return s_edit == ED_CHOICE; }

int ui_take_choice(void)
{
    const int a = s_ch_answer;
    s_ch_answer = -1;
    return a;
}

char ui_take_dtmf(void)
{
#if PHONE_FACE
    char k = 0;
    taskENTER_CRITICAL(&s_kp_mux);
    if (s_dtmf_r != s_dtmf_w) k = s_dtmf_q[s_dtmf_r++ % sizeof s_dtmf_q];
    taskEXIT_CRITICAL(&s_kp_mux);
    return k;
#else
    return 0;
#endif
}

bool ui_take_dial(char *out, size_t cap)
{
#if PHONE_FACE
    bool due = false;
    taskENTER_CRITICAL(&s_kp_mux);
    if (s_dial_due) {
        strlcpy(out, s_dial_req, cap);
        s_dial_due = false;
        due = true;
    }
    taskEXIT_CRITICAL(&s_kp_mux);
    return due;
#else
    (void)out; (void)cap;
    return false;
#endif
}

uint8_t ui_take_key_clicks(void)
{
#if PHONE_FACE
    return __atomic_exchange_n(&s_kp_clicks, 0, __ATOMIC_RELAXED);
#else
    return 0;
#endif
}

bool ui_set_calls(const ui_call_t *calls, uint8_t n)
{
#if PHONE_FACE
    if (!lvgl_port_lock(20)) return false;
    if (n > UI_CALLS_MAX) n = UI_CALLS_MAX;
    if (n && calls) memcpy(s_calls, calls, sizeof s_calls[0] * n);
    s_ncalls = calls ? n : 0;
    if (s_edit == ED_CALLS) {                   /* open: still a call to show */
        s_edit_n = s_ncalls ? s_ncalls : 1;
        if (s_edit_idx >= s_edit_n) s_edit_idx = s_edit_n - 1;
        edit_render();
    }
    lvgl_port_unlock();
    return true;
#else
    (void)calls; (void)n;
    return true;
#endif
}

uint8_t ui_take_call_req(void)
{
#if PHONE_FACE
    return __atomic_exchange_n(&s_call_req, 0, __ATOMIC_RELAXED);
#else
    return 0;
#endif
}

bool ui_take_calls_seen(void)
{
#if PHONE_FACE
    return __atomic_exchange_n(&s_calls_seen, false, __ATOMIC_RELAXED);
#else
    return false;
#endif
}

bool ui_take_commit(ui_commit_t *out)
{
    if (!s_have_commit || !out) return false;
    /* A live editor writes these from the knob task, under the port lock. */
    if (!lvgl_port_lock(20)) return false;
    const bool have = s_have_commit;
    if (have) *out = s_commit;
    s_have_commit = false;
    lvgl_port_unlock();
    return have;
}

uint8_t ui_volume(void)  { return s_volume; }
uint8_t ui_mic_gain(void) { return s_micgain; }

void ui_set_netinfo(const char *text)
{
    if (!text) return;
    /* Copied under the port lock because the card may be on screen and the
     * label points straight at this buffer. */
    if (!lvgl_port_lock(20)) return;
    strlcpy(s_netinfo_text, text, sizeof s_netinfo_text);
    if (s_netinfo && !lv_obj_has_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN))
        lv_label_set_text(s_netinfo, s_netinfo_text);
    lvgl_port_unlock();
}

void ui_set_levels(uint8_t volume, uint8_t mic_gain)
{
    if (volume   <= 100) s_volume  = volume;
    if (mic_gain <= 200) s_micgain = mic_gain;
}

/* --- touch --------------------------------------------------------------- */

static int nearest_digit(int x)
{
    int best = 0, bd = 1 << 30;
    for (int i = 0; i < N_DIG; i++) {
        int d = x - s_dig_x[i];
        if (d < 0) d = -d;
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

/* The addresses come up on a long press on the meter arc. A tap there used
 * to bring them up, and the arc is where a hand reaching for the dial lands:
 * they kept appearing by themselves. They come up the moment the press is
 * long enough, with a click from the motor, so the finger knows it can let
 * go -- not when it does, which left it guessing. */
#define NETINFO_HOLD_MS 600
static uint32_t s_pressed_at;
static bool          s_press_card;        /* this press may bring the card up */
static volatile bool s_card_shown;        /* ...and did: the click is owed */

/* The firmware picker -- the setup firmware, with the WiFi kept -- is a
 * second step behind the addresses: with them on screen, a press on the
 * S-meter or on the addresses themselves, held three seconds, when the motor
 * buzzes. Two fingers would have been the obvious sign, but the CST816
 * reports one touch only; two deliberate holds in a row are not something a
 * hand does by accident, and a turn of the knob must still say yes. Five
 * seconds was too long: counted by hand, most holds let go at 4 to 4.9 s --
 * and the question comes up under the finger, where it cannot be seen. With
 * something wrong -- no link, as on a knob with another radio's firmware --
 * the warning panel carries the addresses in the card's place, and counts as
 * the card where it is: held on the warning, not on the S-meter round it
 * (nolink_warn_up). */
#define PICKER_HOLD_MS 3000
static bool          s_press_picker;      /* this press may ask for the picker */
static bool          s_press_picker_off;  /* ...only for the card: off the card, the warning, the gear */
static volatile bool s_picker_req;

/* Taps act when the finger lifts, not when it lands -- all but PTT and the
 * update question. A swipe starts with a press too, and acting on the press
 * would first take it for a tap on whatever it started on: a swipe begun on
 * the mode would open the mode's editor. So the press is only noted, and the
 * release decides: a gesture on the way, or a finger that wandered, means it
 * was not a tap. */
#define TAP_SLOP 24                       /* px a tap may wander */
static lv_point_t    s_press_pt;
static bool          s_press_tap;         /* this press may still be a tap */
static bool          s_gestured;          /* ...and this one became a gesture */

/* Where a press began, give or take what a tap may wander. */
static bool in_place(lv_point_t p, lv_point_t at)
{
    return LV_ABS(p.x - at.x) <= TAP_SLOP && LV_ABS(p.y - at.y) <= TAP_SLOP;
}

static bool shown_at(lv_obj_t *o, lv_point_t p)
{
    if (!o || lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN)) return false;
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    return p.x >= a.x1 && p.x <= a.x2 && p.y >= a.y1 && p.y <= a.y2;
}

/* The addresses on screen: the card, or the warning panel in its place. */
static bool addresses_up(void)
{
    return (s_netinfo && !lv_obj_has_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN)) ||
           !lv_obj_has_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
}

/* The warning up for a link that is not there -- NO LINK, or the reason
 * the client gives. It counts as the card only where it is: held on the
 * S-meter (the knob's battery or its charging bolt there too), or anywhere
 * on the radar, it asks for no picker -- a hand reaching for the face of a
 * knob that is not connected yet is not choosing another firmware. Held on
 * the warning itself, the picker as ever. A warning over a link that is
 * there (TX DISABLED, VFO LOCKED, a note) stands for the card as before. */
static bool nolink_warn_up(void)
{
    return !s_last.link_ok && s_warn_panel && !lv_obj_has_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
}

static void klock_follow(void);

static void netinfo_show(bool on)
{
    if (!s_netinfo) return;
    if (on) {
        lv_label_set_text(s_netinfo, s_netinfo_text);
        lv_obj_clear_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_netinfo);
        s_netinfo_until = lv_tick_get() + NETINFO_MS;
    } else {
        lv_obj_add_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN);
        s_netinfo_until = 0;
    }
    klock_follow();
}

#if HAS_LOCK
/* The pill says what a tap on it does: LOCK, in the card's colours, or
 * UNLOCK, in amber -- the padlock's glyph beside the word, both centred. */
static void klock_btn_set(void)
{
    const bool l = s_knob_locked;
    const lv_color_t c = l ? C_WARN : C_ACCENT_HI;
    lv_label_set_text(s_klock_icon, l ? SYM_UNLOCK : SYM_LOCK);
    lv_label_set_text(s_klock_txt, l ? "UNLOCK" : "LOCK");
    lv_obj_set_style_text_color(s_klock_icon, c, 0);
    lv_obj_set_style_text_color(s_klock_txt, c, 0);
    lv_obj_set_style_border_color(s_klock_btn, l ? C_WARN : C_ACCENT, 0);
    lv_obj_update_layout(s_klock_btn);
    const int32_t wi = lv_obj_get_width(s_klock_icon), wt = lv_obj_get_width(s_klock_txt);
    const int32_t x0 = (lv_obj_get_content_width(s_klock_btn) - (wi + 8 + wt)) / 2;
    lv_obj_align(s_klock_icon, LV_ALIGN_LEFT_MID, x0, 0);
    lv_obj_align(s_klock_txt, LV_ALIGN_LEFT_MID, x0 + wi + 8, 0);
}

static void klock_set(bool on)
{
    s_knob_locked = on;
    klock_btn_set();
    note("knob %s", on ? "locked" : "unlocked");
}

/* A touch or a turn the lock refused: the padlock says why nothing moved. */
static void klock_nudge(void) { s_klock_nudge_at = tick_mark(lv_tick_get()); }
#endif

bool ui_locked(void)
{
#if HAS_LOCK
    return s_knob_locked;
#else
    return false;
#endif
}

void ui_lock_nudge(void)
{
#if HAS_LOCK
    klock_nudge();
#endif
}

/* The pill with the card -- or, locked, with a warning in the card's place,
 * to unlock where there is no link -- and never under an editor or a
 * question. */
static void klock_follow(void)
{
#if HAS_LOCK
    if (!s_klock_btn) return;
    const bool card = s_netinfo && !lv_obj_has_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN);
    const bool warn = s_warn_panel && !lv_obj_has_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
    const bool on = (card || (s_knob_locked && warn)) && s_edit == ED_NONE && !s_asking;
#if HAS_STANDBY
    /* STANDBY with the card, beside LOCK -- not locked, and not with the
     * warning, which means no link. LOCK takes the row's left half then. */
    const bool sby = on && card && !s_knob_locked && s_last.has_standby;
    if (s_sby_btn && sby == lv_obj_has_flag(s_sby_btn, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_set_width(s_klock_btn, sby ? SBY_LOCK_W : KLOCK_BTN_W);
        lv_obj_align(s_klock_btn, LV_ALIGN_TOP_MID, sby ? SBY_LOCK_DX : 0, KLOCK_BTN_Y);
        klock_btn_set();
        if (sby) {
            lv_obj_remove_flag(s_sby_btn, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_sby_btn);
            s_sby_btn_at = lv_tick_get();
        } else {
            lv_obj_add_flag(s_sby_btn, LV_OBJ_FLAG_HIDDEN);
        }
    }
#endif
    if (on == !lv_obj_has_flag(s_klock_btn, LV_OBJ_FLAG_HIDDEN)) return;
    if (on) {
        lv_obj_remove_flag(s_klock_btn, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_klock_btn);
        s_klock_btn_at = lv_tick_get();
    } else {
        lv_obj_add_flag(s_klock_btn, LV_OBJ_FLAG_HIDDEN);
    }
#endif
}

/* AGC and the gain either side of the S-unit readout, where a tap opens
 * their editors: receive settings, shown only in receive, and like every
 * editor only with a link. The rest of the arc is the addresses'. */
static bool aux_spot(lv_point_t p)
{
    if (REFLECTOR_FACE || p.y < AUX_TOP || p.y >= 104 || !s_last.link_ok || s_last.tx)
        return false;
    const int dx = p.x - CX;
    /* An UberSDR's SNR, where the AGC is, is only a reading; a Kiwi has an
     * AGC to set there. */
    return (dx <= -AUX_IN && dx >= -AUX_OUT && !UBER_FACE && !OWRX_FACE && !WSDR_FACE) ||
           (dx >= AUX_IN && dx <= AUX_OUT && (s_last.have_gain || OWRX_FACE || WSDR_FACE));
}

/* --- the SSTV viewer (a receiver's face) ---------------------------------- */

static void sv_close(void)
{
    if (!s_sv_open) return;
    lv_obj_add_flag(s_sv, LV_OBJ_FLAG_HIDDEN);
    lv_image_set_src(s_sv_img, NULL);
    lv_image_cache_drop(&s_sv_dsc);
    /* Last: closed is what ui_sstv_wanted() says, read without the lock,
     * and the picture's buffer is free from then on (uber_sstv_want). */
    s_sv_open = false;
}

static void sv_title(void)
{
    char t[24];
    s_sv_gen++;
    snprintf(t, sizeof t, "%d / %d", s_sv_idx + 1, (int)s_last.n_sstv);
    lv_label_set_text(s_sv_title, t);
    lv_label_set_text(s_sv_wait, "fetching...");
    lv_obj_remove_flag(s_sv_wait, LV_OBJ_FLAG_HIDDEN);
    /* The last picture stays, dimmed, until the next is there. */
    lv_obj_set_style_image_opa(s_sv_img, LV_OPA_30, 0);
}

static void sv_open(void)
{
    if (!s_sv) {
        /* Over the whole face, black as the receiver's page: the picture in
         * the middle, what it is above it, where and when under it. */
        s_sv = lv_obj_create(s_scr);
        lv_obj_set_size(s_sv, 360, 360);
        lv_obj_center(s_sv);
        lv_obj_set_style_bg_color(s_sv, C_BG, 0);
        lv_obj_set_style_bg_opa(s_sv, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(s_sv, 0, 0);
        lv_obj_set_style_radius(s_sv, 0, 0);
        lv_obj_set_style_pad_all(s_sv, 0, 0);
        lv_obj_remove_flag(s_sv, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(s_sv, LV_OBJ_FLAG_CLICKABLE);
        s_sv_img = lv_image_create(s_sv);
        lv_obj_align(s_sv_img, LV_ALIGN_CENTER, 0, 0);
        lv_obj_remove_flag(s_sv_img, LV_OBJ_FLAG_CLICKABLE);
        s_sv_title = lv_label_create(s_sv);
        lv_obj_set_style_text_font(s_sv_title, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(s_sv_title, C_ACCENT_HI, 0);
        lv_obj_align(s_sv_title, LV_ALIGN_CENTER, 0, 52 - CY);
        s_sv_cap = lv_label_create(s_sv);
        lv_obj_set_style_text_font(s_sv_cap, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_sv_cap, C_TEXT2, 0);
        lv_obj_set_width(s_sv_cap, 250);
        lv_obj_set_style_text_align(s_sv_cap, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_long_mode(s_sv_cap, LV_LABEL_LONG_DOT);
        lv_obj_align(s_sv_cap, LV_ALIGN_CENTER, 0, 304 - CY);
        /* Over a picture, on a pill of its own: grey on a picture could not
         * be read. */
        s_sv_wait = lv_label_create(s_sv);
        lv_obj_set_style_text_font(s_sv_wait, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(s_sv_wait, C_TEXT, 0);
        lv_obj_set_style_bg_color(s_sv_wait, C_BG1, 0);
        lv_obj_set_style_bg_opa(s_sv_wait, LV_OPA_90, 0);
        lv_obj_set_style_border_color(s_sv_wait, C_ACCENT, 0);
        lv_obj_set_style_border_width(s_sv_wait, 2, 0);
        lv_obj_set_style_radius(s_sv_wait, 14, 0);
        lv_obj_set_style_pad_hor(s_sv_wait, 16, 0);
        lv_obj_set_style_pad_ver(s_sv_wait, 8, 0);
        lv_obj_align(s_sv_wait, LV_ALIGN_CENTER, 0, 0);
    }
    s_sv_open = true;
    s_sv_idx  = 0;
    netinfo_show(false);
    lv_obj_add_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_sv_img, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_sv_cap, "");
    sv_title();
    lv_obj_remove_flag(s_sv, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_sv);
}

int ui_sstv_wanted(uint32_t *gen)
{
    if (gen) *gen = s_sv_gen;
    return s_sv_open ? s_sv_idx : -1;
}

int ui_sstv_show(const uint16_t *px, int w, int h, int idx, const char *title,
                 const char *caption, bool failed)
{
    if (!s_scr || !s_sv_open) return 0;     /* closed: nothing to wait for */
    if (!lvgl_port_lock(50)) return -1;
    /* Only the one the knob is on: one it has turned past is let go. */
    const bool take = s_sv_open && idx == s_sv_idx;
    if (take) {
        lv_image_set_src(s_sv_img, NULL);
        lv_image_cache_drop(&s_sv_dsc);
        if (failed || !px || w <= 0 || h <= 0) {
            lv_obj_add_flag(s_sv_img, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(s_sv_wait, caption && caption[0] ? caption : "not to be had");
            lv_obj_remove_flag(s_sv_wait, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(s_sv_cap, "");
        } else {
            memset(&s_sv_dsc, 0, sizeof s_sv_dsc);
            s_sv_dsc.header.magic  = LV_IMAGE_HEADER_MAGIC;
            s_sv_dsc.header.cf     = LV_COLOR_FORMAT_RGB565;
            s_sv_dsc.header.w      = (uint32_t)w;
            s_sv_dsc.header.h      = (uint32_t)h;
            s_sv_dsc.header.stride = (uint32_t)w * 2;
            s_sv_dsc.data_size     = (uint32_t)(w * h * 2);
            s_sv_dsc.data          = (const uint8_t *)px;
            lv_image_set_src(s_sv_img, &s_sv_dsc);
            lv_obj_align(s_sv_img, LV_ALIGN_CENTER, 0, 0);
            lv_obj_set_style_image_opa(s_sv_img, LV_OPA_COVER, 0);
            lv_obj_remove_flag(s_sv_img, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_sv_wait, LV_OBJ_FLAG_HIDDEN);
            lv_label_set_text(s_sv_cap, caption ? caption : "");
        }
        if (title && title[0]) lv_label_set_text(s_sv_title, title);
    }
    lvgl_port_unlock();
    return take ? 1 : 0;
}

void ui_set_spots(const ui_spot_t *spots, uint8_t n)
{
    if (!lvgl_port_lock(20)) return;
    if (n > UI_SPOTS_MAX) n = UI_SPOTS_MAX;
    if (n && spots) memcpy(s_spots, spots, sizeof s_spots[0] * n);
    s_nspots = spots ? n : 0;
    lvgl_port_unlock();
}

bool ui_set_bands(const ui_band_t *bands, uint8_t n)
{
#if OWN_BANDS
    if (!lvgl_port_lock(20)) return false;
    if (n > UI_BANDS_MAX) n = UI_BANDS_MAX;
    if (n && bands) memcpy(s_obands, bands, sizeof s_obands[0] * n);
    s_n_obands = bands ? n : 0;
    lvgl_port_unlock();
#else
    (void)bands;
    (void)n;
#endif
    return true;
}

bool ui_set_xbands(const ui_xband_t *bands, uint8_t n)
{
#if XBANDS
    if (!lvgl_port_lock(20)) return false;
    if (n > UI_XBANDS_MAX) n = UI_XBANDS_MAX;
    if (n && bands) memcpy(s_xbands, bands, sizeof s_xbands[0] * n);
    s_n_xbands = bands ? n : 0;
    lvgl_port_unlock();
#else
    (void)bands;
    (void)n;
#endif
    return true;
}

/* A spot's two lines: its call -- or, for a voice nobody has named, its
 * frequency -- and under it where and what it is. */
static void spot_lines(const ui_spot_t *sp, char *l1, size_t n1, char *l2, size_t n2)
{
    char f[16], m[6];
    snprintf(f, sizeof f, "%lu.%03lu.%lu", (unsigned long)(sp->hz / 1000000),
             (unsigned long)(sp->hz / 1000 % 1000), (unsigned long)(sp->hz / 100 % 10));
    upcase(sp->mode, m, sizeof m);
    if (sp->call[0]) {
        snprintf(l1, n1, "%.11s", sp->call);
        snprintf(l2, n2, "%s %s  %.23s", f, m, sp->what);
    } else {
        snprintf(l1, n1, "%s", f);
        snprintf(l2, n2, "%s  %.23s", m, sp->what);
    }
}

/* A tap at p, the finger down for `held` ms. */
#if EPI_FACE
/* --- EpiBeam: an array's beam, on a compass --------------------------------
 * The whole glass is the compass: the array's directions round its edge, 4
 * or 8 of them (the page's Array), the one the beam is on in gold, and that
 * one again in the middle, big, with its heading. The knob steps the beam a
 * direction a detent, round and round; a tap on one goes straight to it.
 * Once it has rested BEAM_SETTLE_MS that is the direction taken
 * (ui_take_beam): the motor counts it out, N one, on round clockwise, for a
 * hand that is not looking (app_main.c), and it goes to EpiCenter, the
 * station's brain, once the knob has a link to it -- not yet: the line under
 * the heading says so. Under that the gear: a tap, the address card, for the
 * page; held PICKER_HOLD_MS, the firmware picker.
 *
 * Built over the radio's face, which goes on under it unseen: the card, the
 * warnings, the questions and the lock are that face's, and come up over
 * this. Not clickable, so every touch is the screen's own, as on any face
 * (touch_cb, tap). */
#define BEAM_SETTLE_MS 400
#define BEAM_R_OUT     178                 /* the ring of directions, at the glass's edge */
#define BEAM_RING_W    46
#define BEAM_R_LABEL   (BEAM_R_OUT - BEAM_RING_W / 2)
#define BEAM_R_TAP     (BEAM_R_OUT - BEAM_RING_W - 8)  /* a tap nearer the middle: no direction */
#define BEAM_GAP       2                   /* degrees left dark either side of one */
#define BEAM_GEAR_Y    (CY + 84)
#define BEAM_GEAR_R    32                  /* px from the gear's middle a tap may land */

static lv_obj_t   *s_beam, *s_beam_arc[BEAM_MAX], *s_beam_lbl[BEAM_MAX];
static lv_obj_t   *s_beam_cap, *s_beam_big, *s_beam_deg, *s_beam_link, *s_beam_gear;
static uint8_t     s_beam_n = 4, s_beam_dir;
static uint32_t    s_beam_moved;           /* the last move, by a turn or a tap: 0, settled */
static atomic_int  s_beam_detents;         /* from the knob's task, applied in detents_cb */
static atomic_int  s_beam_taken = -1;      /* settled on, for app_main: -1, nothing new */
static atomic_bool s_beam_stirred;         /* moved since app_main last looked */

static void set_text(lv_obj_t *o, const char *s);
static void set_text_color(lv_obj_t *o, lv_color_t c);
static void vis(lv_obj_t *o, bool on);

static void beam_draw(void)
{
    const uint8_t n = s_beam_n;
    const int span = 360 / n;
    for (uint8_t i = 0; i < BEAM_MAX; i++) {
        vis(s_beam_arc[i], i < n);
        vis(s_beam_lbl[i], i < n);
        if (i >= n) continue;
        const bool on = i == s_beam_dir;
        const int deg = beam_deg(n, i);
        /* The arcs turned to start at north (rotation 270): each spans its
         * half-step either side, a sliver dark between two. */
        lv_arc_set_bg_angles(s_beam_arc[i], (deg - span / 2 + BEAM_GAP + 360) % 360,
                             (deg + span / 2 - BEAM_GAP) % 360);
        lv_obj_set_style_arc_color(s_beam_arc[i], on ? C_ACCENT : C_SUBTLE, LV_PART_MAIN);
        set_text(s_beam_lbl[i], beam_name(n, i));
        set_text_color(s_beam_lbl[i], on ? C_BG : C_LABEL);
        const float a = (float)deg * (3.14159265f / 180.0f);
        lv_obj_align(s_beam_lbl[i], LV_ALIGN_CENTER, (int32_t)lroundf(BEAM_R_LABEL * sinf(a)),
                     (int32_t)lroundf(-BEAM_R_LABEL * cosf(a)));
    }
    set_text(s_beam_cap, n == 8 ? "8 DIRECTIONS" : "4-SQUARE");
    set_text(s_beam_big, beam_name(n, s_beam_dir));
    char d[8];
    snprintf(d, sizeof d, "%u\xC2\xB0", (unsigned)beam_deg(n, s_beam_dir));
    set_text(s_beam_deg, d);
}

static lv_obj_t *beam_label(const lv_font_t *f, lv_color_t c, int y)
{
    lv_obj_t *l = lv_label_create(s_beam);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_label_set_text(l, "");
    lv_obj_align(l, LV_ALIGN_CENTER, 0, y - CY);
    return l;
}

static void beam_build(void)
{
    s_beam = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_beam);
    lv_obj_set_size(s_beam, 360, 360);
    lv_obj_set_pos(s_beam, 0, 0);
    lv_obj_set_style_bg_color(s_beam, C_BG, 0);
    lv_obj_set_style_bg_opa(s_beam, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_beam, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_beam, LV_OBJ_FLAG_SCROLLABLE);

    for (int i = 0; i < BEAM_MAX; i++) {
        lv_obj_t *a = lv_arc_create(s_beam);
        lv_obj_set_size(a, 2 * BEAM_R_OUT, 2 * BEAM_R_OUT);
        lv_obj_center(a);
        lv_arc_set_rotation(a, 270);
        lv_obj_remove_style(a, NULL, LV_PART_KNOB);
        lv_obj_remove_flag(a, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_arc_width(a, BEAM_RING_W, LV_PART_MAIN);
        lv_obj_set_style_arc_rounded(a, false, LV_PART_MAIN);
        lv_obj_set_style_arc_opa(a, LV_OPA_TRANSP, LV_PART_INDICATOR);
        s_beam_arc[i] = a;
        s_beam_lbl[i] = beam_label(&lv_font_montserrat_20, C_LABEL, CY);
    }

    s_beam_cap  = beam_label(&lv_font_montserrat_14, C_LABEL, CY - 76);
    s_beam_big  = beam_label(&lv_font_montserrat_48, C_TEXT, CY - 30);
    s_beam_deg  = beam_label(&lv_font_montserrat_20, C_TEXT2, CY + 14);
    s_beam_link = beam_label(&lv_font_montserrat_14, C_LABEL, CY + 44);

    lv_obj_t *g = lv_obj_create(s_beam);
    lv_obj_remove_style_all(g);
    lv_obj_set_size(g, 52, 52);
    lv_obj_align(g, LV_ALIGN_CENTER, 0, BEAM_GEAR_Y - CY);
    lv_obj_set_style_radius(g, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(g, C_BG1, 0);
    lv_obj_set_style_bg_opa(g, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(g, C_SUBTLE, 0);
    lv_obj_set_style_border_width(g, 2, 0);
    lv_obj_remove_flag(g, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(g, LV_OBJ_FLAG_SCROLLABLE);
    s_beam_gear = lv_label_create(g);
    lv_obj_set_style_text_font(s_beam_gear, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_beam_gear, C_TEXT2, 0);
    lv_label_set_text(s_beam_gear, LV_SYMBOL_SETTINGS);
    lv_obj_center(s_beam_gear);

    beam_draw();
}

static void beam_update(const ui_state_t *st)
{
    set_text(s_beam_link, st->link_ok ? "EpiCenter" : "EpiCenter: not connected");
    set_text_color(s_beam_link, st->link_ok ? C_GREEN : C_LABEL);
}

/* A direction, chosen: drawn at once, taken once the knob has rested. */
static void beam_go(uint8_t dir)
{
    s_beam_dir   = dir;
    s_beam_moved = tick_mark(lv_tick_get());
    atomic_store(&s_beam_stirred, true);
    beam_draw();
}

static void beam_turn_now(int32_t detents) { beam_go(beam_step(s_beam_n, s_beam_dir, detents)); }

/* Every 15 ms, on the LVGL task (detents_cb): the knob's detents, and a
 * beam rested long enough taken. */
static void beam_tick(void)
{
    const int d = atomic_exchange(&s_beam_detents, 0);
    if (d) beam_turn_now(d);
    if (!s_beam_moved || lv_tick_elaps(s_beam_moved) < BEAM_SETTLE_MS) return;
    s_beam_moved = 0;
    atomic_store(&s_beam_taken, s_beam_dir);
}

static bool beam_gear_at(lv_point_t p)
{
    const int32_t dx = p.x - CX, dy = p.y - BEAM_GEAR_Y;
    return dx * dx + dy * dy <= BEAM_GEAR_R * BEAM_GEAR_R;
}

/* A tap out on the ring: that direction. Nearer the middle, nothing. */
static void beam_tap(lv_point_t p)
{
    const int32_t dx = p.x - CX, dy = p.y - CY;
    if (dx * dx + dy * dy < BEAM_R_TAP * BEAM_R_TAP) return;
    beam_go(beam_at(s_beam_n, dx, dy));
}

void ui_beam_set(uint8_t n_dirs, uint8_t dir)
{
    s_beam_n   = n_dirs == 8 ? 8 : 4;
    s_beam_dir = dir < s_beam_n ? dir : 0;
    if (!s_beam || !lvgl_port_lock(200)) return;
    s_beam_moved = 0;
    beam_draw();
    lvgl_port_unlock();
}

void ui_beam_turn(int32_t detents)
{
    if (detents) atomic_fetch_add(&s_beam_detents, (int)detents);
}

int  ui_take_beam(void)       { return atomic_exchange(&s_beam_taken, -1); }
bool ui_take_beam_moved(void) { return atomic_exchange(&s_beam_stirred, false); }
#endif /* EPI_FACE */

#if RADAR_FACE || CLOCK_FACE
/* A canvas shown hides all under it, its pixels opaque. LVGL 9.3 asks an
 * image's background first, transparent, and so drew the face's under it on
 * every chunk of every refresh. */
static void canvas_cover_cb(lv_event_t *e)
{
    lv_cover_check_info_t *info = lv_event_get_param(e);
    const lv_area_t *a = info->area;
    lv_area_t c;
    lv_obj_get_coords(lv_event_get_target(e), &c);
    if (info->res != LV_COVER_RES_MASKED && a->x1 >= c.x1 && a->y1 >= c.y1 && a->x2 <= c.x2 && a->y2 <= c.y2)
        info->res = LV_COVER_RES_COVER;
}
#endif

#if RADAR_FACE
/* --- ADS-B Radar: the aircraft round the knob, on a radar ------------------
 * The whole glass is the radar: north up, the page's middle in the middle,
 * the range on the dial at its edge -- a detent a range, ten of them
 * (components/vfo_core adsb.h), held at either end. Under the aircraft the
 * map: coasts and borders, the airports, rings at a quarter, half and three
 * quarters of the range, the compass round the edge. The aircraft are
 * arrows along their track, coloured by altitude as ADSB-Radar colours them,
 * the nearest labelled with their callsign and level; an emergency red, a
 * type on the page's list gold, and either called out at the top. A tap on
 * one: its card, with its route from adsbdb. The sweep goes round over it
 * all, as on a radar's screen, unless the page turns it off. Near the foot
 * the gear: a tap, the address card; held PICKER_HOLD_MS, the firmware
 * picker -- as on EpiBeam; under it the feed's state. The gear stands off
 * the rim, where the glass may not feel a finger, and everything from its
 * middle down to the rim is the gear's. A hold anywhere else on the
 * radar brings the card too, as the S-meter does on a radio's face, and
 * with the card up a hold of PICKER_HOLD_MS anywhere the picker: the way
 * back to the setup firmware does not hang on one spot of the glass.
 *
 * Three pictures, RGB565 in PSRAM: the map's, drawn again only when the range
 * or the page changes it; the scene's, a hidden canvas -- the map copied, and
 * the aircraft and every label drawn over it each time they come; and the
 * one shown, the scene with the sweep on it. The map's lines and the sweep
 * are drawn here pixel by pixel; the text and the aircraft by LVGL, a few
 * dozen at a time, as its draw tasks come from its 64 kB pool. The sweep is
 * not LVGL's: eight arcs, each a mask over all it covers, kept the LVGL task
 * near 80 % busy, and a whole redraw under them took long enough for a TLS
 * handshake beside it to starve the idle task into the watchdog. A tap's
 * ring is an object over the picture, so a card comes and goes without the
 * scene drawn again.
 *
 * Built over the radio's face, which goes on under it unseen: the card, the
 * warnings, the questions and the lock are that face's, and come up over
 * this, as over EpiBeam's compass. Not clickable: every touch is the
 * screen's own (touch_cb, tap).
 *
 * AIS Radar's is the same radar, for ships (AIS_FACE): everything here but
 * what a contact is -- an aircraft or a ship, its shape, colour, label,
 * card and alerts -- and the places on the map, airports or harbours; those
 * are each firmware's below ("a contact"). */
#define AD_W          360
#define AD_R          172                 /* the radar's edge, from the middle */
#define AD_LABELS     12                  /* aircraft labelled, nearest first */
#define AD_APT_LABELS 16
#define AD_FIXED      6                   /* the boxes every label keeps out of */
#define AD_SETTLE_MS  600                 /* the dial at rest so long: the range taken */
#define AD_TAP_R      24                  /* px from an aircraft a tap may land */
#define AD_GEAR_Y     (CY + 102)          /* off the rim: at CY + 146, until 1.27.0, it did not answer */
#define AD_GEAR_R     30                  /* px from the gear's middle a tap may land */
#define AD_GEAR_W     80                  /* ...or below it, this far either side, to the rim */
#define AD_FOOT_Y     (CY + 136)          /* the feed's state, under the gear */
#define AD_FOOT_TEXT_W 160                /* ...its text inside the glass, 8 px under it */
#define AD_BANNER_Y   62                  /* an alert, under the battery's row */
#define AD_SWEEP_MS   50
#define AD_SWEEP_STEP 5                   /* degrees a tick: 3.6 s a turn */
#define AD_TRAIL      8                   /* the sweep's trail, a step each */
#define AD_SLICES     (360 / AD_SWEEP_STEP)
#define AD_HUB        24                  /* px round the middle redone each step: the slices narrower than the line */
#define AD_BATCH      40                  /* LVGL draws to a layer at most */
#if ADSB_FACE
#define AD_STALE_S    20.0f               /* a position this old drawn dim */
#else
#define AD_STALE_S    360.0f              /* ...a ship's: twice an anchored one's report */
#endif
#define AD_SEEN       16                  /* alerts remembered, so each buzzes once */

/* The radar's colours, ADSB-Radar's where it has them; under 2000 ft pink
 * where it has red, red here an emergency's alone. */
#define AD_BG         0x030806
#define AD_RING       0x0E3A1C
#define AD_RING_HALF  0x16582C
#define AD_AXIS       0x0A2614
#define AD_TICK       0x2E8C4A
#define AD_COAST      0x2A7088
#define AD_BORDER     0x1D4A58
#define AD_APT        0x5FA36A
#define AD_TEXT       0x8CFF9E
#define AD_SWEEP      0x35DB5F
#define AD_EMERGENCY  0xFF3030
#define AD_WATCHED    0xE5A823            /* on the page's list: gold */

/* --- a contact: each firmware's ------------------------------------------- */
#if ADSB_FACE
static const uint32_t AD_BAND[ADSB_BANDS] = {
    0x9CA3AF, 0xFF6EC7, 0xFFA22D, 0xFFE15C, 0x4ADE80, 0x38BDF8, 0xA78BFA,
};
typedef adsb_ac_t  ad_c_t;                /* an aircraft */
typedef net_adsb_t ad_cfg_t;
#define AD_UI_MAX     ADSB_UI_MAX
#define AD_NO_POS     NET_ADSB_NO_POS
#define AD_OPT_PLACES NET_ADSB_AIRPORTS
#define AD_OPT_COAST  NET_ADSB_COUNTRIES
#define AD_OPT_SWEEP  NET_ADSB_SWEEP
#define AD_AL_NONE    ADSB_AL_NONE
#define AD_AL_EMERG   ADSB_AL_EMERGENCY
#define AD_KEY_N      7                   /* its key: the ICAO hex */
#define AD_NAME_MAX   9                   /* a label's name, at most */
#define AD_PLACE_N    5                   /* a place's label: an ICAO code */
#else
/* The ships' colours as the chart plotters and MarineTraffic have them, by
 * kind (components/vfo_core ais.h AIS_K_*); a tanker a deeper red than an
 * emergency's. */
static const uint32_t AD_KIND[AIS_KINDS] = {
    [AIS_K_OTHER] = 0x9CA3AF, [AIS_K_CARGO] = 0x4ADE80, [AIS_K_TANKER] = 0xD9534F,
    [AIS_K_PASSENGER] = 0x3B9BF5, [AIS_K_HSC] = 0xFFE15C, [AIS_K_SPECIAL] = 0x2DD4BF,
    [AIS_K_FISHING] = 0xFFA07A, [AIS_K_PLEASURE] = 0xD36BF2, [AIS_K_ATON] = 0xF472B6,
    [AIS_K_BASE] = 0xB0B7C3, [AIS_K_SAR_AIRCRAFT] = 0xFFFFFF, [AIS_K_EMERGENCY] = 0xFF3030,
};
typedef ais_ship_t ad_c_t;                /* a ship, an aid, a base station */
typedef net_ais_t  ad_cfg_t;
#define AD_UI_MAX     AIS_UI_MAX
#define AD_NO_POS     NET_AIS_NO_POS
#define AD_OPT_PLACES NET_AIS_PORTS
#define AD_OPT_COAST  NET_AIS_COUNTRIES
#define AD_OPT_SWEEP  NET_AIS_SWEEP
#define AD_AL_NONE    AIS_AL_NONE
#define AD_AL_EMERG   AIS_AL_EMERGENCY
#define AD_KEY_N      11                  /* its key: the MMSI, nine digits (30 bits: ten at most) */
#define AD_NAME_MAX   14
#define AD_PLACE_N    14                  /* a harbour's name, cut */
#endif

typedef struct { int16_t x, y; bool on; } ad_xy_t;

static lv_obj_t   *s_ad, *s_ad_scene, *s_ad_cleanc, *s_ad_selring, *s_ad_range, *s_ad_foot, *s_ad_gear;
static lv_obj_t   *s_ad_banner, *s_ad_card, *s_ad_cs, *s_ad_c[6], *s_ad_hint, *s_ad_hint2;
/* AD_W x AD_W, s_ad_stride pixels a row: the map, the scene (s_ad_cleanc's),
 * and the picture shown (s_ad_scene's). */
static uint16_t   *s_ad_map, *s_ad_clean, *s_ad_buf;
static uint32_t    s_ad_stride = AD_W;
/* AD_W x AD_W: each pixel's slice of the glass for the sweep, AD_SWEEP_STEP
 * degrees clockwise from north; 0xFF off it. */
static uint8_t    *s_ad_slice;
static bool        s_ad_swept;               /* the trail is on the picture shown */
static bool        s_ad_alert_up;            /* an alert to call out, card or not */
static lv_timer_t *s_ad_timer;
EXT_RAM_BSS_ATTR static ad_cfg_t   s_ad_cfg;
EXT_RAM_BSS_ATTR static ad_c_t     s_ad_ac[AD_UI_MAX];
EXT_RAM_BSS_ATTR static ad_xy_t    s_ad_xy[AD_UI_MAX];
static int         s_ad_n = -1;              /* -1: nothing from the feed yet */
static adsb_view_t s_ad_view;
static const uint8_t *s_ad_tmap, *s_ad_tapt; /* the image's tables, checked: the map, the places */
static bool        s_ad_map_dirty = true, s_ad_scene_dirty = true, s_ad_have_cfg;
static int         s_ad_sweep_deg;
static uint32_t    s_ad_moved;               /* the last range change: 0, settled */
static atomic_int  s_ad_detents;             /* from the knob's task, applied in detents_cb */
static atomic_int  s_ad_taken = -1;          /* the range settled on, for app_main: -1, none */
static atomic_int  s_ad_steps;               /* ranges stepped, a click each for app_main */
static atomic_int  s_ad_alert_new;           /* AD_AL_* of an alert new since asked */
static char        s_ad_sel[AD_KEY_N];       /* the card's contact, by its key: "" none */
static uint32_t    s_ad_sel_at;
static char        s_ad_feed[24] = "asking";
static bool        s_ad_feed_ok;
EXT_RAM_BSS_ATTR static char s_ad_seen[AD_SEEN][AD_KEY_N];
#if ADSB_FACE
static char        s_ad_route_cs[9], s_ad_route[56];
static bool        s_ad_route_pending;
#endif
/* The top of the glass the map leaves clear: the range's label, and the row
 * under it where the knob's battery and the padlock come. */
static lv_area_t   s_ad_plate;
static atomic_int  s_ad_map_ms, s_ad_scene_ms, s_ad_sweep_ms;   /* the longest draws since app_main asked */
/* The places the map named -- airports, harbours -- to label in the scene
 * where no contact's label is. */
typedef struct { int16_t x, y; int32_t d2; char code[AD_PLACE_N]; } ad_apt_lab_t;
EXT_RAM_BSS_ATTR static ad_apt_lab_t s_ad_apt_lab[AD_APT_LABELS];
static int         s_ad_apt_n;

static void set_text(lv_obj_t *o, const char *s);
static void set_text_color(lv_obj_t *o, lv_color_t c);
static void vis(lv_obj_t *o, bool on);
static bool screen_dark(void);

static uint16_t ad_565(uint32_t hex)
{
    return (uint16_t)((((hex >> 19) & 0x1F) << 11) | (((hex >> 10) & 0x3F) << 5) | ((hex >> 3) & 0x1F));
}

/* Halfway to the radar's ground: a position gone stale. */
static uint32_t ad_dim(uint32_t hex)
{
    uint32_t o = 0;
    for (int s = 0; s <= 16; s += 8)
        o |= ((((hex >> s) & 0xFF) + ((AD_BG >> s) & 0xFF)) / 2) << s;
    return o;
}

static void ad_px(uint16_t *b, int x, int y, uint16_t c)
{
    if ((unsigned)x >= AD_W || (unsigned)y >= AD_W) return;
    const int dx = x - CX, dy = y - CY;
    if (dx * dx + dy * dy > AD_R * AD_R) return;
    if (x >= s_ad_plate.x1 && x <= s_ad_plate.x2 && y >= s_ad_plate.y1 && y <= s_ad_plate.y2) return;
    b[(uint32_t)y * s_ad_stride + (uint32_t)x] = c;
}

/* Cohen-Sutherland to the glass's square, then Bresenham: a coast far off
 * the glass is a long line, but only the part on it is walked. */
static int ad_code(float x, float y)
{
    return (x < 0) | (x > AD_W - 1) << 1 | (y < 0) << 2 | (y > AD_W - 1) << 3;
}

static void ad_line(uint16_t *b, float x0, float y0, float x1, float y1, uint16_t c)
{
    int c0 = ad_code(x0, y0), c1 = ad_code(x1, y1);
    while (c0 | c1) {
        if (c0 & c1) return;
        const int out = c0 ? c0 : c1;
        float x, y;
        if (out & 8)      { x = x0 + (x1 - x0) * (AD_W - 1 - y0) / (y1 - y0); y = AD_W - 1; }
        else if (out & 4) { x = x0 + (x1 - x0) * (0 - y0) / (y1 - y0);        y = 0; }
        else if (out & 2) { y = y0 + (y1 - y0) * (AD_W - 1 - x0) / (x1 - x0); x = AD_W - 1; }
        else              { y = y0 + (y1 - y0) * (0 - x0) / (x1 - x0);        x = 0; }
        if (out == c0) { x0 = x; y0 = y; c0 = ad_code(x0, y0); }
        else           { x1 = x; y1 = y; c1 = ad_code(x1, y1); }
    }
    int xa = (int)lroundf(x0), ya = (int)lroundf(y0);
    const int xb = (int)lroundf(x1), yb = (int)lroundf(y1);
    const int dx = abs(xb - xa), sx = xa < xb ? 1 : -1;
    const int dy = -abs(yb - ya), sy = ya < yb ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        ad_px(b, xa, ya, c);
        if (xa == xb && ya == yb) break;
        const int e2 = 2 * err;
        if (e2 >= dy) { err += dy; xa += sx; }
        if (e2 <= dx) { err += dx; ya += sy; }
    }
}

static void ad_circle(uint16_t *b, int r, uint16_t c)
{
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        const int p[8][2] = { { x, y }, { y, x }, { -y, x }, { -x, y },
                              { -x, -y }, { -y, -x }, { y, -x }, { x, -y } };
        for (int i = 0; i < 8; i++) ad_px(b, CX + p[i][0], CY + p[i][1], c);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x) + 1; }
    }
}

#if ADSB_FACE
static uint16_t ad_rng_val(void)  { return adsb_range_val(s_ad_cfg.units, s_ad_cfg.range); }
static float    ad_range_nm(void) { return adsb_range_nm(s_ad_cfg.units, s_ad_cfg.range); }
static uint8_t  ad_rng_step(uint8_t i, int32_t d) { return adsb_range_step(i, d); }

/* The filter, on the range's label at the top; nothing at the foot. */
static const char *ad_show_name(void)
{
    static const char *const SHOW[] = { "", "  " LV_SYMBOL_BULLET "  MIL", "  " LV_SYMBOL_BULLET "  INT" };
    return SHOW[s_ad_cfg.show < ADSB_SHOWS ? s_ad_cfg.show : 0];
}
static const char *ad_show_foot(void) { return ""; }
#define AD_FOOT_SEP "  " LV_SYMBOL_BULLET "  "

static void    ad_key(const ad_c_t *a, char *k)        { strlcpy(k, a->hex, AD_KEY_N); }
static bool    ad_is(const ad_c_t *a, const char *k)   { return !strcmp(a->hex, k); }
static uint8_t ad_alert(const ad_c_t *a)               { return adsb_alert(a, s_ad_cfg.types); }
static bool    ad_shown(const ad_c_t *a)
{
    return adsb_shown(a, s_ad_cfg.show, s_ad_cfg.opts & NET_ADSB_GROUND, s_ad_cfg.types);
}
static uint32_t ad_base_colour(const ad_c_t *a) { return AD_BAND[adsb_band(a)]; }
static bool     ad_places_ok(const uint8_t *p, size_t n) { return adsb_apt_ok(p, n); }

static const char *ad_name(const ad_c_t *a, char *b, size_t n)
{
    (void)b;
    (void)n;
    return a->flight[0] ? a->flight : a->reg[0] ? a->reg : a->hex;
}

static void ad_level(const adsb_ac_t *a, char *t, size_t n)
{
    const char *arrow = a->vrate_fpm == ADSB_VR_NONE ? "" : a->vrate_fpm > 300 ? " " LV_SYMBOL_UP
                      : a->vrate_fpm < -300 ? " " LV_SYMBOL_DOWN : "";
    if (a->ground)                         snprintf(t, n, "GND");
    else if (a->alt_ft == ADSB_ALT_NONE)   snprintf(t, n, "---");
    else if (a->alt_ft >= 10000)           snprintf(t, n, "FL%03d%s", (int)((a->alt_ft + 50) / 100) % 1000, arrow);
    else                                   snprintf(t, n, "%d ft%s", (int)a->alt_ft % 10000, arrow);
}

/* A label's second line: the level. */
static void ad_line2(const ad_c_t *a, char *t, size_t n) { ad_level(a, t, n); }

/* The banner's word for an alert: the emergency, or the type called out. */
static const char *ad_alert_what(const ad_c_t *a, uint8_t al)
{
    return al == ADSB_AL_EMERGENCY ? adsb_emergency_name(a) : a->type;
}
#else
static uint16_t ad_rng_val(void)  { return ais_range_val(s_ad_cfg.units, s_ad_cfg.range); }
static float    ad_range_nm(void) { return ais_range_nm(s_ad_cfg.units, s_ad_cfg.range); }
static uint8_t  ad_rng_step(uint8_t i, int32_t d) { return ais_range_step(i, d); }

/* The filter at the foot, after the count -- its words too wide for the
 * top of the glass beside the range. */
static const char *ad_show_name(void) { return ""; }
#define AD_FOOT_SEP " " LV_SYMBOL_BULLET " "      /* "AIS-catcher · 12 moving" inside the glass */
static const char *ad_show_foot(void)
{
    static const char *const SHOW[] = { "", " ships", " moving" };
    return SHOW[s_ad_cfg.show < AIS_SHOWS ? s_ad_cfg.show : 0];
}

static void    ad_key(const ad_c_t *a, char *k)        { snprintf(k, AD_KEY_N, "%09lu", (unsigned long)a->mmsi); }
static bool    ad_is(const ad_c_t *a, const char *k)   { return a->mmsi == (uint32_t)strtoul(k, NULL, 10); }
static uint8_t ad_alert(const ad_c_t *a)               { return ais_alert(a, s_ad_cfg.watch); }
static bool    ad_shown(const ad_c_t *a)               { return ais_shown(a, s_ad_cfg.show, s_ad_cfg.watch); }
static uint32_t ad_base_colour(const ad_c_t *a)        { return AD_KIND[ais_kind(a)]; }
static bool     ad_places_ok(const uint8_t *p, size_t n) { return ais_port_ok(p, n); }

static const char *ad_name(const ad_c_t *a, char *b, size_t n)
{
    if (a->name[0]) return a->name;
    snprintf(b, n, "%09lu", (unsigned long)a->mmsi);
    return b;
}

/* A label's second line: its speed under way; else moored, at anchor,
 * aground, or stopped; nothing for an aid or a base station. */
static void ad_line2(const ad_c_t *a, char *t, size_t n)
{
    const uint8_t k = ais_kind(a);
    if (k == AIS_K_ATON || k == AIS_K_BASE)  t[0] = 0;
    else if (ais_moving(a))                  snprintf(t, n, "%d.%d kn", a->sog_dk / 10, a->sog_dk % 10);
    else if (a->nav == 5)                    snprintf(t, n, "moored");
    else if (a->nav == 1)                    snprintf(t, n, "at anchor");
    else if (a->nav == 6)                    snprintf(t, n, "aground");
    else if (a->sog_dk >= 0)                 snprintf(t, n, "stopped");
    else                                     t[0] = 0;
}

static const char *ad_alert_what(const ad_c_t *a, uint8_t al)
{
    if (al == AIS_AL_EMERGENCY) return ais_emergency_name(a);
    const char *t = ais_type_name(a);
    return t[0] ? t : "Ship";
}
#endif

static bool ad_have_pos(void) { return s_ad_have_cfg && s_ad_cfg.lat_e6 != AD_NO_POS; }

static void ad_set_view(void)
{
    adsb_view_set(&s_ad_view, s_ad_cfg.lat_e6 / 1e6, s_ad_cfg.lon_e6 / 1e6, ad_range_nm(), AD_R);
}

/* LVGL's draws to a canvas, a batch at a time: finished, and begun again. */
typedef struct { lv_obj_t *canvas; lv_layer_t layer; int n; } ad_layer_t;

static void ad_layer_begin(ad_layer_t *l, lv_obj_t *canvas)
{
    l->canvas = canvas;
    l->n = 0;
    lv_canvas_init_layer(canvas, &l->layer);
}

static void ad_layer_count(ad_layer_t *l)
{
    if (++l->n < AD_BATCH) return;
    lv_canvas_finish_layer(l->canvas, &l->layer);
    lv_canvas_init_layer(l->canvas, &l->layer);
    l->n = 0;
}

static void ad_layer_end(ad_layer_t *l) { lv_canvas_finish_layer(l->canvas, &l->layer); }

static void ad_text(ad_layer_t *l, const lv_font_t *f, uint32_t hex, int x, int y, int w,
                    lv_text_align_t align, const char *s)
{
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.font = f;
    d.color = lv_color_hex(hex);
    d.align = align;
    d.text = s;
    d.text_local = 1;               /* copied: the caller's buffer goes */
    const lv_area_t a = { x, y, x + w - 1, y + lv_font_get_line_height(f) * 2 };
    lv_draw_label(&l->layer, &d, &a);
    ad_layer_count(l);
}

#if LV_FONT_MONTSERRAT_12
#define AD_FONT_S (&lv_font_montserrat_12)
#else
#define AD_FONT_S (&lv_font_montserrat_14)
#endif

/* The range's label: "50 NM", and the filter if one is on. */
static void ad_range_text(char *t, size_t n)
{
    snprintf(t, n, "%u %s%s", (unsigned)ad_rng_val(), adsb_unit_name(s_ad_cfg.units), ad_show_name());
}

/* The plate as wide as the range's label is now, or the battery's row with
 * the padlock beside it, whichever is wider. */
static void ad_set_plate(void)
{
    char t[32];
    lv_point_t sz;
    ad_range_text(t, sizeof t);
    lv_text_get_size(&sz, t, &lv_font_montserrat_20, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    int half = sz.x / 2 + 6;
    if (half < BATT_W / 2 + 30) half = BATT_W / 2 + 30;
    s_ad_plate = (lv_area_t){ CX - half, 0, CX + half, KNOB_BATT_Y + 24 };
}

/* A place's label kept among the nearest AD_APT_LABELS: a nearer one in
 * the farthest's place. */
static void ad_keep_place(int ix, int iy, const char *name)
{
    const int32_t d2 = (ix - CX) * (ix - CX) + (iy - CY) * (iy - CY);
    int at = s_ad_apt_n;
    if (at == AD_APT_LABELS) {
        at = 0;
        for (int j = 1; j < AD_APT_LABELS; j++)
            if (s_ad_apt_lab[j].d2 > s_ad_apt_lab[at].d2) at = j;
        if (s_ad_apt_lab[at].d2 <= d2) return;
    } else {
        s_ad_apt_n++;
    }
    ad_apt_lab_t *k = &s_ad_apt_lab[at];
    k->x = (int16_t)ix;
    k->y = (int16_t)iy;
    k->d2 = d2;
    strlcpy(k->code, name, sizeof k->code);
}

#if ADSB_FACE
/* The airports: every one near, from close in; only the large far out,
 * and the nearest named -- in the scene, where nothing else is. */
static void ad_draw_places(uint16_t *b, float nm)
{
    s_ad_apt_n = 0;
    if (!s_ad_tapt || !(s_ad_cfg.opts & NET_ADSB_AIRPORTS)) return;
    const uint16_t dot = ad_565(AD_APT);
    const int32_t dlat = (int32_t)(nm / 60.0f * 1e4f);
    const size_t n = adsb_apt_count(s_ad_tapt);
    for (size_t i = adsb_apt_from(s_ad_tapt, (int32_t)(s_ad_view.lat0 * 1e4) - dlat); i < n; i++) {
        adsb_apt_t a;
        adsb_apt_get(s_ad_tapt, i, &a);
        if (a.lat > (int32_t)(s_ad_view.lat0 * 1e4) + dlat) break;
        if (!a.large && nm > 100) continue;
        float x, y;
        adsb_project(&s_ad_view, a.lat / 1e4, a.lon / 1e4, &x, &y);
        if (x * x + y * y > (AD_R - 6) * (AD_R - 6)) continue;
        const int ix = CX + (int)lroundf(x), iy = CY + (int)lroundf(y);
        if (ix >= s_ad_plate.x1 - 44 && ix <= s_ad_plate.x2 && iy <= s_ad_plate.y2 + 8) continue;
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++) ad_px(b, ix + dx, iy + dy, dot);
        if (!a.large && nm > 50) continue;
        ad_keep_place(ix, iy, a.code);
    }
}
#else
/* The harbours: every one near, and the nearest named -- in the scene,
 * where nothing else is. */
static void ad_draw_places(uint16_t *b, float nm)
{
    s_ad_apt_n = 0;
    if (!s_ad_tapt || !(s_ad_cfg.opts & NET_AIS_PORTS)) return;
    const uint16_t dot = ad_565(AD_APT);
    const int32_t dlat = (int32_t)(nm / 60.0f * 1e4f) + 1;
    const size_t n = ais_port_count(s_ad_tapt);
    for (size_t i = ais_port_from(s_ad_tapt, (int32_t)(s_ad_view.lat0 * 1e4) - dlat); i < n; i++) {
        ais_port_t p;
        ais_port_get(s_ad_tapt, i, &p);
        if (p.lat > (int32_t)(s_ad_view.lat0 * 1e4) + dlat) break;
        float x, y;
        adsb_project(&s_ad_view, p.lat / 1e4, p.lon / 1e4, &x, &y);
        if (x * x + y * y > (AD_R - 6) * (AD_R - 6)) continue;
        const int ix = CX + (int)lroundf(x), iy = CY + (int)lroundf(y);
        if (ix >= s_ad_plate.x1 - 44 && ix <= s_ad_plate.x2 && iy <= s_ad_plate.y2 + 8) continue;
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++) ad_px(b, ix + dx, iy + dy, dot);
        ad_keep_place(ix, iy, p.name);
    }
}
#endif

static void ad_draw_map(void)
{
    uint16_t *b = s_ad_map;
    const uint16_t bg = ad_565(AD_BG);
    for (uint32_t i = 0; i < s_ad_stride * AD_W; i++) b[i] = bg;
    ad_set_plate();
    if (!ad_have_pos()) return;
    ad_set_view();
    const float nm = ad_range_nm();

    /* Faint axes, north-south and east-west. */
    const uint16_t axis = ad_565(AD_AXIS);
    ad_line(b, CX, CY - AD_R, CX, CY + AD_R, axis);
    ad_line(b, CX - AD_R, CY, CX + AD_R, CY, axis);

    /* The coasts and borders near: a run's box round the middle first. */
    if (s_ad_tmap && (s_ad_cfg.opts & AD_OPT_COAST)) {
        const uint16_t coast = ad_565(AD_COAST), border = ad_565(AD_BORDER);
        const size_t runs = adsb_map_runs(s_ad_tmap);
        for (size_t r = 0; r < runs; r++) {
            adsb_run_t run;
            if (!adsb_map_run(s_ad_tmap, r, &s_ad_view, nm * 1.05f, &run)) continue;
            const uint16_t c = run.kind == ADSB_RUN_COAST ? coast : border;
            int32_t la = run.lat, lo = run.lon;
            float px, py;
            adsb_project(&s_ad_view, la / 1e4, lo / 1e4, &px, &py);
            for (uint16_t k = 0; k < run.steps; k++) {
                int32_t dla, dlo;
                adsb_run_step(&run, k, &dla, &dlo);
                la += dla;
                lo += dlo;
                float qx, qy;
                adsb_project(&s_ad_view, la / 1e4, lo / 1e4, &qx, &qy);
                ad_line(b, CX + px, CY + py, CX + qx, CY + qy, c);
                px = qx;
                py = qy;
            }
        }
    }

    /* The rings, the half brighter, and the compass round the edge. */
    ad_circle(b, AD_R / 4, ad_565(AD_RING));
    ad_circle(b, AD_R / 2, ad_565(AD_RING_HALF));
    ad_circle(b, AD_R * 3 / 4, ad_565(AD_RING));
    ad_circle(b, AD_R, ad_565(AD_RING_HALF));
    const uint16_t tick = ad_565(AD_TICK);
    for (int deg = 0; deg < 360; deg += 10) {
        const float a = (float)deg * (3.14159265f / 180.0f), s = sinf(a), c = cosf(a);
        const int len = deg % 90 == 0 ? 12 : deg % 30 == 0 ? 8 : 4;
        ad_line(b, CX + s * (AD_R - len), CY - c * (AD_R - len), CX + s * AD_R, CY - c * AD_R, tick);
    }
    for (int d = -3; d <= 3; d++) {                 /* the middle: the knob's place */
        ad_px(b, CX + d, CY, tick);
        ad_px(b, CX, CY + d, tick);
    }

    ad_draw_places(b, nm);
}

static bool ad_box_free(const lv_area_t *boxes, int n, const lv_area_t *a)
{
    for (int i = 0; i < n; i++)
        if (a->x1 <= boxes[i].x2 && boxes[i].x1 <= a->x2 && a->y1 <= boxes[i].y2 && boxes[i].y1 <= a->y2)
            return false;
    return true;
}

static uint32_t ad_colour(const ad_c_t *a)
{
    const uint8_t al = ad_alert(a);
    const uint32_t c = al == AD_AL_EMERG ? AD_EMERGENCY : al != AD_AL_NONE ? AD_WATCHED : ad_base_colour(a);
    return a->seen_s > AD_STALE_S && al != AD_AL_EMERG ? ad_dim(c) : c;
}

/* A label's box inside the radar, every corner of it. */
static bool ad_in_glass(const lv_area_t *a)
{
    const int32_t xs[2] = { a->x1 - CX, a->x2 - CX }, ys[2] = { a->y1 - CY, a->y2 - CY };
    for (int i = 0; i < 4; i++)
        if (xs[i & 1] * xs[i & 1] + ys[i >> 1] * ys[i >> 1] > (AD_R - 2) * (AD_R - 2)) return false;
    return true;
}

/* Where each aircraft is drawn, at the range now: off when the filter or
 * the radar's edge leaves it out. */
static void ad_place(void)
{
    for (int i = 0; i < (s_ad_n > 0 ? s_ad_n : 0); i++) {
        const ad_c_t *a = &s_ad_ac[i];
        ad_xy_t *p = &s_ad_xy[i];
        float x, y;
        adsb_project(&s_ad_view, a->lat, a->lon, &x, &y);
        p->on = ad_shown(a) && x * x + y * y <= (AD_R - 3) * (AD_R - 3);
        p->x = (int16_t)(CX + lroundf(x));
        p->y = (int16_t)(CY + lroundf(y));
    }
}

static void ad_ring(ad_layer_t *l, int x, int y, lv_color_t c)
{
    lv_draw_arc_dsc_t d;
    lv_draw_arc_dsc_init(&d);
    d.color = c;
    d.center.x = x;
    d.center.y = y;
    d.radius = 12;
    d.width = 2;
    d.start_angle = 0;
    d.end_angle = 360;
    lv_draw_arc(&l->layer, &d);
    ad_layer_count(l);
}

#if ADSB_FACE
/* An aircraft: an arrow along its track -- the tip ahead, the tail's
 * corners either side behind -- or, without one, a square. */
static void ad_shape(ad_layer_t *l, const ad_c_t *a, int x, int y, lv_color_t col)
{
    if (a->track >= 0) {
        const float t = (float)a->track * (3.14159265f / 180.0f);
        lv_draw_triangle_dsc_t d;
        lv_draw_triangle_dsc_init(&d);
        d.color = col;
        d.opa = LV_OPA_COVER;
        const float r[3] = { 8, 6, 6 }, off[3] = { 0, 2.44f, -2.44f };
        for (int k = 0; k < 3; k++) {
            d.p[k].x = x + (int32_t)lroundf(r[k] * sinf(t + off[k]));
            d.p[k].y = y - (int32_t)lroundf(r[k] * cosf(t + off[k]));
        }
        lv_draw_triangle(&l->layer, &d);
    } else {
        lv_draw_rect_dsc_t d;
        lv_draw_rect_dsc_init(&d);
        d.bg_color = col;
        d.radius = 2;
        const lv_area_t sq = { x - 3, y - 3, x + 3, y + 3 };
        lv_draw_rect(&l->layer, &d, &sq);
    }
    ad_layer_count(l);
}
#else
/* A ship under way: a slim arrow along its course; at rest, a dot. An aid
 * to navigation a diamond, a base station a square, a SAR aircraft an
 * aircraft's arrow. */
static void ad_shape(ad_layer_t *l, const ad_c_t *a, int x, int y, lv_color_t col)
{
    const uint8_t k = ais_kind(a);
    const int c = ais_course(a);
    if (k == AIS_K_ATON) {
        lv_draw_triangle_dsc_t d;
        lv_draw_triangle_dsc_init(&d);
        d.color = col;
        d.opa = LV_OPA_COVER;
        for (int h = -1; h <= 1; h += 2) {
            d.p[0] = (lv_point_precise_t){ x - 5, y };
            d.p[1] = (lv_point_precise_t){ x + 5, y };
            d.p[2] = (lv_point_precise_t){ x, y + 5 * h };
            lv_draw_triangle(&l->layer, &d);
            ad_layer_count(l);
        }
        return;
    }
    if (c >= 0 && (ais_moving(a) || k == AIS_K_SAR_AIRCRAFT)) {
        const float t = (float)c * (3.14159265f / 180.0f);
        lv_draw_triangle_dsc_t d;
        lv_draw_triangle_dsc_init(&d);
        d.color = col;
        d.opa = LV_OPA_COVER;
        const bool air = k == AIS_K_SAR_AIRCRAFT;
        const float r[3] = { air ? 8.0f : 10.0f, 6, 6 }, w = air ? 2.44f : 2.7f, off[3] = { 0, w, -w };
        for (int j = 0; j < 3; j++) {
            d.p[j].x = x + (int32_t)lroundf(r[j] * sinf(t + off[j]));
            d.p[j].y = y - (int32_t)lroundf(r[j] * cosf(t + off[j]));
        }
        lv_draw_triangle(&l->layer, &d);
    } else {
        lv_draw_rect_dsc_t d;
        lv_draw_rect_dsc_init(&d);
        d.bg_color = col;
        d.radius = k == AIS_K_BASE ? 0 : LV_RADIUS_CIRCLE;
        const int h = k == AIS_K_BASE ? 3 : 3;
        const lv_area_t sq = { x - h, y - h, x + h, y + h };
        lv_draw_rect(&l->layer, &d, &sq);
    }
    ad_layer_count(l);
}
#endif

static void ad_banner(void);
static void ad_show_all(void);

/* The scene: the map, the aircraft over it, and the labels -- the radar's
 * own first, then the aircraft's nearest first, then the airports' --
 * each where none before it is. The banner's room kept while a card hides
 * it, so that it comes back over nothing when the card goes. */
static void ad_draw_scene(void)
{
    static lv_area_t boxes[AD_FIXED + AD_LABELS + AD_APT_LABELS];
    memcpy(s_ad_clean, s_ad_map, (size_t)s_ad_stride * AD_W * sizeof s_ad_clean[0]);
    ad_place();
    ad_banner();
    int nb = 0, labelled = 0;
    boxes[nb++] = s_ad_plate;
    boxes[nb++] = (lv_area_t){ CX - 80, AD_GEAR_Y - 24, CX + 80, AD_W - 1 };   /* the gear, the feed's state */
    if (s_ad_alert_up)
        boxes[nb++] = (lv_area_t){ CX - 125, AD_BANNER_Y - 2, CX + 125, AD_BANNER_Y + 26 };
    ad_layer_t l;
    ad_layer_begin(&l, s_ad_cleanc);
    if (ad_have_pos()) {
        /* The half ring's distance, on it to the north-east of the middle;
         * east and west at the edge (north is the range's, south the gear's). */
        char t[12];
        const uint16_t half = ad_rng_val();
        if (half % 2) snprintf(t, sizeof t, "%u.5", (unsigned)(half / 2));
        else          snprintf(t, sizeof t, "%u", (unsigned)(half / 2));
        const int hx = CX + (int)(AD_R / 2 * 0.707f) + 3, hy = CY - (int)(AD_R / 2 * 0.707f) - 14;
        ad_text(&l, AD_FONT_S, AD_RING_HALF + 0x204020, hx, hy, 40, LV_TEXT_ALIGN_LEFT, t);
        boxes[nb++] = (lv_area_t){ hx, hy, hx + 30, hy + 14 };
        ad_text(&l, AD_FONT_S, AD_TICK, CX + AD_R - 22, CY - 8, 14, LV_TEXT_ALIGN_LEFT, "E");
        boxes[nb++] = (lv_area_t){ CX + AD_R - 24, CY - 9, CX + AD_R, CY + 8 };
        ad_text(&l, AD_FONT_S, AD_TICK, CX - AD_R + 10, CY - 8, 14, LV_TEXT_ALIGN_LEFT, "W");
        boxes[nb++] = (lv_area_t){ CX - AD_R, CY - 9, CX - AD_R + 26, CY + 8 };
    }
    for (int i = 0; i < (s_ad_n > 0 ? s_ad_n : 0); i++) {
        const ad_c_t *a = &s_ad_ac[i];
        const ad_xy_t *p = &s_ad_xy[i];
        if (!p->on) continue;
        ad_shape(&l, a, p->x, p->y, lv_color_hex(ad_colour(a)));
        /* An emergency ringed red; the card's contact white, by s_ad_selring. */
        if (ad_alert(a) == AD_AL_EMERG) ad_ring(&l, p->x, p->y, lv_color_hex(AD_EMERGENCY));
        if (labelled >= AD_LABELS) continue;
        /* Its label right of it, else left; none where it would leave the
         * radar or cover another. As wide as its longer line. */
        char t[48], lv[24], nm_b[12];
        ad_line2(a, lv, sizeof lv);
        snprintf(t, sizeof t, "%.*s\n%s", AD_NAME_MAX, ad_name(a, nm_b, sizeof nm_b), lv);
        const char *nl = strchr(t, '\n');
        const int32_t w = LV_MAX(lv_text_get_width(t, (uint32_t)(nl - t), AD_FONT_S, 0),
                                 lv_text_get_width(nl + 1, (uint32_t)strlen(nl + 1), AD_FONT_S, 0)) + 2;
        lv_area_t box = { p->x + 8, p->y - 15, p->x + 8 + w, p->y + 14 };
        bool left = false;
        if (!ad_in_glass(&box) || !ad_box_free(boxes, nb, &box)) {
            box.x1 = p->x - 8 - w;
            box.x2 = p->x - 8;
            left = true;
            if (!ad_in_glass(&box) || !ad_box_free(boxes, nb, &box)) continue;
        }
        boxes[nb++] = box;
        labelled++;
        ad_text(&l, AD_FONT_S, ad_colour(a), box.x1, box.y1, w + 1, left ? LV_TEXT_ALIGN_RIGHT : LV_TEXT_ALIGN_LEFT, t);
    }
    /* The places' names, clear of every label and every contact. */
    for (int i = 0; i < s_ad_apt_n; i++) {
        const ad_apt_lab_t *k = &s_ad_apt_lab[i];
        const int32_t w = lv_text_get_width(k->code, strlen(k->code), AD_FONT_S, 0);
        const lv_area_t box = { k->x + 4, k->y - 7, k->x + 4 + w, k->y + 7 };
        if (!ad_in_glass(&box) || !ad_box_free(boxes, nb, &box)) continue;
        bool clear = true;
        for (int j = 0; j < (s_ad_n > 0 ? s_ad_n : 0) && clear; j++)
            clear = !s_ad_xy[j].on || s_ad_xy[j].x < box.x1 - 6 || s_ad_xy[j].x > box.x2 + 6 ||
                    s_ad_xy[j].y < box.y1 - 6 || s_ad_xy[j].y > box.y2 + 6;
        if (!clear) continue;
        boxes[nb++] = box;
        ad_text(&l, AD_FONT_S, ad_dim(AD_APT), box.x1, box.y1, w + 2, LV_TEXT_ALIGN_LEFT, k->code);
    }
    ad_layer_end(&l);
    ad_show_all();
}

/* The wedge the sweep covers, as an area of the glass: the middle and its
 * edge from `from` to `to`, degrees clockwise from north. */
static void ad_wedge(int from, int to, lv_area_t *a)
{
    a->x1 = a->x2 = CX;
    a->y1 = a->y2 = CY;
    for (int d = from; ; d += AD_SWEEP_STEP) {
        if (d > to) d = to;
        const float r = (float)d * (3.14159265f / 180.0f);
        const int x = CX + (int)lroundf(AD_R * sinf(r)), y = CY - (int)lroundf(AD_R * cosf(r));
        if (x < a->x1) a->x1 = x;
        if (x > a->x2) a->x2 = x;
        if (y < a->y1) a->y1 = y;
        if (y > a->y2) a->y2 = y;
        if (d == to) break;
    }
    a->x1 -= 2; a->y1 -= 2; a->x2 += 2; a->y2 += 2;
}

/* Each pixel's slice of the glass, once: AD_SWEEP_STEP degrees clockwise
 * from north. */
static void ad_slices(void)
{
    for (int y = 0; y < AD_W; y++)
        for (int x = 0; x < AD_W; x++) {
            const int dx = x - CX, dy = y - CY;
            uint8_t s = 0xFF;
            if (dx * dx + dy * dy <= AD_R * AD_R) {
                float deg = atan2f((float)dx, (float)-dy) * (180.0f / 3.14159265f);
                if (deg < 0) deg += 360.0f;
                s = (uint8_t)((int)(deg / AD_SWEEP_STEP) % AD_SLICES);
            }
            s_ad_slice[y * AD_W + x] = s;
        }
}

static bool ad_on_plate(int x, int y)
{
    return x >= s_ad_plate.x1 && x <= s_ad_plate.x2 && y >= s_ad_plate.y1 && y <= s_ad_plate.y2;
}

/* A pixel with k/256 of the sweep's colour over it. */
static inline uint16_t ad_mix(uint16_t p, int k)
{
    enum { SR = (AD_SWEEP >> 19) & 0x1F, SG = (AD_SWEEP >> 10) & 0x3F, SB = (AD_SWEEP >> 3) & 0x1F };
    const int q = 256 - k;
    return (uint16_t)(((((p >> 11) * q + SR * k) >> 8) << 11) |
                      (((((p >> 5) & 0x3F) * q + SG * k) >> 8) << 5) |
                      (((p & 0x1F) * q + SB * k) >> 8));
}

/* The box round what the sweep changed: one area. Strips of rows round the
 * wedge alone are fewer pixels, but LVGL's cost is mostly per area and per
 * draw-buffer chunk, and on the knob they took more. x1 > x2: none. */
static lv_area_t s_ad_dirty = { AD_W, AD_W, -1, -1 };

static void ad_mark(int y, int x1, int x2)
{
    if (x1 < s_ad_dirty.x1) s_ad_dirty.x1 = x1;
    if (x2 > s_ad_dirty.x2) s_ad_dirty.x2 = x2;
    if (y < s_ad_dirty.y1) s_ad_dirty.y1 = y;
    if (y > s_ad_dirty.y2) s_ad_dirty.y2 = y;
}

/* The box invalidated (or forgotten), from an even column to an odd one: the
 * rows of the draw buffer and of the canvas then start on the same word, and
 * LVGL copies them a word at a time, not a byte. */
static void ad_dirty_done(bool invalidate)
{
    if (invalidate && s_ad_dirty.x1 <= s_ad_dirty.x2) {
        lv_area_t a = s_ad_dirty;
        a.x1 &= ~1;
        a.x2 = LV_MIN(a.x2 | 1, AD_W - 1);
        lv_obj_invalidate_area(s_ad_scene, &a);
    }
    s_ad_dirty = (lv_area_t){ AD_W, AD_W, -1, -1 };
}

/* The sweep's trail on the picture shown, within `a`: each slice behind the
 * line fainter than the one before it, and the one it leaves the scene's
 * again; round the middle every pixel, where a slice is narrower than the
 * line. `clear`: the scene's alone there, the trail and the line gone. */
static void ad_trail(const lv_area_t *a, bool clear)
{
    static const uint8_t OPA[AD_TRAIL] = { 64, 50, 38, 28, 20, 13, 8, 4 };
    enum { KEEP = 0xFF, SCENE = 0xFE };
    /* What each slice gets this step: its fade, the scene again, or nothing. */
    uint8_t act[256];
    memset(act, KEEP, sizeof act);
    const int ahead = s_ad_sweep_deg / AD_SWEEP_STEP;      /* the slice the line starts */
    for (int s = 0; s < AD_SLICES; s++) {
        const int age = (ahead - 1 - s + 2 * AD_SLICES) % AD_SLICES;
        act[s] = age < AD_TRAIL ? OPA[age] : age == AD_TRAIL ? SCENE : KEEP;
    }
    const int x1 = LV_MAX(a->x1, 0), x2 = LV_MIN(a->x2, AD_W - 1);
    const int y1 = LV_MAX(a->y1, 0), y2 = LV_MIN(a->y2, AD_W - 1);
    if (x1 > x2 || y1 > y2) return;
    for (int y = y1; y <= y2; y++) {
        const uint16_t *c = s_ad_clean + (uint32_t)y * s_ad_stride;
        uint16_t *o = s_ad_buf + (uint32_t)y * s_ad_stride;
        if (clear) {
            memcpy(o + x1, c + x1, (size_t)(x2 - x1 + 1) * sizeof *o);
            continue;
        }
        /* The middle's columns on this row: every pixel there done. */
        const int dy = y - CY, r2 = AD_HUB * AD_HUB - dy * dy;
        int hx1 = AD_W, hx2 = -1;
        if (r2 >= 0) {
            int h = (int)sqrtf((float)r2);
            while ((h + 1) * (h + 1) <= r2) h++;
            while (h * h > r2) h--;
            hx1 = CX - h;
            hx2 = CX + h;
        }
        const uint8_t *sl = s_ad_slice + (uint32_t)y * AD_W;
        for (int x = x1; x <= x2; x++) {
            const uint8_t g = act[sl[x]];
            if (g == KEEP) {
                if (x >= hx1 && x <= hx2) o[x] = c[x];
            } else {
                o[x] = g == SCENE ? c[x] : ad_mix(c[x], g);
            }
        }
        /* Nothing of it on the plate: the scene's there, as it was. */
        if (y >= s_ad_plate.y1 && y <= s_ad_plate.y2) {
            const int p1 = LV_MAX(x1, s_ad_plate.x1), p2 = LV_MIN(x2, s_ad_plate.x2);
            if (p1 <= p2) memcpy(o + p1, c + p1, (size_t)(p2 - p1 + 1) * sizeof *o);
        }
    }
    ad_mark(y1, x1, x2);
    ad_mark(y2, x1, x2);
}

/* The sweep's line over the trail, from the middle to the edge, two pixels
 * wide; next step its pixels are the trail's, done again. */
static void ad_sweep_line(void)
{
    const float r = (float)s_ad_sweep_deg * (3.14159265f / 180.0f);
    const int xb = CX + (int)lroundf(AD_R * sinf(r)), yb = CY - (int)lroundf(AD_R * cosf(r));
    int xa = CX, ya = CY;
    const int dx = abs(xb - xa), sx = xa < xb ? 1 : -1;
    const int dy = -abs(yb - ya), sy = ya < yb ? 1 : -1;
    const bool steep = -dy > dx;
    int err = dx + dy;
    for (;;) {
        for (int k = 0; k < 2; k++) {
            const int x = xa + (steep ? k : 0), y = ya + (steep ? 0 : k), ex = x - CX, ey = y - CY;
            if ((unsigned)x >= AD_W || (unsigned)y >= AD_W || ex * ex + ey * ey > AD_R * AD_R || ad_on_plate(x, y))
                continue;
            uint16_t *o = s_ad_buf + (uint32_t)y * s_ad_stride + (uint32_t)x;
            *o = ad_mix(*o, 150);
            ad_mark(y, x, x);
        }
        if (xa == xb && ya == yb) break;
        const int e2 = 2 * err;
        if (e2 >= dy) { err += dy; xa += sx; }
        if (e2 <= dx) { err += dx; ya += sy; }
    }
}

/* The trail from `from` to `to`, degrees that may run past north either
 * way: painted, or cleared -- in two pieces across north. */
static void ad_trail_wedge(int from, int to, bool clear)
{
    while (from < 0) { from += 360; to += 360; }
    const int span[2][2] = { { from, LV_MIN(to, 360) }, { 0, to - 360 } };
    for (int i = 0; i < (to > 360 ? 2 : 1); i++) {
        lv_area_t a;
        ad_wedge(span[i][0], span[i][1], &a);
        ad_trail(&a, clear);
    }
}

/* The picture shown, the scene drawn again: the scene, with the trail and
 * the line on it while the sweep goes. */
static void ad_show_all(void)
{
    memcpy(s_ad_buf, s_ad_clean, (size_t)s_ad_stride * AD_W * sizeof s_ad_buf[0]);
    if (s_ad_swept) {
        ad_trail_wedge(s_ad_sweep_deg - (AD_TRAIL + 1) * AD_SWEEP_STEP, s_ad_sweep_deg, false);
        ad_sweep_line();
    }
    ad_dirty_done(false);
    lv_obj_invalidate(s_ad_scene);
}

static void ad_sweep_step(void)
{
    const bool on = s_ad_slice && (s_ad_cfg.opts & AD_OPT_SWEEP) && ad_have_pos() && !screen_dark() &&
                    s_edit == ED_NONE && !s_asking && !addresses_up() && !s_ad_sel[0];
    if (!on) {
        /* Stopped: its trail and line taken off, once. */
        if (s_ad_swept) {
            s_ad_swept = false;
            ad_trail_wedge(s_ad_sweep_deg - (AD_TRAIL + 1) * AD_SWEEP_STEP, s_ad_sweep_deg + AD_SWEEP_STEP, true);
            ad_dirty_done(true);
        }
        return;
    }
    /* A step on: the old trail and the slice it leaves done again, to the
     * new line. */
    const uint32_t t0 = lv_tick_get();
    s_ad_swept = true;
    s_ad_sweep_deg = (s_ad_sweep_deg + AD_SWEEP_STEP) % 360;
    ad_trail_wedge(s_ad_sweep_deg - (AD_TRAIL + 1) * AD_SWEEP_STEP, s_ad_sweep_deg, false);
    ad_sweep_line();
    ad_dirty_done(true);
    const int ms = (int)lv_tick_elaps(t0);
    if (ms > atomic_load(&s_ad_sweep_ms)) atomic_store(&s_ad_sweep_ms, ms);
}

static const ad_c_t *ad_find(const char *key)
{
    for (int i = 0; i < (s_ad_n > 0 ? s_ad_n : 0); i++)
        if (ad_is(&s_ad_ac[i], key)) return &s_ad_ac[i];
    return NULL;
}

static void ad_card_close(void);

#if ADSB_FACE
/* An aircraft's card: its callsign; type and registration; its route;
 * level; speed and track; distance and bearing; squawk. */
static void ad_card_rows(const ad_c_t *a)
{
    char t[64], lv[24];
    set_text(s_ad_cs, ad_name(a, NULL, 0));
    if (a->type[0] && a->reg[0])  snprintf(t, sizeof t, "%s  " LV_SYMBOL_BULLET "  %s", a->type, a->reg);
    else                          snprintf(t, sizeof t, "%s", a->type[0] ? a->type : a->reg[0] ? a->reg : a->hex);
    set_text(s_ad_c[0], t);
    set_text(s_ad_c[1], s_ad_route_cs[0] && !strcmp(s_ad_route_cs, a->flight) ? s_ad_route : "");
    ad_level(a, lv, sizeof lv);
    if (a->vrate_fpm != ADSB_VR_NONE && abs(a->vrate_fpm) > 300)
        snprintf(t, sizeof t, "%s  %+d ft/min", lv, (int)a->vrate_fpm);
    else
        snprintf(t, sizeof t, "%s", lv);
    set_text(s_ad_c[2], t);
    char gs[12] = "--- kt", tr[8] = "";
    if (a->gs_kt >= 0) snprintf(gs, sizeof gs, "%d kt", (int)a->gs_kt);
    if (a->track >= 0) snprintf(tr, sizeof tr, "%03d\xC2\xB0", (int)a->track);
    snprintf(t, sizeof t, "%s%s%s", gs, tr[0] ? "  " LV_SYMBOL_BULLET "  " : "", tr);
    set_text(s_ad_c[3], t);
    const float d = adsb_nm_in(s_ad_cfg.units, a->dist_nm);
    const int brg = (int)lroundf(a->brg) % 360;
    if (d < 10) snprintf(t, sizeof t, "%.1f %s at %03d\xC2\xB0", (double)d, adsb_unit_name(s_ad_cfg.units), brg);
    else        snprintf(t, sizeof t, "%.0f %s at %03d\xC2\xB0", (double)d, adsb_unit_name(s_ad_cfg.units), brg);
    set_text(s_ad_c[4], t);
    const char *em = adsb_emergency_name(a);
    if (em[0])               snprintf(t, sizeof t, "%s  %s", a->squawk[0] ? a->squawk : "", em);
    else if (a->squawk[0])   snprintf(t, sizeof t, "squawk %s", a->squawk);
    else                     t[0] = 0;
    set_text(s_ad_c[5], t);
    set_text_color(s_ad_c[5], em[0] ? C_DANGER : C_LABEL);
}
#else
/* A ship's card: its name; its kind and size; where it is bound and when;
 * speed and course; its status and draught; distance and bearing; its MMSI
 * and call sign -- or the emergency, in red. */
static void ad_card_rows(const ad_c_t *a)
{
    char t[72], nb[12];
    set_text(s_ad_cs, ad_name(a, nb, sizeof nb));
    const char *ty = ais_type_name(a);
    if (a->len_m && a->beam_m) snprintf(t, sizeof t, "%s%s%u x %u m", ty, ty[0] ? "  " LV_SYMBOL_BULLET "  " : "",
                                        (unsigned)a->len_m, (unsigned)a->beam_m);
    else if (a->len_m)         snprintf(t, sizeof t, "%s%s%u m", ty, ty[0] ? "  " LV_SYMBOL_BULLET "  " : "",
                                        (unsigned)a->len_m);
    else                       snprintf(t, sizeof t, "%s", ty);
    set_text(s_ad_c[0], t);
    if (a->dest[0] && a->eta_mon && a->eta_day && a->eta_h < 24 && a->eta_m < 60)
        snprintf(t, sizeof t, LV_SYMBOL_RIGHT "  %s  %02u/%02u %02u:%02u", a->dest, (unsigned)a->eta_day,
                 (unsigned)a->eta_mon, (unsigned)a->eta_h, (unsigned)a->eta_m);
    else if (a->dest[0])
        snprintf(t, sizeof t, LV_SYMBOL_RIGHT "  %s", a->dest);
    else
        t[0] = 0;
    set_text(s_ad_c[1], t);
    char sp[16] = "--- kn", co[16] = "";
    if (a->sog_dk >= 0) snprintf(sp, sizeof sp, "%d.%d kn", a->sog_dk / 10, a->sog_dk % 10);
    const int c = ais_course(a);
    if (c >= 0 && ais_moving(a)) snprintf(co, sizeof co, "%03d\xC2\xB0", c);
    snprintf(t, sizeof t, "%s%s%s", sp, co[0] ? "  " LV_SYMBOL_BULLET "  " : "", co);
    set_text(s_ad_c[2], t);
    const char *nav = ais_nav_name(a->nav);
    if (nav[0] && a->draught_dm)
        snprintf(t, sizeof t, "%s  " LV_SYMBOL_BULLET "  %u.%u m draught", nav, a->draught_dm / 10u, a->draught_dm % 10u);
    else if (a->draught_dm)
        snprintf(t, sizeof t, "%u.%u m draught", a->draught_dm / 10u, a->draught_dm % 10u);
    else
        snprintf(t, sizeof t, "%s", nav);
    set_text(s_ad_c[3], t);
    const float d = adsb_nm_in(s_ad_cfg.units, a->dist_nm);
    const int brg = (int)lroundf(a->brg) % 360;
    if (d < 10) snprintf(t, sizeof t, "%.1f %s at %03d\xC2\xB0", (double)d, adsb_unit_name(s_ad_cfg.units), brg);
    else        snprintf(t, sizeof t, "%.0f %s at %03d\xC2\xB0", (double)d, adsb_unit_name(s_ad_cfg.units), brg);
    set_text(s_ad_c[4], t);
    const char *em = ais_emergency_name(a);
    if (em[0])               snprintf(t, sizeof t, "%s  %09lu", em, (unsigned long)a->mmsi);
    else if (a->callsign[0]) snprintf(t, sizeof t, "MMSI %09lu  " LV_SYMBOL_BULLET "  %s", (unsigned long)a->mmsi,
                                      a->callsign);
    else                     snprintf(t, sizeof t, "MMSI %09lu", (unsigned long)a->mmsi);
    set_text(s_ad_c[5], t);
    set_text_color(s_ad_c[5], em[0] ? C_DANGER : C_LABEL);
}
#endif

static void ad_card_fill(void)
{
    const ad_c_t *a = s_ad_sel[0] ? ad_find(s_ad_sel) : NULL;
    if (!a) {                                         /* gone from the feed */
        ad_card_close();
        return;
    }
    /* Its ring where it is now, over the picture. */
    const ad_xy_t *p = &s_ad_xy[a - s_ad_ac];
    if (p->on) lv_obj_set_pos(s_ad_selring, p->x - 12, p->y - 12);
    vis(s_ad_selring, p->on);
    ad_card_rows(a);
    vis(s_ad_card, true);
}

/* A card comes and goes over the picture as it is: its ring an object, the
 * banner hidden and back, the scene not drawn again. */
static void ad_card_open(const char *key)
{
    strlcpy(s_ad_sel, key, sizeof s_ad_sel);
    s_ad_sel_at = lv_tick_get();
#if ADSB_FACE
    s_ad_route[0] = 0;
    s_ad_route_cs[0] = 0;
    s_ad_route_pending = false;
#endif
    vis(s_ad_banner, false);
    ad_card_fill();
}

static void ad_card_close(void)
{
    if (!s_ad_sel[0]) return;
    s_ad_sel[0] = 0;
    vis(s_ad_card, false);
    vis(s_ad_selring, false);
    vis(s_ad_banner, s_ad_alert_up);
}

static void ad_banner(void)
{
    const ad_c_t *best = NULL;
    uint8_t best_al = AD_AL_NONE;
    int more = 0;
    for (int i = 0; i < (s_ad_n > 0 ? s_ad_n : 0); i++) {
        const uint8_t al = ad_alert(&s_ad_ac[i]);
        if (al == AD_AL_NONE || !s_ad_xy[i].on) continue;
        if (al > best_al) { best = &s_ad_ac[i]; best_al = al; }  /* nearest first: the first of its kind */
        more++;
    }
    s_ad_alert_up = best != NULL;
    vis(s_ad_banner, best && !s_ad_sel[0]);          /* not over an aircraft's card */
    if (!best) return;
    char t[56], nb[12];
    const char *what = ad_alert_what(best, best_al);
    if (more > 1) snprintf(t, sizeof t, "%s  %s  +%d", what, ad_name(best, nb, sizeof nb), more - 1);
    else          snprintf(t, sizeof t, "%s  %s", what, ad_name(best, nb, sizeof nb));
    set_text(s_ad_banner, t);
    lv_obj_set_style_bg_color(s_ad_banner, best_al == AD_AL_EMERG ? lv_color_hex(AD_EMERGENCY)
                                                                   : lv_color_hex(0x3A2C08), 0);
    set_text_color(s_ad_banner, best_al == AD_AL_EMERG ? C_TEXT : C_ACCENT);
}

/* The alerts in this snapshot: one not in the last is new, and buzzes. */
static void ad_alerts(void)
{
    static char now[AD_SEEN][AD_KEY_N];
    int k = 0, fresh = AD_AL_NONE;
    for (int i = 0; i < (s_ad_n > 0 ? s_ad_n : 0) && k < AD_SEEN; i++) {
        const ad_c_t *a = &s_ad_ac[i];
        const uint8_t al = ad_alert(a);
        if (al == AD_AL_NONE || !ad_shown(a) || a->dist_nm > ad_range_nm()) continue;
        char key[AD_KEY_N];
        ad_key(a, key);
        bool seen = false;
        for (int j = 0; j < AD_SEEN && !seen; j++) seen = !strcmp(s_ad_seen[j], key);
        if (!seen && al > fresh) fresh = al;
        strlcpy(now[k++], key, sizeof now[0]);
    }
    for (int j = 0; j < AD_SEEN; j++) {
        if (j < k) memcpy(s_ad_seen[j], now[j], sizeof s_ad_seen[j]);
        else       s_ad_seen[j][0] = 0;
    }
    if (fresh > atomic_load(&s_ad_alert_new)) atomic_store(&s_ad_alert_new, fresh);
}

static void ad_labels(void)
{
    char t[32];
    ad_range_text(t, sizeof t);
    set_text(s_ad_range, t);
    int shown = 0;
    for (int i = 0; i < (s_ad_n > 0 ? s_ad_n : 0); i++) shown += s_ad_xy[i].on;
    if (s_ad_feed_ok && s_ad_n >= 0) {
        snprintf(t, sizeof t, "%s" AD_FOOT_SEP "%d%s", s_ad_feed, shown, ad_show_foot());
        /* Too wide for the glass so low (its pill's padding aside): the
         * count and the filter alone. */
        if (lv_text_get_width(t, strlen(t), &lv_font_montserrat_14, 0) > AD_FOOT_TEXT_W)
            snprintf(t, sizeof t, "%d%s", shown, ad_show_foot());
    } else {
        snprintf(t, sizeof t, "%s", s_ad_feed);
    }
    set_text(s_ad_foot, t);
    set_text_color(s_ad_foot, s_ad_feed_ok ? C_LABEL : C_WARN);
    vis(s_ad_hint, !ad_have_pos());
    vis(s_ad_hint2, !ad_have_pos());
}

static void ad_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_ad_map_dirty) {
        s_ad_map_dirty = false;
        const uint32_t t = lv_tick_get();
        ad_draw_map();
        const int ms = (int)lv_tick_elaps(t);
        if (ms > atomic_load(&s_ad_map_ms)) atomic_store(&s_ad_map_ms, ms);
        s_ad_scene_dirty = true;
    }
    if (s_ad_scene_dirty) {
        s_ad_scene_dirty = false;
        const uint32_t t = lv_tick_get();
        ad_draw_scene();
        const int ms = (int)lv_tick_elaps(t);
        if (ms > atomic_load(&s_ad_scene_ms)) atomic_store(&s_ad_scene_ms, ms);
        ad_labels();
        if (s_ad_sel[0]) ad_card_fill();
    }
    ad_sweep_step();
}

static lv_obj_t *ad_canvas(uint16_t **buf)
{
    s_ad_stride = lv_draw_buf_width_to_stride(AD_W, LV_COLOR_FORMAT_RGB565) / 2;
    *buf = heap_caps_malloc((size_t)s_ad_stride * AD_W * 2, MALLOC_CAP_SPIRAM);
    lv_obj_t *c = lv_canvas_create(s_ad);
    if (*buf) lv_canvas_set_buffer(c, *buf, AD_W, AD_W, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(c, 0, 0);
    lv_obj_remove_flag(c, LV_OBJ_FLAG_CLICKABLE);
    return c;
}

static lv_obj_t *ad_label(lv_obj_t *parent, const lv_font_t *f, lv_color_t c)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_label_set_text(l, "");
    return l;
}

static void radar_build(void)
{
    s_ad = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_ad);
    lv_obj_set_size(s_ad, AD_W, AD_W);
    lv_obj_set_pos(s_ad, 0, 0);
    lv_obj_set_style_bg_color(s_ad, C_BG, 0);
    lv_obj_set_style_bg_opa(s_ad, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_ad, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_ad, LV_OBJ_FLAG_SCROLLABLE);

    /* The scene drawn on a canvas never shown; the one shown its copy with
     * the sweep on it. */
    s_ad_cleanc = ad_canvas(&s_ad_clean);
    lv_obj_add_flag(s_ad_cleanc, LV_OBJ_FLAG_HIDDEN);
    s_ad_scene = ad_canvas(&s_ad_buf);
    lv_obj_add_event_cb(s_ad_scene, canvas_cover_cb, LV_EVENT_COVER_CHECK, NULL);
    s_ad_map = heap_caps_malloc((size_t)s_ad_stride * AD_W * 2, MALLOC_CAP_SPIRAM);
    if (!s_ad_map || !s_ad_buf || !s_ad_clean) return;   /* no PSRAM: an empty face */
    s_ad_slice = heap_caps_malloc((size_t)AD_W * AD_W, MALLOC_CAP_SPIRAM);
    if (s_ad_slice) ad_slices();                      /* else no sweep */
    ad_dirty_done(false);

    /* The card's aircraft ringed white, over the picture. */
    s_ad_selring = lv_obj_create(s_ad);
    lv_obj_remove_style_all(s_ad_selring);
    lv_obj_set_size(s_ad_selring, 25, 25);
    lv_obj_set_style_radius(s_ad_selring, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_color(s_ad_selring, C_TEXT, 0);
    lv_obj_set_style_border_width(s_ad_selring, 2, 0);
    lv_obj_remove_flag(s_ad_selring, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_ad_selring, LV_OBJ_FLAG_HIDDEN);

    s_ad_range = ad_label(s_ad, &lv_font_montserrat_20, lv_color_hex(AD_TEXT));
    lv_obj_align(s_ad_range, LV_ALIGN_TOP_MID, 0, 12);
    s_ad_foot = ad_label(s_ad, &lv_font_montserrat_14, C_LABEL);
    /* On the radar's own ground: the map's dots and lines run under it. */
    lv_obj_set_style_bg_color(s_ad_foot, lv_color_hex(AD_BG), 0);
    lv_obj_set_style_bg_opa(s_ad_foot, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_ad_foot, 6, 0);
    lv_obj_set_style_pad_hor(s_ad_foot, 6, 0);
    lv_obj_align(s_ad_foot, LV_ALIGN_CENTER, 0, AD_FOOT_Y - CY);

    /* No middle set yet: what to do about it, in the middle. */
    s_ad_hint = ad_label(s_ad, &lv_font_montserrat_20, C_WARN);
    lv_label_set_text(s_ad_hint, "NO LOCATION");
    lv_obj_align(s_ad_hint, LV_ALIGN_CENTER, 0, -24);
    s_ad_hint2 = ad_label(s_ad, &lv_font_montserrat_14, C_TEXT2);
    lv_label_set_text(s_ad_hint2, "Set the radar's middle\non the configuration page");
    lv_obj_set_style_text_align(s_ad_hint2, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_ad_hint2, LV_ALIGN_CENTER, 0, 14);

    s_ad_banner = ad_label(s_ad, &lv_font_montserrat_14, C_TEXT);
    lv_obj_set_style_bg_opa(s_ad_banner, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_ad_banner, 10, 0);
    lv_obj_set_style_pad_hor(s_ad_banner, 10, 0);
    lv_obj_set_style_pad_ver(s_ad_banner, 3, 0);
    lv_obj_align(s_ad_banner, LV_ALIGN_TOP_MID, 0, AD_BANNER_Y);
    lv_obj_add_flag(s_ad_banner, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *g = lv_obj_create(s_ad);
    lv_obj_remove_style_all(g);
    lv_obj_set_size(g, 40, 40);
    lv_obj_align(g, LV_ALIGN_CENTER, 0, AD_GEAR_Y - CY);
    lv_obj_set_style_radius(g, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(g, C_BG1, 0);
    lv_obj_set_style_bg_opa(g, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(g, C_SUBTLE, 0);
    lv_obj_set_style_border_width(g, 2, 0);
    lv_obj_remove_flag(g, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(g, LV_OBJ_FLAG_SCROLLABLE);
    s_ad_gear = ad_label(g, &lv_font_montserrat_20, C_TEXT2);
    lv_label_set_text(s_ad_gear, LV_SYMBOL_SETTINGS);
    lv_obj_center(s_ad_gear);

    /* An aircraft's card: over the radar, under the address card. */
    s_ad_card = lv_obj_create(s_ad);
    lv_obj_set_size(s_ad_card, 250, 196);
    lv_obj_align(s_ad_card, LV_ALIGN_CENTER, 0, -4);
    lv_obj_set_style_radius(s_ad_card, 18, 0);
    lv_obj_set_style_bg_color(s_ad_card, C_BG1, 0);
    lv_obj_set_style_bg_opa(s_ad_card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_ad_card, C_ACCENT, 0);
    lv_obj_set_style_border_width(s_ad_card, 2, 0);
    lv_obj_set_style_pad_all(s_ad_card, 0, 0);
    lv_obj_remove_flag(s_ad_card, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(s_ad_card, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_ad_card, LV_OBJ_FLAG_HIDDEN);
    s_ad_cs = ad_label(s_ad_card, &lv_font_montserrat_28, C_TEXT);
    lv_obj_align(s_ad_cs, LV_ALIGN_TOP_MID, 0, 10);
    static const int16_t Y[6] = { 46, 68, 94, 120, 142, 164 };
    for (int i = 0; i < 6; i++) {
        s_ad_c[i] = ad_label(s_ad_card, i == 2 ? &lv_font_montserrat_20 : &lv_font_montserrat_14,
                             i == 1 ? C_ACCENT : i == 2 ? C_TEXT : i == 0 ? C_LABEL : C_TEXT2);
        lv_label_set_long_mode(s_ad_c[i], LV_LABEL_LONG_DOT);
        lv_obj_set_width(s_ad_c[i], 226);
        lv_obj_set_style_text_align(s_ad_c[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(s_ad_c[i], LV_ALIGN_TOP_MID, 0, Y[i] - (i == 2 ? 3 : 0));
    }

    if (s_ad_have_cfg) ad_set_view();
    ad_labels();
    s_ad_timer = lv_timer_create(ad_timer_cb, AD_SWEEP_MS, NULL);
}

static void radar_update(const ui_state_t *st)
{
    (void)st;
    if (!s_ad_card) return;
    /* A card left open goes on its own, as the address card does. */
    if (s_ad_sel[0] && lv_tick_elaps(s_ad_sel_at) >= 20000) ad_card_close();
}

/* Every 15 ms, on the LVGL task (detents_cb): the knob's detents, a range
 * each, and a range at rest long enough taken. */
static void radar_tick(void)
{
    const int d = atomic_exchange(&s_ad_detents, 0);
    if (d && s_ad_card) {
        const uint8_t r = ad_rng_step(s_ad_cfg.range, d);
        if (r != s_ad_cfg.range) {
            s_ad_cfg.range = r;
            atomic_fetch_add(&s_ad_steps, 1);
            s_ad_moved = lv_tick_get();
            s_ad_map_dirty = true;
            ad_labels();
        }
    }
    if (!s_ad_moved || lv_tick_elaps(s_ad_moved) < AD_SETTLE_MS) return;
    s_ad_moved = 0;
    atomic_store(&s_ad_taken, s_ad_cfg.range);
}

/* The gear, or anywhere under its middle to the rim: the feed's state, and
 * a finger aimed at the gear that the glass places low. */
static bool radar_gear_at(lv_point_t p)
{
    const int32_t dx = p.x - CX, dy = p.y - AD_GEAR_Y;
    return dx * dx + dy * dy <= AD_GEAR_R * AD_GEAR_R || (dy >= 0 && LV_ABS(dx) <= AD_GEAR_W);
}

/* A tap: the contact under it, its card; the card itself, or nothing near,
 * puts a card away. */
static void radar_tap(lv_point_t p)
{
    if (!s_ad_card) return;
    if (s_ad_sel[0] && shown_at(s_ad_card, p)) { ad_card_close(); return; }
    int best = -1, best_d2 = AD_TAP_R * AD_TAP_R;
    for (int i = 0; i < (s_ad_n > 0 ? s_ad_n : 0); i++) {
        if (!s_ad_xy[i].on) continue;
        const int dx = p.x - s_ad_xy[i].x, dy = p.y - s_ad_xy[i].y, d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best = i; best_d2 = d2; }
    }
    if (best >= 0) {
        char key[AD_KEY_N];
        ad_key(&s_ad_ac[best], key);
        ad_card_open(key);
    } else {
        ad_card_close();
    }
}

static void ad_tables(const uint8_t *map, size_t mn, const uint8_t *places, size_t pn)
{
    s_ad_tmap = adsb_map_ok(map, mn) ? map : NULL;
    s_ad_tapt = ad_places_ok(places, pn) ? places : NULL;
}

static void ad_set(const ad_cfg_t *a)
{
    const bool lock = s_ad_card != NULL;
    if (lock && !lvgl_port_lock(200)) return;
    /* A new middle: the aircraft round the old one gone until the feed's
     * next answer. */
    const bool moved = s_ad_have_cfg && (a->lat_e6 != s_ad_cfg.lat_e6 || a->lon_e6 != s_ad_cfg.lon_e6);
    s_ad_cfg = *a;
    s_ad_have_cfg = true;
    s_ad_moved = 0;
    if (moved && s_ad_card) {
        s_ad_n = -1;
        ad_card_close();
    }
    if (lock) {
        ad_set_view();
        s_ad_map_dirty = true;
        ad_labels();
        lvgl_port_unlock();
    }
}

static void ad_contacts(const ad_c_t *ac, int n)
{
    if (!s_ad_card || !lvgl_port_lock(200)) return;
    if (n > AD_UI_MAX) n = AD_UI_MAX;
    memcpy(s_ad_ac, ac, (size_t)n * sizeof ac[0]);
    s_ad_n = n;
    ad_place();                 /* the taps need it before the scene is drawn again */
    ad_alerts();
    s_ad_scene_dirty = true;
    lvgl_port_unlock();
}

static void ad_feed(const char *what, bool ok)
{
    if (!s_ad_card || !lvgl_port_lock(200)) return;
    if (strcmp(s_ad_feed, what) || ok != s_ad_feed_ok) {
        strlcpy(s_ad_feed, what, sizeof s_ad_feed);
        s_ad_feed_ok = ok;
        ad_labels();
    }
    lvgl_port_unlock();
}

#if ADSB_FACE
bool ui_adsb_card_callsign(char *cs, size_t n)
{
    if (!s_ad_card || !lvgl_port_lock(20)) return false;
    const adsb_ac_t *a = s_ad_sel[0] ? ad_find(s_ad_sel) : NULL;
    const bool got = a && a->flight[0];
    if (got) strlcpy(cs, a->flight, n);
    lvgl_port_unlock();
    return got;
}

void ui_adsb_route(const char *cs, const char *from, const char *to, bool pending)
{
    char r[sizeof s_ad_route];
    if (from[0] && to[0]) snprintf(r, sizeof r, "%s  " LV_SYMBOL_RIGHT "  %s", from, to);
    else                  snprintf(r, sizeof r, "%s", pending ? "route ..." : "");
    if (!strcmp(cs, s_ad_route_cs) && !strcmp(r, s_ad_route) && pending == s_ad_route_pending) return;
    if (!s_ad_card || !lvgl_port_lock(20)) return;
    strlcpy(s_ad_route_cs, cs, sizeof s_ad_route_cs);
    strlcpy(s_ad_route, r, sizeof s_ad_route);
    s_ad_route_pending = pending;
    if (s_ad_sel[0]) ad_card_fill();
    lvgl_port_unlock();
}
#endif

static void ad_take_draw_ms(int *map, int *scene, int *sweep)
{
    *map = atomic_exchange(&s_ad_map_ms, 0);
    *scene = atomic_exchange(&s_ad_scene_ms, 0);
    *sweep = atomic_exchange(&s_ad_sweep_ms, 0);
}

#if ADSB_FACE
void ui_adsb_tables(const uint8_t *map, size_t mn, const uint8_t *apt, size_t an) { ad_tables(map, mn, apt, an); }
void ui_adsb_set(const net_adsb_t *a)              { ad_set(a); }
void ui_adsb_aircraft(const adsb_ac_t *ac, int n)  { ad_contacts(ac, n); }
void ui_adsb_feed(const char *what, bool ok)       { ad_feed(what, ok); }
void ui_adsb_turn(int32_t detents)                 { if (detents) atomic_fetch_add(&s_ad_detents, (int)detents); }
int  ui_take_adsb_range(void) { return atomic_exchange(&s_ad_taken, -1); }
int  ui_take_adsb_steps(void) { return atomic_exchange(&s_ad_steps, 0); }
int  ui_take_adsb_alert(void) { return atomic_exchange(&s_ad_alert_new, AD_AL_NONE); }
void ui_take_adsb_draw_ms(int *map, int *scene, int *sweep) { ad_take_draw_ms(map, scene, sweep); }
#else
void ui_ais_tables(const uint8_t *map, size_t mn, const uint8_t *ports, size_t pn) { ad_tables(map, mn, ports, pn); }
void ui_ais_set(const net_ais_t *a)                { ad_set(a); }
void ui_ais_ships(const ais_ship_t *s, int n)      { ad_contacts(s, n); }
void ui_ais_feed(const char *what, bool ok)        { ad_feed(what, ok); }
void ui_ais_turn(int32_t detents)                  { if (detents) atomic_fetch_add(&s_ad_detents, (int)detents); }
int  ui_take_ais_range(void)  { return atomic_exchange(&s_ad_taken, -1); }
int  ui_take_ais_steps(void)  { return atomic_exchange(&s_ad_steps, 0); }
int  ui_take_ais_alert(void)  { return atomic_exchange(&s_ad_alert_new, AD_AL_NONE); }
void ui_take_ais_draw_ms(int *map, int *scene, int *sweep)  { ad_take_draw_ms(map, scene, sweep); }
#endif
#endif /* RADAR_FACE */

#if CLOCK_FACE
/* --- Clock: the knob as a clock --------------------------------------------
 * The whole glass is the clock: one of clockface.c's faces, the page's Clock
 * face. The knob goes on to the next, a face a detent, round and round, and
 * the one it rests on CK_SETTLE_MS is kept (ui_take_clock_face). A tap
 * on its middle: the alarms (al_tap, below); anywhere else, the address
 * card, for the page; held PICKER_HOLD_MS, the firmware picker -- the whole
 * glass the gear at EpiBeam's foot.
 *
 * The face is a canvas in PSRAM, and a tick invalidates only the box the
 * hands left and came to: some 16 kpx a second, an eighth of the glass.
 * Every CK_SHIFT_MIN minutes the canvas moves a pixel, round a 3 x 3 square,
 * so that a dial that never changes does not burn into the AMOLED; the edge
 * it leaves, outside the round glass, is black. While the screensaver or a
 * dark screen hides it, it is not drawn; back, it is drawn whole.
 *
 * Built over the radio's face, which goes on under it unseen: the card, the
 * warnings, the questions and the lock are that face's, and come up over
 * this, as over EpiBeam's compass. Not clickable: every touch is the
 * screen's own (touch_cb, tap). */
#define CK_W         360
#define CK_SETTLE_MS 600
#define CK_TICK_MS   20
#define CK_SHIFT_MIN 3

static lv_obj_t   *s_ck, *s_ck_cv;
static uint16_t   *s_ck_px;
static cf_opts_t   s_ck_o;
static uint32_t    s_ck_due, s_ck_moved;   /* the next tick; the last turn, 0 settled */
static int8_t      s_ck_dx, s_ck_dy;       /* the burn-in shift the canvas is at */
static bool        s_ck_hidden;            /* hidden at the last tick */
static atomic_int  s_ck_detents;           /* from the knob's task */
static atomic_int  s_ck_taken = -1;        /* the face settled on, for app_main */
static atomic_bool s_ck_changed;           /* the page's: the face, its seconds, the hours */

static void ck_opts(void)
{
    s_ck_o.face    = net_prov_clock_face() < CF_N ? net_prov_clock_face() : CF_SHACK;
    s_ck_o.seconds = net_prov_clock_seconds();
    s_ck_o.h24     = net_prov_clock24();
}

/* The burn-in shift for this minute of the day: a pixel's step round the
 * square every CK_SHIFT_MIN minutes, the middle between. */
static void ck_shift(void)
{
    static const int8_t STEP[9][2] = {
        { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 }, { -1, 1 }, { -1, 0 }, { -1, -1 }, { 0, -1 }, { 1, -1 },
    };
    struct tm lt;
    if (!wallclock_now(&lt, NULL, NULL)) return;
    const int i = (lt.tm_hour * 60 + lt.tm_min) / CK_SHIFT_MIN % 9;
    if (STEP[i][0] == s_ck_dx && STEP[i][1] == s_ck_dy) return;
    s_ck_dx = STEP[i][0];
    s_ck_dy = STEP[i][1];
    lv_obj_set_pos(s_ck_cv, s_ck_dx, s_ck_dy);   /* the glass whole, once */
}

/* --- The Clock's alarms -----------------------------------------------------
 * Ten (components/vfo_core alarm.h), set on the knob or on the page. A tap on
 * the clock's middle, within AL_HIT_R of it, brings their list, one alarm at
 * a time: the dial goes from one to the next, round ten dots at the rim, lit
 * green those on. A tap on the time sets it -- the hours with the dial, a
 * tap, the minutes, a tap, the days, a tap -- and it is kept, on. A tap on
 * ON / OFF switches it. A tap anywhere else, or AL_IDLE_MS of nothing, and
 * the clock is back: an alarm half set is left as it was.
 *
 * Due -- at its minute, on one of its days, the time known -- it rings: its
 * time large over everything, a red ring flashing round the glass, the
 * screen lit and kept lit; app_main drives the motor and the jack's beeps
 * from ui_alarm_ringing(). A tap stops it, locked or not; a turn snoozes it
 * for the page's minutes, and the rest of that turn is spent on nothing.
 * Left alone it stops after the page's minutes. Once (no days), it is off as
 * it starts ringing. The dial carries the next alarm, with a bell, or the
 * snooze's time; the list's pill stops a snooze.
 *
 * The page's copy comes in through ui_alarms_set, the knob's goes out
 * through ui_take_alarms, each under s_al_mux: app_main keeps it. */
LV_FONT_DECLARE(font_hack_96);
static void set_text(lv_obj_t *o, const char *s);
static void set_text_color(lv_obj_t *o, lv_color_t c);

#define AL_HIT_R     90           /* the clock's middle: a tap within it */
#define AL_IDLE_MS   30000        /* the list left alone: the clock back */
#define AL_FLASH_MS  500          /* the ringing ring's on, then off */
#define AL_QUIET_MS  1500         /* a snoozing turn's rest, spent on nothing */
#define AL_DOTS_R    162          /* the ten dots' circle */
#define AL_TIME_Y    160          /* the time's middle */
#define AL_ON        lv_color_hex(0x3FD46C)
#define AL_SET       lv_color_hex(0xFFB000)   /* what the dial sets */
#define AL_RING      lv_color_hex(0xFF3030)

enum { AL_SHUT, AL_LIST, AL_HOUR, AL_MIN, AL_DAYS };

static net_alarms_t s_al = { .snooze_min = 9, .ring_min = 10, .volume = 60 };   /* the face's: the LVGL task's alone */
static net_alarms_t s_al_new, s_al_out;     /* the page's in, the knob's out */
static portMUX_TYPE s_al_mux = portMUX_INITIALIZER_UNLOCKED;
static atomic_bool  s_al_due, s_al_out_due, s_al_ringing;
static uint8_t      s_al_mode;              /* AL_* */
static uint8_t      s_al_sel;               /* the alarm the list is on */
static alarm_t      s_al_edit;              /* ...as it is being set */
static uint8_t      s_al_rep;               /* its days: alarm_rep_days, ALARM_REPS the page's own */
static uint8_t      s_al_own;               /* ...those, when they are none of the dial's */
static uint32_t     s_al_used;              /* the list's last tap or turn */
static int8_t       s_al_ring = -1;         /* the alarm ringing, -1 none */
static uint32_t     s_al_ring_at;
static int8_t       s_al_snooze = -1;       /* the alarm snoozed, -1 none */
static uint32_t     s_al_snooze_at;
static char         s_al_snooze_t[12];      /* ...when it rings again: "07:39", "7:39 AM" */
static uint32_t     s_al_quiet;             /* a snoozing turn's: its rest begun */
static int          s_al_minute = -1;       /* the minute of the week last looked at */
static bool         s_al_mark_due = true;   /* the dial's mark to work out again */
static lv_obj_t    *s_al_scr, *s_al_title, *s_al_note, *s_al_hh, *s_al_colon, *s_al_mm, *s_al_row,
                   *s_al_ampm, *s_al_days, *s_al_pill, *s_al_pill_l, *s_al_dot[ALARM_N];
static lv_obj_t    *s_alr, *s_alr_ring, *s_alr_time, *s_alr_days;

static lv_obj_t *al_label(lv_obj_t *p, const lv_font_t *f, lv_color_t c)
{
    lv_obj_t *o = lv_label_create(p);
    lv_obj_set_style_text_font(o, f, 0);
    lv_obj_set_style_text_color(o, c, 0);
    lv_label_set_text(o, "");
    return o;
}

/* A screen of its own over the clock, black, hidden. */
static lv_obj_t *al_screen(void)
{
    lv_obj_t *o = lv_obj_create(s_scr);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, 360, 360);
    lv_obj_set_pos(o, 0, 0);
    lv_obj_set_style_bg_color(o, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    return o;
}

/* The knob's copy out, for app_main to keep. */
static void al_keep(void)
{
    taskENTER_CRITICAL(&s_al_mux);
    s_al_out = s_al;
    taskEXIT_CRITICAL(&s_al_mux);
    atomic_store(&s_al_out_due, true);
    s_al_mark_due = true;
}

static uint8_t al_edit_days(void)
{
    return s_al_rep >= ALARM_REPS ? s_al_own : alarm_rep_days(s_al_rep);
}

/* The list as it now is: the alarm it is on, or the one being set, the part
 * the dial sets in amber. */
static void al_show(void)
{
    const bool edit = s_al_mode >= AL_HOUR;
    alarm_t a = edit ? s_al_edit : s_al.a[s_al_sel];
    if (edit) a.days = al_edit_days();
    const bool h24 = net_prov_clock24();
    char t[24];
    if (s_al_mode == AL_HOUR)      set_text(s_al_title, "HOURS");
    else if (s_al_mode == AL_MIN)  set_text(s_al_title, "MINUTES");
    else if (s_al_mode == AL_DAYS) set_text(s_al_title, "DAYS");
    else {
        snprintf(t, sizeof t, "ALARM %u", (unsigned)s_al_sel + 1);
        set_text(s_al_title, t);
    }
    set_text_color(s_al_title, edit ? AL_SET : C_TEXT2);

    const lv_color_t base = edit || a.on ? C_TEXT : C_LABEL;
    snprintf(t, sizeof t, h24 ? "%02u" : "%u", (unsigned)(h24 ? a.hour : a.hour % 12 ? a.hour % 12 : 12));
    set_text(s_al_hh, t);
    snprintf(t, sizeof t, "%02u", (unsigned)a.min);
    set_text(s_al_mm, t);
    set_text_color(s_al_hh, s_al_mode == AL_HOUR ? AL_SET : base);
    set_text_color(s_al_colon, base);
    set_text_color(s_al_mm, s_al_mode == AL_MIN ? AL_SET : base);

    set_text(s_al_ampm, h24 ? "" : a.hour < 12 ? "AM" : "PM");
    set_text_color(s_al_ampm, s_al_mode == AL_HOUR ? AL_SET : C_LABEL);
    alarm_days_text(a.days, t, sizeof t);
    set_text(s_al_days, t);
    set_text_color(s_al_days, s_al_mode == AL_DAYS ? AL_SET : a.on || edit ? C_TEXT2 : C_LABEL);

    /* The pill: ON, OFF -- or STOP, for the snooze of this one. */
    if (edit) {
        lv_obj_add_flag(s_al_pill, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_remove_flag(s_al_pill, LV_OBJ_FLAG_HIDDEN);
        const bool snoozed = s_al_snooze == (int8_t)s_al_sel;
        set_text(s_al_pill_l, snoozed ? "STOP" : a.on ? "ON" : "OFF");
        set_text_color(s_al_pill_l, snoozed || a.on ? lv_color_black() : C_LABEL);
        lv_obj_set_style_bg_color(s_al_pill, snoozed ? AL_RING : a.on ? AL_ON : C_SUBTLE, 0);
        lv_obj_set_style_border_width(s_al_pill, snoozed || a.on ? 0 : 2, 0);
    }

    for (int i = 0; i < ALARM_N; i++) {
        const bool here = i == s_al_sel, on = here && edit ? true : s_al.a[i].on;
        const int32_t d = here ? 22 : 14;
        const float r = (float)i * 36.0f * (float)M_PI / 180.0f;
        lv_obj_set_size(s_al_dot[i], d, d);
        lv_obj_set_pos(s_al_dot[i], CX + (int32_t)lroundf(AL_DOTS_R * sinf(r)) - d / 2,
                       CY - (int32_t)lroundf(AL_DOTS_R * cosf(r)) - d / 2);
        lv_obj_set_style_bg_color(s_al_dot[i], on ? AL_ON : C_DISABLED, 0);
        lv_obj_set_style_border_width(s_al_dot[i], here ? 3 : 0, 0);
    }
    lv_obj_set_flag(s_al_note, LV_OBJ_FLAG_HIDDEN, wallclock_now(NULL, NULL, NULL));
}

static void al_close(void)
{
    s_al_mode = AL_SHUT;
    lv_obj_add_flag(s_al_scr, LV_OBJ_FLAG_HIDDEN);
}

static void al_open(void)
{
    s_al_mode = AL_LIST;
    s_al_used = tick_mark(lv_tick_get());
    /* On the snoozed one, to stop it; else the next to ring; else the first. */
    struct tm lt;
    int next = -1;
    if (wallclock_now(&lt, NULL, NULL)) next = alarm_next(s_al.a, ALARM_N, &lt, NULL);
    s_al_sel = (uint8_t)(s_al_snooze >= 0 ? s_al_snooze : next >= 0 ? next : 0);
    al_show();
    lv_obj_remove_flag(s_al_scr, LV_OBJ_FLAG_HIDDEN);
}

/* The time as the clock writes it: "07:30", or "7:30 AM". */
static void al_time(uint8_t hour, uint8_t min, char *out, size_t n)
{
    char t[8];
    bool pm;
    const bool h24 = net_prov_clock24();
    alarm_time_text(hour, min, h24, t, sizeof t, &pm);
    snprintf(out, n, "%s%s", t, h24 ? "" : pm ? " PM" : " AM");
}

static void al_ring_start(int i)
{
    const uint32_t now = lv_tick_get();
    s_al_ring    = (int8_t)i;
    s_al_ring_at = tick_mark(now);
    s_al_snooze  = -1;
    /* Once: off now, as it rings. */
    if (!s_al.a[i].days && s_al.a[i].on) {
        s_al.a[i].on = false;
        al_keep();
    }
    al_close();
    char t[8], d[24], line[32];
    bool pm;
    alarm_time_text(s_al.a[i].hour, s_al.a[i].min, net_prov_clock24(), t, sizeof t, &pm);
    set_text(s_alr_time, t);
    alarm_days_text(s_al.a[i].days, d, sizeof d);
    snprintf(line, sizeof line, "%s%s", net_prov_clock24() ? "" : pm ? "PM  " : "AM  ", d);
    set_text(s_alr_days, line);
    /* Over everything, the card put away. */
    netinfo_show(false);
    lv_obj_remove_flag(s_alr, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_alr);
    ui_note_activity();
    atomic_store(&s_al_ringing, true);
    s_al_mark_due = true;
}

static void al_ring_stop(bool snooze)
{
    if (snooze && s_al_ring >= 0) {
        s_al_snooze    = s_al_ring;
        s_al_snooze_at = tick_mark(lv_tick_get());
        struct tm lt;
        s_al_snooze_t[0] = 0;
        if (wallclock_now(&lt, NULL, NULL)) {
            const int m = (lt.tm_hour * 60 + lt.tm_min + s_al.snooze_min) % 1440;
            al_time((uint8_t)(m / 60), (uint8_t)(m % 60), s_al_snooze_t, sizeof s_al_snooze_t);
        }
    }
    s_al_ring = -1;
    lv_obj_add_flag(s_alr, LV_OBJ_FLAG_HIDDEN);
    atomic_store(&s_al_ringing, false);
    s_al_mark_due = true;
}

/* The dial's mark: the snooze's time, or the next alarm's with a bell -- its
 * day too, when that is not within a day. */
static void al_mark(const struct tm *lt, bool have)
{
    static const char *const DAY[7] = { "SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT" };
    char m[sizeof s_ck_o.mark] = "", t[12];
    int mins = 0;
    const int i = have ? alarm_next(s_al.a, ALARM_N, lt, &mins) : -1;
    if (s_al_snooze >= 0 && s_al_snooze_t[0]) {
        snprintf(m, sizeof m, "SNOOZE %s", s_al_snooze_t);
    } else if (i >= 0) {
        al_time(s_al.a[i].hour, s_al.a[i].min, t, sizeof t);
        if (mins < 1440) {
            snprintf(m, sizeof m, LV_SYMBOL_BELL " %s", t);
        } else {
            const int day = (lt->tm_wday + (lt->tm_hour * 60 + lt->tm_min + mins) / 1440) % 7;
            snprintf(m, sizeof m, LV_SYMBOL_BELL " %s %s", DAY[day], t);
        }
    }
    if (strcmp(m, s_ck_o.mark)) {
        strlcpy(s_ck_o.mark, m, sizeof s_ck_o.mark);
        s_ck_due = lv_tick_get();
    }
}

/* Every tick: the page's alarms in, one due rung, a ring timed out or
 * flashing, a snooze over, the list left alone closed, the mark kept. */
static void al_tick(void)
{
    if (atomic_exchange(&s_al_due, false)) {
        taskENTER_CRITICAL(&s_al_mux);
        s_al = s_al_new;
        taskEXIT_CRITICAL(&s_al_mux);
        s_al_mark_due = true;
        if (s_al_mode == AL_LIST) al_show();
    }
    struct tm lt;
    const bool have = wallclock_now(&lt, NULL, NULL);
    if (have) {
        const int m = (lt.tm_wday * 24 + lt.tm_hour) * 60 + lt.tm_min;
        if (m != s_al_minute) {
            s_al_minute   = m;
            s_al_mark_due = true;
            const int i = alarm_due(s_al.a, ALARM_N, &lt);
            if (i >= 0) al_ring_start(i);
        }
    }
    if (s_al_snooze >= 0 && s_al_ring < 0 && lv_tick_elaps(s_al_snooze_at) >= s_al.snooze_min * 60000u) {
        const int i = s_al_snooze;
        al_ring_start(i);
    }
    if (s_al_ring >= 0) {
        ui_note_activity();                   /* lit, and kept lit */
        if (lv_tick_elaps(s_al_ring_at) >= s_al.ring_min * 60000u) al_ring_stop(false);
        else lv_obj_set_flag(s_alr_ring, LV_OBJ_FLAG_HIDDEN, lv_tick_elaps(s_al_ring_at) / AL_FLASH_MS % 2);
    }
    if (s_al_mode != AL_SHUT && lv_tick_elaps(s_al_used) >= AL_IDLE_MS) al_close();
    if (s_al_mark_due) {
        s_al_mark_due = false;
        al_mark(&lt, have);
    }
}

/* The dial's detents, while the alarms have them: true, taken. */
static bool al_turn(int d)
{
    if (s_al_ring >= 0) {
        al_ring_stop(true);
        s_al_quiet = tick_mark(lv_tick_get());
        return true;
    }
    if (s_al_quiet && lv_tick_elaps(s_al_quiet) < AL_QUIET_MS) return true;
    s_al_quiet = 0;
    if (s_al_mode == AL_SHUT) return false;
    s_al_used = tick_mark(lv_tick_get());
    switch (s_al_mode) {
    case AL_LIST: s_al_sel = (uint8_t)((s_al_sel + d % ALARM_N + ALARM_N) % ALARM_N); break;
    case AL_HOUR: s_al_edit.hour = (uint8_t)((s_al_edit.hour + d % 24 + 24) % 24); break;
    case AL_MIN:  s_al_edit.min = (uint8_t)((s_al_edit.min + d % 60 + 60) % 60); break;
    default: {
        /* The dial's days, and the page's own after them where they are
         * none of those. */
        const int n = ALARM_REPS + (alarm_rep_of(s_al_own) < 0);
        s_al_rep = (uint8_t)((s_al_rep + d % n + n) % n);
        break;
    }
    }
    al_show();
    return true;
}

/* A tap, while the alarms want it: true, taken. One ringing stops at a tap
 * anywhere, locked or not; the clock's middle opens the list -- not under
 * the card, nor locked; open, the list takes every tap. */
static bool al_tap(lv_point_t p)
{
    if (s_al_ring >= 0) {
        al_ring_stop(false);
        return true;
    }
    if (s_al_mode == AL_SHUT) {
        if (addresses_up() || s_knob_locked) return false;
        const int32_t dx = p.x - CX, dy = p.y - CY;
        if (dx * dx + dy * dy > AL_HIT_R * AL_HIT_R) return false;
        al_open();
        return true;
    }
    s_al_used = tick_mark(lv_tick_get());
    switch (s_al_mode) {
    case AL_LIST: {
        lv_area_t a;
        lv_obj_get_coords(s_al_pill, &a);
        /* A finger is wider than the pill's edge. */
        if (p.x >= a.x1 - 14 && p.x <= a.x2 + 14 && p.y >= a.y1 - 14 && p.y <= a.y2 + 14) {
            if (s_al_snooze == (int8_t)s_al_sel) {
                s_al_snooze = -1;
                s_al_mark_due = true;
            } else {
                s_al.a[s_al_sel].on = !s_al.a[s_al_sel].on;
                al_keep();
            }
            al_show();
        } else if (p.y >= AL_TIME_Y - 62 && p.y < AL_TIME_Y + 66) {
            s_al_edit = s_al.a[s_al_sel];
            s_al_own  = s_al_edit.days;
            const int r = alarm_rep_of(s_al_own);
            s_al_rep  = (uint8_t)(r >= 0 ? r : ALARM_REPS);
            s_al_mode = AL_HOUR;
            al_show();
        } else {
            al_close();
        }
        break;
    }
    case AL_HOUR: s_al_mode = AL_MIN;  al_show(); break;
    case AL_MIN:  s_al_mode = AL_DAYS; al_show(); break;
    default:
        /* Set: kept, on, its snooze -- an old time's -- forgotten. */
        s_al_edit.days = al_edit_days();
        s_al_edit.on   = true;
        s_al.a[s_al_sel] = s_al_edit;
        if (s_al_snooze == (int8_t)s_al_sel) s_al_snooze = -1;
        al_keep();
        s_al_mode = AL_LIST;
        al_show();
        break;
    }
    return true;
}

/* The list and the ringing screen, over the clock, under the card, the
 * questions and the lock. */
static void al_build(void)
{
    s_al_scr = al_screen();
    for (int i = 0; i < ALARM_N; i++) {
        lv_obj_t *d = lv_obj_create(s_al_scr);
        lv_obj_remove_style_all(d);
        lv_obj_set_style_radius(d, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(d, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(d, C_TEXT, 0);
        lv_obj_remove_flag(d, LV_OBJ_FLAG_CLICKABLE);
        s_al_dot[i] = d;
    }
    s_al_title = al_label(s_al_scr, &lv_font_montserrat_20, C_TEXT2);
    lv_obj_align(s_al_title, LV_ALIGN_TOP_MID, 0, 46);
    s_al_note = al_label(s_al_scr, &lv_font_montserrat_14, C_WARN);
    lv_label_set_text(s_al_note, "NO TIME YET: NONE CAN RING");
    lv_obj_align(s_al_note, LV_ALIGN_TOP_MID, 0, 74);

    /* The time in three parts, each coloured on its own: the colon at the
     * middle, the hours right of nothing but it, the minutes after it. */
    const int32_t w = lv_font_get_glyph_width(&font_hack_96, '0', 0), x0 = CX - w / 2;
    const int32_t top = AL_TIME_Y - lv_font_get_line_height(&font_hack_96) / 2;
    s_al_hh = al_label(s_al_scr, &font_hack_96, C_TEXT);
    lv_obj_set_width(s_al_hh, 2 * w);
    lv_obj_set_style_text_align(s_al_hh, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_pos(s_al_hh, x0 - 2 * w, top);
    s_al_colon = al_label(s_al_scr, &font_hack_96, C_TEXT);
    lv_label_set_text(s_al_colon, ":");
    lv_obj_set_width(s_al_colon, w);
    lv_obj_set_pos(s_al_colon, x0, top);
    s_al_mm = al_label(s_al_scr, &font_hack_96, C_TEXT);
    lv_obj_set_width(s_al_mm, 2 * w);
    lv_obj_set_pos(s_al_mm, x0 + w, top);

    /* AM or PM and the days, a line under it, centred together. */
    s_al_row = lv_obj_create(s_al_scr);
    lv_obj_remove_style_all(s_al_row);
    lv_obj_set_size(s_al_row, 300, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_al_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_al_row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(s_al_row, 12, 0);
    lv_obj_remove_flag(s_al_row, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_al_row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(s_al_row, LV_ALIGN_TOP_MID, 0, AL_TIME_Y + 56);
    s_al_ampm = al_label(s_al_row, &lv_font_montserrat_20, C_LABEL);
    s_al_days = al_label(s_al_row, &lv_font_montserrat_20, C_TEXT2);

    s_al_pill = lv_obj_create(s_al_scr);
    lv_obj_remove_style_all(s_al_pill);
    lv_obj_set_size(s_al_pill, 128, 50);
    lv_obj_align(s_al_pill, LV_ALIGN_TOP_MID, 0, 262);
    lv_obj_set_style_radius(s_al_pill, 25, 0);
    lv_obj_set_style_bg_opa(s_al_pill, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_al_pill, C_DISABLED, 0);
    lv_obj_remove_flag(s_al_pill, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_al_pill, LV_OBJ_FLAG_SCROLLABLE);
    s_al_pill_l = al_label(s_al_pill, &lv_font_montserrat_28, C_LABEL);
    lv_obj_center(s_al_pill_l);

    s_alr = al_screen();
    s_alr_ring = lv_obj_create(s_alr);
    lv_obj_remove_style_all(s_alr_ring);
    lv_obj_set_size(s_alr_ring, 360, 360);
    lv_obj_set_style_radius(s_alr_ring, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_color(s_alr_ring, AL_RING, 0);
    lv_obj_set_style_border_width(s_alr_ring, 16, 0);
    lv_obj_remove_flag(s_alr_ring, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *t = al_label(s_alr, &lv_font_montserrat_28, AL_RING);
    lv_label_set_text(t, LV_SYMBOL_BELL "  ALARM");
    lv_obj_align(t, LV_ALIGN_TOP_MID, 0, 58);
    s_alr_time = al_label(s_alr, &font_hack_96, C_TEXT);
    lv_obj_align(s_alr_time, LV_ALIGN_TOP_MID, 0, AL_TIME_Y - lv_font_get_line_height(&font_hack_96) / 2);
    s_alr_days = al_label(s_alr, &lv_font_montserrat_20, C_TEXT2);
    lv_obj_align(s_alr_days, LV_ALIGN_TOP_MID, 0, AL_TIME_Y + 56);
    t = al_label(s_alr, &lv_font_montserrat_14, C_LABEL);
    lv_obj_set_style_text_align(t, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(t, "TAP TO STOP\nTURN TO SNOOZE");
    lv_obj_align(t, LV_ALIGN_TOP_MID, 0, 270);
}

/* Covered by the list or the ringing: the clock not drawn meanwhile. */
static bool al_covers(void) { return s_al_mode != AL_SHUT || s_al_ring >= 0; }

static void ck_timer_cb(lv_timer_t *t)
{
    (void)t;
    const uint32_t now = lv_tick_get();
    al_tick();
    const int d = atomic_exchange(&s_ck_detents, 0);
    if (d && !al_turn(d)) {
        s_ck_o.face  = (uint8_t)((s_ck_o.face + d % CF_N + CF_N) % CF_N);
        s_ck_moved   = tick_mark(now);
        s_ck_due     = now;
    }
    if (s_ck_moved && lv_tick_elaps(s_ck_moved) >= CK_SETTLE_MS) {
        s_ck_moved = 0;
        atomic_store(&s_ck_taken, s_ck_o.face);
    }
    if (atomic_exchange(&s_ck_changed, false)) {
        ck_opts();
        s_ck_due = now;
    }
    /* Under the screensaver or dark: nothing to see. Back, drawn whole.
     * Under the alarms: the last picture kept, and drawn on from it. */
    const bool hidden = screen_hidden();
    if (hidden || !s_ck_px) { s_ck_hidden = hidden; return; }
    if (al_covers()) return;
    if (s_ck_hidden) { s_ck_hidden = false; clockface_reset(); s_ck_due = now; }
    if ((int32_t)(now - s_ck_due) < 0) return;
    ck_shift();
    lv_area_t a;
    if (clockface_draw(s_ck_px, &s_ck_o, &a)) {
        lv_area_move(&a, s_ck_dx, s_ck_dy);
        lv_obj_invalidate_area(s_ck_cv, &a);
    }
    s_ck_due = now + clockface_wait_ms(&s_ck_o);
}

static void ck_build(void)
{
    ck_opts();
    s_ck = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_ck);
    lv_obj_set_size(s_ck, CK_W, CK_W);
    lv_obj_set_pos(s_ck, 0, 0);
    lv_obj_set_style_bg_color(s_ck, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_ck, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_ck, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_ck, LV_OBJ_FLAG_SCROLLABLE);

    /* Its rows CK_W pixels apart, as clockface.c draws them (LVGL's stride
     * alignment is 1). */
    s_ck_px = heap_caps_malloc((size_t)CK_W * CK_W * 2, MALLOC_CAP_SPIRAM);
    s_ck_cv = lv_canvas_create(s_ck);
    if (s_ck_px) {
        memset(s_ck_px, 0, (size_t)CK_W * CK_W * 2);
        lv_canvas_set_buffer(s_ck_cv, s_ck_px, CK_W, CK_W, LV_COLOR_FORMAT_RGB565);
    }
    lv_obj_set_pos(s_ck_cv, 0, 0);
    lv_obj_remove_flag(s_ck_cv, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_ck_cv, canvas_cover_cb, LV_EVENT_COVER_CHECK, NULL);
    clockface_reset();
    s_ck_due = lv_tick_get();
    al_build();
    lv_timer_create(ck_timer_cb, CK_TICK_MS, NULL);
}

void ui_clock_turn(int32_t detents)
{
    if (detents) atomic_fetch_add(&s_ck_detents, (int)detents);
}

int ui_take_clock_face(void) { return atomic_exchange(&s_ck_taken, -1); }

void ui_alarms_set(const net_alarms_t *a)
{
    taskENTER_CRITICAL(&s_al_mux);
    s_al_new = *a;
    taskEXIT_CRITICAL(&s_al_mux);
    atomic_store(&s_al_due, true);
}

bool ui_take_alarms(net_alarms_t *out)
{
    if (!atomic_exchange(&s_al_out_due, false)) return false;
    taskENTER_CRITICAL(&s_al_mux);
    *out = s_al_out;
    taskEXIT_CRITICAL(&s_al_mux);
    return true;
}

bool ui_alarm_ringing(void) { return atomic_load(&s_al_ringing); }
#endif /* CLOCK_FACE */

#if WEATHER_FACE
/* --- Weather: Open-Meteo's forecast, on three faces -------------------------
 * The whole glass is the weather, a face at a time; the dial goes on to the
 * next and round, a face a detent, and the one it rests on WX_SETTLE_MS is
 * kept (ui_take_weather_face). The faces go on by themselves too, every
 * cycle_s seconds the glass is seen (0: never), a detent starting the count
 * again; what they come to that way is never kept, the dial's alone is.
 * Either way the face rolls over: out the way the dial went, the next in
 * behind it, over WX_SLIDE_MS (wx_slide). A face the page sets comes at once:
 *   NOW: the weather's icon and the temperature, its words, what it feels
 *     like, the wind -- an arrow the way it blows, where from and how hard --
 *     the humidity and the pressure, and today's sunrise and sunset;
 *   NEXT 24 HOURS: the temperature a line and the chance of rain bars, an
 *     icon every four hours over them, the hours under them, and the first
 *     rain likely;
 *   5 DAYS: a row a day, today first: its icon, its highest and lowest, its
 *     greatest chance of rain.
 * Over each the knob's time; under each Open-Meteo, as its licence asks,
 * with the forecast's time, or what went wrong asking for it. The icons are
 * drawn from shapes (wx_icon_draw), as the chart and the days are, in their
 * objects' own draw events: no font, no picture. A tap anywhere: the address
 * card; held PICKER_HOLD_MS, the firmware picker -- as on the clock. Every
 * WX_SHIFT_MIN minutes it all moves a pixel round a 3 x 3 square, as the
 * clock does, so that nothing stands still on the AMOLED for days.
 *
 * Built over the radio's face, which goes on under it unseen: the card, the
 * warnings, the questions and the lock are that face's, and come up over
 * this. Not clickable: every touch is the screen's own (touch_cb, tap). */
#define WX_SETTLE_MS 600
#define WX_SLIDE_MS  450
#define WX_TICK_MS   20
#define WX_CLOCK_MS  250                      /* the time and the shift looked at */
#define WX_SHIFT_MIN 3
#define WX_DAYS_SHOWN 5
#define WX_SUN       0xFFC83C
#define WX_MOON      0xE8E2C0
#define WX_CLOUD     0xDCE3EC
#define WX_CLOUD_DK  0x8C96A4
#define WX_RAIN      0x4AA8FF
#define WX_SNOW      0xFFFFFF
#define WX_BOLT      0xFFD23C
#define WX_FOG       0xA8B0BC
#define WX_LINE      0xFFA040                 /* the temperature on the chart */
#define WX_BG        0x000000                 /* black, as the clock's: the AMOLED dark */

static lv_obj_t   *s_wx, *s_wx_in, *s_wx_pg[NET_WX_FACES];
static lv_obj_t   *s_wx_time, *s_wx_foot, *s_wx_cap[NET_WX_FACES];
static lv_obj_t   *s_wx_icon, *s_wx_temp, *s_wx_feels, *s_wx_cond, *s_wx_arrow, *s_wx_wind, *s_wx_hum, *s_wx_sun;
static lv_obj_t   *s_wx_chart, *s_wx_rain, *s_wx_days;
EXT_RAM_BSS_ATTR static wx_t s_wx_d, s_wx_new;    /* the face's, and the one handed over */
static net_weather_t s_wx_cfg, s_wx_cfg_new;
static char        s_wx_state[24], s_wx_state_new[24];
static bool        s_wx_have;
static uint8_t     s_wx_face;
static uint32_t    s_wx_moved;               /* the last turn: 0, settled */
static uint32_t    s_wx_since;               /* the face up since, for the faces' own turn */
static int8_t      s_wx_out = -1;            /* the face rolling away, -1 none */
static int8_t      s_wx_dx, s_wx_dy;
static portMUX_TYPE s_wx_mux = portMUX_INITIALIZER_UNLOCKED;
static atomic_bool s_wx_data_due, s_wx_cfg_due, s_wx_state_due;
static atomic_int  s_wx_detents;
static atomic_int  s_wx_taken = -1;

static void set_text(lv_obj_t *o, const char *s);
static void set_text_color(lv_obj_t *o, lv_color_t c);
static void vis(lv_obj_t *o, bool on);

/* ---- the shapes ---- */

static void wx_disc(lv_layer_t *l, float x, float y, float r, uint32_t c)
{
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = lv_color_hex(c);
    d.radius   = LV_RADIUS_CIRCLE;
    const lv_area_t a = { (int32_t)lroundf(x - r), (int32_t)lroundf(y - r), (int32_t)lroundf(x + r),
                          (int32_t)lroundf(y + r) };
    lv_draw_rect(l, &d, &a);
}

static void wx_line(lv_layer_t *l, float x1, float y1, float x2, float y2, float w, uint32_t c)
{
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.p1 = (lv_point_precise_t){ x1, y1 };
    d.p2 = (lv_point_precise_t){ x2, y2 };
    d.color = lv_color_hex(c);
    d.width = (int32_t)lroundf(w < 1 ? 1 : w);
    d.round_start = d.round_end = 1;
    lv_draw_line(l, &d);
}

static void wx_tri(lv_layer_t *l, float x1, float y1, float x2, float y2, float x3, float y3, uint32_t c)
{
    lv_draw_triangle_dsc_t d;
    lv_draw_triangle_dsc_init(&d);
    d.p[0] = (lv_point_precise_t){ x1, y1 };
    d.p[1] = (lv_point_precise_t){ x2, y2 };
    d.p[2] = (lv_point_precise_t){ x3, y3 };
    d.color = lv_color_hex(c);
    d.opa = LV_OPA_COVER;
    lv_draw_triangle(l, &d);
}

static void wx_sun(lv_layer_t *l, float x, float y, float r)
{
    for (int i = 0; i < 8; i++) {
        const float a = (float)i * 0.785398f, s = sinf(a), c = cosf(a);
        wx_line(l, x + 1.4f * r * s, y - 1.4f * r * c, x + 1.85f * r * s, y - 1.85f * r * c, r * 0.28f, WX_SUN);
    }
    wx_disc(l, x, y, r, WX_SUN);
}

/* A crescent: the moon, and the night's black over all but its edge. */
static void wx_moon(lv_layer_t *l, float x, float y, float r)
{
    wx_disc(l, x, y, r, WX_MOON);
    wx_disc(l, x + 0.5f * r, y - 0.35f * r, 0.82f * r, WX_BG);
}

/* A cloud `w` wide, its middle at x, y: a flat foot and three domes. */
static void wx_cloud(lv_layer_t *l, float x, float y, float w, uint32_t c)
{
    wx_disc(l, x - 0.24f * w, y + 0.04f * w, 0.2f * w, c);
    wx_disc(l, x + 0.02f * w, y - 0.08f * w, 0.27f * w, c);
    wx_disc(l, x + 0.27f * w, y + 0.07f * w, 0.17f * w, c);
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = lv_color_hex(c);
    d.radius   = (int32_t)lroundf(0.12f * w);
    const lv_area_t a = { (int32_t)lroundf(x - 0.46f * w), (int32_t)lroundf(y + 0.0f * w),
                          (int32_t)lroundf(x + 0.46f * w), (int32_t)lroundf(y + 0.24f * w) };
    lv_draw_rect(l, &d, &a);
}

/* Under a cloud: n strokes of rain, or of drizzle, slanting. */
static void wx_drops(lv_layer_t *l, float x, float y, float s, int n, float len, uint32_t c)
{
    for (int i = 0; i < n; i++) {
        const float dx = ((float)i - (float)(n - 1) / 2) * 0.22f * s;
        wx_line(l, x + dx, y, x + dx - 0.35f * len, y + len, 0.07f * s, c);
    }
}

static void wx_flake(lv_layer_t *l, float x, float y, float r)
{
    for (int i = 0; i < 3; i++) {
        const float a = (float)i * 1.0472f, s = sinf(a) * r, c = cosf(a) * r;
        wx_line(l, x - s, y - c, x + s, y + c, r * 0.45f, WX_SNOW);
    }
}

/* The icon for a WX_I_* in a box `s` wide round x, y; by night the moon. */
static void wx_icon_draw(lv_layer_t *l, uint8_t icon, bool day, float x, float y, float s)
{
    const float cy = y - 0.08f * s;           /* the cloud, above what falls */
    switch (icon) {
    case WX_I_CLEAR:
        if (day) wx_sun(l, x, y, 0.24f * s);
        else     wx_moon(l, x, y, 0.32f * s);
        break;
    case WX_I_PARTLY:
    case WX_I_SHOWERS:
        if (day) wx_sun(l, x - 0.16f * s, y - 0.17f * s, 0.15f * s);
        else     wx_moon(l, x - 0.14f * s, y - 0.16f * s, 0.2f * s);
        if (icon == WX_I_PARTLY) { wx_cloud(l, x + 0.07f * s, y + 0.06f * s, 0.74f * s, WX_CLOUD); break; }
        wx_cloud(l, x + 0.06f * s, cy + 0.02f * s, 0.72f * s, WX_CLOUD);
        wx_drops(l, x + 0.08f * s, y + 0.27f * s, s, 3, 0.16f * s, WX_RAIN);
        break;
    case WX_I_FOG:
        wx_cloud(l, x, y - 0.18f * s, 0.7f * s, WX_CLOUD_DK);
        for (int i = 0; i < 3; i++)
            wx_line(l, x - (0.36f - 0.06f * (float)(i % 2)) * s, y + (0.12f + 0.12f * (float)i) * s,
                    x + (0.36f - 0.06f * (float)((i + 1) % 2)) * s, y + (0.12f + 0.12f * (float)i) * s,
                    0.06f * s, WX_FOG);
        break;
    case WX_I_DRIZZLE:
        wx_cloud(l, x, cy, 0.8f * s, WX_CLOUD);
        wx_drops(l, x, y + 0.28f * s, s, 3, 0.07f * s, WX_RAIN);
        break;
    case WX_I_RAIN:
        wx_cloud(l, x, cy, 0.8f * s, WX_CLOUD_DK);
        wx_drops(l, x, y + 0.26f * s, s, 3, 0.18f * s, WX_RAIN);
        break;
    case WX_I_SLEET:
        wx_cloud(l, x, cy, 0.8f * s, WX_CLOUD_DK);
        wx_drops(l, x - 0.11f * s, y + 0.26f * s, s, 2, 0.16f * s, WX_RAIN);
        wx_flake(l, x + 0.24f * s, y + 0.34f * s, 0.07f * s);
        break;
    case WX_I_SNOW:
        wx_cloud(l, x, cy, 0.8f * s, WX_CLOUD);
        for (int i = 0; i < 3; i++)
            wx_flake(l, x + ((float)i - 1) * 0.24f * s, y + (i == 1 ? 0.38f : 0.3f) * s, 0.07f * s);
        break;
    case WX_I_THUNDER:
        wx_cloud(l, x, cy, 0.8f * s, WX_CLOUD_DK);
        /* The bolt: two wedges, offset at the waist. */
        wx_tri(l, x + 0.1f * s, y + 0.08f * s, x - 0.15f * s, y + 0.32f * s, x + 0.05f * s, y + 0.3f * s, WX_BOLT);
        wx_tri(l, x + 0.13f * s, y + 0.24f * s, x - 0.09f * s, y + 0.27f * s, x - 0.06f * s, y + 0.5f * s, WX_BOLT);
        break;
    default:
        wx_cloud(l, x + 0.14f * s, y - 0.1f * s, 0.6f * s, WX_CLOUD_DK);
        wx_cloud(l, x - 0.04f * s, y + 0.04f * s, 0.78f * s, WX_CLOUD);
        break;
    }
}

static void wx_text_at(lv_layer_t *l, const char *t, const lv_font_t *f, lv_color_t c, int32_t x1, int32_t x2,
                       int32_t ymid, lv_text_align_t al)
{
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.text = t;
    d.text_local = 1;                         /* t is the caller's, gone when the layer draws */
    d.font = f;
    d.color = c;
    d.align = al;
    const int32_t h = lv_font_get_line_height(f);
    const lv_area_t a = { x1, ymid - h / 2, x2, ymid - h / 2 + h - 1 };
    lv_draw_label(l, &d, &a);
}

/* The place's hour, a forecast's Unix time in its own offset. */
static void wx_local(int64_t t, int32_t off, struct tm *out)
{
    const time_t lt = (time_t)(t + off);
    gmtime_r(&lt, out);
}

static void wx_hour_text(int hour, char *out, size_t n)
{
    if (net_prov_clock24()) snprintf(out, n, "%02d:00", hour);
    else snprintf(out, n, "%d %s", hour % 12 ? hour % 12 : 12, hour < 12 ? "AM" : "PM");
}

static void wx_hm(int64_t t, int32_t off, char *out, size_t n)
{
    struct tm tm;
    wx_local(t, off, &tm);
    if (net_prov_clock24()) snprintf(out, n, "%02d:%02d", tm.tm_hour, tm.tm_min);
    else snprintf(out, n, "%d:%02d %s", tm.tm_hour % 12 ? tm.tm_hour % 12 : 12, tm.tm_min,
                  tm.tm_hour < 12 ? "AM" : "PM");
}

/* ---- the draw events ---- */

static void wx_icon_cb(lv_event_t *e)
{
    if (!s_wx_have) return;
    lv_obj_t *o = lv_event_get_target(e);
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    wx_icon_draw(lv_event_get_layer(e), wx_icon(s_wx_d.now.code), s_wx_d.now.day,
                 (float)(a.x1 + a.x2) / 2, (float)(a.y1 + a.y2) / 2, (float)lv_area_get_width(&a));
}

/* The way the wind blows: from wind_deg, so the arrow points the other way. */
static void wx_arrow_cb(lv_event_t *e)
{
    if (!s_wx_have) return;
    lv_obj_t *o = lv_event_get_target(e);
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    const float x = (float)(a.x1 + a.x2) / 2, y = (float)(a.y1 + a.y2) / 2;
    const float r = (float)(s_wx_d.now.wind_deg + 180) * 0.0174533f, s = sinf(r), c = -cosf(r);
    lv_layer_t *l = lv_event_get_layer(e);
    wx_line(l, x - 8 * s, y - 8 * c, x + 3 * s, y + 3 * c, 3, 0xC0C8D4);
    wx_tri(l, x + 10 * s, y + 10 * c, x + 2 * s + 6 * c, y + 2 * c - 6 * s, x + 2 * s - 6 * c, y + 2 * c + 6 * s,
           0xC0C8D4);
}

/* The next 24 hours: the chance of rain as bars, the temperature a line over
 * them, its highest and lowest said; an icon every four hours above, the
 * hour every six under. */
static void wx_chart_cb(lv_event_t *e)
{
    const wx_t *w = &s_wx_d;
    const int n = w->n_hours;
    if (!s_wx_have || n < 2) return;
    lv_obj_t *o = lv_event_get_target(e);
    lv_layer_t *l = lv_event_get_layer(e);
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    const float x0 = (float)a.x1 + 14, x1 = (float)a.x2 - 14, dx = (x1 - x0) / (float)(n - 1);
    const float top = (float)a.y1 + 40, bot = (float)a.y1 + 148;
    char t[16];

    float lo = w->hour[0].temp_c, hi = lo;
    int ilo = 0, ihi = 0;
    for (int i = 1; i < n; i++) {
        if (w->hour[i].temp_c < lo) { lo = w->hour[i].temp_c; ilo = i; }
        if (w->hour[i].temp_c > hi) { hi = w->hour[i].temp_c; ihi = i; }
    }
    /* At least 4 degrees tall, the line kept off the bars' top and foot. */
    const float mid = (lo + hi) / 2, span = hi - lo < 4 ? 4 : hi - lo;
    const float ty0 = top + 14, ty1 = bot - 22;
#define WX_TY(c) (ty1 - ((c) - (mid - span / 2)) / span * (ty1 - ty0))

    lv_draw_rect_dsc_t bar;
    lv_draw_rect_dsc_init(&bar);
    bar.bg_color = lv_color_hex(WX_RAIN);
    bar.bg_opa = LV_OPA_60;
    bar.radius = 2;
    for (int i = 0; i < n; i++) {
        if (!w->hour[i].rain_pct) continue;
        const float x = x0 + dx * (float)i, h = (bot - top) * (float)w->hour[i].rain_pct / 100.0f;
        const lv_area_t b = { (int32_t)lroundf(x - 4), (int32_t)lroundf(bot - h), (int32_t)lroundf(x + 4),
                              (int32_t)bot };
        lv_draw_rect(l, &bar, &b);
    }
    wx_line(l, x0, bot + 1, x1, bot + 1, 1, 0x30363F);
    for (int i = 1; i < n; i++)
        wx_line(l, x0 + dx * (float)(i - 1), WX_TY(w->hour[i - 1].temp_c), x0 + dx * (float)i,
                WX_TY(w->hour[i].temp_c), 3, WX_LINE);

    const uint8_t u = s_wx_cfg.temp_unit;
    snprintf(t, sizeof t, "%d\xC2\xB0", wx_temp(hi, u));
    float xh = x0 + dx * (float)ihi;
    wx_text_at(l, t, &lv_font_montserrat_14, lv_color_hex(WX_LINE), (int32_t)xh - 30, (int32_t)xh + 30,
               (int32_t)WX_TY(hi) - 12, LV_TEXT_ALIGN_CENTER);
    if (ihi != ilo) {
        snprintf(t, sizeof t, "%d\xC2\xB0", wx_temp(lo, u));
        xh = x0 + dx * (float)ilo;
        wx_text_at(l, t, &lv_font_montserrat_14, lv_color_hex(WX_LINE), (int32_t)xh - 30, (int32_t)xh + 30,
                   (int32_t)WX_TY(lo) + 13, LV_TEXT_ALIGN_CENTER);
    }
#undef WX_TY

    for (int i = 0; i < n; i += 4)
        wx_icon_draw(l, wx_icon(w->hour[i].code), w->hour[i].day, x0 + dx * (float)i, (float)a.y1 + 16, 28);
    for (int i = 0; i < n; i += 6) {
        struct tm tm;
        wx_local(w->hour[i].t, w->utc_offset_s, &tm);
        wx_hour_text(tm.tm_hour, t, sizeof t);
        /* The first from the chart's edge: centred under its hour it would
         * stand out of the chart, and be cut. */
        const int32_t x = (int32_t)lroundf(x0 + dx * (float)i);
        wx_text_at(l, t, &lv_font_montserrat_14, C_TEXT2, i ? x - 30 : a.x1, i ? x + 30 : a.x1 + 60,
                   (int32_t)bot + 16, i ? LV_TEXT_ALIGN_CENTER : LV_TEXT_ALIGN_LEFT);
    }
}

/* A row a day, today first: its name, icon, highest and lowest, and its
 * greatest chance of rain where there is one to speak of. */
static void wx_days_cb(lv_event_t *e)
{
    const wx_t *w = &s_wx_d;
    if (!s_wx_have) return;
    static const char *const WD[7] = { "SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT" };
    lv_obj_t *o = lv_event_get_target(e);
    lv_layer_t *l = lv_event_get_layer(e);
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    const uint8_t u = s_wx_cfg.temp_unit;
    const int n = w->n_days < WX_DAYS_SHOWN ? w->n_days : WX_DAYS_SHOWN;
    char t[16];
    for (int i = 0; i < n; i++) {
        const wx_day_t *d = &w->day[i];
        const int32_t y = a.y1 + 20 + 40 * i;
        struct tm tm;
        wx_local(d->t, w->utc_offset_s, &tm);
        wx_text_at(l, i ? WD[tm.tm_wday] : "TODAY", &lv_font_montserrat_20, i ? C_TEXT : C_ACCENT_HI, a.x1 + 8,
                   a.x1 + 92, y, LV_TEXT_ALIGN_LEFT);
        wx_icon_draw(l, wx_icon(d->code), true, (float)a.x1 + 114, (float)y, 34);
        snprintf(t, sizeof t, "%d\xC2\xB0", wx_temp(d->max_c, u));
        wx_text_at(l, t, &lv_font_montserrat_20, C_TEXT, a.x1 + 134, a.x1 + 184, y, LV_TEXT_ALIGN_RIGHT);
        snprintf(t, sizeof t, "%d\xC2\xB0", wx_temp(d->min_c, u));
        wx_text_at(l, t, &lv_font_montserrat_20, C_LABEL, a.x1 + 188, a.x1 + 234, y, LV_TEXT_ALIGN_RIGHT);
        if (d->rain_pct >= 10) {
            snprintf(t, sizeof t, "%u%%", (unsigned)d->rain_pct);
            wx_text_at(l, t, &lv_font_montserrat_14, lv_color_hex(WX_RAIN), a.x1 + 236, a.x2, y,
                       LV_TEXT_ALIGN_RIGHT);
        }
    }
}

/* ---- the faces ---- */

static lv_obj_t *wx_label(lv_obj_t *p, const lv_font_t *f, lv_color_t c, int32_t y)
{
    lv_obj_t *o = lv_label_create(p);
    lv_obj_set_style_text_font(o, f, 0);
    lv_obj_set_style_text_color(o, c, 0);
    lv_label_set_text(o, "");
    lv_obj_align(o, LV_ALIGN_TOP_MID, 0, y - lv_font_get_line_height(f) / 2);
    return o;
}

static lv_obj_t *wx_drawn(lv_obj_t *p, int32_t x, int32_t y, int32_t w, int32_t h, lv_event_cb_t cb)
{
    lv_obj_t *o = lv_obj_create(p);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(o, cb, LV_EVENT_DRAW_MAIN, NULL);
    return o;
}

/* The time over every face, the knob's own; the foot under it. */
static void wx_clock(void)
{
    struct tm lt;
    char t[16] = "--:--";
    if (wallclock_now(&lt, NULL, NULL)) {
        if (net_prov_clock24()) snprintf(t, sizeof t, "%02d:%02d", lt.tm_hour, lt.tm_min);
        else snprintf(t, sizeof t, "%d:%02d %s", lt.tm_hour % 12 ? lt.tm_hour % 12 : 12, lt.tm_min,
                      lt.tm_hour < 12 ? "AM" : "PM");
    }
    set_text(s_wx_time, t);
}

static void wx_foot(void)
{
    char t[48];
    if (s_wx_state[0]) {
        snprintf(t, sizeof t, "Open-Meteo: %s", s_wx_state);
        set_text_color(s_wx_foot, C_WARN);
    } else if (!s_wx_have) {
        snprintf(t, sizeof t, "asking Open-Meteo...");
        set_text_color(s_wx_foot, C_LABEL);
    } else {
        char hm[12];
        wx_hm(s_wx_d.now.t, s_wx_d.utc_offset_s, hm, sizeof hm);
        snprintf(t, sizeof t, "Open-Meteo, %s", hm);
        set_text_color(s_wx_foot, C_LABEL);
    }
    set_text(s_wx_foot, t);
}

/* Everything said again: a forecast came, or the units changed. */
static void wx_fill(void)
{
    const wx_t *w = &s_wx_d;
    const uint8_t u = s_wx_cfg.temp_unit;
    char t[64];
    set_text(s_wx_cap[0], s_wx_cfg.place);
    vis(s_wx_icon, s_wx_have);
    vis(s_wx_arrow, s_wx_have);
    if (!s_wx_have) {
        set_text(s_wx_temp, "--");
        set_text(s_wx_feels, "");
        for (lv_obj_t **o = (lv_obj_t *[]){ s_wx_cond, s_wx_wind, s_wx_hum, s_wx_sun, s_wx_rain, NULL }; *o; o++)
            set_text(*o, "");
    } else {
        snprintf(t, sizeof t, "%d\xC2\xB0%s", wx_temp(w->now.temp_c, u), u == WX_F ? "F" : "C");
        set_text(s_wx_temp, t);
        snprintf(t, sizeof t, "feels like %d\xC2\xB0", wx_temp(w->now.feels_c, u));
        set_text(s_wx_feels, t);
        set_text(s_wx_cond, wx_text(w->now.code));
        const uint8_t wu = s_wx_cfg.wind_unit;
        const int ws = wx_wind(w->now.wind_kmh, wu), gs = wx_wind(w->now.gust_kmh, wu);
        if (wu == WX_BFT) snprintf(t, sizeof t, "%s  %d Bft", wx_compass(w->now.wind_deg), ws);
        else if (gs > ws) snprintf(t, sizeof t, "%s  %d %s, gusts %d", wx_compass(w->now.wind_deg), ws,
                                   wx_wind_unit(wu), gs);
        else snprintf(t, sizeof t, "%s  %d %s", wx_compass(w->now.wind_deg), ws, wx_wind_unit(wu));
        set_text(s_wx_wind, t);
        lv_obj_update_layout(s_wx_wind);
        lv_obj_align_to(s_wx_arrow, s_wx_wind, LV_ALIGN_OUT_LEFT_MID, -4, 0);
        snprintf(t, sizeof t, "humidity %u %%    %d hPa", (unsigned)w->now.humidity,
                 (int)lroundf(w->now.pressure_hpa));
        set_text(s_wx_hum, t);
        t[0] = 0;
        if (w->n_days && w->day[0].sunrise && w->day[0].sunset) {
            char r[12], s[12];
            wx_hm(w->day[0].sunrise, w->utc_offset_s, r, sizeof r);
            wx_hm(w->day[0].sunset, w->utc_offset_s, s, sizeof s);
            snprintf(t, sizeof t, "sunrise %s    sunset %s", r, s);
        }
        set_text(s_wx_sun, t);
        /* The first hour rain is likely, else the first it may come. */
        int at = -1;
        for (int i = 0; i < w->n_hours && at < 0; i++) if (w->hour[i].rain_pct >= 50) at = i;
        for (int i = 0; i < w->n_hours && at < 0; i++) if (w->hour[i].rain_pct >= 20) at = i;
        if (at < 0) {
            snprintf(t, sizeof t, "no rain likely");
        } else {
            char hm[12];
            struct tm tm;
            wx_local(w->hour[at].t, w->utc_offset_s, &tm);
            wx_hour_text(tm.tm_hour, hm, sizeof hm);
            snprintf(t, sizeof t, "%s %s, %u %%", w->hour[at].rain_pct >= 50 ? "rain likely at" : "rain possible at",
                     hm, (unsigned)w->hour[at].rain_pct);
        }
        set_text(s_wx_rain, t);
    }
    lv_obj_invalidate(s_wx_icon);
    lv_obj_invalidate(s_wx_arrow);
    lv_obj_invalidate(s_wx_chart);
    lv_obj_invalidate(s_wx_days);
    wx_foot();
}

static void wx_slide_x(void *o, int32_t x) { lv_obj_set_x(o, x); }

static void wx_slid(lv_anim_t *a)
{
    (void)a;
    if (s_wx_out < 0) return;
    vis(s_wx_pg[s_wx_out], false);
    lv_obj_set_x(s_wx_pg[s_wx_out], 0);
    s_wx_out = -1;
}

/* A roll over cut short: each face where it would have ended. */
static void wx_slid_now(void)
{
    for (int i = 0; i < NET_WX_FACES; i++) {
        lv_anim_delete(s_wx_pg[i], wx_slide_x);
        lv_obj_set_x(s_wx_pg[i], 0);
    }
    wx_slid(NULL);
}

static void wx_show(uint8_t face)
{
    wx_slid_now();
    s_wx_face = face % NET_WX_FACES;
    for (int i = 0; i < NET_WX_FACES; i++) vis(s_wx_pg[i], i == s_wx_face);
}

/* To `face`, rolling over: the face up goes out to the left for a turn
 * forward, `dir` > 0, to the right for one back, and the next comes in
 * behind it, both easing in and out. Only x moves -- no fade, which would
 * need a layer the size of the glass from LVGL's 64 kB. */
static void wx_slide(uint8_t face, int dir)
{
    face %= NET_WX_FACES;
    if (face == s_wx_face) return;
    wx_slid_now();
    const uint8_t from = s_wx_face;
    const int32_t w    = dir < 0 ? -360 : 360;
    s_wx_face = face;
    s_wx_out  = (int8_t)from;
    lv_obj_set_x(s_wx_pg[face], w);
    vis(s_wx_pg[face], true);
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_exec_cb(&a, wx_slide_x);
    lv_anim_set_duration(&a, WX_SLIDE_MS);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_in_out);
    lv_anim_set_var(&a, s_wx_pg[from]);
    lv_anim_set_values(&a, 0, -w);
    lv_anim_set_completed_cb(&a, wx_slid);
    lv_anim_start(&a);
    lv_anim_set_completed_cb(&a, NULL);
    lv_anim_set_var(&a, s_wx_pg[face]);
    lv_anim_set_values(&a, w, 0);
    lv_anim_start(&a);
}

/* As the clock's: a pixel's step round the square every WX_SHIFT_MIN
 * minutes, the middle between. */
static void wx_shift(void)
{
    static const int8_t STEP[9][2] = {
        { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 }, { -1, 1 }, { -1, 0 }, { -1, -1 }, { 0, -1 }, { 1, -1 },
    };
    struct tm lt;
    if (!wallclock_now(&lt, NULL, NULL)) return;
    const int i = (lt.tm_hour * 60 + lt.tm_min) / WX_SHIFT_MIN % 9;
    if (STEP[i][0] == s_wx_dx && STEP[i][1] == s_wx_dy) return;
    s_wx_dx = STEP[i][0];
    s_wx_dy = STEP[i][1];
    lv_obj_set_pos(s_wx_in, s_wx_dx, s_wx_dy);
}

static void wx_timer_cb(lv_timer_t *t)
{
    (void)t;
    const int d = atomic_exchange(&s_wx_detents, 0);
    if (d) {
        wx_slide((uint8_t)((s_wx_face + d % NET_WX_FACES + NET_WX_FACES) % NET_WX_FACES), d);
        s_wx_moved = tick_mark(lv_tick_get());
        s_wx_since = lv_tick_get();
    }
    if (s_wx_moved && lv_tick_elaps(s_wx_moved) >= WX_SETTLE_MS) {
        s_wx_moved = 0;
        atomic_store(&s_wx_taken, s_wx_face);
    }
    bool fill = false;
    if (atomic_exchange(&s_wx_cfg_due, false)) {
        taskENTER_CRITICAL(&s_wx_mux);
        s_wx_cfg = s_wx_cfg_new;
        taskEXIT_CRITICAL(&s_wx_mux);
        if (!s_wx_moved) wx_show(s_wx_cfg.face);
        s_wx_since = lv_tick_get();
        fill = true;
    }
    /* The faces' own turn. Dark or under a screensaver, none: the count
     * starts again as the glass comes back, so its first face has its time. */
    if (screen_hidden() || !s_wx_cfg.cycle_s) {
        s_wx_since = lv_tick_get();
    } else if (lv_tick_elaps(s_wx_since) >= s_wx_cfg.cycle_s * 1000u) {
        wx_slide((uint8_t)(s_wx_face + 1), 1);
        s_wx_since = lv_tick_get();
    }
    if (atomic_exchange(&s_wx_data_due, false)) {
        taskENTER_CRITICAL(&s_wx_mux);
        s_wx_d = s_wx_new;
        taskEXIT_CRITICAL(&s_wx_mux);
        s_wx_have = true;
        fill = true;
    }
    if (atomic_exchange(&s_wx_state_due, false)) {
        taskENTER_CRITICAL(&s_wx_mux);
        memcpy(s_wx_state, s_wx_state_new, sizeof s_wx_state);
        taskEXIT_CRITICAL(&s_wx_mux);
        wx_foot();
    }
    if (fill) wx_fill();
    static uint32_t looked;
    if (screen_hidden() || lv_tick_elaps(looked) < WX_CLOCK_MS) return;
    looked = lv_tick_get();
    wx_clock();
    wx_shift();
}

static void wx_build(void)
{
    s_wx = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_wx);
    lv_obj_set_size(s_wx, 360, 360);
    lv_obj_set_pos(s_wx, 0, 0);
    lv_obj_set_style_bg_color(s_wx, lv_color_hex(WX_BG), 0);
    lv_obj_set_style_bg_opa(s_wx, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_wx, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_wx, LV_OBJ_FLAG_SCROLLABLE);
    /* What shifts, inside what does not. */
    s_wx_in = lv_obj_create(s_wx);
    lv_obj_remove_style_all(s_wx_in);
    lv_obj_set_size(s_wx_in, 360, 360);
    lv_obj_remove_flag(s_wx_in, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_wx_in, LV_OBJ_FLAG_SCROLLABLE);

    s_wx_time = wx_label(s_wx_in, &lv_font_montserrat_20, C_TEXT2, 22);
    s_wx_foot = wx_label(s_wx_in, &lv_font_montserrat_14, C_LABEL, 318);
    static const char *const CAP[NET_WX_FACES] = { "", "NEXT 24 HOURS", "5 DAYS" };
    for (int i = 0; i < NET_WX_FACES; i++) {
        lv_obj_t *p = lv_obj_create(s_wx_in);
        lv_obj_remove_style_all(p);
        lv_obj_set_size(p, 360, 360);
        lv_obj_remove_flag(p, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
        s_wx_pg[i] = p;
        s_wx_cap[i] = wx_label(p, &lv_font_montserrat_14, C_LABEL, 74);
        /* The place's name can be long: one line, cut short within the round, 290 px across there. */
        lv_obj_set_size(s_wx_cap[i], 270, lv_font_get_line_height(&lv_font_montserrat_14));
        lv_obj_set_style_text_align(s_wx_cap[i], LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_long_mode(s_wx_cap[i], LV_LABEL_LONG_DOT);
        set_text(s_wx_cap[i], CAP[i]);
    }
    lv_obj_t *now = s_wx_pg[0];
    s_wx_icon  = wx_drawn(now, 52, 88, 92, 92, wx_icon_cb);
    s_wx_temp  = lv_label_create(now);
    lv_obj_set_style_text_font(s_wx_temp, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_wx_temp, C_TEXT, 0);
    lv_obj_set_pos(s_wx_temp, 158, 94);
    s_wx_feels = lv_label_create(now);
    lv_obj_set_style_text_font(s_wx_feels, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_wx_feels, C_TEXT2, 0);
    lv_obj_set_pos(s_wx_feels, 161, 150);
    s_wx_cond  = wx_label(now, &lv_font_montserrat_20, C_TEXT, 202);
    s_wx_wind  = wx_label(now, &lv_font_montserrat_14, C_TEXT2, 232);
    lv_obj_align(s_wx_wind, LV_ALIGN_TOP_MID, 12, 232 - lv_font_get_line_height(&lv_font_montserrat_14) / 2);
    s_wx_arrow = wx_drawn(now, 0, 0, 24, 24, wx_arrow_cb);
    s_wx_hum   = wx_label(now, &lv_font_montserrat_14, C_TEXT2, 256);
    s_wx_sun   = wx_label(now, &lv_font_montserrat_14, C_TEXT2, 280);
    s_wx_chart = wx_drawn(s_wx_pg[1], 24, 90, 312, 182, wx_chart_cb);
    s_wx_rain  = wx_label(s_wx_pg[1], &lv_font_montserrat_14, C_TEXT2, 290);
    s_wx_days  = wx_drawn(s_wx_pg[2], 40, 88, 280, 200, wx_days_cb);

    taskENTER_CRITICAL(&s_wx_mux);
    s_wx_cfg = s_wx_cfg_new;
    taskEXIT_CRITICAL(&s_wx_mux);
    atomic_store(&s_wx_cfg_due, false);
    wx_show(s_wx_cfg.face);
    s_wx_since = lv_tick_get();
    wx_fill();
    wx_clock();
    lv_timer_create(wx_timer_cb, WX_TICK_MS, NULL);
}

void ui_weather_set(const net_weather_t *w)
{
    taskENTER_CRITICAL(&s_wx_mux);
    s_wx_cfg_new = *w;
    taskEXIT_CRITICAL(&s_wx_mux);
    atomic_store(&s_wx_cfg_due, true);
}

void ui_weather_data(const wx_t *wx)
{
    taskENTER_CRITICAL(&s_wx_mux);
    s_wx_new = *wx;
    taskEXIT_CRITICAL(&s_wx_mux);
    atomic_store(&s_wx_data_due, true);
}

void ui_weather_state(const char *state)
{
    bool news;
    taskENTER_CRITICAL(&s_wx_mux);
    news = strcmp(s_wx_state_new, state) != 0;
    if (news) strlcpy(s_wx_state_new, state, sizeof s_wx_state_new);
    taskEXIT_CRITICAL(&s_wx_mux);
    if (news) atomic_store(&s_wx_state_due, true);
}

void ui_weather_turn(int32_t detents)
{
    if (detents) atomic_fetch_add(&s_wx_detents, (int)detents);
}

int ui_take_weather_face(void) { return atomic_exchange(&s_wx_taken, -1); }
#endif /* WEATHER_FACE */

#if WIFITEST_FACE
/* --- WiFi Test: what the knob finds of its network, on four pages ---------
 * The whole glass is the test, a page at a time; the dial goes on to the next
 * and round, a page a detent:
 *   SIGNAL: the signal now, in dBm and a word, and its last minute; the
 *     network's name, channel, mode and security, the access point and how
 *     long this join has lasted;
 *   PINGS: the router, a host -- the first of the page's, a radio or the
 *     computer it talks to -- and the internet: each one's mean answer and
 *     what it loses, and its last minute a bar a second, higher the slower,
 *     amber past WT_LATE_MS, red where an answer never came;
 *   DROPS: how often the network was lost, and the newest events, timed;
 *   CHANNELS: the networks heard on each channel at the last scan, the
 *     knob's own channel lit, those it overlaps with amber; its own
 *     network's access points.
 * Over each its name, under each the verdict (wt_verdict) in its colour. A
 * tap anywhere: the address card; held PICKER_HOLD_MS, the firmware picker --
 * as on the clock. Every WT_SHIFT_MIN minutes it all moves a pixel round a
 * 3 x 3 square, so nothing stands still on the AMOLED for days.
 *
 * Built over the radio's face, which goes on under it unseen, as the
 * weather's is. Not clickable: every touch is the screen's own. */
#define WT_PAGES     4
#define WT_TICK_MS   50
#define WT_SHIFT_MIN 3
#define WTC_GOOD     0x3FD26A
#define WTC_FAIR     0xFFB000
#define WTC_POOR     0xFF4040
#define WTC_GUIDE    0x262C36
#define WT_ROWS      3                        /* the pings page: the router, a host, the internet */
#define WT_EV_LINES  5

static lv_obj_t   *s_wt, *s_wt_in, *s_wt_pg[WT_PAGES], *s_wt_cap, *s_wt_dot[WT_PAGES], *s_wt_foot;
static lv_obj_t   *s_wt_rssi, *s_wt_word, *s_wt_rchart, *s_wt_ssid, *s_wt_l1, *s_wt_l2;
static lv_obj_t   *s_wt_pname[WT_ROWS], *s_wt_pstat[WT_ROWS], *s_wt_pchart[WT_ROWS];
static lv_obj_t   *s_wt_drops, *s_wt_dsub, *s_wt_dline, *s_wt_ev[WT_EV_LINES];
static lv_obj_t   *s_wt_chans, *s_wt_c1, *s_wt_c2;
EXT_RAM_BSS_ATTR static wt_t s_wt_d, s_wt_new;   /* the face's, and the one handed over */
static int8_t      s_wt_row[WT_ROWS];         /* each row's target, -1 none */
static bool        s_wt_have;
static uint8_t     s_wt_page;
static int8_t      s_wt_dx, s_wt_dy;
static portMUX_TYPE s_wt_mux = portMUX_INITIALIZER_UNLOCKED;
static atomic_bool s_wt_due;
static atomic_int  s_wt_detents;

static void set_text(lv_obj_t *o, const char *s);
static void set_text_color(lv_obj_t *o, lv_color_t c);
static void vis(lv_obj_t *o, bool on);

static uint32_t wt_grade_hex(int g) { return g == WT_POOR ? WTC_POOR : g == WT_FAIR ? WTC_FAIR : WTC_GOOD; }

static uint32_t wt_rssi_hex(int rssi)
{
    if (!rssi) return WTC_POOR;
    return rssi >= -65 ? WTC_GOOD : rssi >= -75 ? WTC_FAIR : WTC_POOR;
}

static void wt_rect(lv_layer_t *l, int32_t x1, int32_t y1, int32_t x2, int32_t y2, uint32_t c)
{
    if (x2 < x1 || y2 < y1) return;
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = lv_color_hex(c);
    const lv_area_t a = { x1, y1, x2, y2 };
    lv_draw_rect(l, &d, &a);
}

static void wt_text_at(lv_layer_t *l, const char *t, const lv_font_t *f, lv_color_t c, int32_t x1, int32_t x2,
                       int32_t ymid)
{
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.text = t;
    d.text_local = 1;                         /* t is the caller's, gone when the layer draws */
    d.font = f;
    d.color = c;
    d.align = LV_TEXT_ALIGN_CENTER;
    const int32_t h = lv_font_get_line_height(f);
    const lv_area_t a = { x1, ymid - h / 2, x2, ymid - h / 2 + h - 1 };
    lv_draw_label(l, &d, &a);
}

/* The slots of the last minute before counting began: none to draw. */
static int wt_first_slot(void)
{
    return s_wt_d.up_s >= WT_HIST ? 0 : WT_HIST - (int)s_wt_d.up_s;
}

/* ---- the draw events ---- */

/* The signal's last minute: a bar a second up to its dBm, -95 at the foot
 * and -35 at the top, in its colour; off the network, a red one whole. The
 * guides at -65 and -75, where good turns fair and fair weak. */
static void wt_rchart_cb(lv_event_t *e)
{
    lv_layer_t *l = lv_event_get_layer(e);
    lv_area_t a;
    lv_obj_get_coords(lv_event_get_target(e), &a);
    const int32_t w = lv_area_get_width(&a), h = lv_area_get_height(&a);
#define WT_RY(db) (a.y2 - ((db) + 95) * (h - 1) / 60)
    wt_rect(l, a.x1, WT_RY(-65), a.x2, WT_RY(-65), WTC_GUIDE);
    wt_rect(l, a.x1, WT_RY(-75), a.x2, WT_RY(-75), WTC_GUIDE);
    if (!s_wt_have) return;
    for (int i = wt_first_slot(); i < WT_HIST; i++) {
        const int32_t x1 = a.x1 + i * w / WT_HIST, x2 = a.x1 + (i + 1) * w / WT_HIST - 2;
        int r = s_wt_d.rssi_hist[i];
        if (!r) {
            wt_rect(l, x1, a.y1, x2, a.y2, WTC_POOR);
            continue;
        }
        if (r < -95) r = -95;
        if (r > -35) r = -35;
        wt_rect(l, x1, WT_RY(r), x2, a.y2, wt_rssi_hex(r));
    }
#undef WT_RY
}

/* A target's last minute: a bar a second, its height the second's slowest
 * answer on a scale of tens -- 1, 10, 100, 1000 ms -- amber past
 * WT_LATE_MS; a red cap where some went unanswered, a red bar whole where
 * none came back. */
static void wt_pchart_cb(lv_event_t *e)
{
    lv_layer_t *l = lv_event_get_layer(e);
    const int row = (int)(intptr_t)lv_event_get_user_data(e);
    lv_area_t a;
    lv_obj_get_coords(lv_event_get_target(e), &a);
    const int32_t w = lv_area_get_width(&a), h = lv_area_get_height(&a);
    wt_rect(l, a.x1, a.y2, a.x2, a.y2, WTC_GUIDE);
    const int t = s_wt_row[row];
    if (!s_wt_have || t < 0) return;
    const wt_ping_t *p = &s_wt_d.p[t];
    for (int i = wt_first_slot(); i < WT_HIST; i++) {
        const uint16_t v = p->hist[i];
        if (!v) continue;
        const int32_t x1 = a.x1 + i * w / WT_HIST, x2 = a.x1 + (i + 1) * w / WT_HIST - 2;
        if (v == WT_LOST) {
            wt_rect(l, x1, a.y1, x2, a.y2, WTC_POOR);
            continue;
        }
        const unsigned ms = v & 0x7FFF;
        float f = log10f((float)ms) / 3.0f;
        if (f > 1.0f) f = 1.0f;
        int32_t bh = (int32_t)lroundf(f * (float)(h - 4));
        if (bh < 2) bh = 2;
        wt_rect(l, x1, a.y2 - bh + 1, x2, a.y2, ms > WT_LATE_MS ? WTC_FAIR : WTC_GOOD);
        if (v & 0x8000) wt_rect(l, x1, a.y1, x2, a.y1 + 2, WTC_POOR);
    }
}

/* The channels, 1 to 13: a bar of the networks heard on each, the count
 * over it and the channel under it; the knob's own lit, those it overlaps
 * with -- less than 5 apart -- amber. */
static void wt_chans_cb(lv_event_t *e)
{
    lv_layer_t *l = lv_event_get_layer(e);
    lv_area_t a;
    lv_obj_get_coords(lv_event_get_target(e), &a);
    const int32_t w = lv_area_get_width(&a);
    const int32_t foot = a.y2 - 20, top = a.y1 + 18;
    const int own = s_wt_d.channel;
    int most = 4;
    for (int c = 1; c <= 13; c++) if (s_wt_d.per_ch[c] > most) most = s_wt_d.per_ch[c];
    char t[8];
    for (int c = 1; c <= 13; c++) {
        const int32_t x1 = a.x1 + (c - 1) * w / 13 + 3, x2 = a.x1 + c * w / 13 - 3;
        const int n = s_wt_have && s_wt_d.scan_at_s ? s_wt_d.per_ch[c] : 0;
        const bool mine = c == own, near = own && c - own < 5 && own - c < 5;
        const uint32_t col = mine ? 0x5A9BFF : near ? 0xB07A10 : 0x4A5260;
        wt_rect(l, x1, foot, x2, foot, WTC_GUIDE);
        if (n) {
            const int32_t bh = n * (foot - top) / most;
            wt_rect(l, x1, foot - bh, x2, foot, col);
            snprintf(t, sizeof t, "%d", n);
            wt_text_at(l, t, &lv_font_montserrat_14, mine ? C_TEXT : C_TEXT2, x1 - 6, x2 + 6, foot - bh - 10);
        }
        snprintf(t, sizeof t, "%d", c);
        wt_text_at(l, t, &lv_font_montserrat_14, mine ? lv_color_hex(0x5A9BFF) : C_LABEL, x1 - 6, x2 + 6,
                   a.y2 - 8);
    }
}

/* ---- the pages ---- */

static lv_obj_t *wt_label(lv_obj_t *p, const lv_font_t *f, lv_color_t c, int32_t y, int32_t w)
{
    lv_obj_t *o = lv_label_create(p);
    lv_obj_set_style_text_font(o, f, 0);
    lv_obj_set_style_text_color(o, c, 0);
    lv_label_set_text(o, "");
    if (w) {
        lv_obj_set_size(o, w, lv_font_get_line_height(f));
        lv_obj_set_style_text_align(o, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_long_mode(o, LV_LABEL_LONG_DOT);
    }
    lv_obj_align(o, LV_ALIGN_TOP_MID, 0, y - lv_font_get_line_height(f) / 2);
    return o;
}

static lv_obj_t *wt_drawn(lv_obj_t *p, int32_t x, int32_t y, int32_t w, int32_t h, lv_event_cb_t cb, void *ud)
{
    lv_obj_t *o = lv_obj_create(p);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(o, cb, LV_EVENT_DRAW_MAIN, ud);
    return o;
}

static void wt_dur(char *s, size_t n, uint32_t sec)
{
    if (sec >= 86400) snprintf(s, n, "%ud %uh", (unsigned)(sec / 86400), (unsigned)(sec / 3600 % 24));
    else if (sec >= 3600) snprintf(s, n, "%uh %02um", (unsigned)(sec / 3600), (unsigned)(sec / 60 % 60));
    else if (sec >= 60) snprintf(s, n, "%um %02us", (unsigned)(sec / 60), (unsigned)(sec % 60));
    else snprintf(s, n, "%us", (unsigned)sec);
}

static void wt_fill(void)
{
    static const char *const CAP[WT_PAGES] = { "SIGNAL", "PINGS", "DROPS", "CHANNELS" };
    const wt_t *w = &s_wt_d;
    char t[72], d1[16];
    set_text(s_wt_cap, CAP[s_wt_page]);
    for (int i = 0; i < WT_PAGES; i++)
        lv_obj_set_style_bg_color(s_wt_dot[i], i == s_wt_page ? C_TEXT : C_DISABLED, 0);
    if (!s_wt_have) {
        set_text(s_wt_foot, "starting...");
        set_text_color(s_wt_foot, C_LABEL);
        return;
    }
    char why[48];
    const int g = wt_verdict(w, why, sizeof why);
    set_text(s_wt_foot, why);
    set_text_color(s_wt_foot, lv_color_hex(wt_grade_hex(g)));

    /* SIGNAL */
    if (w->joined && w->rssi) {
        snprintf(t, sizeof t, "%d dBm", w->rssi);
        set_text(s_wt_rssi, t);
        set_text_color(s_wt_rssi, lv_color_hex(wt_rssi_hex(w->rssi)));
        set_text(s_wt_word, wt_signal_word(w->rssi));
        set_text_color(s_wt_word, lv_color_hex(wt_rssi_hex(w->rssi)));
    } else {
        set_text(s_wt_rssi, "--");
        set_text_color(s_wt_rssi, lv_color_hex(WTC_POOR));
        set_text(s_wt_word, "off WiFi");
        set_text_color(s_wt_word, lv_color_hex(WTC_POOR));
    }
    set_text(s_wt_ssid, w->ssid);
    snprintf(t, sizeof t, "ch %u%s  %.7s  %.15s", (unsigned)w->channel, w->ht40 ? "+" : "", w->phy, w->auth);
    set_text(s_wt_l1, w->channel ? t : "");
    wt_dur(d1, sizeof d1, w->join_s);
    snprintf(t, sizeof t, "AP ..%02x:%02x:%02x  %s %s", w->bssid[3], w->bssid[4], w->bssid[5],
             w->joined ? "joined" : "off", w->joined ? d1 : "");
    set_text(s_wt_l2, w->channel ? t : "");
    lv_obj_invalidate(s_wt_rchart);

    /* PINGS: the router, the first host there is, the internet. */
    s_wt_row[0] = WT_T_GW;
    s_wt_row[1] = -1;
    for (int i = WT_T_HOST; i < WT_T_HOST + WT_HOSTS; i++)
        if (w->p[i].state != WT_P_OFF) { s_wt_row[1] = (int8_t)i; break; }
    s_wt_row[2] = WT_T_NET;
    for (int r = 0; r < WT_ROWS; r++) {
        const int ti = s_wt_row[r];
        /* The hosts' names run long: the row's name has the room the numbers
         * leave, and with no host the whole row. */
        lv_obj_set_width(s_wt_pname[r], ti < 0 ? 260 : r == 1 ? 150 : 160);
        if (ti < 0) {
            set_text(s_wt_pname[r], "no host: set one on the page");
            set_text(s_wt_pstat[r], "");
            lv_obj_invalidate(s_wt_pchart[r]);
            continue;
        }
        const wt_ping_t *p = &w->p[ti];
        if (ti == WT_T_GW) snprintf(t, sizeof t, "router %.15s", p->addr);
        else if (ti == WT_T_NET) snprintf(t, sizeof t, "internet %.15s", p->addr);
        else snprintf(t, sizeof t, "%.39s", p->name);
        set_text(s_wt_pname[r], t);
        uint32_t col = WTC_GOOD;
        if (p->state == WT_P_FINDING) {
            snprintf(t, sizeof t, "looking up");
            col = 0x707884;
        } else if (p->state == WT_P_NOTFOUND) {
            snprintf(t, sizeof t, "not found");
            col = WTC_FAIR;
        } else if (!p->sent) {
            snprintf(t, sizeof t, "-");
            col = 0x707884;
        } else if (!p->got) {
            snprintf(t, sizeof t, "no answer");
            col = WTC_POOR;
        } else {
            const unsigned pm = wt_loss_pm(p);
            snprintf(t, sizeof t, "%u ms  %u.%u%%", wt_mean_ms(p), pm / 10, pm % 10);
            col = pm >= 50 ? WTC_POOR : pm >= 10 || wt_mean_ms(p) > WT_LATE_MS ? WTC_FAIR : WTC_GOOD;
        }
        set_text(s_wt_pstat[r], t);
        set_text_color(s_wt_pstat[r], lv_color_hex(col));
        lv_obj_invalidate(s_wt_pchart[r]);
    }

    /* DROPS */
    snprintf(t, sizeof t, "%u", (unsigned)w->drops);
    set_text(s_wt_drops, t);
    set_text_color(s_wt_drops, lv_color_hex(w->drops ? WTC_POOR : WTC_GOOD));
    wt_dur(d1, sizeof d1, w->up_s);
    snprintf(t, sizeof t, "drop%s in %s", w->drops == 1 ? "" : "s", d1);
    set_text(s_wt_dsub, t);
    snprintf(t, sizeof t, "roamed %u  beacons missed %u  silent %u", (unsigned)w->roams, (unsigned)w->beacons,
             (unsigned)w->silences);
    set_text(s_wt_dline, t);
    int k = 0;
    for (int i = 0; i < w->n_ev && k < WT_EV_LINES; i++) {
        const wt_event_t *e = &w->ev[i];
        if (e->kind == WT_EV_SCAN || e->kind == WT_EV_START) continue;
        char when[12];
        if (e->unix_s) {
            struct tm tm;
            const time_t tt = (time_t)e->unix_s;
            localtime_r(&tt, &tm);
            snprintf(when, sizeof when, "%02d:%02d", tm.tm_hour, tm.tm_min);
        } else {
            wt_dur(when, sizeof when, e->at_s);
        }
        snprintf(t, sizeof t, "%.11s  %.55s", when, e->what);
        set_text(s_wt_ev[k], t);
        set_text_color(s_wt_ev[k], e->kind == WT_EV_DROPPED ? lv_color_hex(WTC_POOR)
                                   : e->kind == WT_EV_JOINED ? C_TEXT2 : lv_color_hex(WTC_FAIR));
        k++;
    }
    if (!k) {
        set_text(s_wt_ev[0], "nothing has happened");
        set_text_color(s_wt_ev[0], C_LABEL);
        k = 1;
    }
    for (; k < WT_EV_LINES; k++) set_text(s_wt_ev[k], "");

    /* CHANNELS */
    if (w->scanning) {
        set_text(s_wt_c1, "scanning...");
        set_text(s_wt_c2, "");
    } else if (!w->scan_at_s) {
        set_text(s_wt_c1, "not scanned yet");
        set_text(s_wt_c2, "");
    } else {
        int near = 0, mine = 0;
        for (int c = 1; c <= WT_CHANNELS; c++)
            if (w->channel && c - w->channel < 5 && w->channel - c < 5) near += w->per_ch[c];
        snprintf(t, sizeof t, "%u networks, %d near ch %u", (unsigned)w->n_heard, near, (unsigned)w->channel);
        set_text(s_wt_c1, t);
        int o = snprintf(t, sizeof t, "own APs:");
        for (int i = 0; i < w->n_ap && o < (int)sizeof t; i++) {
            if (!w->ap[i].ours) continue;
            if (++mine > 3) break;
            o += snprintf(t + o, sizeof t - o, "%s ch %u %d", mine > 1 ? "," : "", (unsigned)w->ap[i].channel,
                          w->ap[i].rssi);
        }
        set_text(s_wt_c2, mine ? t : "");
    }
    lv_obj_invalidate(s_wt_chans);
}

static void wt_show(uint8_t page)
{
    s_wt_page = page % WT_PAGES;
    for (int i = 0; i < WT_PAGES; i++) vis(s_wt_pg[i], i == s_wt_page);
    wt_fill();
}

/* As the clock's: a pixel's step round the square every WT_SHIFT_MIN
 * minutes -- by the knob's uptime, the time maybe unknown. */
static void wt_shift(void)
{
    static const int8_t STEP[9][2] = {
        { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 }, { -1, 1 }, { -1, 0 }, { -1, -1 }, { 0, -1 }, { 1, -1 },
    };
    const int i = (int)(lv_tick_get() / 60000u / WT_SHIFT_MIN % 9);
    if (STEP[i][0] == s_wt_dx && STEP[i][1] == s_wt_dy) return;
    s_wt_dx = STEP[i][0];
    s_wt_dy = STEP[i][1];
    lv_obj_set_pos(s_wt_in, s_wt_dx, s_wt_dy);
}

static void wt_timer_cb(lv_timer_t *t)
{
    (void)t;
    const int d = atomic_exchange(&s_wt_detents, 0);
    if (d) wt_show((uint8_t)((s_wt_page + d % WT_PAGES + WT_PAGES) % WT_PAGES));
    if (atomic_exchange(&s_wt_due, false)) {
        taskENTER_CRITICAL(&s_wt_mux);
        s_wt_d = s_wt_new;
        taskEXIT_CRITICAL(&s_wt_mux);
        s_wt_have = true;
        if (!screen_hidden()) wt_fill();
    }
    if (!screen_hidden()) wt_shift();
}

static lv_obj_t *wt_page(void)
{
    lv_obj_t *p = lv_obj_create(s_wt_in);
    lv_obj_remove_style_all(p);
    lv_obj_set_size(p, 360, 360);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    return p;
}

static void wt_build(void)
{
    s_wt = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_wt);
    lv_obj_set_size(s_wt, 360, 360);
    lv_obj_set_pos(s_wt, 0, 0);
    lv_obj_set_style_bg_color(s_wt, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(s_wt, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_wt, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_wt, LV_OBJ_FLAG_SCROLLABLE);
    s_wt_in = lv_obj_create(s_wt);
    lv_obj_remove_style_all(s_wt_in);
    lv_obj_set_size(s_wt_in, 360, 360);
    lv_obj_remove_flag(s_wt_in, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_wt_in, LV_OBJ_FLAG_SCROLLABLE);

    /* Over every page its name, above the knob's battery; the dots under it. */
    s_wt_cap = wt_label(s_wt_in, &lv_font_montserrat_14, C_LABEL, 26, 0);
    for (int i = 0; i < WT_PAGES; i++) {
        lv_obj_t *o = lv_obj_create(s_wt_in);
        lv_obj_remove_style_all(o);
        lv_obj_set_size(o, 6, 6);
        lv_obj_set_pos(o, 180 - 3 - 27 + i * 18, 63);
        lv_obj_set_style_radius(o, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(o, C_DISABLED, 0);
        lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
        s_wt_dot[i] = o;
    }
    s_wt_foot = wt_label(s_wt_in, &lv_font_montserrat_14, C_LABEL, 318, 232);
    for (int i = 0; i < WT_PAGES; i++) s_wt_pg[i] = wt_page();

    lv_obj_t *p = s_wt_pg[0];
    s_wt_rssi   = wt_label(p, &lv_font_montserrat_48, C_TEXT, 108, 0);
    s_wt_word   = wt_label(p, &lv_font_montserrat_20, C_TEXT2, 150, 0);
    s_wt_rchart = wt_drawn(p, 60, 172, 240, 52, wt_rchart_cb, NULL);
    s_wt_ssid   = wt_label(p, &lv_font_montserrat_14, C_TEXT, 246, 260);
    s_wt_l1     = wt_label(p, &lv_font_montserrat_14, C_TEXT2, 266, 270);
    s_wt_l2     = wt_label(p, &lv_font_montserrat_14, C_LABEL, 286, 260);

    p = s_wt_pg[1];
    for (int r = 0; r < WT_ROWS; r++) {
        const int32_t y = 86 + r * 74;
        s_wt_pname[r] = lv_label_create(p);
        lv_obj_set_style_text_font(s_wt_pname[r], &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_wt_pname[r], C_TEXT2, 0);
        lv_obj_set_size(s_wt_pname[r], 160, lv_font_get_line_height(&lv_font_montserrat_14));
        lv_label_set_long_mode(s_wt_pname[r], LV_LABEL_LONG_DOT);
        lv_obj_set_pos(s_wt_pname[r], 50, y - 8);
        s_wt_pstat[r] = lv_label_create(p);
        lv_obj_set_style_text_font(s_wt_pstat[r], &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_align(s_wt_pstat[r], LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_size(s_wt_pstat[r], 100, lv_font_get_line_height(&lv_font_montserrat_14));
        lv_obj_set_pos(s_wt_pstat[r], 210, y - 8);
        lv_label_set_text(s_wt_pstat[r], "");
        s_wt_pchart[r] = wt_drawn(p, 50, y + 12, 260, 34, wt_pchart_cb, (void *)(intptr_t)r);
    }

    p = s_wt_pg[2];
    s_wt_drops = wt_label(p, &lv_font_montserrat_48, C_TEXT, 104, 0);
    s_wt_dsub  = wt_label(p, &lv_font_montserrat_14, C_TEXT2, 144, 0);
    s_wt_dline = wt_label(p, &lv_font_montserrat_14, C_LABEL, 166, 280);
    for (int i = 0; i < WT_EV_LINES; i++) {
        s_wt_ev[i] = lv_label_create(p);
        lv_obj_set_style_text_font(s_wt_ev[i], &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_wt_ev[i], C_TEXT2, 0);
        lv_obj_set_size(s_wt_ev[i], 276, lv_font_get_line_height(&lv_font_montserrat_14));
        lv_label_set_long_mode(s_wt_ev[i], LV_LABEL_LONG_DOT);
        lv_obj_set_pos(s_wt_ev[i], 42, 186 + i * 20);
        lv_label_set_text(s_wt_ev[i], "");
    }

    p = s_wt_pg[3];
    s_wt_chans = wt_drawn(p, 40, 82, 280, 156, wt_chans_cb, NULL);
    s_wt_c1    = wt_label(p, &lv_font_montserrat_14, C_TEXT2, 260, 280);
    s_wt_c2    = wt_label(p, &lv_font_montserrat_14, C_LABEL, 282, 270);

    for (int r = 0; r < WT_ROWS; r++) s_wt_row[r] = -1;
    wt_show(0);
    lv_timer_create(wt_timer_cb, WT_TICK_MS, NULL);
}

void ui_wifitest_data(const wt_t *w)
{
    taskENTER_CRITICAL(&s_wt_mux);
    s_wt_new = *w;
    taskEXIT_CRITICAL(&s_wt_mux);
    atomic_store(&s_wt_due, true);
}

void ui_wifitest_turn(int32_t detents)
{
    if (detents) atomic_fetch_add(&s_wt_detents, (int)detents);
}
#endif /* WIFITEST_FACE */

#if TAG_FACE
/* --- TailChaser Tag: who was heard, through the knob's own microphone -------
 * The whole glass is the list, an entry at a time, the newest first; the
 * dial goes back through the older ones and on to the newest, an entry a
 * detent:
 *   over all, the state: LISTENING, or ON THE AIR while the newest's tag is
 *     being heard; under the battery, where in the list the face is;
 *   the callsign, big; under it LOCAL -- the repeater's own input, or the
 *     repeater itself -- or NETWORK;
 *   when it was heard, the day too if not today, and how long ago and for
 *     how long;
 *   the tag as the decoder hears it now: the start's match over the last
 *     frames, how far that start stands out, the level in the tag's band;
 *   at the foot a microphone and a gear. The microphone: the placement meter
 *     -- the level in the tag's band against the room's floor, the loudest of
 *     the last seconds, what to do, the tag's match, the counts -- and a tap
 *     anywhere, back. Anywhere else: the address card; held PICKER_HOLD_MS,
 *     the firmware picker, as on the clock.
 * A new entry brings the face to it and lights the screen. Every
 * TG_SHIFT_MIN minutes it all moves a pixel round a 3 x 3 square, as the
 * WiFi Test's. Built over the radio's face, which goes on under it unseen. */
#define TG_TICK_MS    100
#define TG_SHIFT_MIN  3
#define TG_MIC_X      (CX - 40)
#define TG_GEAR_X     (CX + 40)
#define TG_ICON_Y     288
#define TG_MIC_R      38                      /* px from the microphone's middle a tap may land */
#define TG_ON_AIR_MS  3000                    /* the newest heard this recently: on the air */
#define TG_LOUD_N     40                      /* the loudest of the last ~10 s, 4 levels a second */
#define TG_BAR_X      60
#define TG_BAR_Y      150
#define TG_BAR_W      240
#define TG_BAR_H      14
#define TG_BAR_LO     (-100.0f)
#define TG_BAR_HI     (-20.0f)
#define TG_TAG_UNDER  38.0f                   /* the tag under the repeater's speech, dB (TailChaser's) */
#define TG_CALL_Y     126                     /* the callsign's middle */
#define TG_CALL_W     330                     /* ...and its room: nine wide letters step down to 28 */
#define TGC_GOOD      0x3FD26A
#define TGC_FAIR      0xFFB000
#define TGC_POOR      0xFF4040

static lv_obj_t   *s_tg, *s_tg_in, *s_tg_main, *s_tg_mp;
static lv_obj_t   *s_tg_cap, *s_tg_pos, *s_tg_call, *s_tg_kind, *s_tg_time, *s_tg_ago, *s_tg_now;
static lv_obj_t   *s_tg_mic, *s_tg_gear;
static lv_obj_t   *s_tg_lvl, *s_tg_unit, *s_tg_track, *s_tg_fill, *s_tg_floor, *s_tg_loud, *s_tg_room;
static lv_obj_t   *s_tg_say, *s_tg_heard, *s_tg_counts, *s_tg_cpu;
EXT_RAM_BSS_ATTR static tag_view_t s_tg_d, s_tg_new;   /* the face's, and the one handed over */
static atomic_bool s_tg_due;
static atomic_int  s_tg_detents;
static bool        s_tg_have, s_tg_meter;
static int         s_tg_at;                   /* the entry shown: 0 the newest */
static int64_t     s_tg_top_ms;               /* the newest's first_ms and call: a new one comes */
static char        s_tg_top_call[TAG_CALL_LEN + 1];
static float       s_tg_loud_v[TG_LOUD_N];
static int         s_tg_loud_i, s_tg_loud_n;
static int8_t      s_tg_dx, s_tg_dy;
static char        s_tg_call_was[TAG_CALL_LEN + 1];

static void set_text(lv_obj_t *o, const char *s);
static void set_text_color(lv_obj_t *o, lv_color_t c);
static void vis(lv_obj_t *o, bool on);

static lv_obj_t *tg_label(lv_obj_t *p, const lv_font_t *f, lv_color_t c, int32_t y, int32_t w)
{
    lv_obj_t *o = lv_label_create(p);
    lv_obj_set_style_text_font(o, f, 0);
    lv_obj_set_style_text_color(o, c, 0);
    lv_label_set_text(o, "");
    if (w) {
        lv_obj_set_size(o, w, lv_font_get_line_height(f));
        lv_obj_set_style_text_align(o, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_long_mode(o, LV_LABEL_LONG_DOT);
    }
    lv_obj_align(o, LV_ALIGN_TOP_MID, 0, y - lv_font_get_line_height(f) / 2);
    return o;
}

static lv_obj_t *tg_box(lv_obj_t *p, int32_t x, int32_t y, int32_t w, int32_t h, lv_color_t c)
{
    lv_obj_t *o = lv_obj_create(p);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, c, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    return o;
}

static void tg_dur(char *s, size_t n, int64_t sec)
{
    if (sec < 0) sec = 0;
    if (sec >= 86400) snprintf(s, n, "%ud %uh", (unsigned)(sec / 86400), (unsigned)(sec / 3600 % 24));
    else if (sec >= 3600) snprintf(s, n, "%uh %02um", (unsigned)(sec / 3600), (unsigned)(sec / 60 % 60));
    else if (sec >= 60) snprintf(s, n, "%u min", (unsigned)(sec / 60));
    else snprintf(s, n, "%u s", (unsigned)sec);
}

/* How long ago entry e was last heard, and for how long, in seconds: false
 * when nothing tells (heard before this start, the time not known yet). */
static bool tg_when(const tag_entry_t *e, int64_t *ago, int64_t *len)
{
    const tag_view_t *v = &s_tg_d;
    if (e->now_start) {
        *ago = (v->now_ms - e->last_ms) / 1000;
        *len = (e->last_ms - e->first_ms) / 1000;
        return true;
    }
    if (!v->now_unix || !e->last_unix) return false;
    *ago = v->now_unix - e->last_unix;
    *len = e->last_unix - e->first_unix;
    return true;
}

/* The callsign, whole: in 48 where it fits, else smaller (fit_text.h), its
 * middle kept. Set again only when it changes. */
static void tg_set_call(const char *call)
{
    if (!strcmp(s_tg_call_was, call)) return;
    strlcpy(s_tg_call_was, call, sizeof s_tg_call_was);
    const lv_font_t *f = fit_text(s_tg_call, call, &lv_font_montserrat_48, TG_CALL_W);
    lv_obj_align(s_tg_call, LV_ALIGN_TOP_MID, 0, TG_CALL_Y - lv_font_get_line_height(f) / 2);
}

static bool tg_on_air(void)
{
    const tag_entry_t *e = tag_hist_at(&s_tg_d.h, 0);
    return e && e->now_start && s_tg_d.now_ms - e->last_ms <= TG_ON_AIR_MS;
}

static float tg_loudest(void)
{
    float m = -120.0f;
    for (int i = 0; i < s_tg_loud_n; i++)
        if (s_tg_loud_v[i] > m) m = s_tg_loud_v[i];
    return m;
}

/* Where the knob is, for the tag: in words, and a colour. The tag is about
 * TG_TAG_UNDER dB under the repeater's speech, so the loudest of the last
 * seconds, less that, against the room's floor is how far the tag stands
 * over what else the microphone hears. Heard clearly, it is said so. */
static uint32_t tg_advice(float loud, const char **say)
{
    const tag_view_t *v = &s_tg_d;
    const tag_stats_t *st = &v->st;
    if (!v->listening) { *say = "No microphone"; return TGC_POOR; }
    if (st->sync_avg >= TAG_SURE_AVG) { *say = "The tag is heard well"; return TGC_GOOD; }
    if (st->all_dbfs > -3.0f) { *say = "Too loud: a little further"; return TGC_FAIR; }
    if (loud - st->floor_dbfs < 12.0f) { *say = "Play the repeater near it"; return 0x94A3B8; }
    const float over = loud - TG_TAG_UNDER - st->floor_dbfs;
    if (over >= 0.0f) { *say = "A good place"; return TGC_GOOD; }
    if (over >= -8.0f) { *say = "Fair: a little closer"; return TGC_FAIR; }
    *say = "Closer to the speaker";
    return TGC_POOR;
}

static int32_t tg_bar_x(float dbfs)
{
    float f = (dbfs - TG_BAR_LO) / (TG_BAR_HI - TG_BAR_LO);
    if (f < 0) f = 0;
    if (f > 1) f = 1;
    return (int32_t)(f * TG_BAR_W);
}

static void tg_fill_meter(void)
{
    const tag_view_t *v = &s_tg_d;
    const tag_stats_t *st = &v->st;
    char b[64];
    const float loud = tg_loudest();
    const char *say;
    const uint32_t c = tg_advice(loud, &say);
    snprintf(b, sizeof b, "%.0f", (double)st->band_dbfs);
    set_text(s_tg_lvl, v->listening ? b : "--");
    lv_obj_set_width(s_tg_fill, tg_bar_x(st->band_dbfs));
    lv_obj_set_style_bg_color(s_tg_fill, lv_color_hex(c), 0);
    lv_obj_set_x(s_tg_floor, TG_BAR_X + tg_bar_x(st->floor_dbfs) - 1);
    lv_obj_set_x(s_tg_loud, TG_BAR_X + tg_bar_x(loud) - 1);
    snprintf(b, sizeof b, "room %.0f, loudest %.0f dBFS", (double)st->floor_dbfs, (double)loud);
    set_text(s_tg_room, b);
    set_text(s_tg_say, say);
    set_text_color(s_tg_say, lv_color_hex(c));
    const bool faint = st->sync_db >= TAG_TRY_DB && st->sync_avg >= TAG_TRY_AVG;
    snprintf(b, sizeof b, "tag %s: %.3f, %.1f dB",
             st->sync_avg >= TAG_SURE_AVG ? "heard" : faint ? "faint" : "not heard", (double)st->sync_avg,
             (double)st->sync_db);
    set_text(s_tg_heard, b);
    set_text_color(s_tg_heard, st->sync_avg >= TAG_SURE_AVG ? lv_color_hex(TGC_GOOD)
                               : faint                         ? lv_color_hex(TGC_FAIR)
                                                               : C_TEXT2);
    snprintf(b, sizeof b, "tried %u, read %u, CRC bad %u", (unsigned)st->tries, (unsigned)st->readings,
             (unsigned)st->crc_bad);
    set_text(s_tg_counts, b);
    snprintf(b, sizeof b, "decoder %u%%, lost %u", (unsigned)v->cpu, (unsigned)v->lost);
    set_text(s_tg_cpu, b);
}

static void tg_fill(void)
{
    if (!s_tg_have) return;
    if (s_tg_meter) {
        tg_fill_meter();
        return;
    }
    const tag_view_t *v = &s_tg_d;
    const tag_stats_t *st = &v->st;
    const int n = tag_hist_count(&v->h);
    char b[64], d1[16], d2[16];
    if (!v->listening) {
        set_text(s_tg_cap, "NO MICROPHONE");
        set_text_color(s_tg_cap, lv_color_hex(TGC_POOR));
    } else if (tg_on_air()) {
        set_text(s_tg_cap, "ON THE AIR");
        set_text_color(s_tg_cap, lv_color_hex(TGC_GOOD));
    } else {
        set_text(s_tg_cap, "LISTENING");
        set_text_color(s_tg_cap, C_LABEL);
    }
    if (n > 1) snprintf(b, sizeof b, "%d / %d", n - s_tg_at, n);
    else b[0] = 0;
    set_text(s_tg_pos, b);

    const tag_entry_t *e = tag_hist_at(&v->h, s_tg_at);
    if (!e) {
        tg_set_call("");
        vis(s_tg_kind, false);
        set_text(s_tg_time, "Nobody heard yet");
        set_text(s_tg_ago, "a TailChaser repeater, played near");
        set_text_color(s_tg_ago, C_LABEL);
    } else {
        tg_set_call(e->call);
        set_text_color(s_tg_call, s_tg_at ? C_TEXT2 : C_TEXT);
        vis(s_tg_kind, true);
        set_text(s_tg_kind, e->local ? "LOCAL" : "NETWORK");
        lv_obj_set_style_bg_color(s_tg_kind, e->local ? C_ACCENT : C_SUBTLE, 0);
        set_text_color(s_tg_kind, e->local ? C_BG : C_TEXT2);
        /* The time it came, the day too when not today. */
        struct tm t, now;
        const time_t f = (time_t)e->first_unix, nu = (time_t)v->now_unix;
        if (e->first_unix && localtime_r(&f, &t)) {
            static const char *const MO[12] = { "Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                                "Jul", "Aug", "Sep", "Oct", "Nov", "Dec" };
            const bool today = v->now_unix && localtime_r(&nu, &now) && now.tm_year == t.tm_year &&
                               now.tm_yday == t.tm_yday;
            if (today) snprintf(b, sizeof b, "%02d:%02d:%02d", t.tm_hour, t.tm_min, t.tm_sec);
            else snprintf(b, sizeof b, "%d %s %02d:%02d", t.tm_mday, MO[t.tm_mon], t.tm_hour, t.tm_min);
        } else {
            snprintf(b, sizeof b, "--:--");
        }
        set_text(s_tg_time, b);
        int64_t ago, len;
        /* An over of one reading has no length to tell. */
        if (s_tg_at == 0 && tg_on_air()) {
            const int64_t on = (e->last_ms - e->first_ms) / 1000;
            tg_dur(d2, sizeof d2, on);
            if (on > 0) snprintf(b, sizeof b, "on the air for %s", d2);
            else snprintf(b, sizeof b, "on the air");
            set_text_color(s_tg_ago, lv_color_hex(TGC_GOOD));
        } else if (tg_when(e, &ago, &len)) {
            tg_dur(d1, sizeof d1, ago);
            tg_dur(d2, sizeof d2, len);
            if (len > 0) snprintf(b, sizeof b, "%s ago, for %s", d1, d2);
            else snprintf(b, sizeof b, "%s ago", d1);
            set_text_color(s_tg_ago, C_TEXT2);
        } else {
            b[0] = 0;
        }
        set_text(s_tg_ago, b);
    }
    /* The tag now, as the decoder hears it. */
    const bool sure = st->sync_avg >= TAG_SURE_AVG;
    const bool faint = st->sync_db >= TAG_TRY_DB && st->sync_avg >= TAG_TRY_AVG;
    snprintf(b, sizeof b, "sync %.3f  %.0f dB  %.0f dBFS", (double)st->sync_avg, (double)st->sync_db,
             (double)st->band_dbfs);
    set_text(s_tg_now, v->listening ? b : "");
    set_text_color(s_tg_now, sure ? lv_color_hex(TGC_GOOD) : faint ? lv_color_hex(TGC_FAIR) : C_LABEL);
}

static void tg_show_meter(bool on)
{
    s_tg_meter = on;
    vis(s_tg_main, !on);
    vis(s_tg_mp, on);
    if (on) {
        set_text(s_tg_cap, "MICROPHONE");
        set_text_color(s_tg_cap, C_LABEL);
        set_text(s_tg_pos, "");
    }
    tg_fill();
}

/* The newest come: a new entry, or the list emptied. */
static void tg_took(void)
{
    const tag_view_t *v = &s_tg_d;
    if (v->listening) {                       /* without a microphone the levels are nothing, not 0 dBFS */
        s_tg_loud_v[s_tg_loud_i] = v->st.band_dbfs;
        s_tg_loud_i = (s_tg_loud_i + 1) % TG_LOUD_N;
        if (s_tg_loud_n < TG_LOUD_N) s_tg_loud_n++;
    }
    const tag_entry_t *e = tag_hist_at(&v->h, 0);
    const bool first = !s_tg_have;
    s_tg_have = true;
    if (!e) {
        s_tg_top_ms = 0;
        s_tg_top_call[0] = 0;
        s_tg_at = 0;
        return;
    }
    if (e->first_ms != s_tg_top_ms || strcmp(e->call, s_tg_top_call)) {
        s_tg_top_ms = e->first_ms;
        strlcpy(s_tg_top_call, e->call, sizeof s_tg_top_call);
        if (!first && e->now_start) {           /* someone new: shown, and the screen lit */
            s_tg_at = 0;
            ui_note_activity();
        }
    }
    const int n = tag_hist_count(&v->h);
    if (s_tg_at >= n) s_tg_at = n ? n - 1 : 0;
}

static void tg_shift(void)
{
    static const int8_t STEP[9][2] = {
        { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 }, { -1, 1 }, { -1, 0 }, { -1, -1 }, { 0, -1 }, { 1, -1 },
    };
    const int i = (int)(lv_tick_get() / 60000u / TG_SHIFT_MIN % 9);
    if (STEP[i][0] == s_tg_dx && STEP[i][1] == s_tg_dy) return;
    s_tg_dx = STEP[i][0];
    s_tg_dy = STEP[i][1];
    lv_obj_set_pos(s_tg_in, s_tg_dx, s_tg_dy);
}

static void tg_timer_cb(lv_timer_t *t)
{
    (void)t;
    bool redo = false;
    if (atomic_load(&s_tg_due)) {
        s_tg_d = s_tg_new;
        atomic_store(&s_tg_due, false);
        tg_took();
        redo = true;
    }
    const int d = atomic_exchange(&s_tg_detents, 0);
    if (d) {
        /* Back (anticlockwise) to the older, on to the newest; the meter, a
         * turn closes. */
        if (s_tg_meter) {
            tg_show_meter(false);
        } else {
            const int n = s_tg_have ? tag_hist_count(&s_tg_d.h) : 0;
            int at = s_tg_at - d;
            if (at > n - 1) at = n - 1;
            if (at < 0) at = 0;
            s_tg_at = at;
        }
        redo = true;
    }
    if (screen_hidden()) return;
    if (redo) tg_fill();
    tg_shift();
}

static bool tg_mic_at(lv_point_t p)
{
    const int32_t dx = p.x - TG_MIC_X, dy = p.y - TG_ICON_Y;
    return dx * dx + dy * dy <= TG_MIC_R * TG_MIC_R;
}

/* A tap: the meter away, or the microphone, the meter. With the card up the
 * tap is the card's, to put it away. */
static bool tg_tap(lv_point_t p)
{
    if (!s_tg || addresses_up()) return false;
    if (s_tg_meter) {
        tg_show_meter(false);
        return true;
    }
    if (!tg_mic_at(p)) return false;
    tg_show_meter(true);
    return true;
}

static lv_obj_t *tg_page(void)
{
    lv_obj_t *p = lv_obj_create(s_tg_in);
    lv_obj_remove_style_all(p);
    lv_obj_set_size(p, 360, 360);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    return p;
}

static void tg_build(void)
{
    s_tg = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_tg);
    lv_obj_set_size(s_tg, 360, 360);
    lv_obj_set_pos(s_tg, 0, 0);
    lv_obj_set_style_bg_color(s_tg, C_BG, 0);
    lv_obj_set_style_bg_opa(s_tg, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_tg, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_tg, LV_OBJ_FLAG_SCROLLABLE);
    s_tg_in = lv_obj_create(s_tg);
    lv_obj_remove_style_all(s_tg_in);
    lv_obj_set_size(s_tg_in, 360, 360);
    lv_obj_remove_flag(s_tg_in, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_tg_in, LV_OBJ_FLAG_SCROLLABLE);

    /* Over both pages the state, above the knob's battery; where in the
     * list, under it. */
    s_tg_cap = tg_label(s_tg_in, &lv_font_montserrat_14, C_LABEL, 26, 0);
    s_tg_pos = tg_label(s_tg_in, &lv_font_montserrat_14, C_LABEL, 68, 0);
    s_tg_main = tg_page();
    s_tg_mp = tg_page();

    lv_obj_t *p = s_tg_main;
    s_tg_call = tg_label(p, &lv_font_montserrat_48, C_TEXT, TG_CALL_Y, 0);
    s_tg_kind = lv_label_create(p);
    lv_obj_set_style_text_font(s_tg_kind, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_opa(s_tg_kind, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_tg_kind, 9, 0);
    lv_obj_set_style_pad_hor(s_tg_kind, 10, 0);
    lv_obj_set_style_pad_ver(s_tg_kind, 2, 0);
    lv_label_set_text(s_tg_kind, "");
    lv_obj_align(s_tg_kind, LV_ALIGN_TOP_MID, 0, 164);
    s_tg_time = tg_label(p, &lv_font_montserrat_20, C_TEXT2, 210, 300);
    s_tg_ago = tg_label(p, &lv_font_montserrat_14, C_TEXT2, 236, 290);
    s_tg_now = tg_label(p, &lv_font_montserrat_14, C_LABEL, 258, 290);
    s_tg_mic = lv_label_create(p);
    lv_obj_set_style_text_font(s_tg_mic, &font_btmic_28, 0);
    lv_obj_set_style_text_color(s_tg_mic, C_TEXT2, 0);
    lv_label_set_text(s_tg_mic, SYM_MIC);
    lv_obj_align(s_tg_mic, LV_ALIGN_CENTER, TG_MIC_X - CX, TG_ICON_Y - CY);
    s_tg_gear = lv_label_create(p);
    lv_obj_set_style_text_font(s_tg_gear, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_tg_gear, C_TEXT2, 0);
    lv_label_set_text(s_tg_gear, LV_SYMBOL_SETTINGS);
    lv_obj_align(s_tg_gear, LV_ALIGN_CENTER, TG_GEAR_X - CX, TG_ICON_Y - CY);

    /* The placement meter. */
    p = s_tg_mp;
    s_tg_lvl = tg_label(p, &lv_font_montserrat_48, C_TEXT, 104, 0);
    s_tg_unit = tg_label(p, &lv_font_montserrat_14, C_LABEL, 136, 0);
    set_text(s_tg_unit, "dBFS in the tag's band");
    s_tg_track = tg_box(p, TG_BAR_X, TG_BAR_Y, TG_BAR_W, TG_BAR_H, C_SUBTLE);
    lv_obj_set_style_radius(s_tg_track, 3, 0);
    s_tg_fill = tg_box(s_tg_track, 0, 0, 0, TG_BAR_H, lv_color_hex(TGC_GOOD));
    lv_obj_set_style_radius(s_tg_fill, 3, 0);
    s_tg_floor = tg_box(p, TG_BAR_X, TG_BAR_Y - 4, 2, TG_BAR_H + 8, C_TEXT2);
    s_tg_loud = tg_box(p, TG_BAR_X, TG_BAR_Y - 4, 2, TG_BAR_H + 8, C_ACCENT);
    s_tg_room = tg_label(p, &lv_font_montserrat_14, C_TEXT2, 184, 280);
    s_tg_say = tg_label(p, &lv_font_montserrat_20, C_TEXT, 212, 300);
    s_tg_heard = tg_label(p, &lv_font_montserrat_14, C_TEXT2, 242, 290);
    s_tg_counts = tg_label(p, &lv_font_montserrat_14, C_LABEL, 266, 280);
    s_tg_cpu = tg_label(p, &lv_font_montserrat_14, C_LABEL, 288, 260);

    vis(s_tg_mp, false);
    vis(s_tg_kind, false);
    set_text(s_tg_cap, "LISTENING");
    set_text(s_tg_time, "Nobody heard yet");
    lv_timer_create(tg_timer_cb, TG_TICK_MS, NULL);
}

void ui_tctag_data(const tag_view_t *v)
{
    /* Handed over when the face has taken the last: one writer (app_main's
     * loop), one reader (the timer above). */
    if (atomic_load(&s_tg_due)) return;
    s_tg_new = *v;
    atomic_store(&s_tg_due, true);
}

void ui_tctag_turn(int32_t detents)
{
    if (detents) atomic_fetch_add(&s_tg_detents, (int)detents);
}
#endif /* TAG_FACE */


/* The faces that own the glass whole, with a gear at their foot for the
 * card and the picker: EpiBeam's compass, ADS-B Radar's radar -- and the
 * clock and the weather, the whole of their glass the gear. */
#define GEAR_FACE (EPI_FACE || RADAR_FACE || CLOCK_FACE || WEATHER_FACE || WIFITEST_FACE || TAG_FACE)
__attribute__((unused)) static bool gear_at(lv_point_t p)
{
#if EPI_FACE
    return beam_gear_at(p);
#elif RADAR_FACE
    return radar_gear_at(p);
#elif CLOCK_FACE || WEATHER_FACE || WIFITEST_FACE || TAG_FACE
    /* TailChaser Tag's microphone is the tap's first (tg_tap): a hold there
     * is the picker's as anywhere. */
    (void)p;
    return true;
#else
    (void)p;
    return false;
#endif
}

static void tap(lv_point_t p, uint32_t held)
{
    (void)held;
#if HAS_LOCK
    /* LOCK, or UNLOCK: the pill over the S-meter -- not in its first
     * moments, while the finger that brought it up may still flicker. */
    if (shown_at(s_klock_btn, p)) {
        if (lv_tick_elaps(s_klock_btn_at) >= KLOCK_ARM_MS) klock_set(!s_knob_locked);
        return;
    }
#endif
#if HAS_STANDBY
    /* STANDBY: the card away, and the client's question in its place. */
    if (shown_at(s_sby_btn, p)) {
        if (lv_tick_elaps(s_sby_btn_at) >= KLOCK_ARM_MS && !s_knob_locked) {
            netinfo_show(false);
            memset(&s_commit, 0, sizeof s_commit);
            s_commit.action = UI_ACT_STANDBY;
            s_have_commit   = true;
            note("card: standby");
        }
        return;
    }
#endif
    /* The SSTV viewer: any tap, anywhere, and the dial is back. */
    if (s_sv_open) {
        sv_close();
        return;
    }
#if PHONE_FACE
    if (s_kp_open) {
        keypad_tap(p, held);
        return;
    }
#endif
    /* An editor is open: ANY tap accepts. Commitment on the imprecise input,
     * selection on the precise one. */
    if (s_edit == ED_CHOICE) {
        /* A question that needs an answer: a tap on the panel gives it, a
         * tap anywhere else is ignored. */
        lv_area_t a;
        lv_obj_get_coords(s_edit_panel, &a);
        if (p.x < a.x1 || p.x > a.x2 || p.y < a.y1 || p.y > a.y2) return;
        s_ch_answer = s_edit_idx;
        edit_close();
        return;
    }
#if CLOCK_FACE
    /* The alarms: one ringing, stopped; the list, open; or the clock's
     * middle, opening it. */
    if (al_tap(p)) return;
#endif
#if TAG_FACE
    /* The microphone: the placement meter; the meter, away. */
    if (tg_tap(p)) return;
#endif
#if GEAR_FACE
    /* The gear: the address card, for the page -- locked too, as the card
     * carries UNLOCK -- or, up already, away. */
    if (gear_at(p)) {
        if (addresses_up()) {
            netinfo_show(false);
        } else {
            netinfo_show(true);
            s_card_shown = true;                 /* the click, as a held S-meter's */
        }
        return;
    }
#endif
#if HAS_LOCK
    /* Locked: a client's question still takes its answer, nothing else. */
    if (s_knob_locked) { klock_nudge(); return; }
#endif
    if (s_edit != ED_NONE) {
        const edit_t was = s_edit;
        /* A live editor has done its work as it turned: any tap closes it --
         * but RF GAIN, tapped on its panel, goes on to POWER, as the swipe
         * down's receiver goes on to its antenna. */
        if (edit_live(was)) {
            /* ...as BALANCE, first while a web SDR is chosen, goes on to
             * RF GAIN. */
            if (was == ED_BALANCE && shown_at(s_edit_panel, p) &&
                s_last.has_levels && s_last.have_levels) {
                edit_open(ED_RFGAIN, &s_last);
                return;
            }
            if (was == ED_RFGAIN && shown_at(s_edit_panel, p)) {
                edit_open(ED_POWER, &s_last);
                return;
            }
            edit_close();
            return;
        }
        /* The panel is the button: a tap on it accepts, anywhere else closes
         * it untouched. */
        lv_area_t a;
        lv_obj_get_coords(s_edit_panel, &a);
        if (p.x < a.x1 || p.x > a.x2 || p.y < a.y1 || p.y > a.y2) { edit_close(); return; }
        /* The switches -- the tuner's memories, the DSP -- toggle in place:
         * the menu stays, the item lit or dimmed as it now is. Each tap says
         * which, not "the other way", so two quick ones cannot leave the
         * radio out of step. */
        if (was == ED_MENU && act_switch(s_menu[s_edit_idx])) {
            const uint8_t a = s_menu[s_edit_idx];
            s_menu_lit   ^= (uint16_t)(1u << a);
            s_menu_tapped = tick_mark(lv_tick_get());
            memset(&s_commit, 0, sizeof s_commit);
            s_commit.action = a;
            s_commit.on     = s_menu_lit >> a & 1;
            s_commit.dsp    = act_dsp(a);
            s_have_commit = true;
            edit_render();
            return;
        }
#if PHONE_FACE
        /* The history's panel calls back the one shown. */
        if (was == ED_CALLS) {
            if (s_ncalls && s_calls[s_edit_idx].number[0] && s_last.link_ok &&
                (s_last.call == 0 || s_last.call == 4)) {
                taskENTER_CRITICAL(&s_kp_mux);
                strlcpy(s_dial_req, s_calls[s_edit_idx].number, sizeof s_dial_req);
                s_dial_due = true;
                taskEXIT_CRITICAL(&s_kp_mux);
            }
            edit_close();
            return;
        }
#endif
        /* SSTV's panel is a door: a tap on it opens the viewer. */
        if (was == ED_SSTV) {
            edit_close();
            if (s_last.n_sstv > 0) sv_open();
            return;
        }
        edit_commit();
        /* The swipe's editors come in a row: what is heard beside the radio
         * -- LOCAL or a web SDR -- then the radio's own receiver, then its
         * antenna. The radio plays on in the left ear with an SDR in the
         * right, so its choices follow either way. */
        if (was == ED_RXSRC && s_last.mem_state == UI_MEM_OFF) {
            if (s_last.n_rx > 1)  { edit_open(ED_RX, &s_last);  return; }
            if (s_last.n_ant)     { edit_open(ED_ANT, &s_last); return; }
        }
        if (was == ED_RX && s_last.n_ant) { edit_open(ED_ANT, &s_last); return; }
        /* The receive antenna goes on to the transmit antenna, where the
         * radio chooses that apart (the FlexRadio), as RF GAIN goes on to
         * POWER -- the slab's hold as the swipe's. */
        if (was == ED_ANT && s_last.n_tx_ant) { edit_open(ED_TXANT, &s_last); return; }
        /* Held open from the slab: the antennas, and nothing after them. */
        if (s_ant_slab) return;
        /* ...and last, on a radio with memories, V/M. */
        if ((was == ED_RXSRC || was == ED_RX || was == ED_ANT || was == ED_TXANT) &&
            s_last.has_memories)
            edit_open(ED_VM, &s_last);
        return;
    }

    /* The address card goes away with a tap on the card itself, and that tap
     * does nothing else. Like any other control on the face it answers only
     * to a tap on itself: a tap beside it goes to whatever is there. */
    if (s_netinfo && !lv_obj_has_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN)) {
        lv_area_t a;
        lv_obj_get_coords(s_netinfo, &a);
        if (p.x >= a.x1 && p.x <= a.x2 && p.y >= a.y1 && p.y <= a.y2) {
            netinfo_show(false);
            return;
        }
    }

#if EPI_FACE
    beam_tap(p);                                 /* a direction; elsewhere nothing */
    return;
#endif
#if RADAR_FACE
    radar_tap(p);                                /* an aircraft's card, a ship's; elsewhere it goes */
    return;
#endif
#if REFLECTOR_FACE
    /* The lock left of the talkgroup, the mute right of it: toggles, with or
     * without a link. */
    if (p.y >= 104 && p.y < 140) {
        /* TailChaser's RX and TX there only show the blocks: they are set
         * in the menu held on the slab, where a stray tap cannot. */
        if (TC_FACE) return;
        if (p.x < CX - 38) { if (!PHONE_FACE) s_lock_tap = true; return; }
        if (p.x > CX + 38) { s_mute_tap = true; return; }
    }
#endif
    /* AGC left of the S-unit readout, the gain right of it. */
    if (aux_spot(p)) {
        /* An OpenWebRX's squelch is where the gain is. */
        edit_open(p.x < CX ? ED_AGC : OWRX_FACE || WSDR_FACE ? ED_SQUELCH : ED_GAIN, &s_last);
        return;
    }

    /* The meter arc: a long press shows the addresses. */
    if (p.y < 104) {
        if (held >= NETINFO_HOLD_MS) netinfo_show(true);
        return;
    }

    /* With no link there is nothing behind any of these: opening an editor
     * would let the operator choose a mode or a filter that goes nowhere. The
     * warning panel is the only thing on screen that means anything, so leave
     * it alone -- the long press on the meter still works, since the
     * addresses are what you want. A Kiwi's slab names its receiver, link
     * or none: a tap there is another, as the swipe up is -- or, the only
     * one, that one again, which is how one its owner's limits hold back is
     * asked for once more. */
    if (NAMED_RX && p.y >= PTT_TOP && s_last.n_radios > 0) {
        edit_open(ED_RADIO, &s_last);
        return;
    }
    if (!s_last.link_ok) return;

    const bool mem = s_last.mem_state != UI_MEM_OFF;
    /* band | mode | filter -- in memory mode the band's place holds the group.
     * A reflector's talkgroup is chosen with the dial, not an editor. */
    if (p.y >= 104 && p.y < 140) {
        if (REFLECTOR_FACE) return;
        if      (p.x < CX - 38) {
            /* No group to choose where it is the band (the IC-9700), or
             * where there are none (the FlexRadio): change the band in VFO
             * mode. */
            if (!(mem && (s_last.mem_band || s_last.mem_all)))
                edit_open(mem ? ED_GROUP : ED_BAND, &s_last);
        }
        else if (p.x > CX + 38) edit_open(ED_FILTER, &s_last);
        else                    edit_open(ED_MODE,   &s_last);
        return;
    }
    /* frequency digits -> step decade; a channel has no digits to pick */
    if (p.y >= 144 && p.y < 212) {
        if (mem || REFLECTOR_FACE) return;
        s_active_dig = nearest_digit(p.x);
        s_step_req   = dig_steps()[s_active_dig];
        s_step_tap   = true;
        return;
    }
    /* A receiver's slab: all the spots and voices, on the dial. */
    if (RX_FACE && p.y >= PTT_TOP) {
        if (UBER_FACE && s_nspots > 0) edit_open(ED_SPOT, &s_last);
        return;
    }
#if TC_FACE
    /* TailChaser's row: the link's state | volume | the speaker (before the
     * receiver's below: its status says rx_only). */
    if (p.y >= 208 && p.y < PTT_TOP) {
        if (p.x > CX + 74) {
            const bool shown = lv_tick_elaps(s_spk_tapped) < SPK_SHOW_MS ? s_spk_want : s_last.spk_muted;
            s_spk_want   = !shown;
            s_spk_tapped = tick_mark(lv_tick_get());
            memset(&s_commit, 0, sizeof s_commit);
            s_commit.action = UI_ACT_SPK_MUTE;
            s_commit.on     = s_spk_want;
            s_have_commit   = true;
            set_text(s_tc_spk, s_spk_want ? SYM_MUTED : SYM_SOUND);
            set_text_color(s_tc_spk, s_spk_want ? C_DANGER : C_TEXT2);
        } else if (p.x > CX + 12) {
            edit_open(ED_VOL, &s_last);
        }
        return;
    }
#endif
#if NET_PROV_CHAN_STEP
    /* The step's name, in FM or AM from 27 MHz: their channel step, chosen
     * (GitHub #34). Elsewhere, and in other modes, it is no control. Where
     * it sits: beside the volume on a receiver, at the left of RIT on a
     * transceiver. */
    if (p.y >= 208 && p.y < PTT_TOP && chan_zone(&s_last) &&
        p.x <= ((RX_FACE || s_last.rx_only) ? CX : CX - 56)) {
        edit_open(ED_CHSTEP, &s_last);
        return;
    }
#endif
    /* step | volume, on a receiver */
    if ((RX_FACE || s_last.rx_only) && p.y >= 208 && p.y < PTT_TOP) {
        if (p.x > CX) edit_open(ED_VOL, &s_last);
        return;
    }
    /* step | rit | volume | mic */
    if (p.y >= 208 && p.y < PTT_TOP) {
        if      (p.x > CX + 74) edit_open(ED_MIC, &s_last);
        else if (p.x > CX + 12) edit_open(ED_VOL, &s_last);
        else if (p.x > CX - 56 && !REFLECTOR_FACE && !s_last.no_rit) edit_open(ED_RIT, &s_last);
        return;
    }
}

/* Still pressed. On the S-meter, as soon as the press is long enough, the
 * address card comes up and the motor clicks. With the addresses already
 * up, three seconds ask for the firmware picker, and they make way for the
 * question. Either once for the press, which is then no tap. On the slab,
 * half a second brings the antennas, with a buzz, in place of the PTT. */
static void pressing_cb(lv_event_t *e)
{
    (void)e;
    const uint32_t held = lv_tick_elaps(s_pressed_at);
    /* Hold to transmit: a slab press that has stayed, in place, keys. Not a
     * swipe on its way, nor with a question or an editor come up meanwhile,
     * nor with the link gone. */
    if (s_hold_arm && held >= PTT_HOLD_KEY_MS) {
        s_hold_arm = false;
        lv_point_t q = s_press_pt;
        lv_indev_t *indev = lv_indev_active();
        if (indev) lv_indev_get_point(indev, &q);
        if (!s_gestured && in_place(q, s_press_pt) && s_edit == ED_NONE && !s_asking &&
            s_last.link_ok) {
            s_hold_down = true;
            atomic_store(&s_ptt_hold_req, 1);
        } else {
            note("PTT hold: not keyed, the press moved or the face changed");
        }
    }
    /* Held on the slab this long, towards the antennas, a press is no tap,
     * whatever comes of it: it keys nothing -- with an editor or a question
     * come up meanwhile too, which keep the antennas shut. */
    if (s_press_ant && held >= ANT_HOLD_MS) s_ptt_armed = false;
    if (s_edit != ED_NONE || s_asking) return;
#if TC_FACE
    /* TailChaser: held on the slab, the repeater's blocks -- on the air too,
     * when a transmitter that should not be is what one wants them for. */
    if (s_press_tcm && held >= ANT_HOLD_MS) {
        lv_point_t q = s_press_pt;
        lv_indev_t *indev = lv_indev_active();
        if (indev) lv_indev_get_point(indev, &q);
        if (s_gestured || !s_last.link_ok) {
            s_press_tcm = false;
        } else if (in_place(q, s_press_pt)) {
            s_press_tcm = false;
            s_slab_hold = true;              /* the motor says so: ui_take_slab_hold() */
            edit_open(ED_MENU, &s_last);
            return;
        }
    }
#endif
    if (s_press_ant && held >= ANT_HOLD_MS) {
        lv_point_t q = s_press_pt;
        lv_indev_t *indev = lv_indev_active();
        if (indev) lv_indev_get_point(indev, &q);
        /* Not for a finger on its way somewhere -- a swipe from the slab --
         * nor once the radio is on the air, or gone. Nor, for now, with the
         * finger away from where it pressed: a drag, or the glass misplacing
         * it for one read -- asked again at the next. */
        if (s_gestured || s_last.tx || s_last.keyed || !s_last.link_ok || !s_last.n_ant) {
            s_press_ant = false;
        } else if (in_place(q, s_press_pt)) {
            s_press_ant   = false;
            s_slab_hold   = true;            /* the motor says so: ui_take_slab_hold() */
            s_slab_finger = true;            /* ...and its lift is no tap (touch_cb) */
            edit_open(ED_ANT, &s_last);
            s_ant_slab    = true;            /* the antennas, and nothing after them */
            return;
        }
    }
    if (s_press_card && held >= NETINFO_HOLD_MS) {
        s_press_card = false;
        /* Not for a finger on its way somewhere: a swipe, or a drag. */
        lv_point_t q = s_press_pt;
        lv_indev_t *indev = lv_indev_active();
        if (indev) lv_indev_get_point(indev, &q);
        if (s_gestured || LV_ABS(q.x - s_press_pt.x) > TAP_SLOP ||
            LV_ABS(q.y - s_press_pt.y) > TAP_SLOP) return;
        s_press_tap  = false;
        netinfo_show(true);
        s_card_shown = true;
        return;
    }
    if (!s_press_picker || held < PICKER_HOLD_MS) return;
    s_press_picker = false;
    /* Armed by the card, off it -- the S-meter, the radar -- and the link
     * lost under the finger meanwhile: the warning, up now, hid the card,
     * and stands for it only on itself. */
    if (s_press_picker_off && nolink_warn_up()) {
        note("press at %d,%d: no picker, the card gone under no link's warning",
             (int)s_press_pt.x, (int)s_press_pt.y);
        return;
    }
    s_press_tap    = false;
    netinfo_show(false);
    s_picker_req   = true;
}

static void release_cb(lv_event_t *e)
{
    (void)e;
    s_released_at = lv_tick_get();
    /* A long press is rare enough to log, and the touch controller cutting
     * one short shows only here. */
    const uint32_t held = lv_tick_elaps(s_pressed_at);
    if (held >= 2000)
        note("press at %d,%d%s released after %u ms",
                 (int)s_press_pt.x, (int)s_press_pt.y,
                 s_press_picker ? " (towards the picker)" : "", (unsigned)held);
    s_press_picker = false;
    s_press_card   = false;
    s_press_tcm    = false;
    /* Hold to transmit: the lift unkeys, PTT_REARM_MS from now (slab_cb) --
     * unless the finger is back sooner (touch_cb). A press too short to have
     * keyed is nothing. */
    if (s_hold_arm || s_hold_down) {
        s_hold_arm = false;
        if (s_hold_down) {
            s_hold_down = false;
            s_hold_up   = tick_mark(s_released_at);
        }
        return;
    }
    /* A press on the PTT slab in receive: a tap keys, a swipe does not --
     * and, with the antennas a hold away, a release may be the glass's. */
    if (s_ptt_armed || s_press_ant) {
        const bool ant = s_press_ant;
        /* Held long enough for the antennas, it was no tap, whether they
         * came up or not (pressing_cb). */
        const bool armed = s_ptt_armed && !(ant && held >= ANT_HOLD_MS);
        s_ptt_armed = false;
        s_press_ant = false;
        lv_point_t q = s_press_pt;
        lv_indev_t *indev = lv_indev_active();
        if (indev) lv_indev_get_point(indev, &q);
        if (s_gestured || LV_ABS(q.x - s_press_pt.x) > TAP_SLOP ||
            LV_ABS(q.y - s_press_pt.y) > TAP_SLOP) {
            note("PTT not keyed: a %s from the slab, %d,%d to %d,%d",
                     s_gestured ? "swipe" : "drag", (int)s_press_pt.x, (int)s_press_pt.y,
                     (int)q.x, (int)q.y);
            return;
        }
        /* With the antennas a hold away, a tap is keyed only once the finger
         * has stayed off (slab_cb): back sooner, and the press goes on
         * (touch_cb). No release is told from the glass's by its length. */
        if (ant) {
            s_slab_wait     = tick_mark(s_released_at);
            s_slab_wait_key = armed;
            return;
        }
        if (!armed) return;                  /* a receiver: nothing to key */
#if PHONE_FACE
        /* The keypad's number, typed: dialled, and the keypad put away. */
        if (s_kp_open && s_kp_digits[0] && (s_last.call == 0 || s_last.call == 4)) {
            taskENTER_CRITICAL(&s_kp_mux);
            strlcpy(s_dial_req, s_kp_digits, sizeof s_dial_req);
            s_dial_due = true;
            taskEXIT_CRITICAL(&s_kp_mux);
            keypad_show(false);
            return;
        }
        /* A call ringing in: with a headset the slab declines -- the
         * headset's button answers -- and without one its left half
         * declines and its right half answers. */
        if (s_last.call == 2) {
            s_call_req = (!s_last.headset && s_press_pt.x >= CX) ? 1 : 2;
            return;
        }
#endif
        s_ptt_tap = true;
        return;
    }
    const bool was_tap = s_press_tap && !s_gestured;
    s_press_tap = false;
    if (!was_tap) return;
    lv_indev_t *indev = lv_indev_active();
    if (indev) {
        lv_point_t q;
        lv_indev_get_point(indev, &q);
        if (LV_ABS(q.x - s_press_pt.x) > TAP_SLOP ||
            LV_ABS(q.y - s_press_pt.y) > TAP_SLOP) return;   /* a drag */
    }
    tap(s_press_pt, lv_tick_elaps(s_pressed_at));
}

/* Hold to transmit, ended now: the press lost to the face (another widget
 * took it, the face's screen gave way), the link gone, a swipe. Whatever the
 * hold was doing, it is over; if it had keyed -- or might have, its key not
 * yet taken -- the radio is told to unkey, at once and not refused. A press
 * not yet keyed keys nothing. Back on the slab, a finger is a new press. */
static void hold_end_now(const char *why)
{
    const bool keyed = s_hold_down || s_hold_up;
    s_hold_arm  = false;
    s_hold_down = false;
    s_hold_up   = 0;
    if (!keyed) return;
    atomic_store(&s_ptt_hold_req, -1);
    note("PTT hold: unkeyed, %s", why);
}

/* A slab release that waited (release_cb), settled: a tap after all. With
 * our PTT keyed meanwhile -- a tap just before this one, the headset's
 * button -- it toggles as any tap does, as it did when taps keyed at the
 * lift: it unkeys, which is never refused, and never leaves the radio on the
 * air for a tap lost. Otherwise it keys -- unless the face has moved on
 * meanwhile: a question up, an editor open, the link gone, or another
 * station on the air. */
static void slab_wait_settle(void)
{
    const bool key = s_slab_wait_key;
    s_slab_wait = 0;
    if (!key) return;
    if (s_last.keyed || (!s_asking && s_edit == ED_NONE && s_last.link_ok && !s_last.tx))
        s_ptt_tap = true;
}

/* ...once the finger has stayed off the glass PTT_REARM_MS: on the LVGL
 * task, every 15 ms, as the touch callbacks are. */
static void slab_cb(lv_timer_t *t)
{
    (void)t;
    if (s_slab_wait && lv_tick_elaps(s_slab_wait) >= PTT_REARM_MS) slab_wait_settle();
    /* Hold to transmit: the finger has stayed off -- the over ends. */
    if (s_hold_up && lv_tick_elaps(s_hold_up) >= PTT_REARM_MS) {
        s_hold_up = 0;
        atomic_store(&s_ptt_hold_req, -1);
    }
}

/* A swipe. Down chooses what is heard: LOCAL or a web SDR, and then, on a
 * radio with a second receiver or a choice of antennas, their editors -- the
 * receiver, and a tap later the antenna -- and last, with memories, V/M. Up
 * chooses the radio. From the left, the levels; from the right, the tuner.
 * On a Kiwi's face: down, the right ear; up, the left ear's receiver; from
 * the left, the balance between them; from the right, the squelch. */
static void gesture_cb(lv_event_t *e)
{
    (void)e;
    lv_indev_t *indev = lv_indev_active();
    if (!indev) return;
    s_gestured = true;
    /* A swipe under a held over ends it, and opens nothing: a hold is held
     * still, and a finger on its way somewhere is not holding the PTT. */
    if (s_hold_down) {
        hold_end_now("a swipe from the slab");
        return;
    }
    const lv_dir_t dir = lv_indev_get_gesture_dir(indev);
#if HAS_LOCK
    if (s_knob_locked) { klock_nudge(); return; }
#endif
#if GEAR_FACE
    /* The compass, the radar, the clock and the weather have nothing a
     * swipe away: the knob and a tap steer them. */
    (void)dir;
    return;
#endif
    if (s_edit != ED_NONE || s_asking || s_last.tx || s_sv_open) return;
#if PHONE_FACE
    /* The keypad: down brings it, up puts it away. From the left, the
     * history -- between calls. Nothing else: a telephone has no levels or
     * tuner to swipe to. */
    if (dir == LV_DIR_BOTTOM) { keypad_show(true); return; }
    if (dir == LV_DIR_TOP && s_kp_open) { keypad_show(false); return; }
    if (s_kp_open) return;
    if (dir == LV_DIR_RIGHT && (s_last.call == 0 || s_last.call == 4)) edit_open(ED_CALLS, &s_last);
    return;
#endif
    /* Up: another radio, where the knob knows more than one -- with or
     * without a link, since the one in use may be switched off. A Kiwi's
     * only receiver too: chosen again, it is asked for once more. */
    if (dir == LV_DIR_TOP) {
        if (s_last.n_radios > (NAMED_RX ? 0 : 1)) edit_open(ED_RADIO, &s_last);
        return;
    }
#if OWN_BANDS
    /* Down: the receiver's bands -- its own list, link or none, which says
     * why none may be asked for yet. */
    if (dir == LV_DIR_BOTTOM) {
        if (s_n_obands) edit_open(ED_BAND, &s_last);
        return;
    }
#endif
#if KIWI_FACE && VFO_HAS_SDR
    /* A Kiwi's right ear, and the balance between the two, are the knob's
     * own -- with the left ear's receiver down too. */
    if (dir == LV_DIR_BOTTOM && s_last.n_sdr > 0) { edit_open(ED_RXSRC, &s_last); return; }
    if (dir == LV_DIR_RIGHT && s_last.rxsrc >= 0) { edit_open(ED_BALANCE, &s_last); return; }
#endif
    if (!s_last.link_ok) return;
    /* From the left: with a web SDR chosen, the balance first -- the one
     * turned most -- then RF gain and power. From the right: the tuner, or
     * the menu -- the FlexRadio's TUNE/ATU/MEM, the receiver's DSP. */
    if (dir == LV_DIR_RIGHT) {
        if (s_last.rxsrc >= 0)                       edit_open(ED_BALANCE, &s_last);
        else if (s_last.has_levels && s_last.have_levels) edit_open(ED_RFGAIN, &s_last);
        return;
    }
    if (dir == LV_DIR_LEFT) {
        /* An UberSDR's: its SSTV pictures, where it keeps them. */
        if (UBER_FACE) {
            if (s_last.n_sstv >= 0) edit_open(ED_SSTV, &s_last);
            return;
        }
        if (s_last.has_tuner && s_last.have_tuner)  edit_open(ED_TUNER, &s_last);
        else if (s_last.has_squelch && s_last.have_squelch) edit_open(ED_SQUELCH, &s_last);
        else if (menu_build(&s_last))                edit_open(ED_MENU, &s_last);
        return;
    }
    if (dir != LV_DIR_BOTTOM) return;
    /* Down: the receiver -- LOCAL or a web SDR -- and after it, a second
     * receiver's and the antennas' choice (see tap()). */
#if VFO_HAS_SDR
    if (s_last.n_sdr > 0) {
        edit_open(ED_RXSRC, &s_last);
        return;
    }
#endif
    if (s_last.mem_state == UI_MEM_OFF && s_last.n_rx > 1) {
        edit_open(ED_RX, &s_last);
        return;
    }
    if (s_last.mem_state == UI_MEM_OFF && s_last.n_ant) {
        edit_open(ED_ANT, &s_last);
        return;
    }
    if (s_last.has_memories) edit_open(ED_VM, &s_last);
}

/* The press taken from the face -- LV_EVENT_PRESS_LOST: a widget come up
 * under the finger, the screen changed; LV_EVENT_INDEV_RESET -- with no
 * release to follow here. A held over must not outlive it. */
static void lost_cb(lv_event_t *e)
{
    (void)e;
    if (s_hold_arm || s_hold_down || s_hold_up) hold_end_now("the press lost to the face");
}

static void touch_cb(lv_event_t *e)
{
    (void)e;
    lv_indev_t *indev = lv_indev_active();
    if (!indev) return;
    lv_point_t p;
    lv_indev_get_point(indev, &p);
    ui_note_activity();
    ui_note_user();                     /* a finger on the glass: someone is listening */
    /* The dial's own VOLUME panel keeps no tap from the face: it goes, and the
     * tap lands where it was aimed -- HANG UP, ANSWER, the keypad. */
    if (s_edit_auto) edit_close();
    s_press_pt   = p;
    s_pressed_at = lv_tick_get();
    s_press_tap  = false;
    s_gestured   = false;
    s_ptt_armed  = false;
    s_press_ant  = false;
    s_hold_arm   = false;
#if GEAR_FACE
    /* The compass, the radar, the clock and the weather have no S-meter:
     * the gear brings the card with a tap (tap), and held PICKER_HOLD_MS
     * the firmware picker -- or the card itself, or the warning, held, as
     * on any face. */
    s_press_picker = gear_at(p) ||
                     (addresses_up() && (shown_at(s_netinfo, p) || shown_at(s_warn_panel, p)));
    s_press_picker_off = false;
    s_press_card   = false;
#if RADAR_FACE
    /* The radar: held anywhere, the card, as on a radio's S-meter; with it
     * up, held anywhere, the picker -- not only on the gear, which by the
     * rim did not answer on a knob (2026-11-21). With no link the warning
     * stands for the card only on itself (nolink_warn_up): held elsewhere,
     * nothing -- the card would go under the warning at once. */
    if (addresses_up() && !nolink_warn_up()) {
        s_press_picker_off = !s_press_picker;
        s_press_picker     = true;
    } else if (!addresses_up()) {
        s_press_card = !s_press_picker;
    }
#endif
#else
    /* With the addresses up, on the S-meter or on them: see PICKER_HOLD_MS.
     * On TailChaser's face also the repeater's name, held as long. With no
     * link, not the S-meter: the warning only on itself (nolink_warn_up). */
    {
        const bool on_them = shown_at(s_netinfo, p) || shown_at(s_warn_panel, p);
        const bool meter   = p.y < 104 && !nolink_warn_up();
        const bool name    = TC_FACE && s_edit == ED_NONE && !s_asking && shown_at(s_mem_big, p);
        s_press_picker     = (addresses_up() && (meter || on_them)) || name;
        s_press_picker_off = s_press_picker && !on_them && !name;
        /* Or, with them not up yet, on the S-meter: see NETINFO_HOLD_MS --
         * nor with no link's warning up, which would hide the card at once. */
        s_press_card = meter && !s_press_picker && !aux_spot(p);
    }
#endif

    /* A question is up: this tap answers it and goes nowhere else. On the
     * panel is yes; anywhere else is no -- the operator was reaching for
     * something, and PTT above all must not be keyed by answering. */
    if (s_asking) {
        lv_area_t a;
        lv_obj_get_coords(s_ask_panel, &a);
        const bool on = p.x >= a.x1 && p.x <= a.x2 && p.y >= a.y1 && p.y <= a.y2;
        /* The question appears over the most-touched part of the face, so a
         * tap already on its way when it popped up was not an answer. */
        if (on && lv_tick_elaps(s_ask_since) < ASK_ARM_MS) return;
        /* A question the knob answers comes up under a finger held on the
         * arc, and a finger lifting can flicker: a press straight after a
         * release is still that finger, not a no. */
        if (s_ask_turn && lv_tick_elaps(s_released_at) < PTT_REARM_MS) return;
        lv_obj_add_flag(s_ask_panel, LV_OBJ_FLAG_HIDDEN);
        s_asking = false;
        s_ptt_tap = false;
        s_slab_wait = 0;
        /* Yes: the update screen at once. It is a separate screen, so PTT is
         * out of reach from this moment until the restart -- not whenever the
         * network task next looks. (The port lock is recursive.) A question
         * the knob answers takes only a no from a tap. */
        const bool yes = on && !s_ask_turn;
        if (yes) {
            if (s_ask_restarts) ui_updating_reboot();
            else                ui_updating_show();
        }
        s_ask_answer = yes ? 1 : -1;
        return;
    }

#if HAS_LOCK
    /* Locked: the glass opens nothing and keys nothing. The pill answers --
     * UNLOCK -- and a client's question; a hold on the S-meter, anywhere on
     * it, still brings the card, and with it the pill and the firmware
     * picker's hold; and on the air the slab still unkeys, once the finger
     * has been off it a moment, as it always does (app_main.c makes any PTT
     * tap an unkey while locked, never a key). */
    /* ...but where the page says the lock leaves the PTT (GitHub #9), a press
     * on the slab is a press on the slab, as unlocked: it keys and unkeys,
     * and opens no antennas (below). */
    const bool slab_free = !RX_FACE && !PHONE_FACE && p.y >= PTT_TOP && net_prov_lock_ptt();
    if (s_knob_locked && !slab_free) {
        s_slab_wait = 0;
        if (!RX_FACE && !PHONE_FACE && p.y >= PTT_TOP && s_last.keyed) {
            if (lv_tick_elaps(s_released_at) >= PTT_REARM_MS) s_ptt_tap = true;
            return;
        }
#if PHONE_FACE
        /* The telephone's slab, as unkeying: it ends a call -- one up, one
         * being made, one ringing in, declined -- and answers or dials
         * nothing. */
        if (p.y >= PTT_TOP && s_last.call >= 1 && s_last.call <= 3) {
            if (lv_tick_elaps(s_released_at) >= PTT_REARM_MS) {
                if (s_last.call == 2) s_call_req = 2;
                else                  s_ptt_tap = true;
            }
            return;
        }
#endif
        if (shown_at(s_klock_btn, p) || s_edit == ED_CHOICE || (GEAR_FACE && gear_at(p))) {
            s_press_tap = true;                  /* see release_cb, tap() */
            return;
        }
        /* The radar's hold anywhere, as above: the card, with UNLOCK -- and
         * the padlock still nudged, a tap on an aircraft being refused. */
        s_press_card = (RADAR_FACE ? s_press_card : !GEAR_FACE && p.y < 104 && !nolink_warn_up()) &&
                       !s_press_picker;
        if ((RADAR_FACE || !s_press_card) && !s_press_picker) klock_nudge();
        return;
    }
#endif

    /* A slab release waiting to be a tap (release_cb), and a finger down
     * again before it is: the glass lost that finger for a moment. In place
     * -- on the slab's edge too -- it is the same press going on, timed from
     * where it began, on its way to the antennas. Anywhere else the press
     * was no tap, and this touch is nothing either: never a key the finger
     * did not mean. */
    if (s_slab_wait && lv_tick_elaps(s_released_at) < PTT_REARM_MS) {
        const uint32_t up = lv_tick_elaps(s_released_at);
        s_slab_wait    = 0;
        s_press_picker = s_press_card = false;
        if (in_place(p, s_slab_pt) && s_edit == ED_NONE && s_last.link_ok &&
            !s_last.tx && !s_last.keyed) {
            s_pressed_at = s_slab_at;
            s_press_pt   = s_slab_pt;
            s_ptt_armed  = s_slab_wait_key;
            s_press_ant  = !ui_locked();         /* locked, the antennas stay shut */
            note("slab: the finger back after %u ms, the same press", (unsigned)up);
        } else {
            note("slab: a touch at %d,%d %u ms after the lift: no tap, nothing",
                 (int)p.x, (int)p.y, (unsigned)up);
        }
        return;
    }
    /* The antennas, come up under a held finger the glass then lost for a
     * moment: that finger, back -- not a tap beside the panel, which would
     * close them as it lifted. */
    if (s_slab_finger) {
        s_slab_finger = false;
        if (lv_tick_elaps(s_released_at) < PTT_REARM_MS && in_place(p, s_slab_pt) &&
            s_ant_slab && s_edit == ED_ANT) {
            s_slab_finger  = true;
            s_press_picker = s_press_card = false;
            note("slab: the finger that held the antennas, back after %u ms",
                 (unsigned)lv_tick_elaps(s_released_at));
            return;
        }
    }

    /* PTT keeps acting on the press: the whole slab, with a link, and not
     * while an editor is open, when a tap there accepts the edit. With no
     * link the slab would arm a transmitter we cannot reach. */
    if (!RX_FACE && !GEAR_FACE && p.y >= PTT_TOP && s_edit == ED_NONE && s_last.link_ok) {
#if TC_FACE
        /* TailChaser keys nothing: held, the slab brings the repeater's
         * blocks (pressing_cb); a tap there is nothing. */
        s_press_tcm = true;
        return;
#endif
#if !PHONE_FACE
        /* Hold to transmit (the configuration page's choice): see
         * PTT_HOLD_KEY_MS. No antennas on a hold here -- a swipe down brings
         * them still. */
        if (net_prov_ptt_hold()) {
            /* The glass lost the finger of an over for a moment: back in
             * place, the over goes on; anywhere else, it ends now. */
            if (s_hold_up) {
                s_hold_up = 0;
                if (in_place(p, s_slab_pt)) {
                    s_hold_down = true;
                    note("PTT hold: the finger back after %u ms, still on the air",
                         (unsigned)lv_tick_elaps(s_released_at));
                } else {
                    atomic_store(&s_ptt_hold_req, -1);
                }
                return;
            }
            /* On the air some other way -- the headset's button, a lost
             * lift: a press unkeys, at once, as ever. */
            if (s_last.tx || s_last.keyed) {
                s_hold_down = false;
                atomic_store(&s_ptt_hold_req, -1);
                return;
            }
            if (s_last.rx_only) return;          /* a receiver: nothing to key */
            s_slab_pt  = p;
            s_hold_arm = true;
            return;
        }
#endif
        /* One tap, one toggle. A light touch can flicker -- press, release,
         * press within a single tap -- and on a toggle each extra press
         * undoes the one before: keyed and unkeyed in one tap, which reads as
         * "PTT needs a hard press". So a press counts only once the finger
         * has been off the glass for a moment. Nothing else on the face
         * toggles, so nothing else needs this. */
        const uint32_t up = lv_tick_elaps(s_released_at);
        if (up < PTT_REARM_MS) {
            note("PTT press ignored: finger up only %u ms", (unsigned)up);
            return;
        }
        /* A release still waiting to be a tap is one, this press a new one. */
        if (s_slab_wait) slab_wait_settle();
        /* On the air, the press unkeys, at once. In receive it keys only
         * once the finger lifts without having moved: a swipe up begun on
         * the slab -- memory mode -- would otherwise key the transmitter on
         * its way, before anything could know it was a swipe. A tap's
         * length, a tenth of a second, is all keying waits -- and, where a
         * hold has the antennas, PTT_REARM_MS more (release_cb). Nor does
         * any press on the air open the antennas. */
        if (s_last.tx || s_last.keyed) {
            s_ptt_tap = true;
            return;
        }
        /* Held, it opens the antennas where the radio has a choice of them
         * (pressing_cb) -- a receiver's too, which has nothing to key. Not
         * the telephone's slab: that is the call's. */
        s_press_ant = !PHONE_FACE && s_last.n_ant > 0 && !ui_locked();
        s_slab_at   = s_pressed_at;
        s_slab_pt   = p;
        /* A receiver has nothing to key. With a headset connected the glass
         * keys as before, beside the headset's button (the knob refuses it
         * while the headset's microphone is muted: app_main.c). */
        if (!PHONE_FACE && s_last.rx_only) return;
        s_ptt_armed = true;
        return;
    }

    /* Everything else: see release_cb. */
    s_press_tap = true;
}

/* --- build --------------------------------------------------------------- */

static lv_obj_t *mklabel(const lv_font_t *f, lv_color_t c, int x, int y,
                         const char *txt)
{
    lv_obj_t *l = lv_label_create(s_scr);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, c, 0);
    lv_label_set_text(l, txt);
    lv_obj_align(l, LV_ALIGN_CENTER, x - CX, y - CY);
    return l;
}

/* Scale ticks are LINES, not text. Seven scattered labels at this diameter
 * collided with the band/mode row and made the face look cluttered; short
 * radial marks read as a scale instantly and cost nothing. The precise value
 * lives in the numeric S-readout instead. */
static lv_obj_t *mkgroup(void)
{
    lv_obj_t *g = lv_obj_create(s_scr);
    lv_obj_set_size(g, 360, 360);
    lv_obj_set_pos(g, 0, 0);
    lv_obj_set_style_bg_opa(g, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(g, 0, 0);
    lv_obj_set_style_pad_all(g, 0, 0);
    lv_obj_remove_flag(g, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(g, LV_OBJ_FLAG_CLICKABLE);
    return g;
}

static float swr_frac(float w)
{
    if (w <= 1.0f) return 0.0f;
    float f = (w - 1.0f) / 2.0f;
    return f > 1.0f ? 1.0f : f;
}

/* Scale for the transmit half: SWR ticks and labels on the right, and a label
 * for the audio meter on the left. Without a scale the SWR arc is just a
 * coloured bar, and 2.5 looks much like 1.5. */
static void add_tx_ticks(void)
{
    static const struct { float swr; const char *t; uint8_t kind; } T[] = {
        { 1.0f, "1",   0 }, { 1.5f, NULL, 0 }, { 2.0f, "2", 1 },
        { 2.5f, NULL, 2 }, { 3.0f, "3",  2 },
    };
    static lv_point_precise_t pts[5][2];

    for (size_t i = 0; i < sizeof T / sizeof T[0]; i++) {
        float a = (SWR_ROT + swr_frac(T[i].swr) * SWR_SPAN) * 3.14159265f / 180.0f;
        float c = cosf(a), sn = sinf(a);
        int r1 = ARC_R0 - 15, r0 = r1 - (T[i].t ? 10 : 6);
        pts[i][0].x = (lv_value_precise_t)(CX + r0 * c);
        pts[i][0].y = (lv_value_precise_t)(CY + r0 * sn);
        pts[i][1].x = (lv_value_precise_t)(CX + r1 * c);
        pts[i][1].y = (lv_value_precise_t)(CY + r1 * sn);

        lv_color_t col = T[i].kind == 2 ? C_DANGER
                       : T[i].kind == 1 ? C_WARN : C_LABEL;
        lv_obj_t *ln = lv_line_create(s_tx_ticks);
        lv_line_set_points(ln, pts[i], 2);
        lv_obj_set_style_line_width(ln, T[i].t ? 3 : 2, 0);
        lv_obj_set_style_line_color(ln, col, 0);
        lv_obj_set_style_line_rounded(ln, true, 0);

        if (T[i].t) {
            lv_obj_t *l = lv_label_create(s_tx_ticks);
            lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
            lv_obj_set_style_text_color(l, col, 0);
            lv_label_set_text(l, T[i].t);
            lv_obj_align(l, LV_ALIGN_CENTER,
                         (int)(128 * c), (int)(128 * sn));
        }
    }

    /* No "SWR" / "AUDIO" captions. At this diameter they land in the same
     * radial band as the tick marks and overlap them, and they are redundant:
     * only one half carries a numbered scale, and the centre already reads out
     * the SWR figure and the forward power in words. */
}

/* Created separately from the pegs because they belong on top of the power
 * arc, which does not exist yet when the pegs are made. */
static void add_pwr_notches(void)
{
    for (int i = 0; i < PWR_PEGS; i++) s_pwr_notch[i] = mknotch(s_tx_ticks);
    int r = s_pwr_range;
    s_pwr_range = -1;          /* force pwr_set_range to redo the geometry */
    pwr_set_range(r);
}

static void add_pwr_pegs(void)
{
    for (int i = 0; i < PWR_PEGS; i++) {
        s_pwr_tick[i] = lv_line_create(s_tx_ticks);
        lv_obj_set_style_line_width(s_pwr_tick[i], 2, 0);
        lv_obj_set_style_line_color(s_pwr_tick[i], C_LABEL, 0);
        lv_obj_set_style_line_rounded(s_pwr_tick[i], true, 0);

        s_pwr_lbl[i] = lv_label_create(s_tx_ticks);
        lv_obj_set_style_text_font(s_pwr_lbl[i], &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_pwr_lbl[i], C_LABEL, 0);
        lv_label_set_text(s_pwr_lbl[i], "");
    }
}

/* Cuts across the meter band at each S-unit boundary, in the background
 * colour. Static: on the filled part of the bar they are gaps, on the unfilled
 * track they disappear, so nothing has to be recoloured as the signal moves. */
/* One cut across a meter band, in the background colour, at a given angle.
 * Runs a pixel proud at both ends so no anti-aliased sliver joins two blocks. */
static void notch_points(float deg, lv_point_precise_t out[2])
{
    float a = deg * 3.14159265f / 180.0f;
    float c = cosf(a), sn = sinf(a);
    int r1 = ARC_R0 + 1, r0 = ARC_R0 - 13;
    out[0].x = (lv_value_precise_t)(CX + r0 * c);
    out[0].y = (lv_value_precise_t)(CY + r0 * sn);
    out[1].x = (lv_value_precise_t)(CX + r1 * c);
    out[1].y = (lv_value_precise_t)(CY + r1 * sn);
}

static lv_obj_t *mknotch(lv_obj_t *parent)
{
    lv_obj_t *ln = lv_line_create(parent);
    lv_obj_set_style_line_width(ln, 3, 0);
    lv_obj_set_style_line_color(ln, C_BG, 0);
    lv_obj_set_style_line_rounded(ln, false, 0);
    return ln;
}

static void add_rx_notches(void)
{
    static lv_point_precise_t pts[sizeof RXNOTCH / sizeof RXNOTCH[0]][2];

    for (size_t i = 0; i < sizeof RXNOTCH / sizeof RXNOTCH[0]; i++) {
        notch_points(ARC_ROT + smeter_frac(RXNOTCH[i]) * ARC_SPAN, pts[i]);
        lv_line_set_points(mknotch(s_rx_ticks), pts[i], 2);
    }
}

static void add_ticks(void)
{
    static const struct { float dbm; uint8_t len; uint8_t kind; } TICKS[] = {
#if SVX_LOOK && !TC_FACE
        { -48, 6, 0 }, { -36, 6, 0 }, { -24, 6, 0 }, { -18, 6, 0 },
        { -12, 11, 1 },                        /* -12 dBFS -- where yellow starts */
        { -6, 6, 2 }, { -3, 6, 2 }, { 0, 9, 2 },
#elif OWRX_FACE
        /* A tenth of the way, then every fifth, on the usual scale: yellow
         * from 70 %, red from 90. */
        { -97.2f, 6, 0 }, { -75.6f, 6, 0 }, { -54.0f, 6, 0 },
        { -32.4f, 11, 1 },                     /* 70 %: where yellow starts */
        { -10.8f, 6, 2 }, { 0, 9, 2 },
#else
        { -121, 6, 0 }, { -109, 6, 0 }, { -97, 6, 0 }, { -85, 6, 0 },
        { -73, 11, 1 },                                  /* S9 -- the landmark */
        { -53, 6, 2 }, { -33, 6, 2 }, { -13, 9, 2 },
#endif
    };
    static lv_point_precise_t pts[sizeof TICKS / sizeof TICKS[0]][2];

    for (size_t i = 0; i < sizeof TICKS / sizeof TICKS[0]; i++) {
        float a = (ARC_ROT + smeter_frac(TICKS[i].dbm) * ARC_SPAN)
                  * 3.14159265f / 180.0f;
        float c = cosf(a), sn = sinf(a);
        int r1 = ARC_R0 - 15, r0 = r1 - TICKS[i].len;
        pts[i][0].x = (lv_value_precise_t)(CX + r0 * c);
        pts[i][0].y = (lv_value_precise_t)(CY + r0 * sn);
        pts[i][1].x = (lv_value_precise_t)(CX + r1 * c);
        pts[i][1].y = (lv_value_precise_t)(CY + r1 * sn);

        lv_obj_t *ln = lv_line_create(s_rx_ticks);
        lv_line_set_points(ln, pts[i], 2);
        lv_obj_set_style_line_width(ln, TICKS[i].kind == 1 ? 3 : 2, 0);
        lv_obj_set_style_line_color(ln,
            TICKS[i].kind == 1 ? C_TEXT2 : TICKS[i].kind == 2 ? C_WARN : C_LABEL, 0);
        lv_obj_set_style_line_rounded(ln, true, 0);
#if TC_FACE
        /* TailChaser's S-points, numbered just inside their ticks, as the
         * repeater's own status page names them: 1 to 9, then +20 to +60. */
        static const char *const SNUM[] = { "1", "3", "5", "7", "9", "+20", "+40", "+60" };
        _Static_assert(sizeof SNUM / sizeof SNUM[0] == sizeof TICKS / sizeof TICKS[0], "a number a tick");
        const int rl = r0 - (TICKS[i].dbm > -73.0f ? 15 : 9);
        lv_obj_t *nl = lv_label_create(s_rx_ticks);
        lv_obj_set_style_text_font(nl, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(nl, TICKS[i].kind == 1 ? C_TEXT2 : TICKS[i].kind == 2 ? C_WARN : C_LABEL, 0);
        lv_label_set_text(nl, SNUM[i]);
        lv_obj_align(nl, LV_ALIGN_CENTER, (int32_t)lroundf(rl * c), (int32_t)lroundf(rl * sn));
#endif
    }
}

#if TC_FACE
/* TailChaser's clock, under the slab's word: the local time to the second,
 * as the knob's wall clock has it -- dashes until the internet has told it.
 * Not drawn while nobody sees the face. */
static lv_obj_t *s_tc_clock;
static void set_text(lv_obj_t *o, const char *s);
static void tc_clock_cb(lv_timer_t *t)
{
    (void)t;
    if (screen_hidden()) return;
    struct tm lt;
    char b[12];
    if (wallclock_now(&lt, NULL, NULL)) snprintf(b, sizeof b, "%02d:%02d:%02d", lt.tm_hour, lt.tm_min, lt.tm_sec);
    else                                 snprintf(b, sizeof b, "--:--:--");
    set_text(s_tc_clock, b);
}
#endif

static void build(void)
{
#if PHONE_FACE
    /* The telephone's face is the busiest -- keypad, two meters, the
     * history -- and outgrows LVGL's 64 kB of internal RAM: a second
     * pool in PSRAM takes what does not fit, slower but never short. */
    {
        const size_t more = 32 * 1024;
        void *p = heap_caps_malloc(more, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (p) lv_mem_add_pool(p, more);
    }
#endif
    s_scr = lv_screen_active();
    lv_obj_set_style_bg_color(s_scr, C_BG, 0);
    lv_obj_remove_flag(s_scr, LV_OBJ_FLAG_SCROLLABLE);
    /* The screen carries default padding, and lv_obj_set_pos() is relative to
     * the parent's CONTENT area -- so x=0 was not the left edge and a
     * full-width label was not centred. This is why the caption kept looking
     * off no matter how it was aligned. */
    lv_obj_set_style_pad_all(s_scr, 0, 0);
    lv_obj_set_style_border_width(s_scr, 0, 0);

    /* TX hairline: a complete ring, which peripheral vision catches instantly
     * and which shares no geometry with anything shown in receive. */
    s_ptt_lbl_shown[0] = s_spot_sub_shown[0] = s_spot_n_shown[0] = '\x01';
    s_ring = lv_arc_create(s_scr);
    lv_obj_set_size(s_ring, 356, 356);
    lv_obj_center(s_ring);
    lv_arc_set_bg_angles(s_ring, 0, 360);
    lv_obj_remove_style(s_ring, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(s_ring, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(s_ring, 4, LV_PART_MAIN);
    lv_obj_set_style_arc_color(s_ring, C_BG, LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_ring, 0, LV_PART_INDICATOR);
#if TC_FACE
    /* TailChaser's voice line runs just inside it, over the meter, and the
     * repeater keyed is when that line moves: the ring only below, where no
     * arc is -- the red slab says the rest (the user, 2026-11-20). */
    lv_arc_set_bg_angles(s_ring, (ARC_ROT + ARC_SPAN) % 360, ARC_ROT);
#endif
    /* Hidden in receive, not drawn in the background's colour: an invisible
     * ring the size of the glass was still drawn under every redraw. */
    lv_obj_add_flag(s_ring, LV_OBJ_FLAG_HIDDEN);

#if NAMED_RX
    {
        int16_t  a0[RX_ZONES], a1[RX_ZONES];
        uint32_t rgb[RX_ZONES];
        for (size_t z = 0; z < RX_ZONES; z++) {
            a0[z]  = (int16_t)(smeter_frac(RXZONES[z].from) * ARC_SPAN);
            a1[z]  = (int16_t)(smeter_frac(RXZONES[z].to) * ARC_SPAN);
            rgb[z] = RXZONES[z].rgb;
        }
        vu_band_build(&s_rx_band, s_scr, CX, CY, ARC_ROT, ARC_SPAN, ARC_R0, 12, false, RX_ZONES, a0, a1, rgb,
                      C_SUBTLE, LED_DEG);
        vu_band_led_color(&s_rx_band, KIWI_PEAK_HEX);
    }
#else
    s_meter = lv_arc_create(s_scr);
    lv_obj_set_size(s_meter, ARC_R0 * 2, ARC_R0 * 2);
    lv_obj_center(s_meter);
    lv_arc_set_rotation(s_meter, ARC_ROT);
    lv_arc_set_bg_angles(s_meter, 0, ARC_SPAN);
    lv_arc_set_range(s_meter, 0, 1000);
    lv_arc_set_value(s_meter, 0);
    lv_obj_remove_style(s_meter, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(s_meter, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(s_meter, 12, LV_PART_MAIN);
    lv_obj_set_style_arc_color(s_meter, C_SUBTLE, LV_PART_MAIN);
    /* s_meter keeps the unfilled track; the coloured fill is the zone arcs
     * below, so its own indicator must not draw or the two would overlap. */
    lv_obj_set_style_arc_width(s_meter, 12, LV_PART_INDICATOR);
    lv_obj_set_style_arc_opa(s_meter, LV_OPA_TRANSP, LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(s_meter, false, LV_PART_MAIN);

    for (size_t z = 0; z < RX_ZONES; z++) {
        lv_obj_t *b = lv_arc_create(s_scr);
        lv_obj_set_size(b, ARC_R0 * 2, ARC_R0 * 2);
        lv_obj_center(b);
        float zlo = RXZONES[z].from, zhi = RXZONES[z].to;
        int a0 = (int)(smeter_frac(zlo) * ARC_SPAN);
        int a1 = (int)(smeter_frac(zhi) * ARC_SPAN);
        lv_arc_set_rotation(b, ARC_ROT + a0);
        lv_arc_set_bg_angles(b, 0, a1 - a0);
        lv_arc_set_range(b, 0, 1000);
        lv_arc_set_value(b, 0);
        lv_obj_remove_style(b, NULL, LV_PART_KNOB);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICKABLE);
        /* No background of its own: s_meter already draws the track. */
        lv_obj_set_style_arc_opa(b, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_set_style_arc_width(b, 12, LV_PART_INDICATOR);
        lv_obj_set_style_arc_color(b, lv_color_hex(RXZONES[z].rgb),
                                   LV_PART_INDICATOR);
        /* Square ends: rounded caps make neighbouring blocks overlap into
         * lozenges and round off the leading edge of the bar. */
        lv_obj_set_style_arc_rounded(b, false, LV_PART_INDICATOR);
        lv_obj_set_style_arc_rounded(b, false, LV_PART_MAIN);
        s_rx_zone[z] = b;
        s_rx_val[z]  = 0;
    }
#endif /* NAMED_RX: the S-meter in one object */
#if VFO_HAS_SDR || TC_FACE
    /* A web SDR's S-meter: a thin line just outside the radio's, on its
     * scale, in the SDR's blue -- clear of the notches and the ticks, and
     * over the hairline, which only shows in transmit, when this does not.
     * TailChaser's is the voice its repeater transmits, in gold, always
     * there. */
    s_sdr_arc = lv_arc_create(s_scr);
    lv_obj_set_size(s_sdr_arc, SDR_R * 2, SDR_R * 2);
    lv_obj_center(s_sdr_arc);
    lv_arc_set_rotation(s_sdr_arc, ARC_ROT);
    lv_arc_set_bg_angles(s_sdr_arc, 0, ARC_SPAN);
    lv_arc_set_range(s_sdr_arc, 0, 1000);
    lv_arc_set_value(s_sdr_arc, 0);
    lv_obj_remove_style(s_sdr_arc, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(s_sdr_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(s_sdr_arc, 4, LV_PART_MAIN);
    lv_obj_set_style_arc_color(s_sdr_arc, C_SUBTLE, LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_sdr_arc, 4, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(s_sdr_arc, TC_FACE ? C_ACCENT : C_SDR, LV_PART_INDICATOR);
    lv_obj_set_style_arc_rounded(s_sdr_arc, false, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(s_sdr_arc, false, LV_PART_INDICATOR);
    if (!TC_FACE) lv_obj_add_flag(s_sdr_arc, LV_OBJ_FLAG_HIDDEN);
#endif
    s_rx_ticks = mkgroup();
    s_tx_ticks = mkgroup();
    add_rx_notches();
    add_ticks();
    add_tx_ticks();
    add_pwr_pegs();
    pwr_set_range(0);
    lv_obj_add_flag(s_tx_ticks, LV_OBJ_FLAG_HIDDEN);

    /* In transmit the arc changes meaning entirely: MIC level across the left
     * half, SWR across the right. Two separate arcs rather than one repurposed
     * one, so the split is visible at a glance and neither has to share a
     * scale with the other. */
    /* Forward power takes the right-hand outer arc. Auto-ranged, because this
     * has to read sensibly at 5 W and at 2.5 kW without the operator picking a
     * scale. */
    s_pwr_arc = lv_arc_create(s_scr);
    lv_obj_set_size(s_pwr_arc, ARC_R0 * 2, ARC_R0 * 2);
    lv_obj_center(s_pwr_arc);
    lv_arc_set_rotation(s_pwr_arc, AUD_ROT);
    lv_arc_set_bg_angles(s_pwr_arc, 0, AUD_SPAN);
    lv_arc_set_range(s_pwr_arc, 0, 1000);
    lv_arc_set_value(s_pwr_arc, 0);
    lv_obj_remove_style(s_pwr_arc, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(s_pwr_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(s_pwr_arc, 12, LV_PART_MAIN);
    lv_obj_set_style_arc_color(s_pwr_arc, C_SUBTLE, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(s_pwr_arc, false, LV_PART_MAIN);
    lv_obj_set_style_arc_rounded(s_pwr_arc, false, LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(s_pwr_arc, 12, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(s_pwr_arc, C_BRAND, LV_PART_INDICATOR);
    lv_obj_add_flag(s_pwr_arc, LV_OBJ_FLAG_HIDDEN);

    /* Mic level: a thin inner ring. Demoted deliberately -- it is a nice-to-
     * have next to SWR and power, and it should not compete with them. Built
     * like the SWR meter, from arcs laid end to end that fill independently,
     * so the bar runs green, then amber, then red.
     *
     * Fills from the bottom end upward, opposite to the power bar above it.
     * Two bars growing the same way on the same side invite being read as one
     * quantity. -40 dB is the bottom end, +10 dB the top. */
    for (size_t z = 0; z < MIC_ZONES; z++) {
        lv_obj_t *b = lv_arc_create(s_scr);
        lv_obj_set_size(b, (ARC_R0 - 22) * 2, (ARC_R0 - 22) * 2);
        lv_obj_center(b);
        int a0 = (int)((1.0f - mic_frac(MIC_ZONE[z].to))   * AUD_SPAN + 0.5f);
        int a1 = (int)((1.0f - mic_frac(MIC_ZONE[z].from)) * AUD_SPAN + 0.5f);
        lv_arc_set_rotation(b, AUD_ROT + a0);
        lv_arc_set_bg_angles(b, 0, a1 - a0);
        lv_arc_set_range(b, 0, 1000);
        lv_arc_set_value(b, 0);
        lv_arc_set_mode(b, LV_ARC_MODE_REVERSE);
        lv_obj_remove_style(b, NULL, LV_PART_KNOB);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_arc_width(b, 5, LV_PART_MAIN);
        lv_obj_set_style_arc_color(b, C_SUBTLE, LV_PART_MAIN);
        lv_obj_set_style_arc_width(b, 5, LV_PART_INDICATOR);
        lv_obj_set_style_arc_color(b, lv_color_hex(MIC_ZONE[z].rgb), LV_PART_INDICATOR);
        lv_obj_set_style_arc_rounded(b, false, LV_PART_INDICATOR);
        lv_obj_set_style_arc_rounded(b, false, LV_PART_MAIN);
        lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);
        s_mic_zone[z] = b;
    }

    /* Three arcs laid end to end, each filling independently. The bar is
     * therefore green up to 2.0, continues amber to 2.5 and red beyond --
     * rather than one bar that changes colour all at once. Reading it is then
     * a glance at how far into the red it has gone, not a colour lookup. */
    for (size_t z = 0; z < SWR_ZONES; z++) {
        lv_obj_t *b = lv_arc_create(s_scr);
        lv_obj_set_size(b, ARC_R0 * 2, ARC_R0 * 2);
        lv_obj_center(b);
        int a0 = (int)(swr_frac(ZONES[z].from) * SWR_SPAN);
        int a1 = (int)(swr_frac(ZONES[z].to)   * SWR_SPAN);
        lv_arc_set_rotation(b, SWR_ROT + a0);
        lv_arc_set_bg_angles(b, 0, a1 - a0);
        lv_arc_set_range(b, 0, 1000);
        lv_arc_set_value(b, 0);
        lv_obj_remove_style(b, NULL, LV_PART_KNOB);
        lv_obj_remove_flag(b, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_arc_width(b, 12, LV_PART_MAIN);
        lv_obj_set_style_arc_color(b, C_SUBTLE, LV_PART_MAIN);
        lv_obj_set_style_arc_width(b, 12, LV_PART_INDICATOR);
        lv_obj_set_style_arc_color(b, lv_color_hex(ZONES[z].rgb), LV_PART_INDICATOR);
        lv_obj_set_style_arc_rounded(b, false, LV_PART_INDICATOR);
        lv_obj_set_style_arc_rounded(b, false, LV_PART_MAIN);
        lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);
        s_swr_zone[z] = b;
    }

    /* Peak LEDs: above the bars they mark, below the notches that cut every
     * band into blocks (both tick groups are lifted after this). */
    {
        uint32_t mic[MIC_ZONES], swr[SWR_ZONES];
        for (size_t z = 0; z < MIC_ZONES; z++) mic[z] = MIC_ZONE[z].rgb;
        for (size_t z = 0; z < SWR_ZONES; z++) swr[z] = ZONES[z].rgb;
        static const uint32_t pwr[1] = { PWR_HEX };             /* the bar's */
#if !NAMED_RX
        uint32_t rx[RX_ZONES];
        for (size_t z = 0; z < RX_ZONES; z++)  rx[z]  = RXZONES[z].rgb;
        led_build(&s_sig_led, ARC_ROT, ARC_SPAN, ARC_R0, 12, false, rx, RX_ZONES);
#endif
        led_build(&s_swr_led, SWR_ROT, SWR_SPAN, ARC_R0, 12, false, swr, SWR_ZONES);
        led_build(&s_pwr_led, AUD_ROT, AUD_SPAN, ARC_R0, 12, false, pwr, 1);
        led_build(&s_mic_led, AUD_ROT, AUD_SPAN, ARC_R0 - 22, 5, true, mic, MIC_ZONES);
        led_show(&s_swr_led, false);
        led_show(&s_pwr_led, false);
        led_show(&s_mic_led, false);
#if VFO_HAS_SDR || TC_FACE
        /* The web SDR's line holds its peak the same way; TailChaser's
         * voice's, in white. */
        static const uint32_t sdr[1] = { TC_FACE ? 0xFFFFFF : SDR_HEX };
        led_build(&s_sdr_led, ARC_ROT, ARC_SPAN, SDR_R, 4, false, sdr, 1);
        led_show(&s_sdr_led, TC_FACE);
#endif
    }

    /* Notch the SWR band at each printed mark, exactly as the receive meter is
     * notched. 1.0 and 3.0 are the ends of the arc and are left alone.
     *
     * These are created after the transmit arcs, and s_tx_ticks was created
     * before them, so the group has to be lifted or the notches would be drawn
     * underneath the bar they are supposed to cut. */
    {
        static const float SWRNOTCH[] = { 1.5f, 2.0f, 2.5f };
        static lv_point_precise_t np[sizeof SWRNOTCH / sizeof SWRNOTCH[0]][2];
        for (size_t i = 0; i < sizeof SWRNOTCH / sizeof SWRNOTCH[0]; i++) {
            notch_points(SWR_ROT + swr_frac(SWRNOTCH[i]) * SWR_SPAN, np[i]);
            lv_line_set_points(mknotch(s_tx_ticks), np[i], 2);
        }
    }
    add_pwr_notches();
    lv_obj_move_foreground(s_rx_ticks);
    lv_obj_move_foreground(s_tx_ticks);

    /* Signal, as a number as well as an arc: an arc shows trend, a number
     * lets you report a readable signal report. */
    s_srd  = mklabel(&lv_font_montserrat_20, C_TEXT,  CX, 76,  "S0");
    s_dbm  = mklabel(&lv_font_montserrat_14, C_LABEL, CX, 98,  "-127 dBm");

    /* Over it, the knob's own battery while it runs on it, as a phone's
     * status bar has one: a headset's battery's glyph and colours, the
     * same 25 px, centred (knob_batt_show()). Under every full-face view
     * made after it -- the SSTV viewer, the telephone's keypad, which have
     * their own titles here -- but over the setup firmware's screen. */
    s_knob_batt = lv_label_create(s_scr);
    lv_obj_set_style_text_font(s_knob_batt, &lv_font_montserrat_20, 0);
    lv_obj_set_pos(s_knob_batt, KNOB_BATT_X, KNOB_BATT_Y);
    lv_obj_remove_flag(s_knob_batt, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_knob_batt, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_knob_batt, LV_SYMBOL_BATTERY_FULL);

    /* Either side of it, a caption and the setting under it: the AGC, and
     * the front end's gain. Tapping either opens its editor. */
    s_agc_cap  = mklabel(&lv_font_montserrat_14, C_LABEL, CX - AUX_DX, 78,
                         UBER_FACE ? "SNR" : OWRX_FACE ? "USERS" : WSDR_FACE ? "" : "AGC");
    s_agc_val  = mklabel(&lv_font_montserrat_14, C_DISABLED, CX - AUX_DX, 97, "--");
    s_gain_cap = mklabel(&lv_font_montserrat_14, C_DISABLED, CX + AUX_DX, 78, GAIN_CAPTION);
    s_gain_val = mklabel(&lv_font_montserrat_14, C_DISABLED, CX + AUX_DX, 97, "--");
#if REFLECTOR_FACE
    /* A reflector has no AGC or gain: a lock for the talkgroup and a mute for
     * its audio take their places, each toggled by a tap. */
    lv_obj_add_flag(s_agc_cap, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_agc_val, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_gain_cap, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_gain_val, LV_OBJ_FLAG_HIDDEN);
    /* In the talkgroup's row, where a radio's band and filter are: the line
     * above belongs to the talker, whose callsign needs all of its width. */
    s_lock_icon = mklabel(&font_svx_icons_24, C_LABEL, CX - 76, 122, SYM_UNLOCK);
    s_mute_icon = mklabel(&font_svx_icons_24, C_LABEL, CX + 76, 122, SYM_SOUND);
#if TC_FACE
    lv_obj_set_style_text_font(s_lock_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_font(s_mute_icon, &lv_font_montserrat_20, 0);
    lv_label_set_text(s_lock_icon, "RX");
    lv_label_set_text(s_mute_icon, "TX");
#endif
#if PHONE_FACE
    /* The row's middle is a number -- +32475123456 is 160 px wide -- and
     * there is no lock: the mute moves out of its way, inside the ticks. */
    lv_obj_align(s_mute_icon, LV_ALIGN_CENTER, 106, 122 - CY);
#endif
#endif

    s_band = mklabel(&lv_font_montserrat_20, C_ACCENT, CX - 76, 122, "--");
    s_mode = mklabel(&lv_font_montserrat_20, C_TEXT,   CX,      122, "USB");
    s_filt = mklabel(&lv_font_montserrat_20, C_TEXT2,  CX + 76, 122, "0");

    /* The 100 Hz and 10 Hz digits were montserrat_28 AND dimmed, which
     * together made them unreadable. Same size as the rest now; only the
     * colour marks them as below the tuning step. Placed by dig_place().
     * Hack centred on 170 puts its digits on the rows Montserrat 48's took,
     * 153 to 186 (the round ones half a pixel over, as drawn). */
    for (int i = 0; i < N_DIG; i++)
        s_dig[i] = mklabel(&font_hack_46, C_TEXT, CX, 170, "0");
    for (int i = 0; i < 2; i++)
        s_sep[i] = mklabel(&font_hack_46, C_LABEL, CX, 170, ".");
    dig_place(0);

    s_underline = lv_obj_create(s_scr);
    lv_obj_set_size(s_underline, DIG_PITCH - 6, 3);
    lv_obj_set_style_bg_color(s_underline, C_ACCENT, 0);
    lv_obj_set_style_border_width(s_underline, 0, 0);
    lv_obj_set_style_radius(s_underline, 2, 0);
    lv_obj_remove_flag(s_underline, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(s_underline, LV_OBJ_FLAG_CLICKABLE);

    /* The memory face, in the digits' place. A fixed width, so a sixteen-
     * character name ends in dots rather than off the glass. */
    s_mem_big = mklabel(&lv_font_montserrat_28, C_TEXT, CX, 160, "");
    lv_obj_set_width(s_mem_big, 300);
    /* Portals name talkgroups like "145.450 ON0ORA-S Simplex Club Opwijk":
     * on the reflector face a name too long for the line goes round in a
     * loop. A memory's name is at most 16 characters, and fits. */
    lv_label_set_long_mode(s_mem_big, REFLECTOR_FACE ? LV_LABEL_LONG_SCROLL_CIRCULAR
                                                     : LV_LABEL_LONG_DOT);
    /* ...twice, then it rests at its start; each new name (set_text) starts
     * it again. Looping for ever redrew 314x44 px fifty times a second,
     * dimmed or dark: 93% of core 1 on the reflector face (2026-10-02). The
     * telephone's long favourite (below) takes the same template. */
    static lv_anim_t name_anim;
    lv_anim_init(&name_anim);
    lv_anim_set_repeat_count(&name_anim, 2);
    lv_obj_set_style_anim(s_mem_big, &name_anim, 0);
    lv_obj_set_style_text_align(s_mem_big, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_mem_big, LV_ALIGN_CENTER, 0, 160 - CY);
    s_mem_small = mklabel(&lv_font_montserrat_20, C_TEXT2, CX, 196, "");
    lv_obj_add_flag(s_mem_big, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_mem_small, LV_OBJ_FLAG_HIDDEN);

    s_step_lbl = mklabel(&lv_font_montserrat_20, C_ACCENT, CX - 98, 220, "1 kHz");
    s_rit      = mklabel(&lv_font_montserrat_14, C_WARN,   CX - 24, 222, "RIT 0");
    if (REFLECTOR_FACE) {
        lv_obj_add_flag(s_rit, LV_OBJ_FLAG_HIDDEN);         /* no RIT on a reflector */
        /* The link's state, where the step is: moved in towards the middle,
         * into the room the RIT leaves, so it does not hang off the edge. */
        lv_obj_align(s_step_lbl, LV_ALIGN_CENTER, -56, 220 - CY);
    }
    s_vol      = mklabel(&lv_font_montserrat_14, C_TEXT2,  CX + 42, 222,
                         LV_SYMBOL_VOLUME_MID " 40");
    s_mic      = mklabel(&font_mic_14,           C_TEXT2,  CX + 104, 222,
                         SYM_MIC " 100");
#if TC_FACE
    /* Nothing to say: the microphone's place is the speaker's, which mutes
     * every repeater -- a tap each way. */
    lv_obj_add_flag(s_mic, LV_OBJ_FLAG_HIDDEN);
    s_tc_spk = mklabel(&font_svx_icons_24, C_TEXT2, CX + 104, 221, SYM_SOUND);
#endif
    if (RX_FACE) {
        /* A receiver has no RIT to set and no microphone: the step and the
         * volume share the row. */
        lv_obj_add_flag(s_rit, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_mic, LV_OBJ_FLAG_HIDDEN);
        lv_obj_align(s_step_lbl, LV_ALIGN_CENTER, -56, 220 - CY);
        lv_obj_align(s_vol, LV_ALIGN_CENTER, 56, 222 - CY);
    }

    /* Full width, hard to the bottom edge. The circle clips it to a chord.
     */
    s_ptt = lv_obj_create(s_scr);
    lv_obj_set_size(s_ptt, PTT_RIGHT - PTT_LEFT, 360 - PTT_TOP);
    lv_obj_set_pos(s_ptt, PTT_LEFT, PTT_TOP);
    lv_obj_set_style_radius(s_ptt, 0, 0);
    lv_obj_set_style_bg_color(s_ptt, C_BG1, 0);
    lv_obj_set_style_border_width(s_ptt, 2, 0);
    lv_obj_set_style_border_side(s_ptt, LV_BORDER_SIDE_TOP, 0);
    lv_obj_set_style_border_color(s_ptt, C_ACCENT, 0);
    lv_obj_set_style_pad_all(s_ptt, 0, 0);
    lv_obj_remove_flag(s_ptt, LV_OBJ_FLAG_SCROLLABLE);
    /* An lv_obj is CLICKABLE by default, so the slab swallowed every tap and
     * the screen-level handler never ran -- PTT simply did nothing. Same trap
     * applies to the editor panel below. */
    lv_obj_remove_flag(s_ptt, LV_OBJ_FLAG_CLICKABLE);
    /* Parented to the SCREEN, not the slab: as a child it inherited the
     * container's box model and would not sit centred. */
    s_ptt_lbl = lv_label_create(s_scr);
    lv_obj_set_style_text_font(s_ptt_lbl, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_ptt_lbl, C_TEXT2, 0);
    set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, "PTT");
    /* Absolute position and an explicit full width. Auto-sized labels centre
     * on their own content, which shifts as the text changes between "PTT",
     * "----" and "TX 118" -- so the caption appeared to wander. */
    lv_obj_set_width(s_ptt_lbl, PTT_RIGHT - PTT_LEFT);
    lv_obj_set_style_text_align(s_ptt_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_pad_all(s_ptt_lbl, 0, 0);
    lv_obj_set_pos(s_ptt_lbl, PTT_LEFT, PTT_TOP + 14);
#if TC_FACE
    s_tc_clock = mklabel(&lv_font_montserrat_20, C_TEXT2, CX, PTT_TOP + 66, "--:--:--");
    lv_timer_create(tc_clock_cb, 250, NULL);
#endif
    lv_obj_remove_flag(s_ptt_lbl, LV_OBJ_FLAG_CLICKABLE);
    if (!RX_FACE && !PHONE_FACE) {
        /* The boom arm as the PTT, and the headset come with it down: a red
         * button under the caption asks for it up -- nothing keys until it
         * has been. Clear of the caption's 28 px, which a headset leaves on
         * the slab. */
        s_hs_raise = lv_label_create(s_scr);
        lv_obj_set_style_text_font(s_hs_raise, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(s_hs_raise, lv_color_white(), 0);
        lv_obj_set_style_bg_color(s_hs_raise, C_TX_RED, 0);
        lv_obj_set_style_bg_opa(s_hs_raise, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(s_hs_raise, 18, 0);
        lv_obj_set_style_pad_hor(s_hs_raise, 18, 0);
        lv_obj_set_style_pad_ver(s_hs_raise, 6, 0);
        lv_label_set_text(s_hs_raise, "RAISE BOOM");
        lv_obj_align(s_hs_raise, LV_ALIGN_TOP_MID, 0, PTT_TOP + 48);
        lv_obj_remove_flag(s_hs_raise, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(s_hs_raise, LV_OBJ_FLAG_HIDDEN);
    }
    if (RX_FACE) {
        /* No PTT: the spot or voice nearest the dial, large, where PTT's
         * caption is; where and what it is under it; and how many there are
         * on the band in the narrow chord at the bottom. */
        lv_obj_set_style_text_color(s_ptt_lbl, C_TEXT, 0);
        lv_label_set_long_mode(s_ptt_lbl, LV_LABEL_LONG_DOT);
        lv_obj_set_width(s_ptt_lbl, 290);
        /* One line: a call too long for it is cut with dots, never wrapped
         * onto the line under it -- as it is in the less room it has beside
         * the time left or a device's battery (call_place()). */
        lv_obj_set_height(s_ptt_lbl, lv_font_get_line_height(&lv_font_montserrat_28));
        lv_obj_set_pos(s_ptt_lbl, CX - 145, PTT_TOP + 8);
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, "");
        s_spot_sub = lv_label_create(s_scr);
        lv_obj_set_style_text_font(s_spot_sub, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_spot_sub, C_TEXT2, 0);
        lv_obj_set_style_text_align(s_spot_sub, LV_TEXT_ALIGN_CENTER, 0);
        lv_label_set_long_mode(s_spot_sub, LV_LABEL_LONG_DOT);
        lv_obj_set_width(s_spot_sub, 246);
        lv_obj_set_pos(s_spot_sub, CX - 123, PTT_TOP + 44);
        lv_obj_remove_flag(s_spot_sub, LV_OBJ_FLAG_CLICKABLE);
        set_text_cut(s_spot_sub, s_spot_sub_shown, sizeof s_spot_sub_shown, "");
        s_spot_n = lv_label_create(s_scr);
        lv_obj_set_style_text_font(s_spot_n, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_spot_n, C_LABEL, 0);
        lv_obj_set_style_text_align(s_spot_n, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_width(s_spot_n, 190);
        lv_obj_set_pos(s_spot_n, CX - 95, PTT_TOP + 64);
        lv_obj_remove_flag(s_spot_n, LV_OBJ_FLAG_CLICKABLE);
        /* A Kiwi's whereabouts can be long: one line, cut, in the chord. */
        if (NAMED_RX) lv_label_set_long_mode(s_spot_n, LV_LABEL_LONG_DOT);
        lv_label_set_text(s_spot_n, "");
        s_left = lv_label_create(s_scr);
        lv_obj_set_style_text_font(s_left, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_left, C_TEXT2, 0);
        lv_obj_set_pos(s_left, LEFT_X, LEFT_Y);
        lv_obj_remove_flag(s_left, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(s_left, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(s_left, "");
    }
    /* A Bluetooth headset connected, on every face: only its logo, at the
     * slab's right end, level with the caption -- the slab keeps its PTT,
     * its spot, its call (headset_slab()). A speaker shows a speaker there. */
    s_hs_bt = lv_label_create(s_scr);
    lv_obj_set_style_text_font(s_hs_bt, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_hs_bt, C_ACCENT, 0);
    lv_obj_set_pos(s_hs_bt, CX + 126, PTT_TOP + 12);
    lv_obj_remove_flag(s_hs_bt, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_hs_bt, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_hs_bt, LV_SYMBOL_BLUETOOTH);
    /* Its battery, where it reports one: left of the logo, level with it
     * (headset_slab()). */
    s_hs_batt = lv_label_create(s_scr);
    lv_obj_set_style_text_font(s_hs_batt, &lv_font_montserrat_20, 0);
    lv_obj_remove_flag(s_hs_batt, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_hs_batt, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_hs_batt, LV_SYMBOL_BATTERY_FULL);

#if PHONE_FACE
    phone_build();
#endif
#if EPI_FACE
    /* The compass, over everything so far; under the card, the warning, the
     * questions and the lock, made after it. The knob's own battery stays
     * over it, at the top of the glass, as over any face. */
    beam_build();
    lv_obj_move_foreground(s_knob_batt);
#endif
#if RADAR_FACE
    /* The radar, the same way: under the card, the warning, the questions
     * and the lock; the knob's battery over it, under the range. */
    radar_build();
    lv_obj_move_foreground(s_knob_batt);
#endif
#if CLOCK_FACE
    /* The clock, the same way. */
    ck_build();
    lv_obj_move_foreground(s_knob_batt);
#endif
#if WEATHER_FACE
    /* The weather, the same way: the battery between the time and the
     * place. */
    wx_build();
    lv_obj_move_foreground(s_knob_batt);
#endif
#if WIFITEST_FACE
    /* The WiFi Test, the same way: the battery between the page's name and
     * its dots. */
    wt_build();
    lv_obj_move_foreground(s_knob_batt);
#endif
#if TAG_FACE
    /* TailChaser Tag, the same way: the battery between the state and the
     * place in the list. */
    tg_build();
    lv_obj_move_foreground(s_knob_batt);
#endif

    /* Editor overlay: hidden until a field is tapped. */
    /* Network address card. Same treatment as the editor panel, and equally
     * not clickable -- the tap that dismisses it lands on the screen. Its
     * padding 10 px: five lines -- the firmware, the knob's power, its three
     * addresses -- keep its corners inside the glass's margin with the
     * widest a LAN's address is, 192.168.254.248. */
    s_netinfo = lv_label_create(s_scr);
    lv_obj_set_style_text_font(s_netinfo, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_netinfo, C_ACCENT_HI, 0);
    lv_obj_set_style_text_align(s_netinfo, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_color(s_netinfo, C_BG1, 0);
    lv_obj_set_style_bg_opa(s_netinfo, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_netinfo, C_ACCENT, 0);
    lv_obj_set_style_border_width(s_netinfo, 2, 0);
    lv_obj_set_style_radius(s_netinfo, 14, 0);
    lv_obj_set_style_pad_all(s_netinfo, 10, 0);
    lv_obj_align(s_netinfo, LV_ALIGN_CENTER, 0, -6);
    lv_obj_remove_flag(s_netinfo, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_netinfo, s_netinfo_text);

#if HAS_LOCK
    /* The lock's pill, over the S-meter with the card (klock_follow()); not
     * clickable either, tap() looks where the finger was. */
    s_klock_btn = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_klock_btn);
    lv_obj_set_size(s_klock_btn, KLOCK_BTN_W, KLOCK_BTN_H);
    lv_obj_set_style_bg_color(s_klock_btn, C_BG1, 0);
    lv_obj_set_style_bg_opa(s_klock_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_klock_btn, 2, 0);
    lv_obj_set_style_radius(s_klock_btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_align(s_klock_btn, LV_ALIGN_TOP_MID, 0, KLOCK_BTN_Y);
    lv_obj_remove_flag(s_klock_btn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_klock_btn, LV_OBJ_FLAG_SCROLLABLE);
    s_klock_icon = lv_label_create(s_klock_btn);
    lv_obj_set_style_text_font(s_klock_icon, &font_svx_icons_24, 0);
    s_klock_txt = lv_label_create(s_klock_btn);
    lv_obj_set_style_text_font(s_klock_txt, &lv_font_montserrat_20, 0);
    klock_btn_set();
    lv_obj_add_flag(s_klock_btn, LV_OBJ_FLAG_HIDDEN);
#if HAS_STANDBY
    /* ...and STANDBY beside it, in the card's colours as LOCK is. */
    s_sby_btn = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_sby_btn);
    lv_obj_set_size(s_sby_btn, SBY_BTN_W, KLOCK_BTN_H);
    lv_obj_set_style_bg_color(s_sby_btn, C_BG1, 0);
    lv_obj_set_style_bg_opa(s_sby_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_sby_btn, 2, 0);
    lv_obj_set_style_border_color(s_sby_btn, C_ACCENT, 0);
    lv_obj_set_style_radius(s_sby_btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_align(s_sby_btn, LV_ALIGN_TOP_MID, SBY_DX, KLOCK_BTN_Y);
    lv_obj_remove_flag(s_sby_btn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_sby_btn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *sby = lv_label_create(s_sby_btn);
    lv_obj_set_style_text_font(sby, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(sby, C_ACCENT_HI, 0);
    lv_label_set_text(sby, "STANDBY");
    lv_obj_center(sby);
    lv_obj_add_flag(s_sby_btn, LV_OBJ_FLAG_HIDDEN);
#endif

    /* ...and the padlock, while locked: at the top of the arc, beside the
     * knob's battery when that shows (klock_update()). */
    s_klock_badge = lv_label_create(s_scr);
    lv_obj_set_style_text_font(s_klock_badge, &font_svx_icons_24, 0);
    lv_obj_set_style_text_color(s_klock_badge, C_WARN, 0);
    lv_label_set_text(s_klock_badge, SYM_LOCK);
    lv_obj_remove_flag(s_klock_badge, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_klock_badge, LV_OBJ_FLAG_HIDDEN);
#endif

    /* One panel for every editor and chooser, wider for a list of names --
     * a firmware's and its version -- than for a value (fit_text.h). */
    s_edit_panel = lv_obj_create(s_scr);
    lv_obj_set_size(s_edit_panel, EDIT_W, EDIT_H);
    lv_obj_align(s_edit_panel, LV_ALIGN_CENTER, 0, -6);
    lv_obj_set_style_radius(s_edit_panel, 18, 0);
    lv_obj_set_style_bg_color(s_edit_panel, C_BG1, 0);
    lv_obj_set_style_bg_opa(s_edit_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_edit_panel, C_ACCENT, 0);
    lv_obj_set_style_border_width(s_edit_panel, 2, 0);
    lv_obj_remove_flag(s_edit_panel, LV_OBJ_FLAG_SCROLLABLE);
    /* Must not be clickable: "tap anywhere to accept" has to include tapping
     * the panel itself, which is the obvious place to tap. */
    lv_obj_remove_flag(s_edit_panel, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_edit_panel, LV_OBJ_FLAG_HIDDEN);

    s_edit_title = lv_label_create(s_edit_panel);
    lv_obj_set_style_text_font(s_edit_title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_edit_title, C_LABEL, 0);
    lv_obj_align(s_edit_title, LV_ALIGN_TOP_MID, 0, 2);
    lv_label_set_text(s_edit_title, "");

    s_edit_value = lv_label_create(s_edit_panel);
    lv_obj_set_style_text_font(s_edit_value, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_edit_value, C_ACCENT_HI, 0);
    lv_obj_align(s_edit_value, LV_ALIGN_CENTER, 0, 4);
    lv_label_set_text(s_edit_value, "");

    s_edit_hint = lv_label_create(s_edit_panel);
    lv_obj_set_style_text_font(s_edit_hint, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_edit_hint, C_LABEL, 0);
    lv_obj_align(s_edit_hint, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_label_set_text(s_edit_hint, "turn to choose  -  tap to accept");

    /* A firmware published as a beta, on the setup firmware's list
     * (tools/release.sh): stamped so in the panel's corner, clear of the
     * title. */
    s_edit_stamp = lv_label_create(s_edit_panel);
    lv_obj_set_style_text_font(s_edit_stamp, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_edit_stamp, C_DANGER, 0);
    lv_obj_set_style_border_color(s_edit_stamp, C_DANGER, 0);
    lv_obj_set_style_border_width(s_edit_stamp, 2, 0);
    lv_obj_set_style_radius(s_edit_stamp, 4, 0);
    lv_obj_set_style_pad_hor(s_edit_stamp, 6, 0);
    lv_obj_set_style_pad_ver(s_edit_stamp, 1, 0);
    lv_obj_align(s_edit_stamp, LV_ALIGN_TOP_RIGHT, -10, 2);
    lv_label_set_text(s_edit_stamp, "BETA");
    lv_obj_add_flag(s_edit_stamp, LV_OBJ_FLAG_HIDDEN);

    /* AetherSDR owns the band plan. When it refuses a key -- out of band, a
     * locked slice, TX disabled -- the protocol gives no reason, only a
     * trx:false. This banner and the refusal haptic are the whole of the
     * operator's feedback, so they have to be unmissable. */
    /* One warning, in the same shape as the editors -- an operator already
     * reads a panel in the middle of the dial as the device saying something
     * -- but in the danger colour. It used to be said twice, as a label over
     * the readout and again under it, which is worse than saying it once:
     * two copies of "NO LINK" invite a look for two different faults. */
    /* Tall enough for the card's five lines -- the firmware, the knob's
     * power, then the addresses -- under the warning. */
    s_warn_panel = lv_obj_create(s_scr);
    lv_obj_set_size(s_warn_panel, WARN_W, WARN_H);
    lv_obj_align(s_warn_panel, LV_ALIGN_CENTER, 0, -6);
    lv_obj_set_style_radius(s_warn_panel, 18, 0);
    lv_obj_set_style_bg_color(s_warn_panel, C_BG1, 0);
    lv_obj_set_style_bg_opa(s_warn_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_warn_panel, C_DANGER, 0);
    lv_obj_set_style_border_width(s_warn_panel, 2, 0);
    lv_obj_set_style_pad_all(s_warn_panel, 0, 0);
    lv_obj_remove_flag(s_warn_panel, LV_OBJ_FLAG_SCROLLABLE);
    /* Not clickable, for the same reason the editor panel is not: a tap
     * anywhere must still reach the screen handler. */
    lv_obj_remove_flag(s_warn_panel, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);

    s_warn = lv_label_create(s_warn_panel);
    lv_obj_set_style_text_font(s_warn, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_warn, C_DANGER, 0);
    lv_label_set_text(s_warn, "");
    lv_obj_align(s_warn, LV_ALIGN_TOP_MID, 0, 8);

    /* Under it, where the client names one, the radio it is about -- the
     * receiver the ubersdr firmware is on, with others in its list: NOT
     * FOUND, then CONNECTING to the next, each with the name. */
    s_warn_name = lv_label_create(s_warn_panel);
    lv_obj_set_style_text_font(s_warn_name, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_warn_name, C_TEXT, 0);
    lv_obj_set_style_text_align(s_warn_name, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_warn_name, LV_LABEL_LONG_DOT);
    lv_obj_set_width(s_warn_name, WARN_W - 28);
    /* One line: a name too long for it is cut with dots, never wrapped onto
     * the card's. */
    lv_obj_set_height(s_warn_name, lv_font_get_line_height(&lv_font_montserrat_20));
    lv_label_set_text(s_warn_name, "");
    lv_obj_align(s_warn_name, LV_ALIGN_TOP_MID, 0, 40);
    lv_obj_add_flag(s_warn_name, LV_OBJ_FLAG_HIDDEN);

    /* The addresses live inside the warning, not on a card behind it. With no
     * link they are the single most useful thing on the screen -- they are how
     * you reach the configuration page to fix whatever is wrong -- and having
     * them peek out from under the panel was worse than not showing them. */
    s_warn_net = lv_label_create(s_warn_panel);
    lv_obj_set_style_text_font(s_warn_net, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_warn_net, C_TEXT2, 0);
    lv_obj_set_style_text_align(s_warn_net, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(s_warn_net, "");
    lv_obj_align(s_warn_net, LV_ALIGN_BOTTOM_MID, 0, -8);

    /* The update question: the same panel as the warning, in the accent
     * colour -- it is an offer, not a fault. */
    s_ask_panel = lv_obj_create(s_scr);
    lv_obj_set_size(s_ask_panel, 268, 116);
    lv_obj_align(s_ask_panel, LV_ALIGN_CENTER, 0, -6);
    lv_obj_set_style_radius(s_ask_panel, 18, 0);
    lv_obj_set_style_bg_color(s_ask_panel, C_BG1, 0);
    lv_obj_set_style_bg_opa(s_ask_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_ask_panel, C_ACCENT, 0);
    lv_obj_set_style_border_width(s_ask_panel, 2, 0);
    lv_obj_set_style_pad_all(s_ask_panel, 0, 0);
    lv_obj_remove_flag(s_ask_panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(s_ask_panel, LV_OBJ_FLAG_CLICKABLE);   /* screen handler */
    lv_obj_add_flag(s_ask_panel, LV_OBJ_FLAG_HIDDEN);

    s_ask_title = lv_label_create(s_ask_panel);
    lv_obj_set_style_text_font(s_ask_title, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_ask_title, C_ACCENT_HI, 0);
    lv_label_set_text(s_ask_title, "");

    s_ask_hint = lv_label_create(s_ask_panel);
    lv_obj_set_style_text_font(s_ask_hint, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_ask_hint, C_TEXT2, 0);
    lv_obj_set_style_text_align(s_ask_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(s_ask_hint, "");

    lv_obj_add_event_cb(s_scr, touch_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(s_scr, pressing_cb, LV_EVENT_PRESSING, NULL);
    lv_obj_add_event_cb(s_scr, release_cb, LV_EVENT_RELEASED, NULL);
    lv_obj_add_event_cb(s_scr, gesture_cb, LV_EVENT_GESTURE, NULL);
    lv_obj_add_event_cb(s_scr, lost_cb, LV_EVENT_PRESS_LOST, NULL);
    lv_obj_add_event_cb(s_scr, lost_cb, LV_EVENT_INDEV_RESET, NULL);
    lv_obj_add_flag(s_scr, LV_OBJ_FLAG_CLICKABLE);
}

bool ui_ask_update(const char *version, const char *running, bool restart_first)
{
    if (!s_scr || !version) return false;
    if (!lvgl_port_lock(200)) return false;
    /* Tags may or may not carry a "v"; the dial shows the number. */
    if (*version == 'v') version++;
    if (running && *running == 'v') running++;
    lv_label_set_text_fmt(s_ask_title, "UPDATE %s", version);
    lv_obj_align(s_ask_title, LV_ALIGN_TOP_MID, 0, 16);
    lv_label_set_text_fmt(s_ask_hint, "tap here to install\nnow running %s",
                          running ? running : "?");
    lv_obj_align(s_ask_hint, LV_ALIGN_BOTTOM_MID, 0, -14);
    lv_obj_add_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(s_ask_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_ask_panel);
    s_ask_restarts = restart_first;
    s_ask_turn   = false;
    s_ask_knob   = false;
    s_ask_answer = 0;
    s_ask_since  = lv_tick_get();
    s_asking     = true;
    lvgl_port_unlock();
    ui_note_activity();              /* a dimmed dial would hide the question */
    return true;
}

bool ui_ask_turn(const char *title, const char *hint)
{
    if (!s_scr || !title) return false;
    if (!lvgl_port_lock(200)) return false;
    lv_label_set_text(s_ask_title, title);
    lv_obj_align(s_ask_title, LV_ALIGN_TOP_MID, 0, 16);
    lv_label_set_text(s_ask_hint, hint ? hint : "turn the knob for yes");
    lv_obj_align(s_ask_hint, LV_ALIGN_BOTTOM_MID, 0, -14);
    lv_obj_add_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(s_ask_panel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_ask_panel);
    s_ask_turn   = true;
    s_ask_knob   = false;
    s_ask_answer = 0;
    s_ask_since  = lv_tick_get();
    s_asking     = true;
    lvgl_port_unlock();
    ui_note_activity();
    return true;
}

bool ui_take_card_shown(void)
{
    const bool r = s_card_shown;
    s_card_shown = false;
    return r;
}

bool ui_take_picker_request(void)
{
    const bool r = s_picker_req;
    s_picker_req = false;
    return r;
}

/* --- the setup firmware's screen ------------------------------------------ */

static lv_obj_t *s_setup, *s_setup_title, *s_setup_text;

void ui_setup_show(const char *title, const char *text)
{
    if (!s_scr || !lvgl_port_lock(200)) return;
    if (!s_setup) {
        /* Over the whole face: the setup firmware has no radio to show. */
        s_setup = lv_obj_create(s_scr);
        lv_obj_set_size(s_setup, 360, 360);
        lv_obj_center(s_setup);
        lv_obj_set_style_bg_color(s_setup, C_BG, 0);
        lv_obj_set_style_bg_opa(s_setup, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(s_setup, 0, 0);
        lv_obj_set_style_radius(s_setup, 0, 0);
        lv_obj_remove_flag(s_setup, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_remove_flag(s_setup, LV_OBJ_FLAG_CLICKABLE);
        s_setup_title = lv_label_create(s_setup);
        lv_obj_set_style_text_font(s_setup_title, &lv_font_montserrat_28, 0);
        lv_obj_set_style_text_color(s_setup_title, C_ACCENT, 0);
        s_setup_text = lv_label_create(s_setup);
        lv_obj_set_width(s_setup_text, 280);
        lv_label_set_long_mode(s_setup_text, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_text_font(s_setup_text, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(s_setup_text, C_TEXT, 0);
        lv_obj_set_style_text_align(s_setup_text, LV_TEXT_ALIGN_CENTER, 0);
    }
    lv_label_set_text(s_setup_title, title ? title : "");
    lv_label_set_text(s_setup_text, text ? text : "");
    /* The title above where a chooser's panel comes (its top is 108 px down),
     * and the text under that panel while one is up, or it is hidden. */
    lv_obj_align(s_setup_title, LV_ALIGN_CENTER, 0, -110);
    const bool panel = s_edit != ED_NONE || s_asking;
    lv_obj_align(s_setup_text, LV_ALIGN_CENTER, 0, panel ? 96 : 20);
    lv_obj_remove_flag(s_setup, LV_OBJ_FLAG_HIDDEN);
    /* Under a question or an editor, if one is up; under the knob's own
     * battery, which stays over the title, as on the face. */
    lv_obj_move_foreground(s_setup);
    lv_obj_move_foreground(s_knob_batt);
    if (s_edit != ED_NONE) lv_obj_move_foreground(s_edit_panel);
    if (s_asking) lv_obj_move_foreground(s_ask_panel);
    lvgl_port_unlock();
    ui_note_activity();
}

void ui_setup_hide(void)
{
    if (!s_setup || !s_scr || !lvgl_port_lock(200)) return;
    lv_obj_add_flag(s_setup, LV_OBJ_FLAG_HIDDEN);
    lvgl_port_unlock();
    ui_note_activity();
}

int ui_take_update_answer(void)
{
    const int a = s_ask_answer;
    if (a) s_ask_answer = 0;
    return a;
}

bool ui_ask_knob_moved(void)
{
    if (s_asking && s_ask_turn) {
        /* Not in its first moments: that turn began before it was asked. */
        if (lv_tick_elaps(s_ask_since) >= ASK_ARM_MS) {
            s_turned_at = lv_tick_get();
            s_ask_knob  = true;
        }
        return true;
    }
    if (s_asking) s_ask_knob = true;
    return s_turned_at && lv_tick_elaps(s_turned_at) < TURN_SPENT_MS;
}

/* The touch, as LVGL polls it every TOUCH_POLL_MS. esp_lvgl_port's own read
 * aborts the knob on the first I2C error (ESP_ERROR_CHECK); polled a hundred
 * times a second, one glitch on the bus the haptic driver shares would do
 * it. A failed read says what the last one did, three in a row a finger
 * lifted -- never a press stuck down. The port only scales, by 1 here; LVGL
 * turns the point with the display. */
static void touch_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    static lv_indev_state_t state = LV_INDEV_STATE_RELEASED;
    static lv_point_t       at;
    static uint8_t          failed;
    esp_lcd_touch_handle_t tp = hal_touch_handle();
    esp_lcd_touch_point_data_t pt[CONFIG_ESP_LCD_TOUCH_MAX_POINTS];
    uint8_t n = 0;
    if (tp && esp_lcd_touch_read_data(tp) == ESP_OK &&
        esp_lcd_touch_get_data(tp, pt, &n, CONFIG_ESP_LCD_TOUCH_MAX_POINTS) == ESP_OK) {
        failed = 0;
        if (n) {
            at.x  = pt[0].x;
            at.y  = pt[0].y;
            state = LV_INDEV_STATE_PRESSED;
        } else {
            state = LV_INDEV_STATE_RELEASED;
        }
    } else if (++failed >= 3) {
        failed = 3;
        state  = LV_INDEV_STATE_RELEASED;
    }
    /* A finger on a screensaver or a dark screen brings the dial back and
     * does nothing else, until it lifts: under the rain a tap could have
     * keyed the transmitter through a PTT slab nobody could see. */
    static bool waking;
    if (state == LV_INDEV_STATE_PRESSED) {
        if (!waking && screen_hidden()) { waking = true; ui_note_activity(); }
    } else {
        waking = false;
    }
    data->point = at;
    data->state = waking ? LV_INDEV_STATE_RELEASED : state;
}

esp_err_t ui_init(void)
{
    lvgl_port_cfg_t pc = ESP_LVGL_PORT_INIT_CONFIG();
    /* Core 1, with the rest of the display and input work, as sdkconfig
     * intends: lwIP is quarantined on core 0. Left to itself LVGL ran on core
     * 0, beside a WebSocket task that takes 40-60% of it just receiving audio
     * -- measured at 2-7% idle while transmitting, with core 1 90% idle.
     * The display's SPI interrupt is on the same core, and has to be: see
     * PANEL_CORE. */
    pc.task_affinity = PANEL_CORE;
    ESP_RETURN_ON_ERROR(lvgl_port_init(&pc), TAG, "lvgl port");

    lvgl_port_display_cfg_t dc = {
        .io_handle     = panel_io_handle(),
        .panel_handle  = panel_handle(),
        /* 2 x 12 lines of internal DMA memory (17 kB). Every bound here was
         * MEASURED on hardware, not chosen:
         *   40 lines                        -> WebSocket task could not spawn
         *   24 lines                        -> TCP connects timed out
         *   32 lines + WiFi buffers in PSRAM-> WiFi could not init its static
         *                                      RX descriptors
         *   16 lines + microphone       -> WebSocket client could not allocate
         * 12 lines is what fits once the display, WiFi, BOTH I2S channels and
         * the TCI client are all resident.
         * Partial rendering means buffer height costs latency only on large
         * redraws, and the readout is per-digit precisely so those are rare.
         * Never a full framebuffer; never PSRAM for flush buffers. */
        .buffer_size   = BOARD_LCD_H_RES * 12,
        .double_buffer = true,
        .hres          = BOARD_LCD_H_RES,
        .vres          = BOARD_LCD_V_RES,
        /* No static rotation. This panel honours MADCTL MX but not MY, so
         * neither the controller nor esp_lcd_panel_mirror() can do a full
         * turn; rotation is applied at runtime instead (console 'r'), which
         * also rotates TOUCH so the two cannot disagree. A mirrored display
         * with un-mirrored touch still "works" -- just on the digit opposite
         * the one you aimed at. */
        .flags         = { .buff_dma = true, .sw_rotate = true,
                           /* RGB565 goes out byte-swapped on this SPI panel.
                            * Without this the background renders grey-green
                            * instead of near-black and every anti-aliased
                            * glyph edge picks up red/cyan fringing -- which
                            * reads as "pixelated", not as "wrong colour". */
                           .swap_bytes = true },
    };
    lv_display_t *disp = lvgl_port_add_disp(&dc);
    ESP_RETURN_ON_FALSE(disp, ESP_FAIL, TAG, "add disp");

    s_disp = disp;
    /* Raw lv_* calls must hold the port lock. lvgl_port_init() has already
     * started the LVGL task by this point, so rotating unguarded races its
     * render pass: main spins forever inside lv_inv_area() and the task
     * watchdog reboots the device before the UI is ever drawn. It was benign
     * for a long time purely because the timing happened not to collide. */
    lvgl_port_lock(0);
    lv_display_set_rotation(disp, ROT[s_rot]);
    lvgl_port_unlock();
    /* A face without touch, if touch did not come up. lvgl_port_add_touch()
     * asserts on a NULL handle rather than failing, and that abort during
     * init was a boot loop into safe mode behind a black screen -- the dial
     * is worth having even when nothing on it can be pressed. */
    if (hal_touch_handle()) {
        const lvgl_port_touch_cfg_t tc = { .disp = disp, .handle = hal_touch_handle() };
        lv_indev_t *touch = lvgl_port_add_touch(&tc);
        ESP_RETURN_ON_FALSE(touch, ESP_FAIL, TAG, "add touch");
        lvgl_port_lock(0);
        lv_indev_set_read_cb(touch, touch_read);
        lvgl_port_unlock();
        /* LVGL reads once per refresh period (16 ms) by default. A brisk tap
         * can fall between slower reads, which reads as "press firmly". */
        lvgl_port_lock(0);
        lv_timer_set_period(lv_indev_get_read_timer(touch), TOUCH_POLL_MS);
        lvgl_port_unlock();
    } else {
        ESP_LOGE(TAG, "no touch -- the dial shows, but nothing on it responds");
    }

    lvgl_port_lock(0);
    build();
    lv_timer_create(detents_cb, 15, NULL);        /* the knob's detents, applied here */
    lv_timer_create(slab_cb, 15, NULL);           /* a slab release waiting to key */
    lv_timer_create(saver_cb, 20, NULL);          /* the screensaver, when nobody uses the knob */
    {
        /* LVGL's objects live in its own fixed pool, not the heap. */
        lv_mem_monitor_t mm;
        lv_mem_monitor(&mm);
        ESP_LOGI(TAG, "LVGL pool %u%% used, %u bytes free, largest %u",
                 (unsigned)mm.used_pct, (unsigned)mm.free_size,
                 (unsigned)mm.free_biggest_size);
    }
    /* Straight after build(), so the splash covers a screen that is already
     * finished rather than one still being assembled. */
    ui_splash_start();
    lvgl_port_unlock();
    ESP_LOGI(TAG, "LVGL up; free internal %u, largest DMA %u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
    return ESP_OK;
}

RADIO_ONLY static const char *step_name(int32_t hz)
{
    switch (hz) {
    case 10:         return "10 Hz";
    case 100:        return "100 Hz";
    case 1000:       return "1 kHz";
    case 10000:      return "10 kHz";
    case 100000:     return "100 kHz";
    case 1000000:    return "1 MHz";
    case 10000000:   return "10 MHz";
    case 100000000:  return "100 MHz";
    case 1000000000: return "1 GHz";
    /* The channel steps, in FM and AM from 27 MHz (vfo_tune.h, GitHub #34). */
    case 5000:       return "5 kHz";
    case 6250:       return "6.25 kHz";
    case 12500:      return "12.5 kHz";
    case 25000:      return "25 kHz";
    case 50000:      return "50 kHz";
    }
    return "-";
}

/* Which zone a value falls in, for the colour of its peak LED. */
static int rx_zone_of(float dbm)
{
#if OWRX_FACE
    /* By its share of the arc: the zones' colours start where they do on
     * any scale. */
    const float f = smeter_frac(dbm);
    for (int z = 0; z < RX_ZONES - 1; z++) if (f < (RXZONES[z].to - OWRX_LO) / OWRX_SPAN) return z;
#else
    for (int z = 0; z < RX_ZONES - 1; z++) if (dbm < RXZONES[z].to) return z;
#endif
    return RX_ZONES - 1;
}
static int mic_zone_of(float db)
{
    for (int z = 0; z < MIC_ZONES - 1; z++) if (db < MIC_ZONE[z].to) return z;
    return MIC_ZONES - 1;
}
static int swr_zone_of(float w)
{
    for (int z = 0; z < SWR_ZONES - 1; z++) if (w < ZONES[z].to) return z;
    return SWR_ZONES - 1;
}
static float s_mic_bar, s_pwr_bar, s_swr_bar;       /* the transmit bars */

/* Write only what changed. LVGL invalidates an object on every text or style
 * write, even one that sets the value it already has, and then redraws
 * everything underneath -- here, arcs the size of the screen. The power arc's
 * colour, written every tick, redrew the whole transmit face twenty times a
 * second. The mic ring's extra arcs made each of those redraws dearer, until
 * LVGL no longer left the idle task on its core a moment to run, and the task
 * watchdog reset the knob mid-over. */
static void set_text(lv_obj_t *o, const char *s)
{
    const char *cur = lv_label_get_text(o);
    if (cur && strcmp(cur, s) == 0) return;
    lv_label_set_text(o, s);
}

/* For a label cut with dots: LVGL writes the "..." into the label's own
 * text, so set_text() never finds it unchanged and redrew it every pass
 * (the slab's long headset name did, twenty times a second). Compared
 * against what was last set instead. */
static void set_text_cut(lv_obj_t *o, char *shown, size_t cap, const char *s)
{
    if (strlen(s) < cap && strcmp(shown, s) == 0) return;
    strlcpy(shown, s, cap);
    lv_label_set_text(o, s);
}

static void set_text_color(lv_obj_t *o, lv_color_t c)
{
    if (lv_color_eq(lv_obj_get_style_text_color(o, LV_PART_MAIN), c)) return;
    lv_obj_set_style_text_color(o, c, 0);
}

/* Shown, or hidden. */
static void vis(lv_obj_t *o, bool on)
{
    if (on == !lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN)) return;
    if (on) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
    else    lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

#if PHONE_FACE
/* --- the telephone's face ---------------------------------------------------
 * SVXConnect's, with the favourites for talkgroups: the chosen one's name in
 * the middle and its number in the talkgroup's row, our own number under it,
 * the call's time under the arc, and the caller's name in the middle. A swipe
 * down brings the keypad: a number dialled with the slab, or, in a call, its
 * DTMF. A long press on 0 is +. */

static int kp_x(int col) { return CX - (3 * KP_W + 2 * KP_GAP_X) / 2 + col * (KP_W + KP_GAP_X); }
static int kp_y(int row) { return KP_TOP + row * (KP_H + KP_GAP_Y); }

/* The arc in two, as in transmit: their audio on the left half, filling up
 * from the left end, ours on the right, filling up from the right end. Each on the reflector's scale (-60 to 0 dBFS, its zones,
 * notches and ticks) with its own peak LED, held a second and then falling,
 * as on a VU meter. */
typedef struct {
    vu_band_t  b;               /* track, zones and LED: one object (vu_band.c) */
    float      disp;
    peak_t     pk;
} vu_t;
static vu_t s_vu[2];
static const struct { float db; uint8_t len, kind; } VU_TICKS[] = {
    { -24, 6, 0 }, { -12, 11, 1 }, { -6, 6, 2 }, { 0, 9, 2 },
};
#define VU_NOTCHES (sizeof RXNOTCH / sizeof RXNOTCH[0])
#define VU_NTICKS  (sizeof VU_TICKS / sizeof VU_TICKS[0])

/* Where dB sits on a half: from its own end -- the left's at the left, the
 * right's at the right -- up to the top. */
static float vu_deg(int rot, bool mirror, float db)
{
    const float f = smeter_frac(db);
    return rot + (mirror ? 1.0f - f : f) * SWR_SPAN;
}

static void vu_build(vu_t *v, int side, lv_obj_t *marks)
{
    const bool mirror = side == 1;
    const int  rot    = side ? AUD_ROT : SWR_ROT;
    /* One object draws the half: its track, the zones lit up to the bar and
     * the peak LED, each clipped to small cells along the ring, and a level
     * redraws only the sectors it changed (vu_band.c). The stack of 17
     * screen-sized lv_arcs a half was took 53-64% of core 1 in a call; on the
     * host the band redraws 51 times fewer pixels, and looks the same. */
    int16_t  a0[RX_ZONES], a1[RX_ZONES];
    uint32_t rgb[RX_ZONES];
    for (size_t z = 0; z < RX_ZONES; z++) {
        a0[z]  = (int16_t)(smeter_frac(RXZONES[z].from) * SWR_SPAN);
        a1[z]  = (int16_t)(smeter_frac(RXZONES[z].to) * SWR_SPAN);
        rgb[z] = RXZONES[z].rgb;
    }
    vu_band_build(&v->b, s_scr, CX, CY, rot, SWR_SPAN, ARC_R0, 12, mirror, RX_ZONES,
                  a0, a1, rgb, C_SUBTLE, LED_DEG);
    peak_reset(&v->pk, -90.0f);
    v->disp = -90.0f;
    /* Its notches and ticks, as the whole arc has them. LVGL keeps the
     * points, so they live on. */
    static lv_point_precise_t np[2][VU_NOTCHES][2], tp[2][VU_NTICKS][2];
    for (size_t i = 0; i < VU_NOTCHES; i++) {
        notch_points(vu_deg(rot, mirror, RXNOTCH[i]), np[side][i]);
        lv_line_set_points(mknotch(marks), np[side][i], 2);
    }
    for (size_t i = 0; i < VU_NTICKS; i++) {
        const float a = vu_deg(rot, mirror, VU_TICKS[i].db) * 3.14159265f / 180.0f;
        const int r1 = ARC_R0 - 15, r0 = r1 - VU_TICKS[i].len;
        tp[side][i][0].x = (lv_value_precise_t)(CX + r0 * cosf(a));
        tp[side][i][0].y = (lv_value_precise_t)(CY + r0 * sinf(a));
        tp[side][i][1].x = (lv_value_precise_t)(CX + r1 * cosf(a));
        tp[side][i][1].y = (lv_value_precise_t)(CY + r1 * sinf(a));
        lv_obj_t *ln = lv_line_create(marks);
        lv_line_set_points(ln, tp[side][i], 2);
        lv_obj_set_style_line_width(ln, VU_TICKS[i].kind == 1 ? 3 : 2, 0);
        lv_obj_set_style_line_color(ln, VU_TICKS[i].kind == 1 ? C_TEXT2
                                        : VU_TICKS[i].kind == 2 ? C_WARN : C_LABEL, 0);
        lv_obj_set_style_line_rounded(ln, true, 0);
    }
}

/* A half's bar follows the level -- up at once, back down within a third of
 * a second -- and its LED the peak. The band writes, and redraws, only what
 * moved: a whole degree of it. */
static void vu_set(vu_t *v, float db)
{
    release(&v->disp, db);
    const float pk = peak_hold(&v->pk, v->disp, 30.0f);
    vu_band_set(&v->b, smeter_frac(v->disp), smeter_frac(pk), rx_zone_of(pk));
}

static void phone_build(void)
{
    lv_obj_add_flag(s_lock_icon, LV_OBJ_FLAG_HIDDEN);       /* no talkgroup to lock */
    lv_obj_add_flag(s_ring, LV_OBJ_FLAG_HIDDEN);            /* see ring_anim() */
    /* The mute is a microphone's here: the knob's own (font_btmic_28). */
    lv_obj_set_style_text_font(s_mute_icon, &font_btmic_28, 0);
    /* The two meters, in the whole arc's place. */
    lv_obj_add_flag(s_meter, LV_OBJ_FLAG_HIDDEN);
    for (size_t z = 0; z < RX_ZONES; z++) lv_obj_add_flag(s_rx_zone[z], LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_rx_ticks, LV_OBJ_FLAG_HIDDEN);
    led_show(&s_sig_led, false);
    lv_obj_t *marks = mkgroup();
    vu_build(&s_vu[0], 0, marks);
    vu_build(&s_vu[1], 1, marks);
    lv_obj_move_foreground(marks);
    /* A call ringing in, no headset: the slab in two, DECLINE red on the
     * left and ANSWER green on the right, each its own button; with a
     * headset, a line under DECLINE says where the answer is. */
    static const char *const HALF[2] = { "DECLINE", "ANSWER" };
    for (int i = 0; i < 2; i++) {
        lv_obj_t *h = lv_obj_create(s_scr);
        lv_obj_remove_style_all(h);
        lv_obj_set_size(h, CX - 1 - PTT_LEFT, 360 - PTT_TOP);
        lv_obj_set_pos(h, i ? CX + 1 : PTT_LEFT, PTT_TOP);
        lv_obj_set_style_bg_color(h, i ? C_GREEN : C_TX_RED, 0);
        lv_obj_set_style_bg_opa(h, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(h, 2, 0);
        lv_obj_set_style_border_side(h, LV_BORDER_SIDE_TOP, 0);
        lv_obj_set_style_border_color(h, C_ACCENT, 0);
        lv_obj_remove_flag(h, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(h, LV_OBJ_FLAG_HIDDEN);
        lv_obj_t *l = lv_label_create(s_scr);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_28, 0);
        lv_obj_set_style_text_color(l, lv_color_white(), 0);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_width(l, 150);
        lv_obj_set_pos(l, (i ? CX + 78 : CX - 78) - 75, PTT_TOP + 14);
        lv_label_set_text(l, HALF[i]);
        lv_obj_remove_flag(l, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(l, LV_OBJ_FLAG_HIDDEN);
        s_half[i] = h;
        s_half_lbl[i] = l;
    }
    s_hs_hint = lv_label_create(s_scr);
    lv_obj_set_style_text_font(s_hs_hint, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_hs_hint, lv_color_white(), 0);
    lv_obj_set_style_text_align(s_hs_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_width(s_hs_hint, 280);
    lv_obj_set_pos(s_hs_hint, CX - 140, PTT_TOP + 52);
    lv_label_set_text(s_hs_hint, "answer on the headset");
    lv_obj_remove_flag(s_hs_hint, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_flag(s_hs_hint, LV_OBJ_FLAG_HIDDEN);
    /* A headset's logo, or a speaker, and its battery: build()'s, as on
     * every face, and over the halves -- they show with a speaker, which is
     * no headset; their place while they do is headset_slab()'s. */
    lv_obj_move_foreground(s_hs_bt);
    lv_obj_move_foreground(s_hs_batt);
    /* The keypad, over everything above the slab. */
    s_kp = lv_obj_create(s_scr);
    lv_obj_remove_style_all(s_kp);
    lv_obj_set_size(s_kp, 360, PTT_TOP - 2);
    lv_obj_set_pos(s_kp, 0, 0);
    lv_obj_set_style_bg_color(s_kp, C_BG, 0);
    lv_obj_set_style_bg_opa(s_kp, LV_OPA_COVER, 0);
    lv_obj_remove_flag(s_kp, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    s_kp_num = lv_label_create(s_kp);
    lv_obj_set_style_text_font(s_kp_num, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_kp_num, C_LABEL, 0);
    lv_obj_set_style_text_align(s_kp_num, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(s_kp_num, LV_LABEL_LONG_CLIP);   /* one line, always */
    lv_obj_set_width(s_kp_num, KP_NUM_W);
    /* Aligned in the keypad's panel, which is shorter than the screen. */
    lv_obj_align(s_kp_num, LV_ALIGN_CENTER, KP_NUM_DX, KP_ROW_Y - (PTT_TOP - 2) / 2);
    lv_label_set_text(s_kp_num, "");
    s_kp_bs = lv_label_create(s_kp);
    lv_obj_set_style_text_font(s_kp_bs, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_kp_bs, C_LABEL, 0);
    lv_label_set_text(s_kp_bs, LV_SYMBOL_BACKSPACE);
    lv_obj_align(s_kp_bs, LV_ALIGN_CENTER, KP_BS_DX, KP_ROW_Y - (PTT_TOP - 2) / 2);
    /* The way out, at the top where the glass is narrow: the keypad came
     * down, and a swipe up still puts it away too. */
    s_kp_x = lv_label_create(s_kp);
    lv_obj_set_style_text_font(s_kp_x, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_kp_x, C_LABEL, 0);
    lv_label_set_text(s_kp_x, LV_SYMBOL_CLOSE);
    lv_obj_align(s_kp_x, LV_ALIGN_TOP_MID, 0, 6);
    for (int i = 0; i < 12; i++) {
        lv_obj_t *k = lv_obj_create(s_kp);
        lv_obj_remove_style_all(k);
        lv_obj_set_style_bg_color(k, C_BG1, 0);
        lv_obj_set_style_bg_opa(k, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(k, 12, 0);
        lv_obj_set_size(k, KP_W, KP_H);
        lv_obj_set_pos(k, kp_x(i % 3), kp_y(i / 3));
        lv_obj_remove_flag(k, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_t *l = lv_label_create(k);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_28, 0);
        lv_obj_set_style_text_color(l, C_TEXT, 0);
        const char t[2] = { KP_KEYS[i], 0 };
        lv_label_set_text(l, t);
        lv_obj_center(l);
        s_kp_key[i] = k;
    }
    lv_obj_add_flag(s_kp, LV_OBJ_FLAG_HIDDEN);
    lv_mem_monitor_t m;
    lv_mem_monitor(&m);
    ESP_LOGI(TAG, "LVGL memory: %u of %u bytes used (%u%%), the largest free %u",
             (unsigned)(m.total_size - m.free_size), (unsigned)m.total_size,
             (unsigned)m.used_pct, (unsigned)m.free_biggest_size);
}

static void keypad_show(bool on)
{
    if (on == s_kp_open) return;
    s_kp_open = on;
    if (on) {
        s_kp_digits[0] = 0;
        s_kp_in_call = s_last.call == 3;
        lv_obj_remove_flag(s_kp, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_kp);
    } else {
        lv_obj_add_flag(s_kp, LV_OBJ_FLAG_HIDDEN);
    }
}

static void keypad_tap(lv_point_t p, uint32_t held)
{
    /* The close, above the number: in a call, the call goes on. */
    if (p.y < KP_CLOSE_Y) {
        keypad_show(false);
        return;
    }
    /* The backspace, right of the number. */
    if (p.y < KP_TOP - 2) {
        if (p.x > CX + KP_BS_DX - 22) {
            const size_t n = strlen(s_kp_digits);
            if (n) s_kp_digits[n - 1] = 0;
            if (s_last.call != 3) s_kp_clicks++;
        }
        return;
    }
    for (int i = 0; i < 12; i++) {
        const int x = kp_x(i % 3), y = kp_y(i / 3);
        if (p.x < x - KP_GAP_X / 2 || p.x >= x + KP_W + KP_GAP_X / 2 ||
            p.y < y - KP_GAP_Y / 2 || p.y >= y + KP_H + KP_GAP_Y / 2) continue;
        char k = KP_KEYS[i];
        const size_t n = strlen(s_kp_digits);
        /* A long press on 0, first: + for an international number. */
        if (k == '0' && held >= 500 && n == 0 && s_last.call != 3) k = '+';
        if (n + 1 < sizeof s_kp_digits) {
            s_kp_digits[n] = k;
            s_kp_digits[n + 1] = 0;
        }
        if (s_last.call == 3) {
            taskENTER_CRITICAL(&s_kp_mux);
            if ((uint8_t)(s_dtmf_w - s_dtmf_r) < sizeof s_dtmf_q)
                s_dtmf_q[s_dtmf_w++ % sizeof s_dtmf_q] = k;
            taskEXIT_CRITICAL(&s_kp_mux);
        } else {
            s_kp_clicks++;
        }
        if (s_kp_flash >= 0) lv_obj_set_style_bg_color(s_kp_key[s_kp_flash], C_BG1, 0);
        lv_obj_set_style_bg_color(s_kp_key[i], C_ACCENT, 0);
        s_kp_flash = i;
        s_kp_flash_at = lv_tick_get();
        return;
    }
}

static void upper_into(char *out, size_t cap, const char *s)
{
    size_t i = 0;
    for (; s[i] && i + 1 < cap; i++) out[i] = (char)toupper((unsigned char)s[i]);
    out[i] = 0;
}

static void phone_update(const ui_state_t *st)
{
    /* A call coming in, or the one the keypad was opened in over: the keypad
     * makes way. */
    if (s_kp_open && (st->call == 2 || (s_kp_in_call && st->call != 3))) keypad_show(false);
    if (s_kp_open) {
        const size_t n = strlen(s_kp_digits);
        /* Eight characters in the big type; a longer number -- +32475123456
         * is twelve -- in the smaller, so it fits beside the backspace. The
         * last twelve of a longer one still. */
        static bool small;
        if ((n > 8) != small) {
            small = n > 8;
            lv_obj_set_style_text_font(s_kp_num, small ? &lv_font_montserrat_20 : &lv_font_montserrat_28, 0);
        }
        set_text(s_kp_num, n > 12 ? s_kp_digits + n - 12 : n ? s_kp_digits : st->call == 3 ? "DTMF" : "number");
        set_text_color(s_kp_num, n ? C_TEXT : C_LABEL);
        if (s_kp_flash >= 0 && lv_tick_elaps(s_kp_flash_at) > 120) {
            lv_obj_set_style_bg_color(s_kp_key[s_kp_flash], C_BG1, 0);
            s_kp_flash = -1;
        }
    }
}

/* A call ringing in: the ANSWER slab breathes, green to a lighter green and
 * back, and the rim is green -- the face rings, as the buzz does. Only the
 * slab moves: the rim's arc would redraw the whole glass each frame. */
static bool s_ring_anim, s_breathing;

static void ring_anim_cb(void *var, int32_t v)
{
    lv_obj_set_style_bg_color(var, lv_color_mix(lv_color_white(), C_GREEN, (uint8_t)v), 0);
}

/* `on`: the rim green, ringing. `breathe`: the ANSWER half breathing -- only
 * where there is one, with no headset. */
static void ring_anim(bool on, bool breathe)
{
    if (on != s_ring_anim) {
        s_ring_anim = on;
        lv_obj_set_style_arc_color(s_ring, on ? C_GREEN : C_BG, LV_PART_MAIN);
        /* In the background's colour it is invisible, and was still drawn
         * under every meter update: hidden but while a call rings in. */
        vis(s_ring, on);
    }
    if (breathe == s_breathing) return;
    s_breathing = breathe;
    if (!breathe) {
        lv_anim_delete(s_half[1], ring_anim_cb);
        lv_obj_set_style_bg_color(s_half[1], C_GREEN, 0);
        return;
    }
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, s_half[1]);
    lv_anim_set_exec_cb(&a, ring_anim_cb);
    lv_anim_set_values(&a, 0, 90);              /* up to a third white */
    lv_anim_set_duration(&a, 600);
    lv_anim_set_reverse_duration(&a, 600);
    lv_anim_set_repeat_count(&a, LV_ANIM_REPEAT_INFINITE);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_in_out);
    lv_anim_start(&a);
}

/* The slab: the call's next step -- CALL, HANG UP in red; a call ringing
 * in, DECLINE | ANSWER, or with a headset DECLINE, the headset answering. */
static void phone_slab(const ui_state_t *st)
{
    const char *t;
    lv_color_t bg = C_BG1, fg = C_TEXT2;
    const bool ring = st->call == 2, split = ring && !st->headset;
    for (int i = 0; i < 2; i++) {
        vis(s_half[i], split);
        vis(s_half_lbl[i], split);
    }
    vis(s_hs_hint, ring && st->headset);
    switch (st->call) {
    case 2:
        if (split) t = "";
        else     { t = "DECLINE"; bg = C_TX_RED; fg = lv_color_white(); }
        break;
    case 1:
    case 3:  t = "HANG UP"; bg = C_TX_RED; fg = lv_color_white(); break;
    case 4:  t = "ENDED"; break;
    default:
        if (!st->link_ok)                      t = "NO SERVICE";
        else if (s_kp_open && s_kp_digits[0])  { t = "CALL"; fg = C_TEXT; }
        else if (st->n_fav)                    t = "CALL";
        else                                   t = "----";
        break;
    }
    set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, t);
    set_text_color(s_ptt_lbl, fg);
    /* Stopped first, so the slab's own colour is the last word. */
    ring_anim(ring, split);
    static uint32_t last = 0xFFFFFFFF;
    const uint32_t c = lv_color_to_u32(bg);
    if (c != last) {
        lv_obj_set_style_bg_color(s_ptt, bg, 0);
        last = c;
    }
}
#endif

/* A Bluetooth headset connected: on every face only its logo, at the slab's
 * right end, and the slab keeps its caption -- the headset's name sat in
 * PTT's way (the user, 2026-10-02). The logo is the accent; red while the
 * headset has its microphone muted, which the knob will not key -- not on a
 * receiver, which keys nothing; and white on the slab gone red: on the air,
 * or the telephone's HANG UP and DECLINE. And RAISE BOOM under the caption
 * while the boom arm, the PTT, waits to be raised.
 *
 * A speaker connected: a speaker in the logo's place, so that the operator
 * sees the knob's own microphone keys -- the accent, white on the red slab,
 * never red: there is no headset microphone to be muted.
 *
 * Either's battery, where the device reports one: left of the logo, level
 * with it -- LVGL's battery, full to empty by the quarter, green, yellow or
 * red by the charge (BATT_HALF, BATT_LOW); white on the red slab, as the
 * logo is. Hidden while the device has said nothing of it. */
#define BATT_GAP 4                 /* between its BATT_W and the logo's ink */

#if RX_FACE
/* A guest's time left on the receiver, at the slab's left end (the ubersdr
 * firmware, uber_time_left): "52 min", "1 h 40" from a hundred minutes, and
 * in the last five the seconds too, "4:59" -- the minutes whole ones, as
 * UberSDR's page has them; an idle limit's last minute, "idle 0:42". The
 * face's dim text, its warning colour in the last five minutes and its
 * danger colour in the last one, and in an idle limit's. Hidden where no
 * limit applies. */
static int16_t left_room(const ui_state_t *st)
{
    if (st->left_idle)     return LEFT_W_IDLE;
    if (st->left_s < 300)  return LEFT_W_SECS;
    if (st->left_s < 6000) return LEFT_W;
    int16_t w = LEFT_W_HOURS;
    for (int32_t h = st->left_s / 3600; h >= 100; h /= 10) w += LEFT_W_DIGIT;
    return w;
}

static void left_text(char *out, size_t cap, int32_t s, bool idle)
{
    if (s < 0) s = 0;
    if (idle)          snprintf(out, cap, "idle %ld:%02ld", (long)(s / 60), (long)(s % 60));
    else if (s < 300)  snprintf(out, cap, "%ld:%02ld", (long)(s / 60), (long)(s % 60));
    else if (s < 6000) snprintf(out, cap, "%ld min", (long)(s / 60));
    else               snprintf(out, cap, "%ld h %02ld", (long)(s / 3600), (long)(s / 60 % 60));
}

static void left_slab(const ui_state_t *st)
{
    vis(s_left, st->have_left);
    if (!st->have_left) return;
    char t[24];
    left_text(t, sizeof t, st->left_s, st->left_idle);
    set_text(s_left, t);
    set_text_color(s_left, st->left_idle || st->left_s < 60 ? C_DANGER : st->left_s < 300 ? C_WARN : C_TEXT2);
}

/* The spot's call -- on a Kiwi's face the receiver's name -- as it reads
 * now, in its room on the slab: from the time left, while that shows, to
 * the device's battery, or its logo, while they do -- else the slab's 290
 * px (headset_slab()). Centred where it fits so; a longer one moved aside
 * just as far as it must, so as to be whole; only one too long for the
 * whole room cut with dots. Measured when the call or its room changes:
 * headset_slab() gives the room, each time before this, and no room is the
 * 0, 0 the first is measured against. What was measured, in PSRAM: a name
 * as long as the state's (server). */
static int16_t s_call_l, s_call_r;
EXT_RAM_BSS_ATTR static char s_call_said[40];

static void call_place(void)
{
    static int16_t l, r;
    if (s_call_l == l && s_call_r == r && strlen(s_ptt_lbl_shown) < sizeof s_call_said &&
        !strcmp(s_call_said, s_ptt_lbl_shown))
        return;
    l = s_call_l;
    r = s_call_r;
    strlcpy(s_call_said, s_ptt_lbl_shown, sizeof s_call_said);
    lv_point_t sz;
    lv_text_get_size(&sz, s_ptt_lbl_shown, &lv_font_montserrat_28, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    const int32_t half = LV_MIN(CX - l, r - CX);
    int32_t x, w;
    if (sz.x <= 2 * half) {
        w = 2 * half;
        x = CX - half;
    } else if (sz.x <= r - l) {
        w = sz.x;
        x = LV_CLAMP(l, CX - w / 2, r - w);
    } else {
        w = r - l;
        x = l;
    }
    lv_obj_set_width(s_ptt_lbl, w);
    lv_obj_set_x(s_ptt_lbl, x);
}
#endif

static const char *batt_symbol(uint8_t pct)
{
    return pct >= 88   ? LV_SYMBOL_BATTERY_FULL
           : pct >= 63 ? LV_SYMBOL_BATTERY_3
           : pct >= 38 ? LV_SYMBOL_BATTERY_2
           : pct >= 13 ? LV_SYMBOL_BATTERY_1
                       : LV_SYMBOL_BATTERY_EMPTY;
}

static lv_color_t batt_colour(uint8_t pct)
{
    return pct >= BATT_HALF ? C_BATT_OK : pct > BATT_LOW ? C_WARN : C_DANGER;
}

static void headset_slab(const ui_state_t *st)
{
    const bool on   = st->headset || st->speaker;
    const bool batt = on && st->have_batt && st->batt <= 100;
    vis(s_hs_bt, on);
    vis(s_hs_batt, batt);
    if (s_hs_raise) vis(s_hs_raise, st->headset && st->headset_raise && !st->rx_only);
#if PHONE_FACE
    /* phone_slab(): HANG UP, DECLINE -- or, a speaker being no headset, the
     * halves of a call ringing in; there the speaker goes under ANSWER, at
     * the end it sat on its R. */
    const bool red   = st->call >= 1 && st->call <= 3;
    const bool under = st->speaker && st->call == 2;
#else
    const bool red   = st->tx;
    const bool under = false;
#endif
    /* The speaker is 23 px wide, the logo 16 at 1 px in: 6 px further left,
     * their right ends meet. The battery's left of where its ink begins. */
    const int x  = under ? CX + 78 - 11 : CX + (st->speaker ? 120 : 126);
    const int y  = under ? PTT_TOP + 52 : PTT_TOP + 12;
    const int bx = x + (st->speaker ? 0 : 1) - BATT_GAP - BATT_W;
#if RX_FACE
    /* The spot's call, or a Kiwi's receiver's name: its room, clear of the
     * time left at the slab's left end and of the battery, or the logo, at
     * its right end (call_place()). */
    s_call_l = (int16_t)(st->have_left ? LEFT_X + left_room(st) + BATT_GAP : CX - 145);
    s_call_r = (int16_t)(batt ? bx - BATT_GAP : on ? x + (st->speaker ? 0 : 1) - BATT_GAP : CX + 145);
#endif
    if (!on) return;
    set_text(s_hs_bt, st->speaker ? LV_SYMBOL_VOLUME_MAX : LV_SYMBOL_BLUETOOTH);
    static int8_t at = -1;
    const int8_t want = under ? 2 : st->speaker ? 1 : 0;
    if (want != at) {
        at = want;
        lv_obj_set_pos(s_hs_bt, x, y);
        lv_obj_set_pos(s_hs_batt, bx, y);
    }
    set_text_color(s_hs_bt, red ? lv_color_white()
                   : st->headset && st->headset_muted && !RX_FACE && !st->rx_only ? C_DANGER : C_ACCENT);
    if (!batt) return;
    set_text(s_hs_batt, batt_symbol(st->batt));
    set_text_color(s_hs_batt, red ? lv_color_white() : batt_colour(st->batt));
}

/* The knob's own battery (s_knob_batt), while it runs on it: by its charge,
 * as a headset's -- full to empty by the quarter, green, yellow or red. Not
 * on a radio's face on the air: the transmit scale's numbers are there, its
 * SWR's 3 and the power's first peg. The reflector's arc stays the audio's
 * on the air, and the battery with it. */
static void knob_batt_show(const ui_state_t *st)
{
    /* Over the clock's 12 only once it is low: a clock is looked at for the
     * time, and the card says the knob's power. On USB, a knob that has run
     * on its battery shows a bolt in its place, green: charging (GitHub
     * #30). How full it is the knob cannot know there -- the rail is the
     * cable's -- nor when it is: the bolt says it is on the cable, which
     * charges it. Not over the clock's 12 either. */
    const bool charging = st->knob_charging && !CLOCK_FACE;
    const bool on = (charging || (st->knob_batt && st->knob_pct <= (CLOCK_FACE ? BATT_LOW : 100))) &&
                    (REFLECTOR_FACE || !st->tx);
    vis(s_knob_batt, on);
    if (!on) return;
    /* The bolt is narrower than the batteries' 25 px, and taller -- 21 rows
     * of ink to their 13: centred the same, a row lower, clear of the arc. */
    static int8_t was = -1;
    if (was != (int8_t)charging) {
        was = (int8_t)charging;
        const int32_t bolt_w = (int32_t)lv_font_get_glyph_width(&lv_font_montserrat_20, 0xF0E7, 0);
        lv_obj_set_pos(s_knob_batt, charging ? CX - bolt_w / 2 : KNOB_BATT_X, KNOB_BATT_Y + (charging ? 1 : 0));
    }
    set_text(s_knob_batt, charging ? LV_SYMBOL_CHARGE : batt_symbol(st->knob_pct));
    set_text_color(s_knob_batt, charging ? C_BATT_OK : batt_colour(st->knob_pct));
}

/* The padlock while locked, at the top of the arc -- left of the knob's own
 * battery when that shows, red for a moment after a refused touch or turn.
 * As the battery, not on a radio's face on the air, nor behind the SSTV
 * viewer. The pill follows the card, the warning and the editors from here. */
static void klock_update(const ui_state_t *st)
{
#if HAS_LOCK
    if (!s_klock_badge) return;
    klock_follow();
    const bool on = s_knob_locked && !s_sv_open && (REFLECTOR_FACE || !st->tx);
    vis(s_klock_badge, on);
    if (!on) return;
    const bool batt = !lv_obj_has_flag(s_knob_batt, LV_OBJ_FLAG_HIDDEN);
    lv_obj_align(s_klock_badge, LV_ALIGN_TOP_MID, batt ? -(BATT_W / 2 + 4 + 11) : 0, KLOCK_BADGE_Y);
    const uint32_t n = s_klock_nudge_at;
    set_text_color(s_klock_badge, n && lv_tick_elaps(n) < KLOCK_NUDGE_MS ? C_DANGER : C_WARN);
#else
    (void)st;
#endif
}

void ui_update(const ui_state_t *st)
{
    if (!st || !s_scr) return;
    if (!lvgl_port_lock(20)) return;      /* never block the caller */
    s_last = *st;                         /* editors open on the live value */
    /* Held to transmit, and the link gone (or the radio a receiver now): the
     * over ends here. Back, the link keys nothing until a new press. */
    if ((!st->link_ok || st->rx_only) && (s_hold_arm || s_hold_down || s_hold_up))
        hold_end_now(st->link_ok ? "the radio a receiver" : "the link gone");
    if (s_edit_auto && lv_tick_elaps(s_edit_turned) >= VOL_PANEL_MS) edit_close();

    /* No countdown: after ten seconds, a turn of the knob, or the radio
     * keying up, the question simply goes away and the answer is no -- but
     * to a question the knob answers (ui_ask_turn), a turn is the yes. */
    if (s_asking && (s_ask_knob || st->tx ||
                     lv_tick_elaps(s_ask_since) >= ASK_MS)) {
        lv_obj_add_flag(s_ask_panel, LV_OBJ_FLAG_HIDDEN);
        s_asking = false;
        s_ask_answer = s_ask_turn && s_ask_knob && !st->tx ? 1 : -1;
    }

    /* The switches' lights follow the radio, but not for a moment after a
     * tap: the radio has not heard it yet. */
    if (s_edit == ED_MENU && menu_lit(st) != s_menu_lit &&
        (!s_menu_tapped || lv_tick_elaps(s_menu_tapped) > 1500)) {
        s_menu_lit = menu_lit(st);
        edit_render();
    }

    /* The antenna editor follows the radio until the knob turns it: opened
     * straight after a change of receiver, it shows the last one's at first. */
    if (s_edit == ED_ANT && !s_edit_moved && st->have_ant && ant_index(st) != s_edit_idx) {
        s_edit_idx = ant_index(st);
        edit_render();
    }
    if (s_edit == ED_TXANT && !s_edit_moved && st->have_tx_ant && st->tx_ant != s_edit_idx) {
        s_edit_idx = st->tx_ant;
        edit_render();
    }

    /* VOLUME's editor follows a VOLUME set elsewhere: the page, or a
     * Bluetooth speaker's own buttons. */
    if (s_edit == ED_VOL && s_vol_drawn != s_volume) edit_render();

#if PHONE_FACE
    /* A call -- in, out from the page, up -- closes the history first: an
     * editor, it would keep the face, the slab's ANSWER, from being drawn. */
    if (s_edit == ED_CALLS && st->call >= 1 && st->call <= 3) edit_close();
#endif
    /* The receiver's gallery shrinks as pictures age out: a viewer left on one
     * past its end would wait for it for good. The last one there is, then;
     * none left, the dial is back. So it is once the gallery is gone with
     * its receiver -- the next in the list taken, which may have none: the
     * last one's picture is not left up. */
    if (s_sv_open && st->n_sstv < 0) sv_close();
    if (s_sv_open && st->n_sstv >= 0 && s_sv_idx >= st->n_sstv) {
        if (st->n_sstv > 0) {
            s_sv_idx = st->n_sstv - 1;
            sv_title();
        } else {
            sv_close();
        }
    }
    /* The knob's own battery, an editor up or not: it is clear of every
     * panel, and goes or comes the moment the knob is plugged in or pulled
     * out -- on the setup firmware the list of firmwares is up for minutes.
     * Not behind the SSTV viewer, which covers it. */
    if (!s_sv_open) knob_batt_show(st);
    klock_update(st);
#if EPI_FACE
    beam_update(st);
#endif
#if RADAR_FACE
    radar_update(st);
#endif
    /* While an editor is open its panel owns the screen; leave the rest of the
     * face alone so the value the operator is choosing does not jitter -- nor,
     * behind the SSTV viewer, redraw a picture from PSRAM for a moving meter.
     * Not under the dial's own VOLUME panel: a tap goes straight through it
     * to the slab, which must say what that tap does now. */
    if ((s_edit != ED_NONE && !s_edit_auto) || s_sv_open) { lvgl_port_unlock(); return; }

    /* The address card times out on its own: it covers the frequency, and an
     * operator who walked away should come back to a working dial. Not under
     * a finger holding on towards the firmware picker. */
    if (s_netinfo_until && lv_tick_get() > s_netinfo_until && !s_press_picker) {
        lv_obj_add_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN);
        s_netinfo_until = 0;
        klock_follow();
    }

    int64_t f = st->freq_hz < 0 ? 0 : st->freq_hz;

    /* Memory mode swaps the frequency readout for the channel -- and a
     * reflector never has one. */
    const bool mem = REFLECTOR_FACE || st->mem_state != UI_MEM_OFF;
    if (mem != s_mem_face) {
        s_mem_face = mem;
        lv_obj_t *vfo[N_DIG + 3];
        for (int i = 0; i < N_DIG; i++) vfo[i] = s_dig[i];
        vfo[N_DIG] = s_sep[0]; vfo[N_DIG + 1] = s_sep[1]; vfo[N_DIG + 2] = s_underline;
        for (int i = 0; i < N_DIG + 3; i++) {
            if (mem) lv_obj_add_flag(vfo[i], LV_OBJ_FLAG_HIDDEN);
            else     lv_obj_remove_flag(vfo[i], LV_OBJ_FLAG_HIDDEN);
        }
        if (mem) {
            lv_obj_remove_flag(s_mem_big, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_mem_small, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_mem_big, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_mem_small, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (mem) {
        char big[40], small[80];
#if PHONE_FACE
        /* Who: in a call -- out, ringing in, or up -- the other end by name,
         * the favourites' or the caller's own, by number where it has none;
         * how a call ended; at rest, the favourite chosen. No favourite
         * while a call is on. Our own number under it. */
        if (st->call >= 1 && st->call <= 3) snprintf(big, sizeof big, "%s", st->peer[0] ? st->peer : st->peer_num);
        else if (st->call == 4)             upper_into(big, sizeof big, st->call_why[0] ? st->call_why : "call ended");
        else if (st->n_fav)                 snprintf(big, sizeof big, "%s", st->tg_name);
        else                                snprintf(big, sizeof big, "NO FAVOURITES");
        snprintf(small, sizeof small, "%s", st->server);
#elif REFLECTOR_FACE
        /* The talkgroup's name, as the reflector's portal gives it, and the
         * reflector under it. */
        if (st->tg_name[0])  snprintf(big, sizeof big, "%s", st->tg_name);
        else if (st->tg)     snprintf(big, sizeof big, "TG %lu", (unsigned long)st->tg);
        else                 snprintf(big, sizeof big, TC_FACE ? "NO REPEATERS" : "MONITOR");
        snprintf(small, sizeof small, "%s", st->server);
#else
        mem_texts(st, big, sizeof big, small, sizeof small);
#endif
#if PHONE_FACE
        /* In a call the name stays put: one too wide at 28 px is set at 20,
         * on two lines if it must -- a name is at most 31 characters -- and
         * ends in dots past those. Going round in a loop it redrew its line
         * forty times a second, all call long. At rest a favourite's name
         * still goes round, as a talkgroup's does. Compared with what was set,
         * not with the label: dots are written into the label's own text. */
        {
            static char   shown[40];
            static int8_t fit = -1;          /* 0 at rest, 1 a call at 28, 2 at 20 */
            const bool in_call = st->call >= 1 && st->call <= 3;
            const int8_t want = !in_call ? 0
                : lv_text_get_width(big, (uint32_t)strlen(big), &lv_font_montserrat_28, 0) > 300 ? 2 : 1;
            if (want != fit) {
                fit = want;
                lv_obj_set_style_text_font(s_mem_big, want == 2 ? &lv_font_montserrat_20
                                                                : &lv_font_montserrat_28, 0);
                lv_label_set_long_mode(s_mem_big, want ? LV_LABEL_LONG_DOT
                                                       : LV_LABEL_LONG_SCROLL_CIRCULAR);
                lv_obj_set_style_max_height(s_mem_big, want == 2
                    ? 2 * lv_font_get_line_height(&lv_font_montserrat_20) : LV_COORD_MAX, 0);
                shown[0] = 0;
            }
            if (strcmp(shown, big)) {
                strlcpy(shown, big, sizeof shown);
                lv_label_set_text(s_mem_big, big);
            }
        }
#else
        set_text(s_mem_big, big);
#endif
        set_text(s_mem_small, small);
        set_text_color(s_mem_big, st->tx ? C_TX_TEXT : C_TEXT);
    }

    /* Across 1 GHz the digits move over, the step staying where it was --
     * 10 Hz, which has no digit up there, becoming 100 Hz -- and across 10 GHz
     * (the icom firmware's IC-905, a FlexRadio's transverter) they close up
     * round the "10". */
#if VFO_RADIO_ICOM || VFO_RADIO_MULTIFLEX
    const uint8_t lay = f >= 10000000000LL ? 2 : f >= 1000000000LL ? 1 : 0;
#else
    const uint8_t lay = f >= 1000000000LL ? 1 : 0;
#endif
    if (lay != s_lay && !mem) {
        int step = dig_steps()[s_active_dig];
        dig_place(lay);
        if (lay && step < 100) { s_step_req = step = 100; s_step_tap = false; }
        int at = -1;
        for (int i = N_DIG - 1; i >= 0; i--)
            if (dig_steps()[i] == step) { at = i; break; }
        /* 1 GHz, back under it: the 100 MHz digit, the biggest there. */
        if (at < 0) { s_step_req = dig_steps()[at = 0]; s_step_tap = false; }
        s_active_dig = at;
    }
#if NET_PROV_CHAN_STEP
    /* A step the knob took by itself -- a channel's, in FM or AM from 27 MHz,
     * and the one from before out of it (app_main.c, GitHub #34) --
     * underlined at the digit of its decade: 12.5 kHz at the 10 kHz one. Only
     * as it changes, so a tap's digit is never undone while its request is
     * on its way. */
    {
        static int32_t seen;
        if (st->step_hz != seen && st->step_hz > 0 && !mem) {
            seen = st->step_hz;
            int at = N_DIG - 1;
            for (int i = 0; i < N_DIG; i++)
                if (dig_steps()[i] <= st->step_hz) { at = i; break; }
            s_active_dig = at;
        }
    }
#endif
    int mhz = (int)(f / 1000000);
    int khz = (int)((f / 1000) % 1000);
    int hz  = (int)((f % 1000) / 10);
    int d[N_DIG] = {
        (mhz / 100) % 10, (mhz / 10) % 10, mhz % 10,
        (khz / 100) % 10, (khz / 10) % 10, khz % 10,
        (hz / 10) % 10,   hz % 10,
    };
    int lead = (mhz >= 100) ? 0 : (mhz >= 10) ? 1 : 2;
    if (s_lay) {
        const int dd[N_DIG] = {
            (mhz / 1000) % (s_lay == 2 ? 100 : 10),        /* from 10 GHz: "10" */
            (mhz / 100) % 10, (mhz / 10) % 10, mhz % 10,
            (khz / 100) % 10,  (khz / 10) % 10,  khz % 10,        hz / 10,
        };
        memcpy(d, dd, sizeof d);
        lead = 0;
    }

    for (int i = 0; i < N_DIG && !mem; i++) {
        char b[3] = { (char)('0' + d[i] % 10), 0, 0 };
        if (d[i] >= 10) { b[0] = (char)('0' + d[i] / 10); b[1] = (char)('0' + d[i] % 10); }
        const char *txt = (i < lead) ? "" : b;
        if (strcmp(lv_label_get_text(s_dig[i]), txt) != 0)
            lv_label_set_text(s_dig[i], txt);
        /* Under a kHz step the digits below it roll to the grid; from a MHz
         * step up they stay (vfo_tune.h). */
        const bool rolls = i > s_active_dig && dig_steps()[s_active_dig] < 1000000;
        lv_color_t c = (i == s_active_dig) ? C_ACCENT_HI
                     : rolls               ? C_TEXT2     /* these will roll */
                                           : C_TEXT;
        set_text_color(s_dig[i], st->tx ? C_TX_TEXT : c);
    }
    if (s_underline_dig != s_active_dig) {
        s_underline_dig = s_active_dig;
        lv_obj_align(s_underline, LV_ALIGN_CENTER,
                     s_dig_x[s_active_dig] - CX, 204 - CY);
    }

    char tb[24];
#if PHONE_FACE
    /* The number where the talkgroup is -- the favourite's at rest, the
     * other end's in a call, its name in the middle -- and the registration
     * where the step is. */
    set_text(s_band, "");
    set_text(s_filt, "");
    {
        const char *row = st->call == 0 ? st->fav_num : st->peer_num;
        set_text(s_mode, row[0] ? row : "--");
        set_text_color(s_mode, C_ACCENT);
    }
    set_text(s_step_lbl, st->link_ok ? "connected" : st->connecting ? "connecting"
                                                                  : "disconnected");
    set_text_color(s_step_lbl, st->link_ok ? C_GREEN : st->connecting ? C_WARN : C_DANGER);
    /* The knob's own microphone, live or struck through. A headset's is the
     * headset's to mute: greyed while one is in use, unless the headset has
     * its own muted -- then struck through in red too. */
    {
        const bool hs = st->headset, off = hs ? st->headset_muted : st->muted;
        set_text(s_mute_icon, off ? SYM_MIC_OFF : SYM_MIC);
        set_text_color(s_mute_icon, off ? C_DANGER : hs ? C_DISABLED : C_LABEL);
    }
    (void)tb;
#elif REFLECTOR_FACE
    /* The talkgroup where band, mode and filter are, and the link where the
     * step is. */
    set_text(s_band, "");
    set_text(s_filt, "");
    if (st->tg) snprintf(tb, sizeof tb, "TG %lu", (unsigned long)st->tg);
    else        snprintf(tb, sizeof tb, "TG --");
    set_text(s_mode, tb);
    set_text_color(s_mode, C_ACCENT);
    /* TailChaser's says which repeater: its role, its place on the dial. */
    set_text(s_step_lbl, TC_FACE && st->where[0] ? st->where
                         : st->link_ok ? "connected" : st->connecting ? "connecting" : "disconnected");
    set_text_color(s_step_lbl, st->link_ok ? C_GREEN : st->connecting ? C_WARN : C_DANGER);
#if TC_FACE
    /* The blocks: green open, red blocked, grey while the repeater is not
     * being read. */
    set_text_color(s_lock_icon, !st->link_ok ? C_DISABLED : st->tg_locked ? C_DANGER : C_GREEN);
    set_text_color(s_mute_icon, !st->link_ok ? C_DISABLED : st->muted ? C_DANGER : C_GREEN);
#else
    set_text(s_lock_icon, st->tg_locked ? SYM_LOCK : SYM_UNLOCK);
    set_text_color(s_lock_icon, st->tg_locked ? C_WARN : C_LABEL);
    set_text(s_mute_icon, st->muted ? SYM_MUTED : SYM_SOUND);
    set_text_color(s_mute_icon, st->muted ? C_DANGER : C_LABEL);
#endif
#else
    if (mem && (st->mem_band || st->mem_all)) {
        /* The IC-9700's group is its band; a FlexRadio's memories have none. */
        set_text(s_band, band_of(f));
    } else if (mem) {
        char g[8];
        snprintf(g, sizeof g, "G%02u", (unsigned)st->mem_group);
        set_text(s_band, g);
    } else if (st->n_rx > 1 && st->rx) {
        /* The second receiver, which only listens: marked, since the band is
         * where the eye goes to see what the dial is on. */
        snprintf(tb, sizeof tb, "SUB %s", band_of(f));
        set_text(s_band, tb);
    } else {
#if OWN_BANDS
        /* The receiver's band, by its own name, fitted to its place; the
         * dial stays on it. */
        const char *bn = st->band_name[0] ? st->band_name : "--";
        if (strcmp(s_band_shown, bn)) {
            strlcpy(s_band_shown, bn, sizeof s_band_shown);
            fit_text(s_band, bn, &lv_font_montserrat_20, OWRX_BAND_ROOM);
        }
#elif XBANDS
        /* On a transverter, its name, as SmartSDR shows it; else the band. */
        set_text(s_band, st->band_name[0] ? st->band_name : band_of(f));
#else
        set_text(s_band, band_of(f));
#endif
    }
    if (st->mode) {
        char up[8];
        upcase(st->mode, up, sizeof up);
        set_text(s_mode, up);
    }
    if (st->filter_no) snprintf(tb, sizeof tb, "FIL%u", (unsigned)st->filter_no);
    else               snprintf(tb, sizeof tb, "%ld", (long)(st->filt_hi - st->filt_lo));
    set_text(s_filt, tb);
    set_text(s_step_lbl, mem ? "MEM" : step_name(st->step_hz));
#endif

    /* Greyed out while the radio has not said -- which for AetherSDR's RF
     * gain is always: its TCI carries none. */
    if (UBER_FACE) {
        /* The SNR, in UberSDR's colours for it: red at 0 dB, green from 15. */
        if (st->have_snr) {
            snprintf(tb, sizeof tb, "%d dB", (int)lroundf(st->snr_db));
            float f = st->snr_db / 15.0f;
            if (f < 0.0f) f = 0.0f;
            if (f > 1.0f) f = 1.0f;
            set_text(s_agc_val, tb);
            set_text_color(s_agc_val, lv_color_hsv_to_rgb((uint16_t)(f * 120.0f), 85, 96));
        } else {
            set_text(s_agc_val, "--");
            set_text_color(s_agc_val, C_DISABLED);
        }
    } else if (OWRX_FACE) {
        /* Everyone listening, the knob with them: a band change moves them
         * all. */
        if (st->users >= 0) snprintf(tb, sizeof tb, "%d", (int)st->users);
        set_text(s_agc_val, st->users >= 0 && st->link_ok ? tb : "--");
        set_text_color(s_agc_val, st->users >= 0 && st->link_ok ? C_TEXT2 : C_DISABLED);
    } else {
        upcase(st->agc, tb, 8);
        set_text(s_agc_val, tb[0] ? tb : "--");
        set_text_color(s_agc_val, tb[0] ? C_TEXT2 : C_DISABLED);
    }
#if OWRX_FACE
    /* Its squelch, in its dB: OPEN, or where on the meter it shuts. */
    if (st->squelch_pct) snprintf(tb, sizeof tb, "%d dB", (int)st->sq_db);
    set_text(s_gain_val, st->squelch_pct ? tb : "OPEN");
    set_text_color(s_gain_val, st->squelch_pct ? C_TEXT2 : C_LABEL);
    set_text_color(s_gain_cap, C_LABEL);
#elif WSDR_FACE
    /* The site's own squelch: on, or open. */
    set_text(s_gain_val, st->squelch_pct ? "ON" : "OPEN");
    set_text_color(s_gain_val, st->squelch_pct ? C_TEXT2 : C_LABEL);
    set_text_color(s_gain_cap, C_LABEL);
#else
    if (st->have_gain) gain_label(st, st->gain, tb, sizeof tb);
    set_text(s_gain_val, st->have_gain ? tb : "--");
    set_text_color(s_gain_val, st->have_gain ? C_TEXT2 : C_DISABLED);
    set_text_color(s_gain_cap, st->have_gain ? C_LABEL : C_DISABLED);
#endif

    /* RIT is always shown so it is always tappable, but greyed at zero: RIT
     * silently non-zero is a classic way to lose a QSO, so when it IS set it
     * has to stand out. */
    if (REFLECTOR_FACE || RX_FACE) {
        /* no RIT */
    } else if (st->rit_hz) {
        snprintf(tb, sizeof tb, "RIT %+ld", (long)st->rit_hz);
        set_text(s_rit, tb);
        set_text_color(s_rit, C_WARN);
    } else {
        set_text(s_rit, "RIT 0");
        set_text_color(s_rit, C_DISABLED);
    }

    /* A receiver radio (the IC-R8600) has no RIT and no microphone either:
     * the step and the volume share the row, as on a receiver's face. */
    static bool rx_row;
    if (!RX_FACE && !REFLECTOR_FACE && st->rx_only != rx_row) {
        rx_row = st->rx_only;
        vis(s_rit, !rx_row);
        vis(s_mic, !rx_row);
        lv_obj_align(s_step_lbl, LV_ALIGN_CENTER, rx_row ? -56 : -98, 220 - CY);
        lv_obj_align(s_vol, LV_ALIGN_CENTER, rx_row ? 56 : 42, 222 - CY);
    }
    /* ...nor has the IC-905: its RIT strip goes, the row left as it is. */
    if (!RX_FACE && !REFLECTOR_FACE && !rx_row) vis(s_rit, !st->no_rit);
    snprintf(tb, sizeof tb, LV_SYMBOL_VOLUME_MID " %u", (unsigned)s_volume);
    set_text(s_vol, tb);
    snprintf(tb, sizeof tb, SYM_MIC " %u", (unsigned)s_micgain);
    set_text(s_mic, tb);
#if TC_FACE
    {
        const bool m = lv_tick_elaps(s_spk_tapped) < SPK_SHOW_MS ? s_spk_want : st->spk_muted;
        set_text(s_tc_spk, m ? SYM_MUTED : SYM_SOUND);
        set_text_color(s_tc_spk, m ? C_DANGER : C_TEXT2);
    }
#endif

    if (st->warn && st->warn[0] && !s_asking && s_edit == ED_NONE) {
        if (strcmp(lv_label_get_text(s_warn), st->warn) != 0) {
            lv_label_set_text(s_warn, st->warn);
            lv_obj_align(s_warn, LV_ALIGN_TOP_MID, 0, 8);
        }
        /* The radio it is about, where the client names one: a line more,
         * the panel taller by it. */
        const bool named = st->warn_name[0];
        set_text_cut(s_warn_name, s_warn_name_shown, sizeof s_warn_name_shown, st->warn_name);
        if (named != !lv_obj_has_flag(s_warn_name, LV_OBJ_FLAG_HIDDEN)) {
            vis(s_warn_name, named);
            lv_obj_set_height(s_warn_panel, named ? WARN_H_NAMED : WARN_H);
        }
        if (strcmp(lv_label_get_text(s_warn_net), s_netinfo_text) != 0) {
            lv_label_set_text(s_warn_net, s_netinfo_text);
            lv_obj_align(s_warn_net, LV_ALIGN_BOTTOM_MID, 0, -8);
        }
        if (lv_obj_has_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_remove_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_warn_panel);
        }
        /* The address card and the warning would otherwise stack. */
        if (s_netinfo) lv_obj_add_flag(s_netinfo, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_warn_panel, LV_OBJ_FLAG_HIDDEN);
    }

    /* The bar follows the signal; the peak LED hangs a second above it and
     * then falls away at 30 dB/s -- about five S-units a second. The readouts
     * give the peak: in SSB that is the figure worth reading. */
#if PHONE_FACE
    /* The telephone's arc is two meters: theirs, ours. Outside a call both
     * fall to rest, whatever the last frame left behind. */
    const bool live = st->call == 3 && s_meters_on;
    vu_set(&s_vu[0], live ? st->rx_level_db : -90.0f);
    vu_set(&s_vu[1], live ? st->tx_mic_dbm : -90.0f);
#else
#if TC_FACE
    /* The receiver's signal, always: the repeater's transmitter keyed is not
     * the knob's microphone. No signal is S0 itself, not the bar's tail
     * creeping towards it -- else a sliver and the peak stay lit there. */
    release(&s_meter_disp, st->smeter_dbm);
    if (s_meter_disp < -126.5f) s_meter_disp = -127.0f;
#elif REFLECTOR_FACE
    /* The whole arc is the audio: what is heard in receive, the microphone in
     * transmit. */
    release(&s_meter_disp, st->tx ? st->tx_mic_dbm : st->rx_level_db);
#else
#if OWRX_FACE
    /* The receiver's own scale, where it has said one. */
    if (st->meter_hi - st->meter_lo >= 10.0f) {
        s_m_lo = st->meter_lo;
        s_m_hi = st->meter_hi;
    }
#endif
    release(&s_meter_disp, st->smeter_dbm);
#endif
    const float sig_pk = peak_hold(&s_sig_pk, s_meter_disp, 30.0f);
#if NAMED_RX
    /* The bar and the red peak mark, written -- and redrawn -- only where
     * they moved, a whole degree at a time (vu_band.c). It never transmits. */
    vu_band_set(&s_rx_band, smeter_frac(s_meter_disp), smeter_frac(sig_pk), rx_zone_of(sig_pk));
#else
    if (!st->tx || REFLECTOR_FACE)
        led_set(&s_sig_led, smeter_frac(sig_pk), rx_zone_of(sig_pk));

    float frac = smeter_frac(s_meter_disp);
    lv_arc_set_value(s_meter, (int)(frac * 1000));
    /* Each band fills only across its own span: full once the signal is past
     * its top, empty until the signal reaches its bottom. */
    for (size_t z = 0; z < RX_ZONES; z++) {
        float lo = RXZONES[z].from, hi = RXZONES[z].to;
        float f = (s_meter_disp - lo) / (hi - lo);
        if (f < 0.0f) f = 0.0f;
        if (f > 1.0f) f = 1.0f;
        int16_t v = (int16_t)(f * 1000.0f);
        /* Only write what changed. An arc's bounding box is the whole screen,
         * so a redundant set on sixteen of them would invalidate the display
         * sixteen times a frame for nothing. In practice one segment moves. */
        if (v == s_rx_val[z]) continue;
        s_rx_val[z] = v;
        lv_arc_set_value(s_rx_zone[z], v);
    }
#endif /* NAMED_RX: the S-meter in one object */
#if TC_FACE
    /* The voice the repeater transmits, as played: the thin line, its peak
     * held a second and falling at 30 dB/s, as the web SDRs' is. */
    {
        static float   s_vo_disp = -120.0f;
        static peak_t  s_vo_pk = { .v = -120.0f };
        static int16_t s_vo_val = -1;
        release(&s_vo_disp, st->rx_level_db);
        const float pk = peak_hold(&s_vo_pk, s_vo_disp, 30.0f);
        led_set(&s_sdr_led, pk > -60.0f ? voice_frac(pk) : 0.0f, 0);
        const int16_t v = (int16_t)(voice_frac(s_vo_disp) * 1000.0f);
        if (v != s_vo_val) {                /* only what changed: see s_rx_val */
            s_vo_val = v;
            lv_arc_set_value(s_sdr_arc, v);
        }
    }
#endif
#endif /* PHONE_FACE: the whole arc */
#if PHONE_FACE
    /* The call's time under the arc, and what it is doing. */
    {
        char a[16], b[40] = "";
        const unsigned secs = (unsigned)(st->call_ms / 1000u);
        lv_color_t ca = C_TEXT, cb = C_LABEL;
        switch (st->call) {
        case 3:  snprintf(a, sizeof a, "%02u:%02u", secs / 60u, secs % 60u);
                 snprintf(b, sizeof b, st->call_hd ? "HD call" : "in call");    /* who: the middle */
                 cb = C_GREEN; break;
        case 2:  snprintf(a, sizeof a, "RINGING");
                 snprintf(b, sizeof b, "incoming call"); ca = cb = C_GREEN; break;
        case 1:  snprintf(a, sizeof a, "%s", strcmp(st->call_why, "ringing") ? "CALLING" : "RINGING");
                 snprintf(b, sizeof b, "%us", secs); cb = C_WARN; break;
        case 4:  snprintf(a, sizeof a, "ENDED");
                 snprintf(b, sizeof b, "%s", st->call_why); ca = C_LABEL; break;
        default: snprintf(a, sizeof a, "--");
                 if (st->n_missed) {
                     snprintf(b, sizeof b, "%u missed", (unsigned)st->n_missed);
                     cb = C_DANGER;
                 } else if (st->n_fav) {
                     snprintf(b, sizeof b, "%u favourites", (unsigned)st->n_fav);
                 }
                 ca = C_LABEL; break;
        }
        set_text(s_srd, a);
        set_text(s_dbm, b);
        set_text_color(s_srd, ca);
        set_text_color(s_dbm, cb);
    }
#elif REFLECTOR_FACE
    /* Who is talking, where the S-units are: now, or dimmed, the last one. */
    {
        char who[40];
        const unsigned secs = (unsigned)(st->talker_ms / 1000u);
        if (st->tx && TC_FACE) {
            /* The repeater on the air: who it repeats, and why it is keyed. */
            set_text(s_srd, st->talker[0] ? st->talker : "ON AIR");
            set_text(s_dbm, st->talker_info);
            set_text_color(s_srd, C_TX_TEXT);
            set_text_color(s_dbm, C_TX_TEXT);
        } else if (st->tx) {
            snprintf(who, sizeof who, "%d dB", (int)sig_pk);
            set_text(s_srd, who);
            set_text(s_dbm, "microphone");
            set_text_color(s_srd, C_TX_TEXT);
            set_text_color(s_dbm, C_TX_TEXT);
        } else if (st->talker[0]) {
            set_text(s_srd, st->talker);
            if (st->talker_info[0]) snprintf(who, sizeof who, "%s", st->talker_info);
            else                    snprintf(who, sizeof who, "%us", secs);
            set_text(s_dbm, who);
            set_text_color(s_srd, C_TEXT);
            set_text_color(s_dbm, C_GREEN);
        } else if (st->last_talker[0]) {
            set_text(s_srd, st->last_talker);
            if (secs < 60) snprintf(who, sizeof who, "%us ago", secs);
            else           snprintf(who, sizeof who, "%um ago", secs / 60u);
            set_text(s_dbm, who);
            set_text_color(s_srd, C_LABEL);
            set_text_color(s_dbm, C_LABEL);
        } else {
            set_text(s_srd, "--");
            set_text(s_dbm, "");
            set_text_color(s_srd, C_LABEL);
        }
    }
#else
    char sbuf[16];                      /* "S9+%d", whatever the int */
#if OWRX_FACE
    /* Its own dB, as its page says it, a tenth at a time. */
    if (st->link_ok) snprintf(sbuf, sizeof sbuf, "%.1f dB", (double)s_meter_disp);
    else             snprintf(sbuf, sizeof sbuf, "-- dB");
#else
    smeter_text(sig_pk, sbuf, sizeof sbuf);
#endif
#if VFO_HAS_SDR
    /* A web SDR playing beside the radio: its S-meter, the thin blue line
     * outside the radio's, and its reading where the dBm is -- in blue, which
     * says whose it is. Not in transmit, when the SDR is silent. */
    static float   s_sdr_disp = -127.0f;
    static peak_t  s_sdr_pk = { .v = -127.0f };
    static int16_t s_sdr_val;
    const bool sdr_on = st->rxsrc >= 0 && st->sdr_streaming && !st->tx;
    if (sdr_on == lv_obj_has_flag(s_sdr_arc, LV_OBJ_FLAG_HIDDEN)) {
        if (sdr_on) lv_obj_remove_flag(s_sdr_arc, LV_OBJ_FLAG_HIDDEN);
        else        lv_obj_add_flag(s_sdr_arc, LV_OBJ_FLAG_HIDDEN);
        led_set(&s_sdr_led, 0.0f, -1);
        led_show(&s_sdr_led, sdr_on);
    }
    float sdr_pk = -127.0f;
    if (sdr_on) {
        release(&s_sdr_disp, st->sdr_dbm);
        /* Its peak held a second above the line, then falling at 30 dB/s
         * to meet it, as the radio's does. */
        sdr_pk = peak_hold(&s_sdr_pk, s_sdr_disp, 30.0f);
        led_set(&s_sdr_led, smeter_frac(sdr_pk), 0);
        const int16_t v = (int16_t)(smeter_frac(s_sdr_disp) * 1000.0f);
        if (v != s_sdr_val) {               /* only what changed: see s_rx_val */
            s_sdr_val = v;
            lv_arc_set_value(s_sdr_arc, v);
        }
    } else {
        s_sdr_disp = -127.0f;
        peak_reset(&s_sdr_pk, -127.0f);
    }
#endif
    if (!st->tx) {
        set_text(s_srd, sbuf);
#if VFO_HAS_SDR
        if (st->rxsrc >= 0) {
            /* Playing, its S-units; on its way, dots; not to be had, why. */
            if (sdr_on)                smeter_text(sdr_pk, tb, sizeof tb);
            else if (st->sdr_trouble)  snprintf(tb, sizeof tb, "%s", st->sdr_note);
            else                       snprintf(tb, sizeof tb, "...");
            set_text(s_dbm, tb);
            set_text_color(s_dbm, sdr_on ? C_SDR : st->sdr_trouble ? C_WARN : C_LABEL);
        } else
#endif
        {
            /* An UberSDR's level is its own, in dB below full scale. A
             * Kiwi's ADC overloaded, this last second: OV after it, the
             * reading in red, as the receivers' page marks it. */
            const bool ov = KIWI_FACE && st->ovl;
            snprintf(tb, sizeof tb, UBER_FACE ? "%d dBFS" : ov ? "%d dBm  OV" : "%d dBm", (int)sig_pk);
            /* An OpenWebRX's dB is the readout above: nothing under it. */
            if (OWRX_FACE) tb[0] = 0;
            set_text(s_dbm, tb);
            set_text_color(s_dbm, ov ? C_DANGER : C_LABEL);
        }
    }
    set_text_color(s_srd, st->tx ? C_TX_TEXT : C_TEXT);
#endif

    if (st->tx && !REFLECTOR_FACE) {
        /* Each over starts from nothing rather than from the last one's
         * held peaks. */
        if (!s_was_tx) {
            s_mic_bar = MIC_DB_MIN - 60.0f;
            s_pwr_bar = 0.0f;
            s_swr_bar = 1.0f;
            peak_reset(&s_mic_pk, MIC_DB_MIN);
            peak_reset(&s_pwr_pk, 0.0f);
            peak_reset(&s_swr_pk, 1.0f);
        }

        /* MIC: the radio's mic level as AetherSDR reports it -- the value its
         * Level gauge draws as the bar -- on that gauge's scale. At rest it
         * sits around -95, off the bottom. Peak LED falls at 20 dB/s. */
        const float mv     = release(&s_mic_bar, st->tx_mic_dbm);
        const float mic_pk = peak_hold(&s_mic_pk, mv, 20.0f);
        led_set(&s_mic_led, mic_frac(mic_pk), mic_zone_of(mic_pk));
        for (size_t z = 0; z < MIC_ZONES; z++) {
            float lo = MIC_ZONE[z].from, hi = MIC_ZONE[z].to;
            float f = (mv <= lo) ? 0.0f : (mv >= hi) ? 1.0f : (mv - lo) / (hi - lo);
            lv_arc_set_value(s_mic_zone[z], (int)(f * 1000));
        }

        /* POWER: auto-ranged onto a sensible ladder rather than a continuous
         * scale, so the full-scale figure is always a number an operator
         * recognises. Holds the highest range reached and decays out of it,
         * otherwise the scale would jump about mid-over. */
        float pw = st->tx_peak_w;
        if (pw > s_pwr_peak) s_pwr_peak = pw;
        else                 s_pwr_peak *= 0.997f;     /* decay out of a range */
        int r = PWR_RANGES - 1;
        for (int i = 0; i < PWR_RANGES; i++) {
            if (s_pwr_peak <= PWR[i].fs) { r = i; break; }
        }
        pwr_set_range(r);
        float fs = PWR[r].fs;
        /* The peak LED falls at half the range per second, and the readout
         * gives the peak: in SSB that is the power of the last words, the
         * figure that means something. */
        const float pw_bar  = release(&s_pwr_bar, pw);
        const float pw_held = peak_hold(&s_pwr_pk, pw_bar, 0.5f * fs);
        float pf = fs > 0 ? pw_bar / fs : 0.0f;
        if (pf < 0) pf = 0;
        if (pf > 1) pf = 1;
        /* One colour, the logo's gold. It used to turn amber above 90% of the
         * range, which beside gold would be no signal at all -- and the range
         * steps up by itself once the power passes full scale. */
        lv_arc_set_value(s_pwr_arc, (int)(pf * 1000));
        const float pk_f = fs > 0 ? pw_held / fs : 0.0f;
        led_set(&s_pwr_led, pk_f, 0);

        /* SWR only counts with real forward power behind it: in a speech
         * pause the radio's figure is noise, and the peak would latch it. The
         * bar follows; the LED and the readout hold the peak, falling at 1.0
         * per second. */
        const float w_bar = release(&s_swr_bar,
                                    st->tx_fwd_w >= 1.0f ? st->tx_swr : 1.0f);
        const float w = peak_hold(&s_swr_pk, w_bar, 1.0f);
        led_set(&s_swr_led, swr_frac(w), swr_zone_of(w));
        for (size_t z = 0; z < SWR_ZONES; z++) {
            float lo = ZONES[z].from, hi = ZONES[z].to;
            float f = (w_bar <= lo) ? 0.0f : (w_bar >= hi) ? 1.0f
                                    : (w_bar - lo) / (hi - lo);
            lv_arc_set_value(s_swr_zone[z], (int)(f * 1000));
        }

        /* The REAL SWR figure, not clamped to the scale. The bar pegs at 3.0
         * because that is where the scale ends, but 11.5 is exactly what an
         * operator needs to see -- it is the difference between a poor match
         * and nothing connected. */
        char b[20];
        fmt1(b, sizeof b, "SWR ", w, "");
        set_text(s_srd, b);
        set_text_color(s_srd, w >= 2.5f ? C_DANGER : w >= 2.0f ? C_WARN : C_TEXT);
        /* Show the full scale alongside the reading. An auto-ranging bar
         * without its scale is misleading: half-deflection could be 50 W or
         * 1250 W. Anywhere on the face is too crowded for a separate caption,
         * so it goes here. */
        /* PWR 1.4kW below a kilowatt boundary, PWR 850W above it -- whichever
         * reads more naturally, with the auto-range's full scale alongside so
         * the bar is never ambiguous. */
        char pb[28];
        if (pw_held >= 1000.0f) {
            char t[16];
            fmt1(t, sizeof t, "", pw_held / 1000.0f, "kW");
            snprintf(pb, sizeof pb, "PWR %s / %dW", t, (int)fs);
        } else {
            snprintf(pb, sizeof pb, "PWR %dW / %dW",
                     (int)(pw_held + 0.5f), (int)fs);
        }
        set_text(s_dbm, pb);
        /* C_LABEL is dark grey, which all but vanishes against the amber TX
         * background -- which is why these readouts could not be found. */
        set_text_color(s_dbm, C_TX_TEXT);
    }

    if (st->tx != s_was_tx) {
        s_was_tx = st->tx;
        lv_obj_set_style_bg_color(s_scr, st->tx ? C_BG_TX : C_BG, 0);
        /* Swap the meter set wholesale. AGC and gain are receive settings
         * and make way for the transmit readouts, which are wider. A
         * reflector's arc stays the arc: only the colours change. */
        lv_obj_t *aux[] = { s_agc_cap, s_agc_val, s_gain_cap, s_gain_val };
        for (size_t i = 0; i < sizeof aux / sizeof aux[0] && !REFLECTOR_FACE; i++) {
            if (st->tx) lv_obj_add_flag(aux[i], LV_OBJ_FLAG_HIDDEN);
            else        lv_obj_remove_flag(aux[i], LV_OBJ_FLAG_HIDDEN);
        }
        if (REFLECTOR_FACE) {
            /* the arc, the notches and the peak LED stay as they are */
        } else if (st->tx) {
#if NAMED_RX
            vu_band_show(&s_rx_band, false);
#else
            lv_obj_add_flag(s_meter, LV_OBJ_FLAG_HIDDEN);
            for (size_t z = 0; z < RX_ZONES; z++)
                lv_obj_add_flag(s_rx_zone[z], LV_OBJ_FLAG_HIDDEN);
            led_show(&s_sig_led, false);
#endif
            lv_obj_add_flag(s_rx_ticks, LV_OBJ_FLAG_HIDDEN);
            led_show(&s_mic_led, true);
            led_show(&s_pwr_led, true);
            led_show(&s_swr_led, true);
            for (size_t z = 0; z < MIC_ZONES; z++)
                lv_obj_remove_flag(s_mic_zone[z], LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_pwr_arc, LV_OBJ_FLAG_HIDDEN);
            s_pwr_peak = 0.0f;              /* re-range for each over */
            lv_obj_remove_flag(s_tx_ticks, LV_OBJ_FLAG_HIDDEN);
            for (size_t z = 0; z < SWR_ZONES; z++)
                lv_obj_remove_flag(s_swr_zone[z], LV_OBJ_FLAG_HIDDEN);
        } else {
#if NAMED_RX
            vu_band_show(&s_rx_band, true);
#else
            lv_obj_remove_flag(s_meter, LV_OBJ_FLAG_HIDDEN);
            for (size_t z = 0; z < RX_ZONES; z++)
                lv_obj_remove_flag(s_rx_zone[z], LV_OBJ_FLAG_HIDDEN);
            led_show(&s_sig_led, true);
#endif
            lv_obj_remove_flag(s_rx_ticks, LV_OBJ_FLAG_HIDDEN);
            led_show(&s_mic_led, false);
            led_show(&s_pwr_led, false);
            led_show(&s_swr_led, false);
            for (size_t z = 0; z < MIC_ZONES; z++)
                lv_obj_add_flag(s_mic_zone[z], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_pwr_arc, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_tx_ticks, LV_OBJ_FLAG_HIDDEN);
            for (size_t z = 0; z < SWR_ZONES; z++)
                lv_obj_add_flag(s_swr_zone[z], LV_OBJ_FLAG_HIDDEN);
        }
        lv_obj_set_style_arc_color(s_ring, st->tx ? C_TX_RED : C_BG, LV_PART_MAIN);
        if (!PHONE_FACE) vis(s_ring, st->tx);   /* the phone's is ring_anim()'s */
        /* Unmissable: the whole bottom slab goes solid red. With toggle PTT
         * you can walk away from it, so it has to shout. */
        lv_obj_set_style_bg_color(s_ptt, st->tx ? C_TX_RED : C_BG1, 0);
        lv_obj_set_style_text_color(s_ptt_lbl,
            st->tx ? lv_color_white() : C_TEXT2, 0);
    }
    headset_slab(st);
#if RX_FACE
    left_slab(st);
#endif
#if PHONE_FACE
    phone_update(st);
    phone_slab(st);
#else
    if (NAMED_RX) {
        /* The receiver in use, by its name; under it its antenna or its
         * address, and where it is -- or that it is on its way. A tap brings
         * the others. A headset's logo, or a speaker, sits at the slab's
         * right end, level with the name, its battery beside it where it
         * reports one: the name kept clear of them as an UberSDR's spot is,
         * moved aside rather than cut where it can be (call_place()). The
         * name white, said each pass as the spot says its colour. */
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, st->server);
        set_text_color(s_ptt_lbl, C_TEXT);
#if RX_FACE
        call_place();
#endif
        set_text_cut(s_spot_sub, s_spot_sub_shown, sizeof s_spot_sub_shown, st->rx_line2 ? st->rx_line2 : "");
        set_text_cut(s_spot_n, s_spot_n_shown, sizeof s_spot_n_shown, st->rx_line3 ? st->rx_line3 : "");
    } else if (RX_FACE) {
        /* The spot or voice nearest the dial: green while it is heard, bright
         * when the dial is on it, dimmer when it is only a pointer. */
        if (!st->has_spots) {
            set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, "");
            set_text_cut(s_spot_sub, s_spot_sub_shown, sizeof s_spot_sub_shown, "");
            set_text(s_spot_n, "");
        } else if (!s_nspots) {
            set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, "");
            set_text_cut(s_spot_sub, s_spot_sub_shown, sizeof s_spot_sub_shown, "no spots or voices here");
            set_text_color(s_spot_sub, C_LABEL);
            set_text(s_spot_n, "");
        } else {
            int k = 0;
            for (int i = 1; i < s_nspots; i++)
                if (llabs((int64_t)s_spots[i].hz - f) < llabs((int64_t)s_spots[k].hz - f)) k = i;
            const ui_spot_t *sp = &s_spots[k];
            char l1[24], l2[56], l3[24];
            spot_lines(sp, l1, sizeof l1, l2, sizeof l2);
            set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, l1);
            set_text_color(s_ptt_lbl, sp->heard ? C_GREEN : llabs((int64_t)sp->hz - f) < 500 ? C_TEXT : C_TEXT2);
            set_text_cut(s_spot_sub, s_spot_sub_shown, sizeof s_spot_sub_shown, l2);
            set_text_color(s_spot_sub, C_TEXT2);
            snprintf(l3, sizeof l3, "%u on %s", (unsigned)s_nspots, band_of(f));
            set_text(s_spot_n, l3);
        }
#if RX_FACE
        call_place();
#endif
    } else if (TC_FACE) {
        /* The repeater's transmitter: TX while it is keyed -- the slab red
         * with it -- and whether it may be. */
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown,
                     !st->link_ok ? "----" : st->tx ? "TX" : st->muted ? "TX BLOCKED" : "STANDBY");
#if TC_FACE
        set_text_color(s_tc_clock, st->tx ? C_TX_TEXT : C_TEXT2);
#endif
    } else if (st->rx_only)
        /* A receiver: the slab says so, dimmed, and keys nothing. */
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, "RECEIVER");
    else if (st->tx_remote)
        /* Keyed by the desktop, a foot switch or another client. Our trx:false
         * would only touch our own producer handle, so tapping cannot stop it
         * and the caption must not imply otherwise. */
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, "TX  REMOTE");
    else if (st->tx)
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, "TX");
    else
#if VFO_PTT_DRY_RUN
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, st->may_key ? "PTT TEST" : "----");
#else
        set_text_cut(s_ptt_lbl, s_ptt_lbl_shown, sizeof s_ptt_lbl_shown, st->may_key ? "PTT" : "----");
#endif
#endif /* PHONE_FACE */

    lvgl_port_unlock();
}

static void rotate(void)
{
    if (lvgl_port_lock(200)) {
        lv_display_set_rotation(s_disp, ROT[s_rot]);
        lv_obj_invalidate(lv_screen_active());
        lvgl_port_unlock();
    }
}

void ui_cycle_rotation(void)
{
    if (!s_disp) return;
    s_rot = (uint8_t)((s_rot + 1) & 3);
    rotate();
}

void ui_set_turned(bool turned)
{
    s_rot = turned ? 0 : UI_ROT_DEFAULT;
    /* From the configuration page too (its task at priority 3, under the
     * LVGL lock's limit): turned at once, for its owner to see. */
    if (s_disp) rotate();
}

uint8_t ui_rotation(void) { return s_rot; }

/* --- screenshot ------------------------------------------------------------
 * The face rendered again into a buffer of our own, not read back from the
 * panel (which cannot be read) nor from LVGL's pool (a frame is 259 kB; the
 * pool has a few tens). Rendered from the screen object, so it is upright
 * whatever the panel's rotation. All of it in PSRAM: internal RAM is for DMA
 * and the tasks that cannot wait, and a picture can -- the one thing taken
 * from internal RAM is the semaphore that says the render is done. */

static void b64_line(const uint8_t *in, size_t n)
{
    static const char T[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    char out[4 * ((57 + 2) / 3) + 1];
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        const uint32_t v = (uint32_t)in[i] << 16 |
                           (i + 1 < n ? (uint32_t)in[i + 1] << 8 : 0) |
                           (i + 2 < n ? (uint32_t)in[i + 2] : 0);
        out[o++] = T[(v >> 18) & 63];
        out[o++] = T[(v >> 12) & 63];
        out[o++] = i + 1 < n ? T[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < n ? T[v & 63] : '=';
    }
    out[o] = '\0';
    printf("SNAP:%s\n", out);
}

typedef struct {
    lv_draw_buf_t     buf;
    lv_result_t       r;
    SemaphoreHandle_t done;
} snap_job_t;

/* On the LVGL task, from lv_async_call. */
static void snap_job(void *arg)
{
    snap_job_t *job = arg;
    job->r = lv_snapshot_take_to_draw_buf(lv_screen_active(),
                                          LV_COLOR_FORMAT_RGB565, &job->buf);
    xSemaphoreGive(job->done);
}

uint16_t *ui_snapshot(uint32_t *out_w, uint32_t *out_h)
{
    if (!s_disp) return NULL;
    const uint32_t w = BOARD_LCD_H_RES, h = BOARD_LCD_V_RES;
    const uint32_t stride = lv_draw_buf_width_to_stride(w, LV_COLOR_FORMAT_RGB565);
    const uint32_t size = stride * h;
    uint8_t *mem = heap_caps_malloc(size + LV_DRAW_BUF_ALIGN, MALLOC_CAP_SPIRAM);
    if (!mem) {
        ESP_LOGE(TAG, "snapshot: no memory");
        return NULL;
    }

    /* Rendered on the LVGL task, not here. A snapshot draws the whole face,
     * and the tasks that ask for one -- the console, the web server -- have
     * stacks sized for their own work, not for LVGL's renderer; the LVGL task
     * has. The job lives on the heap: if it ever outlasts the wait it is
     * left to finish into memory nobody will free, rather than into a stack
     * frame that has gone. */
    snap_job_t *job = heap_caps_calloc(1, sizeof *job, MALLOC_CAP_SPIRAM);
    if (!job || lv_draw_buf_init(&job->buf, w, h, LV_COLOR_FORMAT_RGB565, stride,
                                 lv_draw_buf_align(mem, LV_COLOR_FORMAT_RGB565),
                                 size) != LV_RESULT_OK ||
        !(job->done = xSemaphoreCreateBinary())) {
        heap_caps_free(job);
        heap_caps_free(mem);
        return NULL;
    }
    job->r = LV_RESULT_INVALID;
    bool queued = false;
    if (lvgl_port_lock(500)) {
        queued = lv_async_call(snap_job, job) == LV_RESULT_OK;
        lvgl_port_unlock();
    }
    if (!queued || xSemaphoreTake(job->done, pdMS_TO_TICKS(3000)) != pdTRUE) {
        ESP_LOGE(TAG, "snapshot %s", queued ? "timed out" : "not queued");
        if (!queued) {
            vSemaphoreDelete(job->done);
            heap_caps_free(job);
            heap_caps_free(mem);
        }
        return NULL;
    }
    const lv_result_t r = job->r;
    const uint8_t *data = job->buf.data;
    vSemaphoreDelete(job->done);
    heap_caps_free(job);
    if (r != LV_RESULT_OK) {
        heap_caps_free(mem);
        ESP_LOGE(TAG, "snapshot failed");
        return NULL;
    }
    /* Close up the rows to the start of the allocation, so the caller gets
     * plain w*h pixels and one pointer to free. Forward is safe: each row
     * moves towards the start, never past a row not yet moved. */
    for (uint32_t y = 0; y < h; y++)
        memmove(mem + y * w * 2, data + y * stride, w * 2);
    *out_w = w;
    *out_h = h;
    return (uint16_t *)mem;
}

esp_err_t ui_screenshot(void)
{
    uint32_t w, h;
    uint16_t *px = ui_snapshot(&w, &h);
    if (!px) return ESP_FAIL;

    /* 57 bytes a line: 76 base64 characters, short enough that a line from
     * another task's log landing in between costs nothing. */
    printf("VFO-SNAP-BEGIN %u %u RGB565\n", (unsigned)w, (unsigned)h);
    const uint8_t *b = (const uint8_t *)px;
    for (uint32_t y = 0; y < h; y++) {
        const uint8_t *row = b + y * w * 2;
        for (uint32_t x = 0; x < w * 2; x += 57)
            b64_line(row + x, (w * 2 - x) < 57 ? (w * 2 - x) : 57);
    }
    printf("VFO-SNAP-END\n");
    fflush(stdout);
    heap_caps_free(px);
    return ESP_OK;
}

int32_t ui_take_step_request(void)
{
    int32_t v = s_step_req;
    s_step_req = 0;
    s_step_took_tap = v && s_step_tap;
    return v;
}
bool ui_step_request_tapped(void) { return s_step_took_tap; }
bool    ui_take_ptt_tap(void)      { bool v = s_ptt_tap;     s_ptt_tap  = false; return v; }
int8_t  ui_take_ptt_hold(void)     { return atomic_exchange(&s_ptt_hold_req, 0); }
bool    ui_take_slab_hold(void)    { bool v = s_slab_hold;   s_slab_hold = false; return v; }
bool    ui_take_lock_tap(void)     { bool v = s_lock_tap;    s_lock_tap = false; return v; }
bool    ui_take_mute_tap(void)     { bool v = s_mute_tap;    s_mute_tap = false; return v; }


/* ------------------------------------------------------------------- dim */

/* A knob on a desk spends most of its life being looked at, not touched, so
 * "idle" has to mean nothing happened at all -- no detent, no tap, and no
 * transmit. Three stages, each from the one before (net_screen_t): the
 * screensaver, which moves, so nothing stands still on the panel for hours;
 * dimmed; dark, which is what spares it overnight. With no screensaver the
 * dial itself stays up through the first, then dims and goes dark as ever. */
#define DIM_FULL  200      /* until the page's brightness is set: 80 % */
#define DIM_LOW    18
#define DIM_BLANK   0

enum { LVL_LIT = 0, LVL_SAVER, LVL_SAVER_DIM, LVL_DARK };

/* Never, until app_main hands over the page's (ui_screen_set). */
static net_screen_t s_scr_cfg = { NET_SAVER_NONE, 0, 0, 0 };
static uint32_t s_last_use_ms;
static volatile uint8_t s_level = LVL_LIT;
static volatile uint8_t s_full = DIM_FULL;      /* lit: the page's brightness */
/* The screensaver wanted on the glass (any task), and on it (the LVGL
 * task's saver timer): apart, so waking is a flag and the drawing stays in
 * the one task that may touch the panel. */
static atomic_bool s_saver_want, s_saver_shown;

/* Dimmed stays dimmer than lit, however low the brightness is set. */
static uint8_t duty_of(uint8_t level)
{
    const uint8_t full = s_full;
    return level == LVL_DARK      ? DIM_BLANK
         : level == LVL_SAVER_DIM ? (full < DIM_LOW ? full : DIM_LOW)
                                  : full;
}

static void set_level(uint8_t level)
{
    if (level == s_level) return;
    s_level = level;
    atomic_store(&s_saver_want, (level == LVL_SAVER || level == LVL_SAVER_DIM) &&
                                s_scr_cfg.saver != NET_SAVER_NONE && s_scr_cfg.after);
    /* Woken from a screensaver: lit once the dial is back (saver_cb), not
     * over the last of the rain. */
    if (level == LVL_LIT && atomic_load(&s_saver_shown)) return;
    panel_set_brightness(duty_of(level));
}

void ui_set_brightness(uint8_t percent)
{
    if (percent > 100) percent = 100;
    s_full = (uint8_t)((percent * 255u + 50u) / 100u);
    /* Reachable from the configuration page, as ui_note_activity is: lit at
     * once at the new brightness, for its owner to see. Before the display
     * exists, kept for when it does. */
    if (!s_scr) return;
    ui_note_activity();
    if (!atomic_load(&s_saver_shown)) panel_set_brightness(duty_of(LVL_LIT));
}

uint32_t ui_last_use(void) { return s_last_use_ms; }

/* Nobody sees the dial: a screensaver over it, or the screen dark. */
static bool screen_hidden(void)
{
    return s_level == LVL_DARK || atomic_load(&s_saver_want) || atomic_load(&s_saver_shown);
}

#if RADAR_FACE
/* Gone dark or under a screensaver: the radar's sweep rests. */
static bool screen_dark(void) { return screen_hidden(); }
#endif

/* Kept apart from s_last_use_ms, which questions, setup screens, page saves
 * and calls move too: a receiver's owner limits idle listening, and the
 * knob must not answer for a listener who is not there. An atomic, as the
 * knob's own task (priority 15) counts its detents here without a lock. */
static atomic_uint s_user_seq;

void     ui_note_user(void) { atomic_fetch_add(&s_user_seq, 1u); }
uint32_t ui_user_seq(void)  { return atomic_load(&s_user_seq); }

void ui_note_activity(void)
{
    /* Reachable from the configuration page, which is serving long before the
     * display exists. lv_tick_get() before lv_init() is not survivable. */
    if (!s_scr) return;
    s_last_use_ms = lv_tick_get();
    set_level(LVL_LIT);
}

bool ui_wake(void)
{
    if (!s_scr) return false;
    const bool hidden = screen_hidden();
    ui_note_activity();
    return hidden;
}

void ui_screen_set(const net_screen_t *c)
{
    s_scr_cfg = *c;
    if (!s_scr) return;        /* kept for when the display is up */
    /* Lit, the next stages counted from now with the new times. */
    s_last_use_ms = lv_tick_get();
    s_level = LVL_LIT;
    atomic_store(&s_saver_want, false);
    if (!atomic_load(&s_saver_shown)) panel_set_brightness(duty_of(LVL_LIT));
}

void ui_dim_tick(bool transmitting)
{
    if (!s_scr) return;
    if (transmitting) { ui_note_activity(); return; }

    const net_screen_t c = s_scr_cfg;
    const uint32_t idle = lv_tick_elaps(s_last_use_ms);
    const uint32_t t_saver = c.after * 60000u;
    const uint32_t t_dim   = t_saver + c.dim * 60000u;
    const uint32_t t_dark  = t_dim + c.dark * 60000u;
    /* Darkest first; a stage at 0 never comes, the next counting on. */
    if (c.dark && idle >= t_dark)        set_level(LVL_DARK);
    else if (c.dim && idle >= t_dim)     set_level(LVL_SAVER_DIM);
    else if (c.after && idle >= t_saver) set_level(LVL_SAVER);
    else                                 set_level(LVL_LIT);
}

/* The LVGL task's side: the screensaver put up, drawn and taken down. The
 * dial comes back whole -- one full refresh -- before the backlight rises. */
static void saver_cb(lv_timer_t *t)
{
    (void)t;
    const bool want = atomic_load(&s_saver_want);
    if (want && !saver_running()) {
        saver_start(s_disp, s_scr_cfg.saver);
        atomic_store(&s_saver_shown, saver_running());
    } else if (!want && saver_running()) {
        saver_stop();
        lv_obj_invalidate(lv_screen_active());
        lv_refr_now(s_disp);
        atomic_store(&s_saver_shown, false);
        panel_set_brightness(duty_of(s_level));
    }
    if (saver_running()) saver_frame(lv_tick_get());
}

/* The time zone or the hours changed: a clock on the glass is drawn again
 * at its next second. */
void ui_clock_changed(void)
{
#if CLOCK_FACE
    atomic_store(&s_ck_changed, true);
#endif
}

#if !CLOCK_FACE
static void label_copy(lv_obj_t *l, char *out, size_t n)
{
    snprintf(out, n, "%s", l ? lv_label_get_text(l) : "");
}
#endif

void ui_saver_text(char *big, size_t nb, char *small, size_t ns)
{
    big[0] = small[0] = 0;
#if EPI_FACE
    label_copy(s_beam_big, big, nb);
    label_copy(s_beam_deg, small, ns);
#elif RADAR_FACE
    snprintf(big, nb, ADSB_FACE ? "ADS-B" : "AIS");
    label_copy(s_ad_range, small, ns);
#elif WEATHER_FACE
    label_copy(s_wx_temp, big, nb);
    label_copy(s_wx_cond, small, ns);
#elif WIFITEST_FACE
    label_copy(s_wt_rssi, big, nb);
    label_copy(s_wt_word, small, ns);
#elif TAG_FACE
    label_copy(s_tg_call, big, nb);
    label_copy(s_tg_kind, small, ns);
#elif CLOCK_FACE
    /* The time and the day, as the digital face has them. */
    struct tm lt;
    if (!wallclock_now(&lt, NULL, NULL)) { snprintf(big, nb, "--:--"); return; }
    static const char *const WD[7] = { "SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT" };
    static const char *const MO[12] = { "JAN", "FEB", "MAR", "APR", "MAY", "JUN",
                                        "JUL", "AUG", "SEP", "OCT", "NOV", "DEC" };
    const int h = net_prov_clock24() ? lt.tm_hour : lt.tm_hour % 12 ? lt.tm_hour % 12 : 12;
    snprintf(big, nb, net_prov_clock24() ? "%02d:%02d" : "%d:%02d", h, lt.tm_min);
    snprintf(small, ns, "%s %d %s", WD[lt.tm_wday], lt.tm_mday, MO[lt.tm_mon]);
#else
    if (s_mem_face) {
        label_copy(s_mem_big, big, nb);
        label_copy(s_mem_small, small, ns);
        return;
    }
    /* As the readout groups it: 14.074.000 */
    const int64_t f = s_last.freq_hz < 0 ? 0 : s_last.freq_hz;
    snprintf(big, nb, "%ld.%03ld.%03ld", (long)(f / 1000000), (long)(f / 1000 % 1000), (long)(f % 1000));
    snprintf(small, ns, "%s", s_last.mode ? s_last.mode : "");
    for (char *c = small; *c; c++) *c = (char)toupper((unsigned char)*c);
#endif
}
