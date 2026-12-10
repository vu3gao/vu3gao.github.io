/*
 ============================================================================
  GAO 40m QRP WiFi FT8 Pixie  -  ESP32-C3 Super Mini         VU3GAO  (c) 2026
 ============================================================================
  Stand-alone FT8 transceiver on 7.074 MHz.  The ESP32-C3 receives, decodes and
  transmits FT8 by itself; the phone is only the screen and the clock.

  Hardware: the GAO 40m QRP WiFi Pixie board with an SL100 as the detector / PA
  (clip-on TO-39 heat sink: FT8 keys down for 12.6 s at a time), Cbp1 = 47 nF
  so the audio reaches 3 kHz, and the 40m pi filter.  No Si5351.

    LO / TX ENGINE  The LO is the I2S MCLK divider, 160 MHz / (22 + b/a).  For
                    FT8 the divider is used as a coarse oscillator: the ~760
                    divider settings that fall inside the 3 kHz FT8 window are
                    put in a table, and a 16 kHz timer interrupt switches
                    between the two settings either side of the wanted
                    frequency with phase-error feedback (first-order delta-
                    sigma).  The average frequency is exact, the FT8 GFSK tone
                    shaping is followed, and the phase error stays below
                    gap / (2 x 16 kHz): about 0.1 deg in the dense parts of the
                    window, 0.5 deg in the worst hole (theoretical figures).
                    SNAP mode is the fall-back: one fixed divider per tone,
                    hard tone steps, at the TX offset where the eight dividers
                    fit the 6.25 Hz grid best.
    RX DSP          ADC 64 kHz -> 12.8 kHz -> 2.9 kHz low-pass -> 6400 Hz,
                    one 1024-sample block per FT8 symbol, aligned to the slot.
    FT8 ENGINE      2048-point FFT per symbol (in place, int16 history) into a
                    200-2900 Hz waterfall, decoded at 13.6 s with ft8_lib
                    (Karlis Goba, MIT, in src/).
    QSO ENGINE      standard sequence: CQ / grid / report / R+report / RR73 / 73.
    CLOCK           the phone sends its clock over the WebSocket; the radio
                    keeps the minimum-delay estimate.  ALIGN trims it by the
                    median DT of the decodes.
    WEB / UI        own access point, captive portal, one phone page.

  Board : ESP32-C3 Super Mini, Arduino-ESP32 core 3.x / 4.x
          Tools > Board "Nologo ESP32C3 Super Mini", USB CDC On Boot: Enabled,
          Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
  WiFi  : SSID "GAO_40m_FT8_Pixie", password "admin123",  http://192.168.4.1/

  Licence: transmit only within your amateur licence, with the output low-pass
  filter in place.  Experimental firmware - no warranty.
 ============================================================================
*/

#include <WiFi.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <lwip/sockets.h>
#include <math.h>
#include <type_traits>
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "soc/system_struct.h"
#include "soc/i2s_struct.h"
#include "soc/gpio_sig_map.h"
#include "esp_rom_gpio.h"
#include "esp_adc/adc_continuous.h"
#include "esp_cpu.h"
#include "src/ft8/decode.h"
#include "src/ft8/encode.h"
#include "src/ft8/message.h"
#include "src/fft/kiss_fftr.h"
#include "selftest_wav.h"

// =========================================================== 1. HARDWARE ====
#define AP_SSID            "GAO_40m_FT8_Pixie"
#define AP_PASS            "admin123"           // >= 8 characters
#define AP_CHANNEL         1
#define WIFI_TXPOWER       WIFI_POWER_15dBm

#define PIN_LO             4                    // LO / carrier (I2S MCLK) -> PA/mixer base network
#define PIN_TXEN           5                    // high = PA on (emitter switch)
#define PIN_LED            8                    // on-board LED, active low = TX
#define ADC_CH             ADC_CHANNEL_1        // GPIO1 = audio input
#define ADC_ATTEN          ADC_ATTEN_DB_6       // ~0.15 .. 1.75 V input window
#define ADC_CLIP_LO        24
#define ADC_CLIP_HI        4071

#define LO_SRC_HZ          160000000.0          // I2S clock source (PLL_F160M)
#define LO_N               22                   // integer part of the divider over the whole FT8 window
// LO pin drive (ESP32-C3 pad levels 0..3 = about 5 / 10 / 20 / 40 mA), fixed.  The SL100
// needs more base drive than a 2N2222, so TX uses the strongest level; R1 sets the power.
#define TX_DRIVE           3
#define RX_DRIVE           0

// ============================================================== 2. FT8 =====
#define DIAL_HZ            7074000.0            // 40m FT8 dial frequency (USB)
#define WIN_LO_HZ          100.0                // divider table covers dial + 100 .. 3100 Hz
#define WIN_HI_HZ          3100.0
#define RX_LO_TOL_HZ       60.0                 // RX LO: smallest denominator within this of the dial
#define TX_MIN_HZ          300                  // TX audio offset limits (lowest tone)
#define TX_MAX_HZ          2800
#define DEFAULT_TX_HZ      1500
#define DEC_FMIN           200
#define DEC_FMAX           2900
#ifndef DEC_FREQ_OSR
#define DEC_FREQ_OSR       2                    // waterfall bins per 6.25 Hz tone
#endif
#ifndef DEC_TIME_OSR
#define DEC_TIME_OSR       1                    // waterfall rows per 160 ms symbol
#endif
#define DEC_MAX_CAND       100
#ifndef DEC_MIN_SCORE
#define DEC_MIN_SCORE      10
#endif
#ifndef DEC_LDPC_ITER
#define DEC_LDPC_ITER      25
#endif
#define DEC_MAX_MSG        32
#define DEC_BUDGET_MS      1500                 // stop trying candidates after this
#define AP_MAX_HARD        36                   // a-priori decodes: max disagreements with the channel
#define AP_BUDGET_MS       300                  // extra time for a-priori decoding
#define DEC_AT_BLOCK       84                   // decode after 84 symbols = 13.44 s into the slot
#define SNR_SLOPE          0.74f                // bin SNR -> 2500 Hz SNR, fitted to WSJT-X on the self-test recording
#define SNR_CAL_DB         (-22.1f)
#define SLOT_US            15000000LL
#define TX_START_MS        500                  // FT8 transmissions start 0.5 s into the slot
#define TX_LATE_MS         1500                 // latest start (still ends before the slot does)
#define TX_TICK_HZ         16000                // delta-sigma rate
#define TX_SPS             2560                 // ticks per symbol (0.16 s)
#define TX_SUB             40                   // ticks per GFSK step
#define TX_NSUB            64                   // GFSK steps per symbol
#define TX_TOTAL           (FT8_NN * TX_SPS)
#define TX_RAMP_MS         5                    // per drive step at start / end
#define QSO_MAX_TRIES      6
#define CQ_MAX_TRIES       10

// ========================================================== 3. RX AUDIO ====
#define ADC_FS             64000
#define ADC_DEC            5                    // 64 kHz -> 12.8 kHz
#define FS_MID             12800
#define FS_FT8             6400
#define BLOCK              1024                 // samples per FT8 symbol at 6400 Hz
#define LPF_HZ             2900.0f
#define BLOCK_QLEN         2
#define WF_BLOCKS          DEC_AT_BLOCK         // waterfall depth (symbols kept per slot)
#define BF_TX              1                    // block flag: transmitter was on
#define NFFT               (BLOCK * DEC_FREQ_OSR)
#define SUBB               (BLOCK / DEC_TIME_OSR)
#define HIST               (NFFT - SUBB)        // samples carried from one FFT to the next

#define MAX_CLIENTS        2
#define CLIENT_STALE_MS    10000
#define WS_MAX_INFLIGHT    3                    // queued frames per phone before we start dropping
// Heap guard.  Only ~37 KB are free after start-up, and lwIP / WiFi buffer unacknowledged data
// on the heap (5.7 KB per TCP socket, up to 32 WiFi TX buffers).  When the phone stops ACKing
// (e.g. the 40m PA disturbs the 2.4 GHz link during TX) the heap must never run dry, or the
// WiFi stack wedges and the phone can never reconnect.
#define HEAP_WF            16000                // waterfall rows only above this
#define HEAP_BULK          11000                // decodes / log / messages only above this
#define HEAP_STATUS        7000                 // status frames only above this
#define HEAP_PANIC         5000                 // below this for HEAP_PANIC_MS: drop the phones
#define HEAP_PANIC_MS      2000
#define AP_INACTIVE_S      20                   // softAP drops a silent phone after this (default 300 s)
#define LV_MAX             780                  // 765 divider settings fall in the window

// ---- types (above all functions: Arduino auto-prototypes need them) --------
typedef std::remove_volatile<decltype(I2S0.tx_clkm_div_conf)>::type DivConf;
struct Lvl { uint32_t reg; int32_t fq; };      // fq = (f - dial) in Hz x 1024
struct Bq { int32_t b0, b1, b2, a1, a2, x1, x2, y1, y2; };
struct WsClient { int fd; uint32_t lastRx; };
struct Block { uint32_t slot; uint16_t idx; uint16_t flags; int16_t s[BLOCK]; };
struct Dec { int16_t snr, dt10; uint16_t freq, id; uint8_t flags; char text[FTX_MAX_MESSAGE_LENGTH]; };   // flags: 1 CQ, 2 to me, 4 from DX, 8 a-priori
struct LogQ { uint32_t slot; char call[12]; char grid[5]; int8_t sent, rcvd; uint16_t freq; };
struct HashEnt { char call[12]; uint32_t hash; };
enum { Q_IDLE, Q_CQ, Q_CALL, Q_RPT, Q_RRPT, Q_RR73, Q_RR73S, Q_73 };
struct Qso {
  uint8_t st; char dx[12]; char grid[5]; int8_t sent, rcvd; uint8_t parity, tries; bool logged;
  char text[FTX_MAX_MESSAGE_LENGTH]; uint8_t tones[FT8_NN]; bool ok;
};
struct Tok { char t[4][14]; int n; };
struct WsOut { int ci; size_t n; uint8_t data[1]; };

// ================================================= SETTINGS & SHARED STATE ==
struct Settings {
  char    call[12] = "";
  char    grid[5]  = "";
  int16_t txHz     = DEFAULT_TX_HZ;             // TX audio offset of the lowest tone
  uint8_t mode     = 1;                         // 1 = SMOOTH (delta-sigma GFSK), 0 = SNAP
} S;

static Preferences prefs;
static DNSServer dns;
static httpd_handle_t g_httpd = nullptr;
static TaskHandle_t hNet = nullptr, hAudio = nullptr, hDsp = nullptr, hRadio = nullptr;
static SemaphoreHandle_t g_mx, g_clMx;          // g_mx: decodes, QSO, waterfall row, log
static portMUX_TYPE g_msgMux = portMUX_INITIALIZER_UNLOCKED, g_hashMux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t g_bq;
static WsClient g_cl[MAX_CLIENTS];
static portMUX_TYPE g_timeMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool g_statusReq = true, g_prefsDirty = false;
static volatile uint32_t g_prefsStamp = 0;
static volatile uint32_t g_clipN = 0, g_smpN = 0;
static volatile bool g_txActive = false, g_txAbort = false, g_decBusy = false, g_selfTestReq = false;
static volatile uint32_t g_isrCyc = 0, g_isrMax = 0, g_isrN = 0;     // TX interrupt load (CPU cycles)
static volatile int g_inflight[MAX_CLIENTS];
static portMUX_TYPE g_wsMux = portMUX_INITIALIZER_UNLOCKED;
static int g_tFind = 0, g_tAp = 0, g_apN = 0;                       // decoder profile (ms) / AP decodes
static volatile uint32_t g_wfSeq = 0, g_decSeq = 0, g_logSeq = 0, g_msgSeq = 0, g_dropN = 0, g_heapResets = 0;
static volatile int g_rxDb = -99;
static char g_msg[96] = "";

// clock: utc_us = esp_timer_get_time() + g_utcOff
static int64_t g_utcOff = 0;
static int64_t g_utcAdj = 0;                    // ALIGN trim, kept through re-syncs
static volatile bool g_timeOk = false;
static int64_t g_tsCand[8]; static int64_t g_tsAt[8]; static int g_tsN = 0, g_tsW = 0;

// decodes of the last receive slot
static Dec      g_dec[DEC_MAX_MSG];
static int      g_decN = 0, g_decMs = 0, g_dtMed = 0, g_decCand = 0;
static uint32_t g_decSlot = 0;
static uint16_t g_decId = 1;
static bool     g_decSelf = false;
static int      g_selfMatch = -1, g_blkMs10 = 0;
static uint8_t  g_wfRow[512]; static int g_wfBins = 0;
static LogQ     g_log[10]; static int g_logN = 0;
static Qso      Q;

// =========================================================== 4. CLOCK ======
static inline int64_t utcUs() {
  portENTER_CRITICAL(&g_timeMux);
  const int64_t o = g_utcOff;
  portEXIT_CRITICAL(&g_timeMux);
  return esp_timer_get_time() + o;
}
// one phone timestamp (ms).  The offset with the LEAST network delay is the largest
// (phone - local) value, so keep the maximum over the last 8 samples (about 30 s).
static void timeSample(int64_t phoneMs) {
  const int64_t now = esp_timer_get_time();
  const int64_t cand = phoneMs * 1000 - now;
  g_tsCand[g_tsW] = cand; g_tsAt[g_tsW] = now; g_tsW = (g_tsW + 1) & 7; if (g_tsN < 8) g_tsN++;
  int64_t best = INT64_MIN;
  for (int i = 0; i < g_tsN; i++) if (now - g_tsAt[i] < 60000000LL && g_tsCand[i] > best) best = g_tsCand[i];
  portENTER_CRITICAL(&g_timeMux);
  g_utcOff = best + g_utcAdj;
  portEXIT_CRITICAL(&g_timeMux);
  if (!g_timeOk) { g_timeOk = true; g_statusReq = true; }
}
static void timeAdjust(int64_t us) {            // ALIGN: shift the clock, keep it through re-syncs
  portENTER_CRITICAL(&g_timeMux);
  g_utcAdj += us; g_utcOff += us;
  portEXIT_CRITICAL(&g_timeMux);
}

static void postMsg(const char *m) {
  portENTER_CRITICAL(&g_msgMux);
  strncpy(g_msg, m, sizeof(g_msg) - 1); g_msg[sizeof(g_msg) - 1] = 0;
  portEXIT_CRITICAL(&g_msgMux);
  g_msgSeq = g_msgSeq + 1;
  if (hNet) xTaskNotifyGive(hNet);
}
static void requestStatus() { g_statusReq = true; if (hNet) xTaskNotifyGive(hNet); }

// ========================================================== 5. LO ENGINE ===
// MCLK = 160 MHz / (22 + b/a).  Only tx_clkm_div_conf is ever rewritten after start-up,
// with ONE 32-bit store, so the divider changes cleanly while it runs.
static Lvl      g_lv[LV_MAX];
static int      g_nLv = 0;
static uint32_t g_rxReg = 0;
static int32_t  g_rxFq = 0;                     // RX LO - dial, Hz x 1024
static uint32_t g_snapReg[8];                   // SNAP: one divider register per tone
static int32_t  g_snapBase = 0, g_snapErr = 0;  // Hz x 1024
static int32_t  g_gapWorst = 0;                 // largest table gap over the TX span (Hz x 1024)

static uint32_t divReg(int a, int b) {
  DivConf v; v.val = 0;
  if (a && b) {
    const int yn1 = (b * 2 > a), z = yn1 ? (a - b) : b;
    v.tx_clkm_div_yn1 = yn1; v.tx_clkm_div_z = z; v.tx_clkm_div_x = a / z - 1; v.tx_clkm_div_y = a % z;
  }
  return v.val;
}
static inline double divHz(int b, int a) { return LO_SRC_HZ / (LO_N + (double)b / a); }
static int gcdi(int a, int b) { while (b) { const int t = a % b; a = b; b = t; } return a; }

static void loBuildTable() {                    // every 22 + b/a (a <= 511) inside the window
  const double dlo = LO_SRC_HZ / (DIAL_HZ + WIN_HI_HZ) - LO_N, dhi = LO_SRC_HZ / (DIAL_HZ + WIN_LO_HZ) - LO_N;
  g_nLv = 0;
  for (int a = 2; a <= 511 && g_nLv < LV_MAX; a++)
    for (int b = (int)ceil(dlo * a); b <= (int)floor(dhi * a) && g_nLv < LV_MAX; b++) {
      if (b <= 0 || b >= a || gcdi(a, b) != 1) continue;
      g_lv[g_nLv].reg = divReg(a, b);
      g_lv[g_nLv].fq = (int32_t)lround((divHz(b, a) - DIAL_HZ) * 1024.0);
      g_nLv++;
    }
  for (int i = 1; i < g_nLv; i++) {             // insertion sort by frequency
    const Lvl x = g_lv[i]; int j = i - 1;
    while (j >= 0 && g_lv[j].fq > x.fq) { g_lv[j + 1] = g_lv[j]; j--; }
    g_lv[j + 1] = x;
  }
  // RX LO: the smallest denominator within RX_LO_TOL_HZ of the dial (fewest spurs)
  const double d = LO_SRC_HZ / DIAL_HZ - LO_N;
  for (int a = 2; a <= 511; a++) {
    const int b = (int)lround(d * a);
    if (b <= 0 || b >= a) continue;
    if (fabs(divHz(b, a) - DIAL_HZ) <= RX_LO_TOL_HZ) {
      g_rxReg = divReg(a, b); g_rxFq = (int32_t)lround((divHz(b, a) - DIAL_HZ) * 1024.0); break;
    }
  }
}
static int lvFind(int32_t fq) {                 // largest i with g_lv[i].fq <= fq
  int lo = 0, hi = g_nLv - 1;
  if (fq < g_lv[0].fq) return 0;
  while (lo < hi) { const int m = (lo + hi + 1) >> 1; if (g_lv[m].fq <= fq) lo = m; else hi = m - 1; }
  return lo;
}
static int lvNearest(int32_t fq) {
  const int i = lvFind(fq);
  if (i + 1 < g_nLv && llabs((int64_t)g_lv[i + 1].fq - fq) < llabs((int64_t)g_lv[i].fq - fq)) return i + 1;
  return i;
}
// prepare both TX plans for the current TX offset
static void loPlan() {
  const int32_t base = (int32_t)S.txHz * 1024;
  // SMOOTH: worst table gap over the GFSK span (base - 3 Hz .. base + 47 Hz)
  int i0 = lvFind(base - 3 * 1024), i1 = lvFind(base + 47 * 1024) + 1;
  if (i1 >= g_nLv) i1 = g_nLv - 1;
  int32_t gw = 0;
  for (int i = i0; i < i1; i++) if (g_lv[i + 1].fq - g_lv[i].fq > gw) gw = g_lv[i + 1].fq - g_lv[i].fq;
  g_gapWorst = gw;
  // SNAP: best base within +-150 Hz (0.25 Hz steps): smallest worst tone error
  int32_t bestErr = INT32_MAX, bestBase = base;
  for (int32_t b = base - 150 * 1024; b <= base + 150 * 1024; b += 256) {
    if (b < TX_MIN_HZ * 1024 || b > TX_MAX_HZ * 1024) continue;
    int32_t we = 0;
    for (int k = 0; k < 8 && we < bestErr; k++) {
      const int32_t t = b + k * 6400, e = (int32_t)llabs((int64_t)g_lv[lvNearest(t)].fq - t);
      if (e > we) we = e;
    }
    if (we < bestErr || (we == bestErr && llabs((int64_t)b - base) < llabs((int64_t)bestBase - base))) { bestErr = we; bestBase = b; }
  }
  g_snapBase = bestBase; g_snapErr = bestErr;
  for (int k = 0; k < 8; k++) g_snapReg[k] = g_lv[lvNearest(bestBase + k * 6400)].reg;
}

static volatile int8_t g_driveNow = -1;
static void loSetDrive(int lv) {
  lv &= 3;
  if (g_driveNow == lv) return;
  gpio_set_drive_capability((gpio_num_t)PIN_LO, (gpio_drive_cap_t)lv);
  g_driveNow = lv;
}
static void loInit() {
  SYSTEM.perip_clk_en0.reg_i2s0_clk_en = 1;
  SYSTEM.perip_rst_en0.reg_i2s0_rst = 1;
  SYSTEM.perip_rst_en0.reg_i2s0_rst = 0;
  I2S0.tx_clkm_conf.clk_en = 1;
  I2S0.tx_clkm_conf.tx_clk_sel = 2;             // PLL_F160M
  I2S0.rx_clkm_conf.mclk_sel = 0;               // MCLK follows the TX divider
  I2S0.tx_clkm_conf.tx_clkm_div_num = 2;        // "small divider first" (once, at start-up only)
  I2S0.tx_clkm_div_conf.val = 0;
  I2S0.tx_clkm_div_conf.val = g_rxReg;
  I2S0.tx_clkm_conf.tx_clkm_div_num = LO_N;
  I2S0.tx_clkm_conf.tx_clk_active = 1;
  gpio_reset_pin((gpio_num_t)PIN_LO);
  gpio_set_direction((gpio_num_t)PIN_LO, GPIO_MODE_OUTPUT);
  esp_rom_gpio_connect_out_signal(PIN_LO, I2S_MCLK_OUT_IDX, false, false);
  loSetDrive(RX_DRIVE);
}

// ---- TX tick interrupt: 16 kHz, SMOOTH = delta-sigma over the divider table --
static gptimer_handle_t g_tim = nullptr;
static volatile uint32_t g_txTick = 0;
static uint8_t  g_txTones[FT8_NN];
static uint8_t  g_txMode = 1;
static int32_t  g_txBase = 0;                   // Hz x 1024 of tone 0
static int32_t  g_pulse[3 * TX_NSUB];           // GFSK (BT = 2) frequency pulse, Q15, sums to 1
static int      g_dsK = 0, g_dsCur = -1;
static int32_t  g_dsErr = 0, g_dsTgt = 0;

static inline int32_t IRAM_ATTR gfskTarget(uint32_t t) {
  const int u = t / TX_SUB, n = u / TX_NSUB, q = u % TX_NSUB;
  int32_t acc = 0;
  for (int j = -1; j <= 1; j++) {
    int m = n + j; if (m < 0) m = 0; if (m >= FT8_NN) m = FT8_NN - 1;
    acc += (int32_t)g_txTones[m] * g_pulse[q + (1 - j) * TX_NSUB];
  }
  return g_txBase + (int32_t)(((int64_t)acc * 6400) >> 15);          // 6.25 Hz per tone
}
static inline void IRAM_ATTR isrLoad(uint32_t c0) {
  const uint32_t d = esp_cpu_get_cycle_count() - c0;
  g_isrCyc = g_isrCyc + d; g_isrN = g_isrN + 1; if (d > g_isrMax) g_isrMax = d;
}
static bool IRAM_ATTR txIsr(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *) {
  const uint32_t c0 = esp_cpu_get_cycle_count();
  const uint32_t t = g_txTick;
  if (t >= TX_TOTAL) return false;              // hold the last setting until the PA is off
  g_txTick = t + 1;
  if (g_txMode == 0) {                          // SNAP: one divider per symbol
    if (t % TX_SPS == 0) I2S0.tx_clkm_div_conf.val = g_snapReg[g_txTones[t / TX_SPS]];
    isrLoad(c0);
    return false;
  }
  if (t % TX_SUB == 0) {
    g_dsTgt = gfskTarget(t);
    while (g_dsK + 2 < g_nLv && g_lv[g_dsK + 1].fq <= g_dsTgt) g_dsK++;
    while (g_dsK > 0 && g_lv[g_dsK].fq > g_dsTgt) g_dsK--;
  }
  const int32_t elo = g_dsErr + g_lv[g_dsK].fq - g_dsTgt, ehi = g_dsErr + g_lv[g_dsK + 1].fq - g_dsTgt;
  int c;
  if ((elo < 0 ? -elo : elo) <= (ehi < 0 ? -ehi : ehi)) { c = g_dsK; g_dsErr = elo; }
  else { c = g_dsK + 1; g_dsErr = ehi; }
  if (c != g_dsCur) { I2S0.tx_clkm_div_conf.val = g_lv[c].reg; g_dsCur = c; }
  isrLoad(c0);
  return false;
}
static void txTimerInit() {
  const float k = (float)M_PI * sqrtf(2.0f / logf(2.0f)), bt = 2.0f;
  float p[3 * TX_NSUB];
  for (int i = 0; i < 3 * TX_NSUB; i++) {
    const float tau = (i + 0.5f) / TX_NSUB - 1.0f;                    // symbol starts at tau = 0
    p[i] = 0.5f * (erff(k * bt * tau) - erff(k * bt * (tau - 1.0f)));
  }
  for (int q = 0; q < TX_NSUB; q++) {                                 // exact partition of unity
    const float s = p[q] + p[q + TX_NSUB] + p[q + 2 * TX_NSUB];
    for (int j = 0; j < 3; j++) g_pulse[q + j * TX_NSUB] = (int32_t)lrintf(32768.0f * p[q + j * TX_NSUB] / s);
  }
  gptimer_config_t tc = {};
  tc.clk_src = GPTIMER_CLK_SRC_DEFAULT; tc.direction = GPTIMER_COUNT_UP; tc.resolution_hz = 10000000;
  if (gptimer_new_timer(&tc, &g_tim) != ESP_OK) { g_tim = nullptr; Serial.println("timer failed"); return; }
  gptimer_event_callbacks_t cb = {}; cb.on_alarm = txIsr;
  gptimer_register_event_callbacks(g_tim, &cb, nullptr);
  gptimer_alarm_config_t al = {}; al.alarm_count = 10000000 / TX_TICK_HZ; al.reload_count = 0; al.flags.auto_reload_on_alarm = true;
  gptimer_set_alarm_action(g_tim, &al);
  gptimer_enable(g_tim);
}

// ============================================================ 6. RX DSP ====
// Fixed point front end (the C3 has no FPU): Q8 ADC counts, Q28 biquad coefficients.
static inline int32_t bqRun(Bq &q, int32_t x) {
  const int64_t acc = (int64_t)q.b0 * x + (int64_t)q.b1 * q.x1 + (int64_t)q.b2 * q.x2
                    - (int64_t)q.a1 * q.y1 - (int64_t)q.a2 * q.y2;
  const int32_t y = (int32_t)(acc >> 28);
  q.x2 = q.x1; q.x1 = x; q.y2 = q.y1; q.y1 = y;
  return y;
}
static void bqLowpass(Bq &q, float fc, float Q, float fs) {
  const float w0 = 2.0f * (float)M_PI * fc / fs, cw = cosf(w0), al = sinf(w0) / (2.0f * Q);
  const float k = 268435456.0f / (1 + al), b0 = (1 - cw) / 2;
  q.b0 = lrintf(b0 * k); q.b1 = lrintf((1 - cw) * k); q.b2 = q.b0;
  q.a1 = lrintf(-2 * cw * k); q.a2 = lrintf((1 - al) * k);
  q.x1 = q.x2 = q.y1 = q.y2 = 0;
}
static Bq rxLp[3];
static int32_t rxDc = 2048 << 8;

// ========================================================= 7. ADC INPUT ====
static adc_continuous_handle_t hAdc = nullptr;
static bool IRAM_ATTR adcDone(adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *) {
  BaseType_t woke = pdFALSE;
  if (hAudio) vTaskNotifyGiveFromISR(hAudio, &woke);
  return woke == pdTRUE;
}
static bool adcStart() {
  adc_continuous_handle_cfg_t hc = {};
  hc.max_store_buf_size = 4096;                 // 16 ms of slack (the audio task has high priority)
  hc.conv_frame_size = 512;                     // 128 samples = 2 ms per callback
  if (adc_continuous_new_handle(&hc, &hAdc) != ESP_OK) return false;
  adc_digi_pattern_config_t pat = {};
  pat.atten = ADC_ATTEN; pat.channel = ADC_CH; pat.unit = ADC_UNIT_1; pat.bit_width = ADC_BITWIDTH_12;
  adc_continuous_config_t dc = {};
  dc.pattern_num = 1; dc.adc_pattern = &pat; dc.sample_freq_hz = ADC_FS; dc.conv_mode = ADC_CONV_SINGLE_UNIT_1;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  dc.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
#pragma GCC diagnostic pop
  adc_continuous_evt_cbs_t cbs = {};
  cbs.on_conv_done = adcDone;
  if (adc_continuous_config(hAdc, &dc) != ESP_OK || adc_continuous_register_event_callbacks(hAdc, &cbs, NULL) != ESP_OK ||
      adc_continuous_start(hAdc) != ESP_OK) {
    adc_continuous_deinit(hAdc); hAdc = nullptr;
    return false;
  }
  return true;
}

// 64 kHz -> 6400 Hz, cut into slot-aligned FT8 symbol blocks
static Block    g_blk;
static int      g_blkFill = 0;
static int64_t  g_lvlAcc = 0;
static int64_t  g_tsQ = INT64_MIN;              // predicted time of the next 6400 Hz sample, us x 4
// ts = measured time of this sample.  The sample clock and esp_timer share one crystal, so the
// time is carried forward sample by sample and only re-anchored when the clock really moved
// (phone sync, ALIGN) - block boundaries then never jitter across a slot edge.
static void pushSample(int32_t xq8, int64_t ts) {
  if (g_tsQ == INT64_MIN || llabs(ts * 4 - g_tsQ) > 4 * 5000) g_tsQ = ts * 4;     // > 5 ms off: re-anchor
  ts = g_tsQ / 4;
  g_tsQ += 4 * 1000000 / FS_FT8;                // 156.25 us
  const uint32_t slot = (uint32_t)(ts / SLOT_US);
  if (slot != g_blk.slot) {                     // a new slot starts at this sample
    g_blk.slot = slot; g_blkFill = 0; g_lvlAcc = 0; g_blk.flags = 0;
    g_blk.idx = (uint16_t)((ts % SLOT_US) / 160000);     // 0 unless we joined mid-slot
  }
  if (g_blk.idx >= DEC_AT_BLOCK) return;         // not needed: the slot is being decoded
  int32_t v = xq8 >> 3;                          // 1 ADC LSB = 32
  if (v > 32767) v = 32767; else if (v < -32767) v = -32767;
  g_blk.s[g_blkFill++] = (int16_t)v;
  g_lvlAcc += (int64_t)v * v;
  if (g_txActive) g_blk.flags |= BF_TX;
  if (g_blkFill < BLOCK) return;
  const float ms = (float)(g_lvlAcc / BLOCK) / (32767.0f * 32767.0f);
  g_rxDb = ms > 1e-10f ? (int)lrintf(10.0f * log10f(ms)) : -99;
  if (xQueueSend(g_bq, &g_blk, 0) != pdTRUE) g_dropN = g_dropN + 1;
  g_blk.idx++; g_blk.flags = 0; g_blkFill = 0; g_lvlAcc = 0;
}
static void audioTask(void *) {
  static uint8_t buf[512];
  static const float q6[3] = {0.5176f, 0.7071f, 1.9319f};             // 6th-order Butterworth
  for (int i = 0; i < 3; i++) bqLowpass(rxLp[i], LPF_HZ, q6[i], FS_MID);
  uint32_t acc = 0, silentMs = 0;
  int n = 0, ph = 0;
  g_blk.slot = 0xFFFFFFFF;
  for (;;) {
    const bool got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50)) > 0;
    uint32_t len = 0;
    bool any = false;
    while (hAdc && adc_continuous_read(hAdc, buf, sizeof(buf), &len, 0) == ESP_OK) {
      any = true;
      const int64_t tEnd = utcUs();              // time of (about) the newest sample read
      const int ns = len / sizeof(adc_digi_output_data_t);
      for (int i = 0; i < ns; i++) {
        const uint32_t s = ((adc_digi_output_data_t *)&buf[i * sizeof(adc_digi_output_data_t)])->type2.data;
        g_smpN = g_smpN + 1;
        if (s < ADC_CLIP_LO || s > ADC_CLIP_HI) g_clipN = g_clipN + 1;
        acc += s;
        if (++n < ADC_DEC) continue;
        int32_t x = (int32_t)(acc * (256 / ADC_DEC)); acc = 0; n = 0;   // 12.8 kHz, Q8
        x -= rxDc >> 0; rxDc += x >> 12;                                // slow DC removal
        x = bqRun(rxLp[0], x); x = bqRun(rxLp[1], x); x = bqRun(rxLp[2], x);
        if ((ph ^= 1)) continue;                                        // 12.8 -> 6.4 kHz
        pushSample(x, tEnd - (int64_t)(ns - 1 - i) * 1000000 / ADC_FS);
      }
    }
    silentMs = (any || got) ? 0 : silentMs + 50;
    if (silentMs >= 1000) {                      // keep-alive: restart a stopped DMA
      silentMs = 0;
      if (hAdc) { adc_continuous_stop(hAdc); adc_continuous_deinit(hAdc); hAdc = nullptr; }
      if (!adcStart()) Serial.println("ADC restart failed");
    }
  }
}

// ====================================================== 8. FT8 ENGINE =====
// Lean integer waterfall (ft8_lib's float monitor needs ~45 KB more and 80 ms per symbol
// here): 32-bit fixed-point FFT in place, half window table, previous symbol kept as int16.
struct Wf { ftx_waterfall_t wf; int min_bin; kiss_fftr_cfg fft; };
static Wf      g_mon;
static int16_t g_hist[HIST > 0 ? HIST : 1];     // samples carried into the next FFT frame
static int32_t g_fbuf[NFFT + 2];                // FFT input (Q30), then (in place) its output
static int16_t g_win[NFFT / 2 + 1];             // half Hann window, Q15
static float g_dbLin[256];                      // waterfall byte -> linear power
static HashEnt g_hash[64];

static bool hashLookup(ftx_callsign_hash_type_t type, uint32_t hash, char *call) {
  const uint8_t sh = (type == FTX_CALLSIGN_HASH_10_BITS) ? 12 : (type == FTX_CALLSIGN_HASH_12_BITS ? 10 : 0);
  bool ok = false;
  portENTER_CRITICAL(&g_hashMux);
  for (auto &e : g_hash) if (e.call[0] && ((e.hash & 0x3FFFFFu) >> sh) == hash) { strcpy(call, e.call); ok = true; break; }
  portEXIT_CRITICAL(&g_hashMux);
  if (!ok) call[0] = 0;
  return ok;
}
static void hashSave(const char *call, uint32_t n22) {
  int freeI = -1, oldest = 0; uint8_t oldAge = 0;
  portENTER_CRITICAL(&g_hashMux);
  for (int i = 0; i < 64; i++) {
    HashEnt &e = g_hash[i];
    if (!e.call[0]) { if (freeI < 0) freeI = i; continue; }
    if ((e.hash & 0x3FFFFFu) == n22 && !strcmp(e.call, call)) { e.hash &= 0x3FFFFFu; portEXIT_CRITICAL(&g_hashMux); return; }
    const uint8_t age = e.hash >> 24; if (age >= oldAge) { oldAge = age; oldest = i; }
  }
  const int i = freeI >= 0 ? freeI : oldest;
  strncpy(g_hash[i].call, call, 11); g_hash[i].call[11] = 0; g_hash[i].hash = n22;
  portEXIT_CRITICAL(&g_hashMux);
}
static void hashAge() {
  portENTER_CRITICAL(&g_hashMux);
  for (auto &e : g_hash) if (e.call[0]) {
    const uint8_t age = e.hash >> 24;
    if (age > 40) e.call[0] = 0; else e.hash = ((uint32_t)(age + 1) << 24) | (e.hash & 0x3FFFFFu);
  }
  portEXIT_CRITICAL(&g_hashMux);
}
static ftx_callsign_hash_interface_t g_hashIf = {hashLookup, hashSave};

static bool monitorStart() {
  ftx_waterfall_t &w = g_mon.wf;
  g_mon.min_bin = (int)(DEC_FMIN * FT8_SYMBOL_PERIOD);
  const int maxBin = (int)(DEC_FMAX * FT8_SYMBOL_PERIOD) + 1;
  w.num_bins = maxBin - g_mon.min_bin;
  w.max_blocks = WF_BLOCKS; w.num_blocks = 0; w.time_osr = DEC_TIME_OSR; w.freq_osr = DEC_FREQ_OSR;
  w.block_stride = w.time_osr * w.freq_osr * w.num_bins; w.protocol = FTX_PROTOCOL_FT8;
  w.mag = (uint8_t *)malloc((size_t)WF_BLOCKS * w.block_stride);
  g_mon.fft = kiss_fftr_alloc(NFFT, 0, NULL, NULL);
  for (int i = 0; i <= NFFT / 2; i++) {
    const float s = sinf((float)M_PI * i / NFFT);
    g_win[i] = (int16_t)lrintf(32767.0f * s * s);
  }
  memset(g_hist, 0, sizeof(g_hist));
  for (int i = 0; i < 256; i++) g_dbLin[i] = powf(10.0f, (i * 0.5f - 120.0f) / 10.0f);
  g_wfBins = w.num_bins < (int)sizeof(g_wfRow) ? w.num_bins : (int)sizeof(g_wfRow);
  return w.mag && g_mon.fft;
}
static inline void wfReset() { g_mon.wf.num_blocks = 0; }
// waterfall byte from |X|^2 (fixed-point FFT units): 0.5 dB steps, 1 ADC LSB of noise ~ 22,
// a full-scale sine ~ 253 (only differences matter to the decoder)
static inline uint8_t wfByte(uint64_t p) {
  if (p < 2) return 0;
  const int e = 63 - __builtin_clzll(p);
  const uint32_t f = (uint32_t)((e >= 16 ? (p >> (e - 16)) : (p << (16 - e))) & 0xFFFF);
  const uint32_t corr = (f * (65536u - f)) >> 16;                     // log2(1+x) ~ x + 0.3466 x(1-x)
  const int32_t l2 = (e << 16) + (int32_t)(f + ((corr * 22713u) >> 16)) - (14 << 16);
  const int32_t v = (int32_t)(((int64_t)l2 * 394567) >> 32);          // x 6.0206 / 65536
  return v < 0 ? 0 : (v > 255 ? 255 : (uint8_t)v);
}
// one FT8 symbol (1024 samples at 6400 Hz, or nullptr = silence) -> DEC_TIME_OSR waterfall rows
static inline int32_t winAt(int n) { return n <= NFFT / 2 ? g_win[n] : g_win[NFFT - n]; }
static void wfProcess(const int16_t *cur) {
  ftx_waterfall_t &w = g_mon.wf;
  if (w.num_blocks >= w.max_blocks) return;
  uint8_t *o = w.mag + w.num_blocks * w.block_stride;
  const int maxBin = g_mon.min_bin + w.num_bins;
  for (int ts = 0; ts < DEC_TIME_OSR; ts++) {
    const int16_t *nw = cur ? cur + ts * SUBB : nullptr;
    for (int i = 0; i < HIST; i++) g_fbuf[i] = winAt(i) * g_hist[i];
    for (int j = 0; j < SUBB; j++) g_fbuf[HIST + j] = nw ? winAt(HIST + j) * nw[j] : 0;
    kiss_fftr(g_mon.fft, (const kiss_fft_scalar *)g_fbuf, (kiss_fft_cpx *)g_fbuf);
    const kiss_fft_cpx *F = (const kiss_fft_cpx *)g_fbuf;
    for (int fs = 0; fs < w.freq_osr; fs++)
      for (int bin = g_mon.min_bin; bin < maxBin; bin++) {
        const kiss_fft_cpx &c = F[bin * w.freq_osr + fs];
        *o++ = wfByte((uint64_t)((int64_t)c.r * c.r) + (uint64_t)((int64_t)c.i * c.i));
      }
    if (HIST > SUBB) {                          // history = the last HIST samples
      memmove(g_hist, g_hist + SUBB, (HIST - SUBB) * sizeof(int16_t));
      if (nw) memcpy(g_hist + HIST - SUBB, nw, SUBB * sizeof(int16_t)); else memset(g_hist + HIST - SUBB, 0, SUBB * sizeof(int16_t));
    } else if (HIST > 0) {
      if (nw) memcpy(g_hist, nw + SUBB - HIST, HIST * sizeof(int16_t)); else memset(g_hist, 0, HIST * sizeof(int16_t));
    }
  }
  w.num_blocks++;
}

// noise floor of each symbol: the median waterfall value across the band (a histogram, cheap)
static uint8_t g_noise[WF_BLOCKS];
static void noiseFloor() {
  const ftx_waterfall_t &w = g_mon.wf;
  static uint16_t h[256];
  for (int b = 0; b < w.num_blocks; b++) {
    memset(h, 0, sizeof(h));
    const uint8_t *row = w.mag + b * w.block_stride;
    for (int i = 0; i < w.num_bins; i++) h[row[i]]++;
    int acc = 0, v = 0;
    while (v < 255 && (acc += h[v]) < w.num_bins / 2) v++;
    g_noise[b] = (uint8_t)v;
  }
}
static int snrEstimate(const ftx_candidate_t &c, const uint8_t *payload) {
  uint8_t tones[FT8_NN];
  ft8_encode(payload, tones);
  const ftx_waterfall_t &w = g_mon.wf;
  float s = 0, nz = 0; int ns = 0;
  for (int k = 0; k < FT8_NN; k++) {
    const int blk = c.time_offset + k;
    if (blk < 0 || blk >= w.num_blocks) continue;
    const uint8_t *p = w.mag + ((((blk * w.time_osr) + c.time_sub) * w.freq_osr + c.freq_sub) * w.num_bins + c.freq_offset);
    s += g_dbLin[p[tones[k]]]; nz += g_dbLin[g_noise[blk]]; ns++;
  }
  if (!ns) return -24;
  const float S1 = s / ns, N1 = 1.445f * nz / ns;      // median -> mean of an exponential: x 1.445
  float r = (S1 - N1) / N1; if (r < 1e-3f) r = 1e-3f;
  int snr = (int)lrintf(SNR_SLOPE * 10.0f * log10f(r) + SNR_CAL_DB);
  return snr < -30 ? -30 : (snr > 40 ? 40 : snr);
}

static void qsoOnDecodes(const Dec *d, int n, uint32_t slot);
static bool apBuild(int8_t ap[77], char *to, char *de);
static bool apBits(int8_t ap[77], const char *to, const char *de);
static char g_apTestTo[12] = "", g_apTestDe[12] = "";
static bool g_apTestAll = false;
static int g_apF[4], g_apOk = 0;                            // AP failures: LDPC, wrong bits, hard errors, CRC
static void tokenize(const char *s, Tok &t);
static bool sameCall(const char *a, const char *b);
static int decodeSlot(uint32_t slot, bool self) {
  const int64_t t0 = esp_timer_get_time();
  static ftx_candidate_t cand[DEC_MAX_CAND];
  static ftx_message_t seen[DEC_MAX_MSG];
  static Dec out[DEC_MAX_MSG];
  static bool got[DEC_MAX_CAND];
  const int nc = ftx_find_candidates(&g_mon.wf, DEC_MAX_CAND, cand, DEC_MIN_SCORE);
  g_tFind = (int)((esp_timer_get_time() - t0) / 1000);
  noiseFloor();
  memset(got, 0, sizeof(got));
  int8_t ap[77]; char apTo[12] = "", apDe[12] = "";
  bool apOn = !self && apBuild(ap, apTo, apDe);
  if (self && g_apTestTo[0]) { strcpy(apTo, g_apTestTo); strcpy(apDe, g_apTestDe); apOn = apBits(ap, apTo, apDe); }
  int nd = 0, nap = 0;
  memset(g_apF, 0, sizeof(g_apF)); g_apOk = 0;
  int64_t tAp0 = 0;
  for (int pass = 0; pass < (apOn ? 2 : 1); pass++)
  for (int i = 0; i < nc && nd < DEC_MAX_MSG; i++) {
    if (pass == 0 && (esp_timer_get_time() - t0) / 1000 > DEC_BUDGET_MS) break;
    if (pass == 1) {
      if (!tAp0) tAp0 = esp_timer_get_time();
      if (got[i] && !(self && g_apTestAll)) continue;
      if (!self && (esp_timer_get_time() - tAp0) / 1000 > AP_BUDGET_MS) break;
    }
    ftx_message_t msg; ftx_decode_status_t st;
    if (pass == 0 ? !ftx_decode_candidate(&g_mon.wf, &cand[i], DEC_LDPC_ITER, &msg, &st)
                  : !ftx_decode_candidate_ap(&g_mon.wf, &cand[i], DEC_LDPC_ITER, ap, AP_MAX_HARD, &msg, &st)) {
      if (pass) g_apF[st.ldpc_errors > 0 ? 0 : st.ldpc_errors == -2 ? 1 : st.ldpc_errors < 0 ? 2 : 3]++;
      continue;
    }
    got[i] = true;
    if (pass) g_apOk++;
    bool dup = false;
    for (int j = 0; j < nd; j++) if (seen[j].hash == msg.hash && !memcmp(seen[j].payload, msg.payload, sizeof(msg.payload))) { dup = true; break; }
    if (dup) continue;
    Dec &o = out[nd];
    ftx_message_offsets_t offs;
    if (ftx_message_decode(&msg, &g_hashIf, o.text, &offs) != FTX_MESSAGE_RC_OK) continue;
    seen[nd] = msg;
    const float fAudio = (g_mon.min_bin + cand[i].freq_offset + (float)cand[i].freq_sub / DEC_FREQ_OSR) / FT8_SYMBOL_PERIOD;
    const float tSec = (cand[i].time_offset + (float)cand[i].time_sub / DEC_TIME_OSR) * FT8_SYMBOL_PERIOD;
    o.freq = (uint16_t)lrintf(fAudio + (self ? 0.0f : g_rxFq / 1024.0f));
    o.dt10 = (int16_t)lrintf((tSec - 0.5f) * 10.0f);
    o.snr = (int16_t)snrEstimate(cand[i], msg.payload);
    o.flags = pass ? 8 : 0;
    if (pass) {                                 // an AP decode must really be the expected stations
      Tok k; tokenize(o.text, k);
      if (k.n < 2 || !sameCall(k.t[0], apTo) || (apDe[0] && !sameCall(k.t[1], apDe))) continue;
      nap++;
    }
    nd++;
  }
  g_tAp = tAp0 ? (int)((esp_timer_get_time() - tAp0) / 1000) : 0;
  g_apN = nap;
  hashAge();
  const int ms = (int)((esp_timer_get_time() - t0) / 1000);
  // median DT (x100) for ALIGN
  int dts[DEC_MAX_MSG]; for (int i = 0; i < nd; i++) dts[i] = out[i].dt10 * 10;
  for (int i = 1; i < nd; i++) { const int x = dts[i]; int j = i - 1; while (j >= 0 && dts[j] > x) { dts[j + 1] = dts[j]; j--; } dts[j + 1] = x; }
  int match = -1;
  if (self) {
    match = 0;
    for (int e = 0; e < SELFTEST_NEXPECT; e++)
      for (int i = 0; i < nd; i++) if (!strcmp(out[i].text, SELFTEST_EXPECT[e])) { match++; break; }
  }
  xSemaphoreTake(g_mx, portMAX_DELAY);
  for (int i = 0; i < nd; i++) { out[i].id = g_decId++; if (!g_decId) g_decId = 1; g_dec[i] = out[i]; }
  g_decN = nd; g_decMs = ms; g_decSlot = slot; g_decSelf = self; g_decCand = nc;
  g_dtMed = nd >= 3 ? dts[nd / 2] : 0;
  if (self) g_selfMatch = match;
  xSemaphoreGive(g_mx);
  if (!self) qsoOnDecodes(out, nd, slot);
  g_decSeq = g_decSeq + 1;
  requestStatus();
  return nd;
}
static void publishRow() {
  const ftx_waterfall_t &w = g_mon.wf;
  if (w.num_blocks <= 0) return;
  const uint8_t *row = w.mag + (w.num_blocks - 1) * w.block_stride;
  xSemaphoreTake(g_mx, portMAX_DELAY);
  const int subs = w.time_osr * w.freq_osr;
  for (int i = 0; i < g_wfBins; i++) {          // strongest of the sub-rows of this symbol
    uint8_t m = 0;
    for (int k = 0; k < subs; k++) { const uint8_t v = row[k * w.num_bins + i]; if (v > m) m = v; }
    g_wfRow[i] = m;
  }
  xSemaphoreGive(g_mx);
  g_wfSeq = g_wfSeq + 1;
  if (hNet) xTaskNotifyGive(hNet);
}
static void runSelfTest() {
  postMsg("Self test: decoding the stored recording...");
  wfReset();
  memset(g_hist, 0, sizeof(g_hist));
  const int nb = SELFTEST_LEN / BLOCK < WF_BLOCKS ? SELFTEST_LEN / BLOCK : WF_BLOCKS;
  const int64_t t0 = esp_timer_get_time();
  for (int b = 0; b < nb; b++) {
    wfProcess(&SELFTEST_WAV[b * BLOCK]);
    if ((b & 3) == 0) vTaskDelay(1);
  }
  g_blkMs10 = (int)((esp_timer_get_time() - t0) / (nb * 100));
  const int nd = decodeSlot(0, true);
  char m[96];
  snprintf(m, sizeof(m), "Self test: %d decoded, %d of %d expected, decode %d ms, %d.%d ms per symbol",
           nd, g_selfMatch, SELFTEST_NEXPECT, g_decMs, g_blkMs10 / 10, g_blkMs10 % 10);
  Serial.println(m);
  for (int i = 0; i < g_decN; i++) {
    int ex = 99;
    for (int e = 0; e < SELFTEST_NEXPECT; e++) if (!strcmp(g_dec[i].text, SELFTEST_EXPECT[e])) ex = SELFTEST_SNR[e];
    Serial.printf("  %+4d (WSJT-X %+3d) %+5.1f %5d  %s\n", g_dec[i].snr, ex, g_dec[i].dt10 / 10.0f, g_dec[i].freq, g_dec[i].text);
  }
  Serial.printf("  candidates %d, sync search %d ms, a-priori %d decodes in %d ms (%s %s), osr time %d freq %d, min score %d\n",
                g_decCand, g_tFind, g_apN, g_tAp, g_apTestTo, g_apTestDe, DEC_TIME_OSR, DEC_FREQ_OSR, DEC_MIN_SCORE);
  for (int i = 0; i < g_decN; i++) if (g_dec[i].flags & 8) Serial.printf("  AP: %s\n", g_dec[i].text);
  Serial.printf("  AP: %d converged, failures LDPC %d, wrong bits %d, hard errors %d, CRC %d\n", g_apOk, g_apF[0], g_apF[1], g_apF[2], g_apF[3]);
  {                                             // profile one candidate: extraction only vs extraction + LDPC
    static ftx_candidate_t c1[4]; const int n1 = ftx_find_candidates(&g_mon.wf, 4, c1, DEC_MIN_SCORE);
    ftx_message_t mm; ftx_decode_status_t ss;
    int64_t a0 = esp_timer_get_time(); for (int r = 0; r < 20; r++) ftx_decode_candidate(&g_mon.wf, &c1[n1 - 1], 0, &mm, &ss);
    int64_t a1 = esp_timer_get_time(); for (int r = 0; r < 20; r++) ftx_decode_candidate(&g_mon.wf, &c1[n1 - 1], DEC_LDPC_ITER, &mm, &ss);
    int64_t a2 = esp_timer_get_time();
    Serial.printf("  per candidate: extract+normalise %lld us, with LDPC %lld us (ldpc_errors %d)\n", (a1 - a0) / 20, (a2 - a1) / 20, ss.ldpc_errors);
  }  Serial.printf("  free heap %u (min %u), stack left: dsp %u net %u audio %u radio %u\n", (unsigned)ESP.getFreeHeap(),
                (unsigned)ESP.getMinFreeHeap(), (unsigned)uxTaskGetStackHighWaterMark(hDsp), (unsigned)uxTaskGetStackHighWaterMark(hNet),
                (unsigned)uxTaskGetStackHighWaterMark(hAudio), (unsigned)uxTaskGetStackHighWaterMark(hRadio));
  postMsg(m);
  wfReset();
}
static void dspTask(void *) {
  static Block b;
  uint32_t slot = 0xFFFFFFFF; int next = 0; bool valid = true, done = false;
  for (;;) {
    if (g_selfTestReq) {
      g_selfTestReq = false;
      runSelfTest();
      xQueueReset(g_bq); slot = 0xFFFFFFFF;
    }
    if (xQueueReceive(g_bq, &b, pdMS_TO_TICKS(100)) != pdTRUE) continue;
    if (b.slot != slot) {
      slot = b.slot; next = 0; valid = true; done = false;
      wfReset();
    }
    if (done || b.idx >= DEC_AT_BLOCK || b.idx < next) continue;
    while (next < b.idx) { wfProcess(nullptr); next++; }   // dropped blocks -> silence
    if (b.flags & BF_TX) valid = false;
    wfProcess(b.s);
    next++;
    publishRow();
    if (next >= DEC_AT_BLOCK) {
      done = true;
      if (valid && g_timeOk) { g_decBusy = true; decodeSlot(slot, false); g_decBusy = false; }
    }
  }
}

// ======================================================== 9. QSO ENGINE ====
static void tokenize(const char *s, Tok &t) {
  t.n = 0;
  while (*s && t.n < 4) {
    while (*s == ' ') s++;
    if (!*s) break;
    int k = 0;
    while (*s && *s != ' ') { if (k < 13) t.t[t.n][k++] = *s; s++; }
    t.t[t.n][k] = 0; t.n++;
  }
}
static void stripCall(char *d, const char *s) {        // "<VU3GAO>" -> "VU3GAO"
  if (*s == '<') s++;
  int k = 0; while (*s && *s != '>' && k < 11) d[k++] = *s++;
  d[k] = 0;
}
static bool sameCall(const char *a, const char *b) { char x[12], y[12]; stripCall(x, a); stripCall(y, b); return x[0] && !strcmp(x, y); }
static bool isGrid(const char *g) {
  return strlen(g) == 4 && strcmp(g, "RR73") && g[0] >= 'A' && g[0] <= 'R' && g[1] >= 'A' && g[1] <= 'R' && isdigit((unsigned char)g[2]) && isdigit((unsigned char)g[3]);
}
static bool isReport(const char *r, int &v) {
  if ((r[0] == '+' || r[0] == '-') && isdigit((unsigned char)r[1]) && isdigit((unsigned char)r[2]) && !r[3]) { v = atoi(r); return true; }
  return false;
}
static bool isRReport(const char *r, int &v) { return r[0] == 'R' && isReport(r + 1, v); }
static int clampRpt(int v) { return v < -30 ? -30 : (v > 49 ? 49 : v); }

static bool qsoSetTx(const char *text) {        // caller holds g_mx
  ftx_message_t m;
  if (ftx_message_encode(&m, &g_hashIf, text) != FTX_MESSAGE_RC_OK) { Q.ok = false; return false; }
  ft8_encode(m.payload, Q.tones);
  strncpy(Q.text, text, sizeof(Q.text) - 1); Q.text[sizeof(Q.text) - 1] = 0;
  Q.ok = true;
  return true;
}
static void qsoCompose() {                      // caller holds g_mx
  char t[48];
  const int s = clampRpt(Q.sent);
  switch (Q.st) {
    case Q_CQ:    snprintf(t, sizeof(t), "CQ %s %s", S.call, S.grid); break;
    case Q_CALL:  snprintf(t, sizeof(t), "%s %s %s", Q.dx, S.call, S.grid); break;
    case Q_RPT:   snprintf(t, sizeof(t), "%s %s %c%02d", Q.dx, S.call, s < 0 ? '-' : '+', abs(s)); break;
    case Q_RRPT:  snprintf(t, sizeof(t), "%s %s R%c%02d", Q.dx, S.call, s < 0 ? '-' : '+', abs(s)); break;
    case Q_RR73: case Q_RR73S: snprintf(t, sizeof(t), "%s %s RR73", Q.dx, S.call); break;
    case Q_73:    snprintf(t, sizeof(t), "%s %s 73", Q.dx, S.call); break;
    default: Q.ok = false; Q.text[0] = 0; return;
  }
  if (!qsoSetTx(t)) { Q.st = Q_IDLE; postMsg("Cannot encode the message - check MY CALL / GRID"); }
}
static void qsoLog() {                          // caller holds g_mx
  if (Q.logged) return;
  Q.logged = true;
  if (g_logN == 10) { memmove(&g_log[0], &g_log[1], sizeof(LogQ) * 9); g_logN = 9; }
  LogQ &l = g_log[g_logN++];
  l.slot = (uint32_t)(utcUs() / SLOT_US); strncpy(l.call, Q.dx, 11); l.call[11] = 0; strncpy(l.grid, Q.grid, 4); l.grid[4] = 0;
  l.sent = clampRpt(Q.sent); l.rcvd = clampRpt(Q.rcvd); l.freq = S.txHz;
  g_logSeq = g_logSeq + 1;
}
static void qsoGo(int st) { Q.st = st; Q.tries = 0; qsoCompose(); requestStatus(); }

// one decoded message addressed to us by the station we work (or anyone, while calling CQ)
static bool qsoStep(const Tok &k, int snr) {
  int v;
  const char *x = k.n >= 3 ? k.t[2] : "";
  switch (Q.st) {
    case Q_CQ:
      if (k.n == 2 || isGrid(x) || isReport(x, v)) {
        stripCall(Q.dx, k.t[1]); strcpy(Q.grid, isGrid(x) ? x : ""); Q.sent = snr; Q.logged = false;
        if (isReport(x, v)) { Q.rcvd = v; qsoGo(Q_RRPT); } else qsoGo(Q_RPT);
        return true;
      }
      return false;
    case Q_CALL:
      if (isReport(x, v))  { Q.rcvd = v; Q.sent = snr; qsoGo(Q_RRPT); return true; }
      if (isRReport(x, v)) { Q.rcvd = v; qsoGo(Q_RR73); qsoLog(); return true; }
      if (!strcmp(x, "RR73") || !strcmp(x, "RRR") || !strcmp(x, "73")) { qsoGo(Q_73); qsoLog(); return true; }
      return false;
    case Q_RPT:
      if (isRReport(x, v) || isReport(x, v)) { Q.rcvd = v; qsoGo(Q_RR73); qsoLog(); return true; }
      if (!strcmp(x, "73") || !strcmp(x, "RR73")) { qsoLog(); Q.st = Q_IDLE; requestStatus(); return true; }
      return false;
    case Q_RRPT:
      if (!strcmp(x, "RR73") || !strcmp(x, "RRR") || !strcmp(x, "73")) { qsoGo(Q_73); qsoLog(); return true; }
      return false;
    case Q_RR73: case Q_RR73S:
      if (isRReport(x, v)) { Q.st = Q_RR73; Q.tries = 0; qsoCompose(); return true; }   // RR73 was lost: again
      if (!strcmp(x, "73")) { Q.st = Q_IDLE; requestStatus(); return true; }
      return false;
  }
  return false;
}
static void qsoOnDecodes(const Dec *d, int n, uint32_t slot) {
  xSemaphoreTake(g_mx, portMAX_DELAY);
  for (int i = 0; i < n; i++) {                 // flags for the UI
    Tok k; tokenize(d[i].text, k);
    uint8_t f = 0;
    if (k.n && !strcmp(k.t[0], "CQ")) f |= 1;
    if (k.n >= 2 && S.call[0] && sameCall(k.t[0], S.call)) f |= 2;
    if (Q.st != Q_IDLE && Q.dx[0] && k.n >= 2 && sameCall(k.t[1], Q.dx)) f |= 4;
    g_dec[i].flags = f;
  }
  if (Q.st != Q_IDLE && (slot & 1) != Q.parity) {
    int best = -1, bestSnr = -99;
    for (int i = 0; i < n; i++) {
      if (!(g_dec[i].flags & 2)) continue;
      Tok k; tokenize(d[i].text, k);
      if (Q.st != Q_CQ && !sameCall(k.t[1], Q.dx)) continue;
      if (d[i].snr > bestSnr) { bestSnr = d[i].snr; best = i; }
    }
    if (best >= 0) { Tok k; tokenize(d[best].text, k); qsoStep(k, d[best].snr); }
  }
  xSemaphoreGive(g_mx);
}
static void qsoAfterTx() {
  xSemaphoreTake(g_mx, portMAX_DELAY);
  if (Q.st == Q_73) Q.st = Q_IDLE;                       // 73 goes out once
  else if (Q.st == Q_RR73) Q.st = Q_RR73S;               // RR73 once; again only if asked
  else if (Q.st == Q_RR73S) Q.st = Q_IDLE;
  else if (Q.st != Q_IDLE && ++Q.tries >= (Q.st == Q_CQ ? CQ_MAX_TRIES : QSO_MAX_TRIES)) {
    Q.st = Q_IDLE;
    xSemaphoreGive(g_mx);
    postMsg("No reply - transmitter stopped");
    requestStatus();
    return;
  }
  xSemaphoreGive(g_mx);
  requestStatus();
}
static bool stationOk() { return S.call[0] && isGrid(S.grid); }
// a-priori bits for the next decode: our call (and the DX call once a QSO is under way)
static bool apBuild(int8_t ap[77], char *to, char *de) {
  bool two;
  xSemaphoreTake(g_mx, portMAX_DELAY);
  const uint8_t st = Q.st;
  two = st != Q_CQ && Q.dx[0];
  if (st == Q_IDLE || !S.call[0]) { xSemaphoreGive(g_mx); return false; }
  strcpy(to, S.call);
  if (two) strcpy(de, Q.dx); else de[0] = 0;
  xSemaphoreGive(g_mx);
  return apBits(ap, to, de);
}
static bool apBits(int8_t ap[77], const char *to, const char *de) {
  char text[48];
  snprintf(text, sizeof(text), "%s %s RRR", to, de[0] ? de : "VU2AAA");
  ftx_message_t m;
  if (ftx_message_encode(&m, &g_hashIf, text) != FTX_MESSAGE_RC_OK || ftx_message_get_i3(&m) != 1) return false;
  for (int i = 0; i < 77; i++) ap[i] = -1;
  const int known = de[0] ? 58 : 29;            // c28 r1 (c28 r1): the calls
  for (int i = 0; i < known; i++) ap[i] = (m.payload[i / 8] >> (7 - i % 8)) & 1;
  for (int i = 74; i < 77; i++) ap[i] = (m.payload[i / 8] >> (7 - i % 8)) & 1;   // i3 = 1
  return true;
}
static int nextParity() {                       // a TX that can still start in this slot, else the next one
  const int64_t u = utcUs();
  const uint32_t slot = (uint32_t)(u / SLOT_US);
  return ((u % SLOT_US) / 1000 < TX_LATE_MS - 300) ? (slot & 1) : ((slot + 1) & 1);
}
static volatile bool g_cqPending = false;       // CQ pressed while a different message was on the air
static void qsoCq() {
  if (!stationOk()) { postMsg("Set MY CALL and MY GRID first"); return; }
  xSemaphoreTake(g_mx, portMAX_DELAY);
  // Never rewrite the QSO state / tone table while the TX interrupt is running a different
  // message: park the request, the radio task applies it as soon as the transmission has ended.
  if (g_txActive && Q.st != Q_CQ) {
    g_cqPending = true;
    xSemaphoreGive(g_mx);
    postMsg("CQ will start after this transmission");
    requestStatus();
    return;
  }
  g_cqPending = false;
  if (Q.st == Q_CQ) { Q.st = Q_IDLE; g_txAbort = true; }      // CQ off also stops a CQ on the air
  else { Q.dx[0] = 0; Q.grid[0] = 0; Q.logged = false; Q.parity = nextParity(); qsoGo(Q_CQ); }
  xSemaphoreGive(g_mx);
  requestStatus();
}
static void qsoReply(uint16_t id) {             // the user tapped a decode
  if (!stationOk()) { postMsg("Set MY CALL and MY GRID first"); return; }
  xSemaphoreTake(g_mx, portMAX_DELAY);
  const Dec *d = nullptr;
  for (int i = 0; i < g_decN; i++) if (g_dec[i].id == id) d = &g_dec[i];
  if (!d || g_decSelf) { xSemaphoreGive(g_mx); postMsg("That decode is gone - pick a newer one"); return; }
  Tok k; tokenize(d->text, k);
  int v;
  Q.logged = false; Q.sent = d->snr; Q.rcvd = 0; Q.grid[0] = 0;
  Q.parity = (g_decSlot + 1) & 1;               // answer in the other half-minute
  if (k.n >= 2 && !strcmp(k.t[0], "CQ")) {      // "CQ CALL GRID" or "CQ DX CALL GRID"
    const int c = (k.n == 4) ? 2 : 1;
    stripCall(Q.dx, k.t[c]);
    if (c + 1 < k.n && isGrid(k.t[c + 1])) strcpy(Q.grid, k.t[c + 1]);
    qsoGo(Q_CALL);
  } else if (k.n >= 2 && sameCall(k.t[0], S.call)) {      // someone called us
    stripCall(Q.dx, k.t[1]);
    const char *x = k.n >= 3 ? k.t[2] : "";
    if (isGrid(x)) strcpy(Q.grid, x);
    if (isRReport(x, v)) { Q.rcvd = v; qsoGo(Q_RR73); qsoLog(); }
    else if (isReport(x, v)) { Q.rcvd = v; qsoGo(Q_RRPT); }
    else qsoGo(Q_RPT);
  } else if (k.n >= 2) {                        // a station working someone else: call it
    stripCall(Q.dx, k.t[1]);
    if (k.n >= 3 && isGrid(k.t[2])) strcpy(Q.grid, k.t[2]);
    qsoGo(Q_CALL);
  }
  xSemaphoreGive(g_mx);
  requestStatus();
}

// ======================================================== 10. TRANSMIT ====
static int clCount();
static void transmit() {
  xSemaphoreTake(g_mx, portMAX_DELAY);
  memcpy(g_txTones, Q.tones, FT8_NN);
  xSemaphoreGive(g_mx);
  g_txMode = S.mode;
  loPlan();
  g_txBase = (int32_t)S.txHz * 1024;
  g_txTick = 0; g_dsErr = 0; g_dsCur = -1;
  g_dsTgt = gfskTarget(0); g_dsK = lvFind(g_dsTgt);
  if (g_dsK > g_nLv - 2) g_dsK = g_nLv - 2;
  I2S0.tx_clkm_div_conf.val = g_txMode ? g_lv[g_dsK].reg : g_snapReg[g_txTones[0]];
  g_txAbort = false;
  g_isrCyc = 0; g_isrMax = 0; g_isrN = 0;
  g_txActive = true;
  loSetDrive(0);
  digitalWrite(PIN_TXEN, HIGH);                 // PA on
  digitalWrite(PIN_LED, LOW);
  gptimer_set_raw_count(g_tim, 0);
  gptimer_start(g_tim);
  const int64_t txT0 = esp_timer_get_time();
  Serial.printf("TX start %s mode=%d base=%d Hz\n", Q.text, g_txMode, S.txHz);
  requestStatus();
  for (int lv = 1; lv <= TX_DRIVE; lv++) { vTaskDelay(pdMS_TO_TICKS(TX_RAMP_MS)); loSetDrive(lv); }   // soft start
  while (g_txTick < TX_TOTAL && !g_txAbort) vTaskDelay(pdMS_TO_TICKS(10));
  for (int lv = TX_DRIVE - 1; lv >= 0; lv--) { loSetDrive(lv); vTaskDelay(pdMS_TO_TICKS(TX_RAMP_MS)); }  // soft stop
  digitalWrite(PIN_TXEN, LOW);                  // PA off
  vTaskDelay(1);
  gptimer_stop(g_tim);
  I2S0.tx_clkm_div_conf.val = g_rxReg;
  loSetDrive(RX_DRIVE);
  digitalWrite(PIN_LED, HIGH);
  g_txActive = false;
  Serial.printf("TX end   ticks=%u (%u expected) %lld ms%s, ISR avg %u max %u cycles = %.1f%% CPU, heap %u (min %u), phones %d\n", (unsigned)g_txTick,
                (unsigned)TX_TOTAL, (long long)((esp_timer_get_time() - txT0) / 1000), g_txAbort ? " ABORTED" : "",
                (unsigned)(g_isrN ? g_isrCyc / g_isrN : 0), (unsigned)g_isrMax,
                g_isrN ? 100.0 * (g_isrCyc / (double)g_isrN) * TX_TICK_HZ / 160e6 : 0.0,
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(), clCount());
  requestStatus();
}
static void radioTask(void *) {
  uint32_t lastSlot = 0xFFFFFFFF; bool sent = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(5));
    if (!g_timeOk || !g_tim) continue;
    const int64_t u = utcUs();
    const uint32_t slot = (uint32_t)(u / SLOT_US);
    const int tin = (int)((u % SLOT_US) / 1000);
    if (slot != lastSlot) { lastSlot = slot; sent = false; requestStatus(); }
    // re-checked every 5 ms until TX_LATE_MS, so a CQ pressed early in the slot goes out at once
    if (sent || tin < TX_START_MS - 20 || tin >= TX_LATE_MS) continue;
    if (g_decBusy) continue;                    // the reply depends on the decode still running
    xSemaphoreTake(g_mx, portMAX_DELAY);
    const bool want = Q.st != Q_IDLE && Q.ok && (slot & 1) == Q.parity && stationOk();
    xSemaphoreGive(g_mx);
    if (!want) continue;
    for (;;) {                                  // exact start: sleep, then spin the last 2 ms
      const int t2 = (int)((utcUs() % SLOT_US) / 1000);
      if (t2 >= TX_START_MS || t2 < tin) break;
      if (TX_START_MS - t2 > 2) vTaskDelay(1);
    }
    sent = true;
    transmit();
    qsoAfterTx();
    if (g_cqPending) { g_cqPending = false; qsoCq(); }      // CQ was pressed during that transmission
  }
}

// ======================================================= 11. WEB / UI ======
static int clCount() { int n = 0; for (auto &c : g_cl) if (c.fd >= 0) n++; return n; }
// Frames are handed to the server task without waiting (a slow phone can never stall the radio
// or the server).  Each frame owns a copy of its data; waterfall rows are dropped while one is
// still queued, everything else after WS_MAX_INFLIGHT.
static void wsDone(esp_err_t, int, void *arg) {
  WsOut *o = (WsOut *)arg;
  portENTER_CRITICAL(&g_wsMux);
  if (g_inflight[o->ci] > 0) g_inflight[o->ci] = g_inflight[o->ci] - 1;
  portEXIT_CRITICAL(&g_wsMux);
  free(o);
}
static bool wsSendTo(int ci, int fd, httpd_ws_type_t type, const uint8_t *p, size_t n, bool droppable) {
  portENTER_CRITICAL(&g_wsMux);
  const int q = g_inflight[ci];
  const bool ok = q < (droppable ? 1 : WS_MAX_INFLIGHT);
  if (ok) g_inflight[ci] = q + 1;
  portEXIT_CRITICAL(&g_wsMux);
  if (!ok) return false;
  WsOut *o = (WsOut *)malloc(sizeof(WsOut) + n);
  if (o) {
    o->ci = ci; o->n = n; memcpy(o->data, p, n);
    httpd_ws_frame_t f = {};
    f.final = true; f.type = type; f.payload = o->data; f.len = n;
    if (httpd_ws_send_data_async(g_httpd, fd, &f, wsDone, o) == ESP_OK) return true;
    free(o);
  }
  portENTER_CRITICAL(&g_wsMux);
  if (g_inflight[ci] > 0) g_inflight[ci] = g_inflight[ci] - 1;
  portEXIT_CRITICAL(&g_wsMux);
  return false;
}
static int clipState() {
  const uint32_t c = g_clipN, n = g_smpN;
  g_clipN = 0; g_smpN = 0;
  if (c == 0) return 0;
  return (n > 0 && c * 10 > n * 9) ? 2 : 1;
}
static const char *const QST[] = {"IDLE", "CQ", "CALL", "RPT", "RRPT", "RR73", "RR73", "73"};
static int buildStatus(char *b, size_t sz) {
  xSemaphoreTake(g_mx, portMAX_DELAY);
  const int n = snprintf(b, sz,
    "{\"ty\":\"s\",\"tok\":%d,\"utc\":%.0f,\"tx\":%d,\"st\":\"%s\",\"dx\":\"%s\",\"dg\":\"%s\",\"msg\":\"%s\",\"par\":%d,\"try\":%d,"
    "\"my\":\"%s\",\"gr\":\"%s\",\"fo\":%d,\"md\":%d,\"gap\":%.1f,\"serr\":%.2f,\"sb\":%.1f,\"dms\":%d,\"nd\":%d,\"nc\":%d,\"dt\":%d,"
    "\"clip\":%d,\"lvl\":%d,\"heap\":%u,\"drop\":%u,\"rxo\":%.1f,\"self\":%d,\"ap\":%d}",
    g_timeOk ? 1 : 0, g_timeOk ? (double)(utcUs() / 1000) : 0.0, g_txActive ? 1 : 0, QST[Q.st], Q.dx, Q.grid,
    Q.st != Q_IDLE ? Q.text : "", Q.parity, Q.tries, S.call, S.grid, S.txHz, S.mode,
    g_gapWorst / 1024.0, g_snapErr / 1024.0, g_snapBase / 1024.0, g_decMs, g_decN, g_decCand, g_dtMed,
    clipState(), (int)g_rxDb, (unsigned)ESP.getFreeHeap(), (unsigned)g_dropN, g_rxFq / 1024.0, g_selfMatch, g_apN);
  xSemaphoreGive(g_mx);
  return n;
}
static int buildDecodes(char *b, size_t sz) {
  xSemaphoreTake(g_mx, portMAX_DELAY);
  int k = snprintf(b, sz, "{\"ty\":\"d\",\"sl\":%u,\"ms\":%d,\"self\":%d,\"d\":[", (unsigned)g_decSlot, g_decMs, g_decSelf ? 1 : 0);
  for (int i = 0; i < g_decN && k < (int)sz - 80; i++)
    k += snprintf(b + k, sz - k, "%s[%u,%d,%d,%u,%u,\"%s\"]", i ? "," : "", g_dec[i].id, g_dec[i].snr, g_dec[i].dt10,
                  g_dec[i].freq, g_dec[i].flags, g_dec[i].text);
  k += snprintf(b + k, sz - k, "]}");
  xSemaphoreGive(g_mx);
  return k;
}
static int buildLog(char *b, size_t sz) {
  xSemaphoreTake(g_mx, portMAX_DELAY);
  int k = snprintf(b, sz, "{\"ty\":\"log\",\"q\":[");
  for (int i = 0; i < g_logN && k < (int)sz - 80; i++)
    k += snprintf(b + k, sz - k, "%s[%u,\"%s\",\"%s\",%d,%d,%u]", i ? "," : "", (unsigned)g_log[i].slot, g_log[i].call,
                  g_log[i].grid, g_log[i].sent, g_log[i].rcvd, g_log[i].freq);
  k += snprintf(b + k, sz - k, "],\"my\":\"%s\",\"gr\":\"%s\"}", S.call, S.grid);
  xSemaphoreGive(g_mx);
  return k;
}
static void clRemove(int fd);
static volatile bool g_logReq = false;
static void netTask(void *) {                   // the ONLY task that writes to the sockets
  static char sb[2400];                         // largest frame: 32 decodes x ~60 bytes
  static uint8_t wb[4 + sizeof(g_wfRow)];
  uint32_t wfSent = 0, decSent = 0, logSent = 0, msgSent = 0, lastStat = 0, lowSince = 0;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
    const uint32_t now = millis();
    int fds[MAX_CLIENTS], cis[MAX_CLIENTS], nf = 0, stale[MAX_CLIENTS], ns = 0;
    xSemaphoreTake(g_clMx, portMAX_DELAY);
    for (int i = 0; i < MAX_CLIENTS; i++) {
      const WsClient &c = g_cl[i];
      if (c.fd < 0) continue;
      if ((int32_t)(now - c.lastRx) > CLIENT_STALE_MS) stale[ns++] = c.fd; else { cis[nf] = i; fds[nf++] = c.fd; }
    }
    xSemaphoreGive(g_clMx);
    if (now - lastStat >= 1000) { lastStat = now; g_statusReq = true; }
    const uint32_t heap = ESP.getFreeHeap();
    if (heap < HEAP_PANIC && nf + ns > 0) {      // the link is dead and its buffers eat the heap:
      if (!lowSince) lowSince = now ? now : 1;   // drop the phones (abortive close frees them at once)
      if (now - lowSince >= HEAP_PANIC_MS) {
        Serial.printf("heap %u < %u for %u ms: closing %d phone(s)\n", (unsigned)heap, HEAP_PANIC, (unsigned)(now - lowSince), nf);
        for (int i = 0; i < nf; i++) stale[ns++] = fds[i];
        nf = 0; lowSince = 0; g_heapResets = g_heapResets + 1;
      }
    } else lowSince = 0;
    if (nf) {
      if (g_statusReq && heap > HEAP_STATUS) {
        g_statusReq = false;
        const int n = buildStatus(sb, sizeof(sb));
        for (int i = 0; i < nf; i++) wsSendTo(cis[i], fds[i], HTTPD_WS_TYPE_TEXT, (const uint8_t *)sb, n, false);
      }
      if (g_wfSeq != wfSent && heap > HEAP_WF) {
        wfSent = g_wfSeq;
        wb[0] = 2; wb[1] = (uint8_t)wfSent; wb[2] = (uint8_t)g_wfBins; wb[3] = (uint8_t)(g_wfBins >> 8);
        xSemaphoreTake(g_mx, portMAX_DELAY); memcpy(wb + 4, g_wfRow, g_wfBins); xSemaphoreGive(g_mx);
        for (int i = 0; i < nf; i++) wsSendTo(cis[i], fds[i], HTTPD_WS_TYPE_BINARY, wb, 4 + g_wfBins, true);
      }
      if (g_decSeq != decSent && heap > HEAP_BULK) {
        decSent = g_decSeq;
        const int n = buildDecodes(sb, sizeof(sb));
        for (int i = 0; i < nf; i++) wsSendTo(cis[i], fds[i], HTTPD_WS_TYPE_TEXT, (const uint8_t *)sb, n, false);
      }
      if ((g_logSeq != logSent || g_logReq) && heap > HEAP_BULK) {
        logSent = g_logSeq; g_logReq = false;
        const int n = buildLog(sb, sizeof(sb));
        for (int i = 0; i < nf; i++) wsSendTo(cis[i], fds[i], HTTPD_WS_TYPE_TEXT, (const uint8_t *)sb, n, false);
      }
      if (g_msgSeq != msgSent && heap > HEAP_BULK) {
        msgSent = g_msgSeq;
        char m[sizeof(g_msg)];
        portENTER_CRITICAL(&g_msgMux); memcpy(m, g_msg, sizeof(m)); portEXIT_CRITICAL(&g_msgMux);
        const int n = snprintf(sb, sizeof(sb), "{\"ty\":\"m\",\"t\":\"%s\"}", m);
        for (int i = 0; i < nf; i++) wsSendTo(cis[i], fds[i], HTTPD_WS_TYPE_TEXT, (const uint8_t *)sb, n, false);
      }
    }
    for (int i = 0; i < ns; i++) { httpd_sess_trigger_close(g_httpd, stale[i]); clRemove(stale[i]); }
  }
}

static void clAdd(int fd) {
  int evict = -1;
  xSemaphoreTake(g_clMx, portMAX_DELAY);
  WsClient *slot = nullptr;
  for (auto &c : g_cl) if (c.fd == fd) slot = &c;
  if (!slot) for (auto &c : g_cl) if (c.fd < 0) { slot = &c; break; }
  if (!slot) {
    slot = &g_cl[0];
    for (auto &c : g_cl) if ((int32_t)(c.lastRx - slot->lastRx) < 0) slot = &c;
    evict = slot->fd;
  }
  slot->fd = fd; slot->lastRx = millis();
  portENTER_CRITICAL(&g_wsMux); g_inflight[slot - g_cl] = 0; portEXIT_CRITICAL(&g_wsMux);
  const int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  struct timeval tv = {0, 300000};               // a blocked send gives up after 0.3 s
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  struct linger lg = {1, 0};                     // close = RST: a dead phone's unsent data is freed at once
  setsockopt(fd, SOL_SOCKET, SO_LINGER, &lg, sizeof(lg));
  xSemaphoreGive(g_clMx);
  if (evict >= 0) httpd_sess_trigger_close(g_httpd, evict);
  g_logReq = true; g_decSeq = g_decSeq + 1;     // a new phone gets the log and the last decodes
  requestStatus();
}
static void clRemove(int fd) {
  xSemaphoreTake(g_clMx, portMAX_DELAY);
  for (auto &c : g_cl) if (c.fd == fd) c.fd = -1;
  xSemaphoreGive(g_clMx);
}
static void clSeen(int fd) {
  bool known = false;
  for (auto &c : g_cl) if (c.fd == fd) { c.lastRx = millis(); known = true; }
  if (!known) clAdd(fd);
}

static void prefsSave();
// commands (WebSocket text):
//   T<ms> phone clock   P heartbeat   S status   L log
//   M<CALL> <GRID> station   F<Hz> TX offset   W0/W1 TX mode SNAP / SMOOTH
//   C call CQ (again = stop)   Q<id> answer decode <id>   H halt   A align clock   X self test
static void handleCmd(char *s) {
  const long v = atol(s + 1);
  switch (s[0]) {
    case 'T': timeSample(atoll(s + 1)); return;
    case 'P': return;
    case 'S': requestStatus(); return;
    case 'L': g_logReq = true; if (hNet) xTaskNotifyGive(hNet); return;
    case 'C': qsoCq(); return;
    case 'Q': qsoReply((uint16_t)v); return;
    case 'H':
      g_cqPending = false;
      xSemaphoreTake(g_mx, portMAX_DELAY); Q.st = Q_IDLE; xSemaphoreGive(g_mx);
      g_txAbort = true; requestStatus(); return;
    case 'X': g_selfTestReq = true; return;
    case 'A':
      if (g_decN >= 3 && !g_decSelf) {
        timeAdjust(-(int64_t)g_dtMed * 10000);
        char m[64]; snprintf(m, sizeof(m), "Clock moved by %+.2f s", -g_dtMed / 100.0); postMsg(m);
      } else postMsg("ALIGN needs at least 3 decodes");
      return;
    case 'F': if (v >= TX_MIN_HZ && v <= TX_MAX_HZ) { S.txHz = (int16_t)v; if (!g_txActive) loPlan(); } else return; break;   // a TX in progress keeps its plan
    case 'W': S.mode = s[1] == '1' ? 1 : 0; break;
    case 'M': {
      char call[16] = "", grid[8] = "";
      sscanf(s + 1, "%15s %7s", call, grid);
      for (char *p = call; *p; p++) *p = toupper((unsigned char)*p);
      for (char *p = grid; *p; p++) *p = toupper((unsigned char)*p);
      char test[48]; ftx_message_t m;
      snprintf(test, sizeof(test), "CQ %s %s", call, grid);
      if (strlen(call) < 3 || strlen(call) > 11 || !isGrid(grid) || ftx_message_encode(&m, &g_hashIf, test) != FTX_MESSAGE_RC_OK) {
        postMsg("Invalid call or grid (grid = 4 characters, e.g. MK82)"); return;
      }
      xSemaphoreTake(g_mx, portMAX_DELAY);
      strcpy(S.call, call); strcpy(S.grid, grid);
      xSemaphoreGive(g_mx);
      postMsg("Station saved");
      break;
    }
    default: return;
  }
  g_prefsDirty = true; g_prefsStamp = millis();
  requestStatus();
}

extern const char PAGE[] PROGMEM;
static esp_err_t closeAfter(httpd_req_t *req, esp_err_t r) {
  httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
  return r;
}
static esp_err_t pageHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return closeAfter(req, httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN));
}
static esp_err_t emptyHandler(httpd_req_t *req) {
  httpd_resp_set_status(req, "204 No Content");
  return closeAfter(req, httpd_resp_send(req, NULL, 0));
}
static esp_err_t wsHandler(httpd_req_t *req) {
  const int fd = httpd_req_to_sockfd(req);
  if (req->method == HTTP_GET) { clAdd(fd); return ESP_OK; }
  httpd_ws_frame_t f = {};
  esp_err_t r = httpd_ws_recv_frame(req, &f, 0);
  if (r != ESP_OK) return r;
  clSeen(fd);
  uint8_t buf[64];
  if (f.len == 0) return ESP_OK;
  if (f.len >= sizeof(buf)) {
    size_t left = f.len;
    while (left) { const size_t k = left > sizeof(buf) ? sizeof(buf) : left; f.payload = buf; if (httpd_ws_recv_frame(req, &f, k) != ESP_OK) break; left -= k; }
    return ESP_OK;
  }
  f.payload = buf;
  r = httpd_ws_recv_frame(req, &f, f.len);
  if (r != ESP_OK) return r;
  buf[f.len] = 0;
  if (f.type == HTTPD_WS_TYPE_TEXT) handleCmd((char *)buf);
  return ESP_OK;
}
static esp_err_t notFound(httpd_req_t *req, httpd_err_code_t) {
  const char *u = req->uri;
  const char *body = nullptr, *type = "text/plain";
  if (strstr(u, "generate_204") || strstr(u, "gen_204")) {
    httpd_resp_set_status(req, "204 No Content");
    return closeAfter(req, httpd_resp_send(req, NULL, 0));
  }
  if (strstr(u, "hotspot-detect") || strstr(u, "library/test/success")) {
    body = "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>"; type = "text/html";
  } else if (strstr(u, "connecttest.txt")) body = "Microsoft Connect Test";
  else if (strstr(u, "ncsi.txt"))         body = "Microsoft NCSI";
  else if (strstr(u, "success.txt"))      body = "success\n";
  if (body) {
    httpd_resp_set_type(req, type);
    return closeAfter(req, httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN));
  }
  httpd_resp_set_status(req, "302 Found");
  httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
  return closeAfter(req, httpd_resp_send(req, "", 0));
}
static void onClose(httpd_handle_t, int fd) { clRemove(fd); close(fd); }
static void webStart() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.stack_size = 6144;
  cfg.max_uri_handlers = 4;
  cfg.max_open_sockets = 4;
  cfg.lru_purge_enable = true;                  // dead sockets can never lock a reconnecting phone out
  cfg.recv_wait_timeout = 3;
  cfg.send_wait_timeout = 1;
  cfg.close_fn = onClose;
  if (httpd_start(&g_httpd, &cfg) != ESP_OK) { Serial.println("HTTP server failed"); return; }
  httpd_uri_t u = {};
  u.method = HTTP_GET;
  u.uri = "/";            u.handler = pageHandler;  httpd_register_uri_handler(g_httpd, &u);
  u.uri = "/favicon.ico"; u.handler = emptyHandler; httpd_register_uri_handler(g_httpd, &u);
  httpd_uri_t ws = {}; ws.uri = "/ws"; ws.method = HTTP_GET; ws.handler = wsHandler; ws.is_websocket = true;
  httpd_register_uri_handler(g_httpd, &ws);
  httpd_register_err_handler(g_httpd, HTTPD_404_NOT_FOUND, notFound);
}

// =================================================== SETTINGS STORAGE ======
static void prefsLoad() {
  prefs.begin("ft8pixie", false);
  prefs.getString("call", S.call, sizeof(S.call));
  prefs.getString("grid", S.grid, sizeof(S.grid));
  S.txHz = prefs.getShort("txhz", DEFAULT_TX_HZ);
  S.mode = prefs.getUChar("mode", 1);
  prefs.end();
  if (S.txHz < TX_MIN_HZ || S.txHz > TX_MAX_HZ) S.txHz = DEFAULT_TX_HZ;
  if (S.mode > 1) S.mode = 1;
  if (!isGrid(S.grid)) S.grid[0] = 0;
}
static void prefsSave() {
  prefs.begin("ft8pixie", false);
  prefs.putString("call", S.call); prefs.putString("grid", S.grid);
  prefs.putShort("txhz", S.txHz); prefs.putUChar("mode", S.mode);
  prefs.end();
}

// ======================================================= SETUP / LOOP ======
SET_LOOP_TASK_STACK_SIZE(4096);                 // loop(): DNS and the serial console
void setup() {
  pinMode(PIN_TXEN, OUTPUT); digitalWrite(PIN_TXEN, LOW);      // PA off first
  pinMode(PIN_LED, OUTPUT);  digitalWrite(PIN_LED, HIGH);
  Serial.begin(115200);
  prefsLoad();
  g_mx = xSemaphoreCreateMutex();
  g_clMx = xSemaphoreCreateMutex();
  for (auto &c : g_cl) { c.fd = -1; c.lastRx = 0; }
  Q.st = Q_IDLE;
  loBuildTable();
  loPlan();
  loInit();
  txTimerInit();
  g_bq = xQueueCreate(BLOCK_QLEN, sizeof(Block));
  const bool monOk = monitorStart();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, MAX_CLIENTS);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_TXPOWER);
  esp_wifi_set_ps(WIFI_PS_NONE);
  if (esp_wifi_set_inactive_time(WIFI_IF_AP, AP_INACTIVE_S) != ESP_OK) Serial.println("AP inactive time not set");
  dns.start(53, "*", WiFi.softAPIP());
  webStart();
  if (!adcStart()) Serial.println("ADC start failed");

  xTaskCreate(netTask,   "net",   3072, NULL, 6,  &hNet);
  xTaskCreate(audioTask, "audio", 2560, NULL, 9,  &hAudio);
  xTaskCreate(dspTask,   "dsp",   5120, NULL, 3,  &hDsp);
  xTaskCreate(radioTask, "radio", 4096, NULL, 10, &hRadio);
  Serial.printf("GAO 40m QRP WiFi FT8 Pixie ready: \"%s\"  http://%s/\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  Serial.printf("  %d divider levels, RX LO %+.1f Hz, waterfall %s, free heap %u\n", g_nLv, g_rxFq / 1024.0,
                monOk ? "ok" : "OUT OF MEMORY", (unsigned)ESP.getFreeHeap());
}

void loop() {
  dns.processNextRequest();
  const uint32_t now = millis();
  if (g_prefsDirty && !g_txActive && (now - g_prefsStamp) > 3000) { g_prefsDirty = false; prefsSave(); }
  // serial console: 'x' = self test, '?' = state, '!<cmd>' = any phone command (e.g. !T<ms>, !C, !H)
  static char line[64]; static int ln = 0;
  while (Serial.available()) {
    const int c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n' && ln < (int)sizeof(line) - 1) { line[ln++] = (char)c; continue; }
    line[ln] = 0; ln = 0;
    if (!strcmp(line, "x") || !strcmp(line, "X")) { g_apTestTo[0] = 0; g_selfTestReq = true; }
    else if (!strncmp(line, "xa ", 3)) {            // self test with a-priori calls: xa <TO> [DE]
      g_apTestDe[0] = 0; sscanf(line + 3, "%11s %11s", g_apTestTo, g_apTestDe); g_apTestAll = false; g_selfTestReq = true;
    } else if (!strncmp(line, "xa* ", 4)) {          // same, also on candidates that decoded normally (AP check)
      g_apTestDe[0] = 0; sscanf(line + 4, "%11s %11s", g_apTestTo, g_apTestDe); g_apTestAll = true; g_selfTestReq = true;
    }
    else if (!strcmp(line, "?")) {
      const int64_t u = utcUs();
      Serial.printf("? t=%lld.%03d slot=%u st=%s tx=%d tick=%u ok=%d par=%d tries=%d heap=%u min=%u drop=%u phones=%d hreset=%u msg=\"%s\"\n",
        (long long)(u / 1000000), (int)((u / 1000) % 1000), (unsigned)(u / SLOT_US), QST[Q.st], g_txActive ? 1 : 0,
        (unsigned)g_txTick, Q.ok ? 1 : 0, Q.parity, Q.tries, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
        (unsigned)g_dropN, clCount(), (unsigned)g_heapResets, Q.text);
    } else if (line[0] == '!') handleCmd(line + 1);
  }
  delay(2);
}

// ============================================================ WEB PAGE =====
const char PAGE[] PROGMEM = R"PAGE(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#0a1628">
<title>VU3GAO 40m_QRP_Wifi_FT8_Pixie</title>
<style>
:root{--bg1:#0a1628;--bg2:#12284a;--panel:#12284a;--panel2:#16345f;--line:#244a7c;--blue:#1e88e5;--blue2:#42a5f5;--blue3:#1565c0;--lite:#90caf9;--text:#e6f0ff;--muted:#8fa8cc;--green:#8fd68f;--red:#e0604a;--amber:#ffc61a;--amber2:#ffe066;--amber3:#e0a800;--ink:#1b1400;--vh:1vh}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%}
body{height:calc(var(--vh)*100);display:flex;flex-direction:column;overflow:hidden;color:var(--text);font-family:Georgia,"Palatino Linotype",serif;
 background:radial-gradient(700px 400px at 50% -120px,rgba(66,165,245,.22),transparent 70%),linear-gradient(180deg,var(--bg2),var(--bg1) 60%)}
button{font-family:ui-monospace,Consolas,monospace;cursor:pointer}
.rail{flex:0 0 auto;background:linear-gradient(180deg,#173a6b,#0f2444);border-bottom:2px solid var(--blue2);padding-top:env(safe-area-inset-top)}
.rail .in{display:flex;align-items:center;gap:8px;height:42px;max-width:560px;margin:0 auto;padding:0 10px}
.brand{flex:1;min-width:0;color:var(--lite);font-weight:700;font-size:15px;letter-spacing:.02em;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.brand small{display:block;color:var(--muted);font-size:10px;letter-spacing:.14em;font-weight:400}
.badge{font:700 12px ui-monospace,Consolas,monospace;letter-spacing:.1em;padding:4px 10px;border-radius:999px;background:#0a1628;border:1px solid var(--line);color:var(--muted)}
.badge.rx{background:var(--green);color:#0b2a12;border-color:var(--green)}
.badge.tx{background:var(--amber);color:var(--ink);border-color:var(--amber2);box-shadow:0 0 12px rgba(255,198,26,.6)}
.badge.dec{background:var(--lite);color:#0a1628;border-color:var(--lite)}
.gear{width:34px;height:34px;border-radius:9px;border:1px solid var(--line);background:#0f2444;color:var(--lite);font-size:18px;line-height:1}
main{flex:1 1 auto;min-height:0;width:100%;max-width:560px;margin:0 auto;display:flex;flex-direction:column;gap:7px;padding:7px 10px calc(6px + env(safe-area-inset-bottom))}
.panel{background:linear-gradient(180deg,var(--panel2),var(--panel));border:1px solid var(--line);border-radius:12px;padding:8px;box-shadow:0 6px 16px rgba(0,0,0,.35)}
.disp{background:#050b14;border:1px solid var(--line);border-radius:10px;padding:6px 10px 6px;box-shadow:inset 0 0 18px rgba(0,0,0,.8)}
.disp.txm{border-color:var(--amber3);box-shadow:inset 0 0 18px rgba(0,0,0,.8),0 0 14px rgba(255,198,26,.35)}
.dtop{display:flex;justify-content:space-between;align-items:center;color:var(--muted);font:600 10.5px ui-monospace,Consolas,monospace;letter-spacing:.18em;text-transform:uppercase}
.drow{display:flex;align-items:baseline;justify-content:space-between;gap:8px}
.dnum{font:700 40px/1.05 ui-monospace,Consolas,monospace;color:var(--lite);text-shadow:0 0 14px rgba(66,165,245,.6);letter-spacing:.04em}
.txm .dnum{color:var(--amber);text-shadow:0 0 14px rgba(255,198,26,.6)}
.du{font-size:14px;color:var(--muted);margin-left:4px}
#clk{font:700 18px ui-monospace,Consolas,monospace;color:var(--text)}
.slot{position:relative;height:16px;border-radius:8px;background:#0a1628;border:1px solid var(--line);overflow:hidden;margin-top:4px}
.slot i{position:absolute;left:0;top:0;bottom:0;width:0;background:linear-gradient(90deg,var(--blue3),var(--blue2))}
.slot.tx i{background:linear-gradient(90deg,var(--amber3),var(--amber))}
.slot span{position:absolute;inset:0;text-align:center;font:700 10px/14px ui-monospace,Consolas,monospace;letter-spacing:.12em;color:#fff;text-shadow:0 1px 2px #000}
.wfw{position:relative;margin-top:6px;border-radius:8px;overflow:hidden;border:1px solid var(--line);background:#000;height:66px}
#wf{display:block;width:100%;height:100%;image-rendering:pixelated}
#txm{position:absolute;top:0;bottom:0;width:3px;background:rgba(255,198,26,.9);box-shadow:0 0 6px var(--amber);pointer-events:none}
.wfl{position:absolute;left:4px;right:4px;bottom:1px;display:flex;justify-content:space-between;font:9px ui-monospace,Consolas,monospace;color:rgba(255,255,255,.6);pointer-events:none}
.lab{display:flex;justify-content:space-between;align-items:center;gap:8px;color:#a9c1e6;font:11px ui-monospace,Consolas,monospace;margin:0 0 5px}
.lab b{color:var(--lite);font-weight:600}
#decp{flex:1 1 auto;min-height:0;display:flex;flex-direction:column}
#dl{flex:1 1 auto;min-height:0;overflow-y:auto;display:flex;flex-direction:column;gap:3px;padding-right:2px}
.dr{display:grid;grid-template-columns:32px 34px 40px 1fr;gap:6px;align-items:center;width:100%;text-align:left;padding:6px 8px;border-radius:8px;border:1px solid #2f5f9a;background:#12305a;color:#f4f8ff;font:13px ui-monospace,Consolas,monospace}
.dr .n{color:#bcd3f2;font-size:11.5px;text-align:right}
.dr .m{white-space:nowrap;overflow:hidden;text-overflow:ellipsis;font-weight:700;color:#fff;letter-spacing:.02em}
.dr.cq{border-color:#62c46e;background:linear-gradient(90deg,rgba(143,214,143,.34),#12305a 70%)}
.dr.cq .m{color:#b4ffb4;text-shadow:0 0 8px rgba(143,214,143,.55)}
.dr.me{border-color:var(--amber);background:linear-gradient(90deg,rgba(255,198,26,.42),#12305a 80%)}
.dr.me .m{color:#fff3a6;text-shadow:0 0 8px rgba(255,198,26,.6)}
.dr.dx{box-shadow:inset 4px 0 0 #bfe3ff}
.dr:active{transform:translateY(1px)}
.empty{color:var(--muted);font:12px/1.5 ui-monospace,Consolas,monospace;text-align:center;padding:14px 6px}
.qrow{display:flex;align-items:center;gap:8px}
#dxc{font:700 20px ui-monospace,Consolas,monospace;color:#e0f0ff;text-shadow:0 0 10px rgba(66,165,245,.65);min-width:90px}
.chips{display:flex;gap:4px;flex:1;justify-content:flex-end}
.chip{font:700 10px ui-monospace,Consolas,monospace;letter-spacing:.06em;padding:3px 6px;border-radius:6px;border:1px solid #3a6aa6;color:#b8cdee;background:#0d1f3a}
.chip.on{background:#6fbaff;border-color:#cfe8ff;color:#0a1628;box-shadow:0 0 8px rgba(66,165,245,.5)}
.chip.now{background:var(--amber);border-color:var(--amber2);color:var(--ink);box-shadow:0 0 10px rgba(255,198,26,.7)}
#txl{margin:6px 0 7px;font:13px ui-monospace,Consolas,monospace;color:#bcd3f2;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
#txl b{color:#ffe27a;text-shadow:0 0 8px rgba(255,198,26,.55)}
.row{display:grid;gap:7px}.r2{grid-template-columns:1fr 1fr}.r3{grid-template-columns:1fr 1fr 1fr}
.b{min-height:44px;border-radius:10px;border:1px solid var(--blue2);background:linear-gradient(180deg,var(--blue),var(--blue3));color:#fff;font-weight:700;font-size:13px;letter-spacing:.08em;box-shadow:0 3px 0 #0d3c7a}
.b:active{filter:brightness(1.3)}
.b.sel,.b.on{background:radial-gradient(circle at 50% 30%,var(--amber2),var(--amber3) 72%,#9a6c00);color:var(--ink);border-color:var(--amber2);box-shadow:0 1px 0 #7a5600,0 0 18px rgba(255,198,26,.6)}
.foot{flex:0 0 auto;color:var(--muted);font:10.5px ui-monospace,Consolas,monospace;text-align:center;line-height:1.45}
#toast{position:fixed;left:50%;bottom:calc(20px + env(safe-area-inset-bottom));transform:translateX(-50%);max-width:92%;background:#0a1628;border:1px solid var(--blue2);color:var(--text);font:12px ui-monospace,Consolas,monospace;padding:8px 12px;border-radius:10px;box-shadow:0 8px 24px rgba(0,0,0,.6);opacity:0;transition:opacity .25s;pointer-events:none;z-index:20}
#toast.show{opacity:1}
.ov{position:fixed;inset:0;z-index:9;background:rgba(10,22,40,.94);display:flex;flex-direction:column;align-items:center;justify-content:center;gap:14px;text-align:center;padding:24px}
.ov h1{margin:0;color:var(--lite);font-size:clamp(18px,6vw,26px);letter-spacing:.03em}
.ov p{margin:0;color:var(--muted);max-width:330px;font-size:14px;line-height:1.5}
#go{font-size:19px;letter-spacing:.14em;padding:16px 32px;border-radius:14px;border:2px solid var(--lite);color:#0a1628;font-weight:700;background:linear-gradient(180deg,var(--lite),var(--blue2));box-shadow:0 6px 0 #1565c0}
#sheet{display:none;justify-content:flex-end;padding:0}
#sheet .box{width:100%;max-width:560px;max-height:92%;overflow-y:auto;background:linear-gradient(180deg,var(--panel2),var(--panel));border-top:2px solid var(--blue2);border-radius:16px 16px 0 0;padding:14px 14px calc(14px + env(safe-area-inset-bottom));text-align:left}
#sheet h2{margin:12px 0 6px;color:var(--lite);font:700 12px ui-monospace,Consolas,monospace;letter-spacing:.14em}
#sheet h2:first-child{margin-top:0}
.in2{display:grid;grid-template-columns:1fr 1fr auto;gap:7px}
.in2 input{min-width:0;height:44px;border-radius:10px;border:1px solid var(--line);background:#0a1628;color:var(--text);font:700 16px ui-monospace,Consolas,monospace;padding:0 10px;text-transform:uppercase}
.sl{display:flex;align-items:center;gap:8px;margin-top:4px;color:var(--muted);font:11px ui-monospace,Consolas,monospace}
.sl input{flex:1;accent-color:var(--blue2)}
.note{margin:6px 0 0;color:var(--muted);font:11px/1.5 ui-monospace,Consolas,monospace}
.note b{color:var(--lite)}
#close{margin-top:14px;width:100%}
@media (max-height:600px){.dnum{font-size:30px}.wfw{height:48px}}
</style></head><body>
<div class="ov" id="ov"><h1>VU3GAO 40m_QRP_Wifi_FT8_Pixie</h1><p>Tap to start. This phone's clock is used for FT8 timing, so keep this page open and the screen on.</p><button id="go">START</button></div>
<div class="ov" id="sheet"><div class="box">
 <h2>STATION</h2>
 <div class="in2"><input id="mc" placeholder="MY CALL" maxlength="11" autocomplete="off" aria-label="My call sign"><input id="mg" placeholder="GRID" maxlength="4" autocomplete="off" aria-label="My grid locator"><button class="b" id="msv">SAVE</button></div>
 <h2>TX FREQUENCY</h2>
 <div class="sl"><span>TX</span><input type="range" id="fo" min="300" max="2800" step="5" value="1500" aria-label="Transmit audio offset"><span id="fov">1500 Hz</span></div>
 <p class="note" id="foq"></p>
 <div class="row r2" style="margin-top:6px"><button class="b" id="mS">SMOOTH</button><button class="b" id="mN">SNAP</button></div>
 <p class="note"><b>SMOOTH</b> switches between the divider settings 16000 times a second, so the tones are exact and shaped like WSJT-X. <b>SNAP</b> uses one fixed setting per tone, moved to the nearest offset where they fit best.</p>
 <h2>CLOCK</h2>
 <p class="note" id="ck">-</p>
 <div class="row r2" style="margin-top:6px"><button class="b" id="al">ALIGN TO BAND</button><button class="b" id="st">SELF TEST</button></div>
 <p class="note" id="stv"></p>
 <h2>LOG</h2>
 <p class="note" id="lgv">No QSOs yet.</p>
 <div class="row r2" style="margin-top:6px"><button class="b" id="adif">EXPORT ADIF</button><button class="b" id="lgc">CLEAR LOG</button></div>
 <button class="b" id="close">CLOSE</button></div></div>
<div class="rail"><div class="in"><div class="brand">VU3GAO 40m_QRP_Wifi_FT8_Pixie<small>WIFI FT8 TRANSCEIVER</small></div><span class="badge" id="bd">OFFLINE</span><button class="gear" id="set" aria-label="Settings">&#9881;</button></div></div>
<main>
 <div class="panel">
  <div class="disp" id="disp" role="status" aria-live="polite">
   <div class="dtop"><span>FT8 &middot; 40M</span><span id="cs">NO TIME</span></div>
   <div class="drow"><div><span class="dnum">7.074</span><span class="du">MHz</span></div><span id="clk">--:--:--</span></div>
   <div class="slot" id="slot"><i id="sp"></i><span id="sl">WAITING FOR CLOCK</span></div>
   <div class="wfw" id="wfw"><canvas id="wf" width="433" height="66"></canvas><div id="txm"></div><div class="wfl"><span>200</span><span>1000</span><span>2000</span><span>2900 Hz</span></div></div>
  </div>
 </div>
 <div class="panel" id="decp">
  <div class="lab"><span>DECODES</span><b id="dh">-</b></div>
  <div id="dl"><div class="empty">Decodes appear here every 15 s.<br>Tap a CQ to call that station.</div></div>
 </div>
 <div class="panel">
  <div class="qrow"><span id="dxc">NO QSO</span><div class="chips"><span class="chip" id="c0">GRID</span><span class="chip" id="c1">RPT</span><span class="chip" id="c2">R-RPT</span><span class="chip" id="c3">RR73</span><span class="chip" id="c4">73</span></div></div>
  <div id="txl">TX &#9656; <b>-</b></div>
  <div class="row r2"><button class="b" id="cq">CALL CQ</button><button class="b" id="ht">HALT TX</button></div>
 </div>
 <div class="foot" id="ft">connecting&hellip;</div>
</main>
<div id="toast"></div>
<script>
(function(){
var $=function(i){return document.getElementById(i)};
function setVh(){document.documentElement.style.setProperty('--vh',(window.innerHeight/100)+'px')}
setVh();window.addEventListener('resize',setVh);
var st={self:-1,lvl:-99,heap:0,nc:0,tok:0,tx:0,st:'IDLE',dx:'',msg:'',my:'',gr:'',fo:1500,md:1,gap:0,serr:0,sb:1500,dms:0,nd:0,dt:0,par:0},ws=null,hb=null,ts=null,clkOff=0,haveOff=false,lock=null,started=false,pend={};
var decs=[],wfBins=433,LOG=[];
try{LOG=JSON.parse(localStorage.getItem('ft8log')||'[]')}catch(e){LOG=[]}
function online(){return ws&&ws.readyState===1&&Date.now()-lastRx<6000}
var lastRx=0;
function send(m){if(online()){try{ws.send(m);return true}catch(e){}}return false}
var tt=null;function toast(t){var e=$('toast');e.textContent=t;e.classList.add('show');clearTimeout(tt);tt=setTimeout(function(){e.classList.remove('show')},3500)}
function p2(n){return(n<10?'0':'')+n}
function utcStr(ms){var d=new Date(ms);return p2(d.getUTCHours())+':'+p2(d.getUTCMinutes())+':'+p2(d.getUTCSeconds())}
// ---------- clock + slot bar ----------
function tick(){var now=Date.now()+(haveOff?clkOff:0);
 if(st.tok){$('clk').textContent=utcStr(now);var s=Math.floor(now/15000),t=(now%15000)/1000,par=s&1;
  $('sp').style.width=(t/15*100)+'%';
  var tx=!!st.tx;
  $('slot').classList.toggle('tx',tx);
  var mine=st.st!=='IDLE'&&par===st.par;
  $('sl').textContent=(par?'ODD':'EVEN')+' \u00b7 '+(tx?'TRANSMIT':(t>=13.6?'DECODE':(mine?'TX SLOT':'RECEIVE')))+' \u00b7 '+t.toFixed(1)+' s';
 }else{$('clk').textContent='--:--:--';$('sp').style.width='0';$('sl').textContent='WAITING FOR CLOCK'}
 requestAnimationFrame(tick)}
requestAnimationFrame(tick);
// ---------- waterfall ----------
var cv=$('wf'),cx=cv.getContext('2d'),img=null;
function col(v){var x=Math.max(0,Math.min(1,v));
 if(x<.5){var k=x/.5;return[8+k*22,22+k*110,40+k*190]}var k2=(x-.5)/.5;return[30+k2*225,132+k2*80,230-k2*200]}
var wfLo=60,wfHi=140;
function wfRow(u8){var n=u8.length;if(cv.width!==n){cv.width=n;wfBins=n;img=null;placeTx()}
 var s=Array.prototype.slice.call(u8).sort(function(a,b){return a-b}),fl=s[Math.floor(n*.3)];
 wfLo+=(fl-6-wfLo)*.1;wfHi+=(fl+40-wfHi)*.1;
 cx.drawImage(cv,0,0,cv.width,cv.height-1,0,1,cv.width,cv.height-1);
 if(!img)img=cx.createImageData(n,1);
 for(var i=0;i<n;i++){var c=col((u8[i]-wfLo)/(wfHi-wfLo));img.data[i*4]=c[0];img.data[i*4+1]=c[1];img.data[i*4+2]=c[2];img.data[i*4+3]=255}
 cx.putImageData(img,0,0)}
function placeTx(){var f=st.md?st.fo:st.sb;$('txm').style.left=(((f+22-200)/(2900-200))*100)+'%'}
$('wfw').onclick=function(e){var r=this.getBoundingClientRect(),f=Math.round((200+(e.clientX-r.left)/r.width*2700-22)/5)*5;
 f=Math.max(300,Math.min(2800,f));st.fo=f;pend.fo=Date.now();placeTx();setUI();send('F'+f);toast('TX frequency '+f+' Hz')};
// ---------- decodes ----------
function renderDec(o){decs=o.d||[];var el=$('dl');el.innerHTML='';
 var t=o.self?'SELF TEST':utcStr(o.sl*15000);
 $('dh').textContent=t+' \u00b7 '+decs.length+' msg \u00b7 '+(o.ms/1000).toFixed(1)+' s';
 if(!decs.length){el.innerHTML='<div class="empty">'+(o.self?'Self test found nothing.':'No decodes in the last slot.')+'</div>';return}
 decs.slice().sort(function(a,b){return((b[4]&2)-(a[4]&2))||((b[4]&1)-(a[4]&1))||(b[1]-a[1])}).forEach(function(d){
  var b=document.createElement('button');b.className='dr'+(d[4]&1?' cq':'')+(d[4]&2?' me':'')+(d[4]&4?' dx':'');
  b.innerHTML='<span class="n">'+(d[1]>0?'+':'')+d[1]+'</span><span class="n">'+(d[2]/10).toFixed(1)+'</span><span class="n">'+d[3]+'</span><span class="m"></span>';
  b.lastChild.textContent=d[5];b.setAttribute('aria-label',d[5]+', '+d[1]+' dB');
  b.onclick=function(){if(o.self){toast('Self-test decodes cannot be answered');return}send('Q'+d[0]);toast('Answering: '+d[5])};
  el.appendChild(b)})}
// ---------- QSO panel ----------
var ORDER={IDLE:-1,CQ:-1,CALL:0,RPT:1,RRPT:2,RR73:3,'73':4};
function setUI(){var on=online();
 var b=$('bd');b.className='badge '+(!on?'':st.tx?'tx':(!st.tok?'':'rx'));b.textContent=!on?'OFFLINE':st.tx?'TX':(!st.tok?'NO TIME':'RX');
 $('disp').classList.toggle('txm',!!st.tx);
 $('cs').textContent=st.tok?('PHONE CLOCK \u00b7 DT '+(st.dt>=0?'+':'')+(st.dt/100).toFixed(2)):'NO TIME';
 $('dxc').textContent=st.st==='IDLE'?'NO QSO':(st.st==='CQ'?'CQ':(st.dx||'-'));
 var o=ORDER[st.st];if(o===undefined)o=-1;
 for(var i=0;i<5;i++){var c=$('c'+i);c.className='chip'+(i<o?' on':'')+(i===o?' now':'')}
 $('txl').innerHTML='TX &#9656; <b></b>'+(st.st!=='IDLE'?' \u00b7 '+(st.par?'ODD':'EVEN'):'');$('txl').firstElementChild.textContent=st.msg||'-';
 $('cq').classList.toggle('on',st.st==='CQ');$('cq').textContent=st.st==='CQ'?'CQ ON':'CALL CQ';
 $('ht').classList.toggle('on',!!st.tx||st.st!=='IDLE');
 if(!(pend.fo&&Date.now()-pend.fo<2000)){$('fo').value=st.fo;$('fov').textContent=st.fo+' Hz'}
 $('foq').textContent=st.md?('Tones '+st.fo+'-'+(st.fo+44)+' Hz. Widest divider gap here '+st.gap.toFixed(1)+' Hz: dither spurs below about '+(st.gap>20?'-70':'-80')+' dBc (theoretical).'):('SNAP moves the tones to '+st.sb.toFixed(1)+' Hz, worst tone error '+st.serr.toFixed(2)+' Hz.');
 $('mS').classList.toggle('sel',st.md===1);$('mN').classList.toggle('sel',st.md===0);
 $('ck').textContent=st.tok?('Clock from this phone. Median DT of the last decodes '+(st.dt>=0?'+':'')+(st.dt/100).toFixed(2)+' s. Decoder: '+st.nd+' messages from '+(st.nc||0)+' candidates in '+(st.dms/1000).toFixed(2)+' s. Free memory '+Math.round(st.heap/1024)+' kB.'):'Waiting for the phone clock.';
 if(st.self>=0)$('stv').textContent='Last self test: '+st.self+' of 18 known messages found.';
 $('lgv').textContent=LOG.length?(LOG.length+' QSO'+(LOG.length>1?'s':'')+' in this phone. Last: '+LOG[LOG.length-1][1]+'.'):'No QSOs yet.';
 if(document.activeElement!==$('mc')&&document.activeElement!==$('mg')){$('mc').value=st.my||'';$('mg').value=st.gr||''}
 $('ft').textContent=(on?'192.168.4.1':'reconnecting')+' \u00b7 '+(st.my?st.my+' '+st.gr:'set MY CALL under \u2699')+' \u00b7 RX '+st.lvl+' dB'+(st.clip?' \u00b7 ADC CLIP':'')+' \u00b7 73 DE VU3GAO';
 placeTx()}
$('cq').onclick=function(){if(!send('C'))toast('Not connected to the radio')};
$('ht').onclick=function(){if(send('H')){st.st='IDLE';setUI();toast('Transmitter stopped')}else toast('Not connected to the radio')};
$('set').onclick=function(){$('sheet').style.display='flex'};$('close').onclick=function(){$('sheet').style.display='none'};
$('sheet').addEventListener('click',function(e){if(e.target===this)this.style.display='none'});
$('msv').onclick=function(){var c=$('mc').value.trim().toUpperCase(),g=$('mg').value.trim().toUpperCase();if(!c||g.length!==4){toast('Enter your call and a 4-character grid');return}send('M'+c+' '+g)};
$('fo').oninput=function(){$('fov').textContent=this.value+' Hz'};$('fo').onchange=function(){st.fo=+this.value;pend.fo=Date.now();send('F'+this.value);setUI()};
$('mS').onclick=function(){send('W1')};$('mN').onclick=function(){send('W0')};
$('al').onclick=function(){send('A')};$('st').onclick=function(){send('X');toast('Self test running (a few seconds)')};
// ---------- log / ADIF ----------
function addLog(q,my,gr){q.forEach(function(r){var key=r[0]+r[1];if(!LOG.some(function(x){return x[0]+x[1]===key}))LOG.push([r[0],r[1],r[2],r[3],r[4],r[5],my,gr])});
 localStorage.setItem('ft8log',JSON.stringify(LOG))}
function af(n,v){v=String(v);return'<'+n+':'+v.length+'>'+v+' '}
$('adif').onclick=function(){if(!LOG.length){toast('The log is empty');return}
 var s='ADIF export from GAO_40m_QRP_Wifi_FT8_Pixie\n'+af('ADIF_VER','3.1.4')+af('PROGRAMID','GAO_FT8_Pixie')+'<EOH>\n';
 LOG.forEach(function(r){var d=new Date(r[0]*15000),ds=d.getUTCFullYear()+p2(d.getUTCMonth()+1)+p2(d.getUTCDate()),tm=p2(d.getUTCHours())+p2(d.getUTCMinutes())+p2(d.getUTCSeconds());
  var rp=function(v){return(v<0?'-':'+')+p2(Math.abs(v))};
  s+=af('CALL',r[1])+(r[2]?af('GRIDSQUARE',r[2]):'')+af('MODE','FT8')+af('BAND','40m')+af('FREQ',((7074000+r[5])/1e6).toFixed(6))+af('QSO_DATE',ds)+af('TIME_ON',tm)+af('RST_SENT',rp(r[3]))+af('RST_RCVD',rp(r[4]))+(r[6]?af('STATION_CALLSIGN',r[6]):'')+(r[7]?af('MY_GRIDSQUARE',r[7]):'')+'<EOR>\n'});
 var a=document.createElement('a');a.href=URL.createObjectURL(new Blob([s],{type:'text/plain'}));a.download='ft8_pixie_log.adi';document.body.appendChild(a);a.click();setTimeout(function(){URL.revokeObjectURL(a.href);a.remove()},500)};
$('lgc').onclick=function(){if(confirm('Clear the log stored in this phone?')){LOG=[];localStorage.setItem('ft8log','[]');setUI()}};
// ---------- websocket ----------
function syncClock(){send('T'+Date.now())}
function conn(){try{ws=new WebSocket('ws://'+location.host+'/ws')}catch(e){setTimeout(conn,1000);return}
 ws.binaryType='arraybuffer';
 ws.onopen=function(){lastRx=Date.now();syncClock();send('S');hb=setInterval(function(){send('P');if(Date.now()-lastRx>6000){try{ws.close()}catch(e){}}},1000);ts=setInterval(syncClock,3000);setUI()};
 ws.onclose=function(){clearInterval(hb);clearInterval(ts);setUI();setTimeout(conn,1000)};
 ws.onerror=function(){try{ws.close()}catch(e){}};
 ws.onmessage=function(ev){lastRx=Date.now();
  if(typeof ev.data!=='string'){var u=new Uint8Array(ev.data);if(u[0]===2){var n=u[2]|(u[3]<<8);wfRow(u.subarray(4,4+n))}return}
  var o;try{o=JSON.parse(ev.data)}catch(e){return}
  if(o.ty==='s'){var fo=st.fo;for(var k in o)st[k]=o[k];if(pend.fo&&Date.now()-pend.fo<2000)st.fo=fo;
   if(o.tok&&o.utc){var d=o.utc-Date.now();clkOff=haveOff?clkOff+(d-clkOff)*.2:d;haveOff=true}setUI()}
  else if(o.ty==='d')renderDec(o);
  else if(o.ty==='log'){addLog(o.q||[],o.my,o.gr);setUI()}
  else if(o.ty==='m')toast(o.t)}}
function wake(){if('wakeLock' in navigator){navigator.wakeLock.request('screen').then(function(l){lock=l}).catch(function(){})}}
document.addEventListener('visibilitychange',function(){if(document.visibilityState==='visible'&&started){wake();syncClock()}});
$('go').onclick=function(){started=true;$('ov').style.display='none';wake();syncClock();if(!st.my)$('sheet').style.display='flex'};
setUI();conn();
})();
</script></body></html>)PAGE";
