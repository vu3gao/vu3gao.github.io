/*
 ============================================================================
  GAO 40m QRP WiFi Pixie  -  ESP32-C3 Super Mini            VU3GAO  (c) 2026
 ============================================================================
  One-transistor 40m CW transceiver ("Pixie" style).  The whole user interface
  is a phone web page served by the ESP32-C3 itself.

  The firmware is built from independent engines with small interfaces, so the
  analog front end or the DSP can be changed without touching the rest:

    HARDWARE PROFILE  pins, band limits, ADC input range        (section 1)
    LO ENGINE         7 MHz LO / carrier from the I2S clock       (section 4)
                      divider: loCompute(), loApply(), loSetDrive()
                      TX uses 4 fixed CHANNELS = the classic 40 m crystal
                      CW frequencies 7.023 / 7.030 / 7.055 / 7.114 MHz;
                      each has the divider 22 + b/a (a <= 511) closest
                      to it (error <= 2 Hz).  The RX LO is the divider
                      closest to channel - 700 Hz, so a station on the
                      channel is heard at 700 Hz (+-1..2 Hz; 7.030 MHz
                      about 711 Hz, the nearest divider available).
    RX DSP ENGINE     rxDesign(), rxReset(), rxSample()           (section 5)
                      16 kHz in -> 8 kHz audio out:
                      DC removal -> de-spike -> noise blanker (look-ahead)
                      -> 200 Hz HP -> 2 kHz LP (6th order) -> decimate
                      -> CW filter (6-pole, 250 Hz, cross-faded) -> AGC
                      (hang) / manual gain -> limiter -> soft mute gate
    ADC INPUT         continuous DMA, 64 kHz averaged to 16 kHz   (section 6)
    STREAM ENGINE     streamPush() -> queue -> netTask -> WebSocket (sect. 7)
    CONTROL / QSK     keying, break-in, dead-man, TX timeout      (section 8)
    WEB / UI          page, WebSocket commands, status            (section 9)

  Board : ESP32-C3 Super Mini, Arduino-ESP32 core 3.x / 4.x
          Tools > Board "Nologo ESP32C3 Super Mini", USB CDC On Boot: Enabled
  WiFi  : SSID "GAO_40m_QRP_Pixie", password "admin123",  http://192.168.4.1/
  Frequency accuracy follows the ESP32-C3 crystal (typ. +-10..20 ppm, i.e.
  +-70..140 Hz at 7 MHz); TX and RX move together, so the tone stays exact.

  Licence: transmit only within your amateur licence, with the output low-pass
  filter (470p / 0.9u 15T T37-2 / 470p + 68p trap) in place and the LO drive left at its fixed
  levels.  Experimental firmware - no warranty.
 ============================================================================
*/

#include <WiFi.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <math.h>
#include "driver/gpio.h"
#include "soc/system_struct.h"
#include "soc/i2s_struct.h"
#include "soc/gpio_sig_map.h"
#include "esp_rom_gpio.h"
#include "esp_adc/adc_continuous.h"

// =========================================================== 1. HARDWARE ====
#define AP_SSID            "GAO_40m_QRP_Pixie"
#define AP_PASS            "admin123"           // >= 8 characters
#define AP_CHANNEL         1
#define WIFI_TXPOWER       WIFI_POWER_8_5dBm    // phone is only ~30 cm away: less RF into the 7 MHz receiver and less supply ripple

#define PIN_LO             4                    // LO / carrier (I2S MCLK) -> PA/mixer base network
#define PIN_TXEN           5                    // high = PA on (emitter switch / PA supply)
#define PIN_KEY            7                    // optional straight key to GND
#define PIN_LED            8                    // on-board LED, active low = TX
#define ADC_CH             ADC_CHANNEL_1        // GPIO1 = audio input (3 pins away from the GPIO4 LO; tie GPIO2/GPIO3 to GND as a guard)
#define ADC_ATTEN          ADC_ATTEN_DB_6       // ~0.15 .. 1.75 V input window
#define ADC_CLIP_LO        24                   // ADC codes treated as clipping
#define ADC_CLIP_HI        4071

#define TX_MIN_HZ          7000000UL            // transmit allowed only inside this (safety check)
#define TX_MAX_HZ          7200000UL
#define LO_SRC_HZ          160000000.0          // I2S clock source (PLL_F160M)
// Channels = the classic 40 m crystal CW frequencies.  MCLK = 160 MHz / (N + b/a); the
// divider (a <= 511, the 9-bit hardware limit) is the closest one to the channel
// frequency, so TX is within 2 Hz of it.  The RX LO is computed from the NOMINAL channel
// frequency minus the tone offset, so a station on the channel is heard at the set tone.
struct Channel { uint8_t n; uint16_t b, a; uint32_t hz; };
static const Channel CHANNELS[] = {
  {22, 212, 271, 7023000},                      // 7.022 999 7 MHz (-0.3 Hz)  QRP CW calling frequency
  {22, 376, 495, 7030000},                      // 7.030 001 8 MHz (+1.8 Hz)  QRP CW calling frequency
  {22, 129, 190, 7055000},                      // 7.055 001 2 MHz (+1.2 Hz)  SKCC straight-key calling
  {22, 188, 383, 7114000},                      // 7.114 000 5 MHz (+0.5 Hz)  beginner / Elmer CW
};
#define NUM_CH             (int)(sizeof(CHANNELS) / sizeof(CHANNELS[0]))
#define DEFAULT_CH         1                    // 7.030 MHz
#define DEFAULT_OFFSET_HZ  700                  // wanted RX tone = sidetone pitch
// LO pin drive strength, ESP32-C3 pad levels 0..3 (about 5 / 10 / 20 / 40 mA). Fixed, there is
// no user setting. TX 20 mA with R1 = 47 ohm gives about 200 mW (theoretical) and softer edges.
// RX 5 mA is the weakest drive that still switches the mixer, so the least LO leaks out.
// Q1 = 2N2219A (2N2222A die in a TO-39 can, clip-on heat sink): same drive as the 2N2222A,
// but it handles the ~0.8 W key-down dissipation.
#define TX_DRIVE           2
#define RX_DRIVE           0
#define TONE_TOL_HZ        1                    // RX LO: first divider within this of the wanted frequency (else the closest)
#define LO_A_MAX           511                  // max fractional denominator for the RX LO search

// ============================================================ 2. TIMING =====
#define RX_HANG_MS         6                    // LO back on RX -> receiver audio back (raise to 8..12 if the receiver thumps after key-up)
#define RETUNE_HANG_MS     25                   // receiver muted while the LO is retuned
#define TX_TAIL_US         300                  // carrier kept on a little after the PA switch turns off
#define TX_LEAD_US         100                  // LO on the TX frequency before the PA is enabled
#define KEY_WATCHDOG_MS    1200                 // web key released if K1 is not refreshed (phone lost)
#define TX_TIMEOUT_MS      30000UL              // maximum continuous key-down
#define CLIENT_STALE_MS    6000                 // WebSocket closed if the phone is silent this long
#define MAX_CLIENTS        2

// ========================================================== 3. RX AUDIO ====
#define ADC_OS             4                    // ADC oversampling
#define ADC_FS             (DSP_FS * ADC_OS)    // 64 kHz (C3 limit 83 kHz)
#define DSP_FS             16000                // front-end DSP rate
#define AUDIO_FS           8000                 // streamed rate
#define FRAME_SAMPLES      160                  // 20 ms per WebSocket frame
#define HPF_HZ             200.0f
#define LPF_HZ             2000.0f
#define CW_BW_HZ           250.0f               // CW filter bandwidth (-3 dB), 6 poles, flat top
#define AGC_TARGET         7000                 // output peak level (of 32767)
#define AGC_HANG_SAMPLES   (AUDIO_FS * 3 / 10)  // 300 ms hang: no noise pumping between elements
#define AGC_MAXGAIN_FLOOR  768                  // max AGC gain limit (Q8 signal units, ~3 ADC LSB)

// ---- types (above all functions: Arduino auto-prototypes need them) --------
struct LoCfg { uint16_t n, a, b; double hz; };
struct Bq { int32_t b0, b1, b2, a1, a2, x1, x2, y1, y2; };
struct WsClient { int fd; uint32_t lastRx; };
struct AudioFrame { uint8_t b[4 + FRAME_SAMPLES * 2]; };
struct KeyEv { uint32_t at; uint8_t down; };    // web key edge, applied at local time 'at' (jitter-free replay)
#define KEY_DELAY_MS       60                   // fixed replay delay: absorbs WiFi jitter so dits/dahs keep the phone's timing
static QueueHandle_t g_kq = nullptr;
static int32_t g_off = 0;                       // local millis() minus phone clock (min-filtered)
static bool    g_offOk = false;
static volatile uint32_t g_lastEdge = 0;        // millis() of the last web key edge received
static volatile uint32_t g_kRx = 0, g_kTx = 0, g_kLate = 0;   // diagnostics: key-down edges received / keyed / edges that arrived too late

// ================================================= SETTINGS & SHARED STATE ==
struct Settings {
  uint8_t  ch     = DEFAULT_CH;                 // TX channel index
  int16_t  offset = DEFAULT_OFFSET_HZ;          // wanted RX tone
  uint8_t  nar    = 0;                          // CW filter on
  uint8_t  agc    = 1;
  uint8_t  nb     = 1;                          // noise blanker on
  int16_t  gdb    = 40;                         // manual digital gain (dB) when AGC is off
} S;

static volatile bool     g_keyWeb = false, g_keyPhys = false, g_tx = false, g_txLock = false;
static volatile bool     g_rxMute = true, g_retune = true;
static volatile uint32_t g_clipN = 0, g_smpN = 0;   // ADC samples at a rail / all samples since the last status
static volatile uint8_t  g_ks = 0;              // key source: 0 none, 1 web, 2 straight key
static volatile uint32_t g_keyStamp = 0, g_unmuteAt = 0;
static volatile uint32_t g_dspSeq = 1;          // bump -> DSP redesigns its filters
static volatile int32_t  g_manG = 25600;        // manual gain, 256 = 0 dB
static volatile bool     g_statusReq = true;    // net task sends a status frame
static volatile int32_t  g_toneHz = DEFAULT_OFFSET_HZ;   // actual RX beat tone (TX - RX LO), Hz
static volatile bool     g_prefsDirty = false;
static uint32_t          g_prefsStamp = 0;

static TaskHandle_t  hRadio = nullptr, hAudio = nullptr, hNet = nullptr;
static QueueHandle_t g_aq = nullptr;            // audio frames: audio task -> net task
static Preferences   prefs;
static DNSServer     dns;
static httpd_handle_t g_httpd = nullptr;

static void requestStatus() { g_statusReq = true; if (hNet) xTaskNotifyGive(hNet); }
static LoCfg loRx = {22, 1, 0, 0}, loTx = {22, 1, 0, 0};
static inline bool txAllowed() { return loTx.hz >= TX_MIN_HZ && loTx.hz <= TX_MAX_HZ; }
static void setManualGain(int db) {
  if (db < 0) db = 0;
  if (db > 70) db = 70;
  S.gdb = db;
  g_manG = (int32_t)(256.0f * powf(10.0f, db / 20.0f));
}

// ========================================================== 4. LO ENGINE ===
// MCLK = 160 MHz / (N + b/a).  The I2S block is used ONLY as a clock divider:
// no I2S driver, no DMA and no interrupt (the C3 has few interrupt lines and
// the ADC DMA needs one).  The divider is rewritten in a few microseconds while
// the clock keeps running, which is what makes the TX <-> RX jump instant.
static inline double loHz(int n, int b, int a) { return LO_SRC_HZ / (n + (double)b / a); }

// best divider for frequency f; with tolHz > 0 the SMALLEST denominator within tolHz wins
static void loCompute(double f, LoCfg &c, double tolHz = 0) {
  const double d = LO_SRC_HZ / f;
  const int N = (int)d;
  const double fr = d - N;
  double best = 1e9;
  c.n = N; c.a = 1; c.b = 0;
  for (int a = 1; a <= LO_A_MAX; a++) {
    int b = (int)(fr * a + 0.5), n = N;
    if (b >= a) { b -= a; n++; }
    const double e = fabs((n + (double)b / a) - d);
    if (e < best - 1e-12) {                     // smallest denominator wins ties (fewest spurs)
      best = e; c.n = n; c.a = a; c.b = b;
      if (e < 1e-6) break;
      if (tolHz > 0 && fabs(loHz(n, b, a) - f) <= tolHz) break;
    }
  }
  if (c.b == 0) c.a = 1;
  c.hz = loHz(c.n, c.b, c.a);
}

static inline void loApply(const LoCfg &c) {
  uint32_t x = 0, y = 0, z = 0, yn1 = 0;
  if (c.a && c.b) {
    yn1 = (c.b * 2 > c.a);
    z = yn1 ? (c.a - c.b) : c.b;
    x = c.a / z - 1;
    y = c.a % z;
  }
  I2S0.tx_clkm_conf.tx_clkm_div_num = 2;        // "small divider first" sequence (as in ESP-IDF i2s_ll)
  I2S0.tx_clkm_div_conf.tx_clkm_div_yn1 = 0;
  I2S0.tx_clkm_div_conf.tx_clkm_div_y = 1;
  I2S0.tx_clkm_div_conf.tx_clkm_div_z = 0;
  I2S0.tx_clkm_div_conf.tx_clkm_div_x = 0;
  I2S0.tx_clkm_div_conf.tx_clkm_div_yn1 = yn1;
  I2S0.tx_clkm_div_conf.tx_clkm_div_z = z;
  I2S0.tx_clkm_div_conf.tx_clkm_div_y = y;
  I2S0.tx_clkm_div_conf.tx_clkm_div_x = x;
  I2S0.tx_clkm_conf.tx_clkm_div_num = c.n;
}

static volatile int8_t g_driveNow = -1;        // drive level currently on the pin
static inline void loSetDrive(bool tx) {        // fixed TX / RX drive levels
  const uint8_t lv = tx ? TX_DRIVE : RX_DRIVE;
  if (g_driveNow == (int8_t)lv) return;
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
  loApply(loRx);
  I2S0.tx_clkm_conf.tx_clk_active = 1;
  gpio_reset_pin((gpio_num_t)PIN_LO);
  gpio_set_direction((gpio_num_t)PIN_LO, GPIO_MODE_OUTPUT);
  esp_rom_gpio_connect_out_signal(PIN_LO, I2S_MCLK_OUT_IDX, false, false);
  loSetDrive(false);
}

static void loRetune() {                        // TX = channel carrier; RX LO = channel - tone offset
  const Channel &c = CHANNELS[S.ch];
  loTx.n = c.n; loTx.b = c.b; loTx.a = c.a; loTx.hz = loHz(c.n, c.b, c.a);
  loCompute((double)c.hz - S.offset, loRx, TONE_TOL_HZ);
  const int32_t tone = (int32_t)lrint((double)c.hz - loRx.hz);   // pitch of a station exactly on the channel
  if (tone != g_toneHz) { g_toneHz = tone; g_dspSeq = g_dspSeq + 1; }   // CW filter + sidetone follow it
}

// ======================================================= 5. RX DSP ENGINE ===
// Fixed point (the C3 has no FPU).  Signal values are ADC counts x 256 (Q8);
// biquad coefficients are Q28 with a 64-bit accumulator.
static inline int32_t bqRun(Bq &q, int32_t x) {
  const int64_t acc = (int64_t)q.b0 * x + (int64_t)q.b1 * q.x1 + (int64_t)q.b2 * q.x2
                    - (int64_t)q.a1 * q.y1 - (int64_t)q.a2 * q.y2;
  const int32_t y = (int32_t)(acc >> 28);
  q.x2 = q.x1; q.x1 = x; q.y2 = q.y1; q.y1 = y;
  return y;
}
static inline void bqClear(Bq &q) { q.x1 = q.x2 = q.y1 = q.y2 = 0; }
enum { BQ_LP, BQ_HP, BQ_BP };
static void bqDesign(Bq &q, int type, float fc, float Q, float fs, float gain = 1.0f) {
  const float w0 = 2.0f * (float)M_PI * fc / fs, cw = cosf(w0), al = sinf(w0) / (2.0f * Q);
  float b0, b1, b2;
  if (type == BQ_LP)      { b0 = (1 - cw) / 2; b1 = 1 - cw;    b2 = b0; }
  else if (type == BQ_HP) { b0 = (1 + cw) / 2; b1 = -(1 + cw); b2 = b0; }
  else                    { b0 = al;           b1 = 0;         b2 = -al; }   // 0 dB at fc
  const float k = 268435456.0f / (1 + al);
  q.b0 = lrintf(b0 * gain * k); q.b1 = lrintf(b1 * gain * k); q.b2 = lrintf(b2 * gain * k);
  q.a1 = lrintf(-2 * cw * k);   q.a2 = lrintf((1 - al) * k);
}
static float bqMag(const Bq &q, float f, float fs) {    // |H| at f (design time only)
  const float w = 2.0f * (float)M_PI * f / fs, c1 = cosf(w), s1 = sinf(w), c2 = cosf(2 * w), s2 = sinf(2 * w);
  const float K = 1.0f / 268435456.0f;
  const float nr = (q.b0 + q.b1 * c1 + q.b2 * c2) * K, ni = -(q.b1 * s1 + q.b2 * s2) * K;
  const float dr = 1.0f + (q.a1 * c1 + q.a2 * c2) * K, di = -(q.a1 * s1 + q.a2 * s2) * K;
  return sqrtf((nr * nr + ni * ni) / (dr * dr + di * di));
}

// ---- noise blanker: look-ahead, blanks only isolated bursts <= ~1 ms --------
// A peak-hold detector (1.5 ms, longer than half a cycle of any CW tone) turns a
// tone into one continuous event, so real signals are never chopped.  An event
// is blanked only if it is short AND the input really went quiet afterwards.
// The decision is made 3 ms ahead of the output through a delay line, so the
// whole impulse is removed (with 4 / 8 sample fades), not just its tail.
#define NB_HOLD   24                            // 1.5 ms peak hold
#define NB_MAXI   40                            // longest held event treated as an impulse (2.5 ms)
#define NB_DELAY  48                            // 3 ms look-ahead (always applied: no latency jump)
#define NB_PAD    3
#define NB_FLOOR  (10 << 8)                     // 10 LSB
#define NB_K      4                             // threshold = 4 x average magnitude + floor
struct Nb { int32_t dl[NB_DELAY]; int dp; int32_t h; int hc; int32_t env; int run; int32_t bpk; int32_t g;
            uint32_t n, rs, bFrom, bTo; bool armed; };
static Nb nb;
static void nbReset() { memset(&nb, 0, sizeof(nb)); nb.g = 256; }
static inline int32_t nbProcess(int32_t x, bool enable) {
  const int32_t ax = x < 0 ? -x : x;
  if (ax >= nb.h) { nb.h = ax; nb.hc = NB_HOLD; } else if (nb.hc > 0) nb.hc--; else nb.h = ax;
  const int32_t thr = nb.env * NB_K + NB_FLOOR;
  const uint32_t i = nb.n++;
  if (nb.h > thr) {
    if (nb.run == 0) { nb.rs = i; nb.bpk = 0; }
    nb.run++;
    if (ax > nb.bpk) nb.bpk = ax;
    nb.env += ((ax > thr ? thr : ax) - nb.env) >> 7;     // winsorised: a real signal still raises the reference
    if (nb.run > NB_MAXI) nb.env += (ax - nb.env) >> 5;  // long event = signal: follow it faster
  } else {
    if (enable && nb.run > 0 && nb.run <= NB_MAXI && nb.h * 3 < nb.bpk) {
      nb.bFrom = nb.rs - NB_PAD - 4; nb.bTo = i - NB_HOLD + NB_PAD + 4; nb.armed = true;
    }
    nb.run = 0;
    nb.env += (ax - nb.env) >> 7;                         // ~8 ms reference
  }
  const uint32_t j = i - NB_DELAY;                        // index of the sample leaving the delay line
  const int32_t y = nb.dl[nb.dp];
  nb.dl[nb.dp] = x;
  if (++nb.dp == NB_DELAY) nb.dp = 0;
  if (nb.armed && (int32_t)(j - nb.bFrom) >= 0 && (int32_t)(nb.bTo - j) >= 0) { nb.g -= 64; if (nb.g < 0) nb.g = 0; }
  else {
    if (nb.armed && (int32_t)(j - nb.bTo) > 0) nb.armed = false;
    nb.g += 32; if (nb.g > 256) nb.g = 256;
  }
  return (int32_t)(((int64_t)y * nb.g) >> 8);
}

// ---- receive chain state ----
static Bq rxHp, rxLp[3], rxCw[3];
static int32_t rxDc = 2048 << 8, rxMed1 = 0, rxMed2 = 0, rxAgcEnv = 0, rxGate = 0, rxCwMix = 0;
static int rxDcFast = 0, rxPhase = 0, rxAgcHang = 0;
static uint32_t rxSeq = 0;

static void rxDesign() {                        // call when the RX tone changes
  static const float q6[3] = {0.5176f, 0.7071f, 1.9319f};      // 6th-order Butterworth LP
  bqDesign(rxHp, BQ_HP, HPF_HZ, 0.7071f, DSP_FS);
  for (int i = 0; i < 3; i++) bqDesign(rxLp[i], BQ_LP, LPF_HZ, q6[i], DSP_FS);
  // CW filter: stagger-tuned Butterworth triple (6 poles), flat top, BW = CW_BW_HZ
  const float f0 = (float)g_toneHz, d = CW_BW_HZ * 0.4330127f, bo = CW_BW_HZ * 0.5f;
  bqDesign(rxCw[0], BQ_BP, f0 - d, (f0 - d) / bo, AUDIO_FS);
  bqDesign(rxCw[1], BQ_BP, f0, f0 / CW_BW_HZ, AUDIO_FS);
  bqDesign(rxCw[2], BQ_BP, f0 + d, (f0 + d) / bo, AUDIO_FS);
  const float g = bqMag(rxCw[0], f0, AUDIO_FS) * bqMag(rxCw[1], f0, AUDIO_FS) * bqMag(rxCw[2], f0, AUDIO_FS);
  const float gs = powf(1.0f / g, 1.0f / 3.0f);               // 0 dB at the tone, spread over the 3 sections
  bqDesign(rxCw[0], BQ_BP, f0 - d, (f0 - d) / bo, AUDIO_FS, gs);
  bqDesign(rxCw[1], BQ_BP, f0, f0 / CW_BW_HZ, AUDIO_FS, gs);
  bqDesign(rxCw[2], BQ_BP, f0 + d, (f0 + d) / bo, AUDIO_FS, gs);
  for (int i = 0; i < 3; i++) bqClear(rxCw[i]);
  rxSeq = g_dspSeq;
}

static void rxReset(int32_t rawQ8) {            // while muted: hold everything quiet and centred
  rxDc = rawQ8; rxDcFast = DSP_FS / 25;         // 40 ms of fast DC tracking after un-mute
  rxMed1 = rxMed2 = 0;
  nbReset();
}

static inline int32_t med3(int32_t a, int32_t b, int32_t c) {
  if (a > b) { const int32_t t = a; a = b; b = t; }
  if (b > c) b = c;
  return a > b ? a : b;
}

static void streamPush(int16_t s, bool muted);

// one 16 kHz input sample (ADC counts x 256)
static void rxSample(int32_t rawQ8) {
  const bool muted = g_rxMute;
  int32_t x;
  if (muted) { rxReset(rawQ8); x = 0; }
  else {
    x = rawQ8 - rxDc;
    rxDc += x >> (rxDcFast > 0 ? 4 : 12);
    if (rxDcFast > 0) rxDcFast--;
  }
  const int32_t m = med3(rxMed2, rxMed1, x);    // removes single-sample ADC spikes
  rxMed2 = rxMed1; rxMed1 = x;
  int32_t y = nbProcess(m, S.nb && !muted);
  y = bqRun(rxHp, y);
  y = bqRun(rxLp[0], y); y = bqRun(rxLp[1], y); y = bqRun(rxLp[2], y);
  if ((rxPhase ^= 1)) return;                   // 16 kHz -> 8 kHz

  // CW filter always runs; on/off is an 8 ms cross-fade (no click, no reset)
  int32_t n = bqRun(rxCw[0], y); n = bqRun(rxCw[1], n); n = bqRun(rxCw[2], n);
  const int32_t tgt = S.nar ? 256 : 0;
  if (rxCwMix < tgt) { rxCwMix += 4; if (rxCwMix > tgt) rxCwMix = tgt; }
  else if (rxCwMix > tgt) { rxCwMix -= 4; if (rxCwMix < tgt) rxCwMix = tgt; }
  y = (int32_t)(((int64_t)y * (256 - rxCwMix) + (int64_t)n * rxCwMix) >> 8);

  // AGC: instant attack, 300 ms hang, then ~0.26 s decay; frozen while muted
  int32_t G;
  if (S.agc) {
    if (!muted) {
      const int32_t a = (y < 0 ? -y : y) << 8;
      if (a > rxAgcEnv) { rxAgcEnv = a; rxAgcHang = AGC_HANG_SAMPLES; }
      else if (a > (rxAgcEnv >> 1)) rxAgcHang = AGC_HANG_SAMPLES;
      else if (rxAgcHang > 0) rxAgcHang--;
      else rxAgcEnv -= rxAgcEnv >> 11;
    }
    int32_t e = rxAgcEnv >> 8;
    if (e < AGC_MAXGAIN_FLOOR) e = AGC_MAXGAIN_FLOOR;
    G = (int32_t)(((int64_t)AGC_TARGET << 16) / e);
  } else G = g_manG;
  int32_t o = (int32_t)(((int64_t)y * G) >> 16);
  if (o > 30000) o = 30000; else if (o < -30000) o = -30000;

  // soft gate (squared ramp): ~3 ms down on key-down, ~3 ms up after the hang time (fast break-in)
  const int32_t gt = muted ? 0 : 32768;
  if (rxGate < gt) { rxGate += 32768 / 24; if (rxGate > gt) rxGate = gt; }
  else if (rxGate > gt) { rxGate -= 32768 / 24; if (rxGate < gt) rxGate = gt; }
  o = (int32_t)(((int64_t)o * (((int64_t)rxGate * rxGate) >> 15)) >> 15);
  streamPush((int16_t)o, muted || rxGate < 32768);
}

// ========================================================= 6. ADC INPUT ====
static adc_continuous_handle_t hAdc = nullptr;

static bool IRAM_ATTR adcDone(adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *) {
  BaseType_t woke = pdFALSE;
  if (hAudio) vTaskNotifyGiveFromISR(hAudio, &woke);
  return woke == pdTRUE;
}

static bool adcStart() {
  adc_continuous_handle_cfg_t hc = {};
  hc.max_store_buf_size = 8192;                 // 32 ms of slack
  hc.conv_frame_size = 512;                     // 128 samples = 2 ms per callback
  if (adc_continuous_new_handle(&hc, &hAdc) != ESP_OK) return false;
  adc_digi_pattern_config_t pat = {};
  pat.atten = ADC_ATTEN; pat.channel = ADC_CH; pat.unit = ADC_UNIT_1; pat.bit_width = ADC_BITWIDTH_12;
  adc_continuous_config_t dc = {};
  dc.pattern_num = 1; dc.adc_pattern = &pat; dc.sample_freq_hz = ADC_FS; dc.conv_mode = ADC_CONV_SINGLE_UNIT_1;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  dc.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;     // needed on IDF 5.x, ignored on IDF 6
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

static void audioTask(void *) {
  static uint8_t buf[512];
  uint32_t acc = 0, silentMs = 0;
  int n = 0;
  rxDesign();
  for (;;) {
    const bool got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50)) > 0;
    if (rxSeq != g_dspSeq) rxDesign();
    uint32_t len = 0;
    bool any = false;
    while (hAdc && adc_continuous_read(hAdc, buf, sizeof(buf), &len, 0) == ESP_OK) {
      any = true;
      for (uint32_t i = 0; i + sizeof(adc_digi_output_data_t) <= len; i += sizeof(adc_digi_output_data_t)) {
        const uint32_t s = ((adc_digi_output_data_t *)&buf[i])->type2.data;
        g_smpN = g_smpN + 1;
        if (s < ADC_CLIP_LO || s > ADC_CLIP_HI) g_clipN = g_clipN + 1;
        acc += s;
        if (++n == ADC_OS) { rxSample((int32_t)(acc * (256 / ADC_OS))); acc = 0; n = 0; }
      }
    }
    // keep-alive: if the DMA ever stops (e.g. a WiFi PHY re-init), restart it
    silentMs = (any || got) ? 0 : silentMs + 50;
    if (silentMs >= 1000) {
      silentMs = 0;
      if (hAdc) { adc_continuous_stop(hAdc); adc_continuous_deinit(hAdc); hAdc = nullptr; }
      if (!adcStart()) Serial.println("ADC restart failed");
    }
  }
}

// ===================================================== 7. STREAM ENGINE ====
static WsClient g_cl[MAX_CLIENTS];
static SemaphoreHandle_t g_clMx;
static int16_t  frameBuf[FRAME_SAMPLES];
static int      frameFill = 0;
static uint8_t  frameSeq = 0;
static AudioFrame txFrame;

static int clCount() { int n = 0; for (auto &c : g_cl) if (c.fd >= 0) n++; return n; }

static void streamPush(int16_t s, bool muted) {  // called by the DSP at 8 kHz
  frameBuf[frameFill++] = s;
  if (frameFill < FRAME_SAMPLES) return;
  frameFill = 0;
  txFrame.b[0] = 1;                             // frame type: audio
  txFrame.b[1] = frameSeq++;                    // sequence number (gap detection on the phone)
  txFrame.b[2] = (muted ? 1 : 0) | (g_tx ? 2 : 0);
  txFrame.b[3] = 0;
  if (clCount() == 0) return;
  memcpy(txFrame.b + 4, frameBuf, sizeof(frameBuf));
  if (xQueueSend(g_aq, &txFrame, 0) != pdTRUE) {          // slow phone: drop the OLDEST frame, never block
    AudioFrame junk;
    xQueueReceive(g_aq, &junk, 0);
    xQueueSend(g_aq, &txFrame, 0);
  }
}

static bool wsSendTo(int fd, httpd_ws_type_t type, const uint8_t *p, size_t n) {
  httpd_ws_frame_t f = {};
  f.final = true; f.type = type; f.payload = (uint8_t *)p; f.len = n;
  return httpd_ws_send_data(g_httpd, fd, &f) == ESP_OK;   // official, thread-safe (runs in the server task)
}

// 0 = fine, 1 = overload (some samples hit a rail), 2 = input stuck at a rail (floating or
// grounded pin, no audio stage): nearly every sample is at a rail, which is not an overload
static int clipState() {
  const uint32_t c = g_clipN, n = g_smpN;
  g_clipN = 0; g_smpN = 0;
  if (c == 0) return 0;
  return (n > 0 && c * 10 > n * 9) ? 2 : 1;
}

static int buildStatus(char *b, size_t sz) {
  const int n = snprintf(b, sz,
    "{\"ch\":%d,\"f\":%.0f,\"lo\":%.0f,\"tn\":%ld,\"tx\":%d,\"ks\":%d,\"off\":%d,\"nar\":%d,\"agc\":%d,\"nb\":%d,\"gdb\":%d,\"txok\":%d,\"clip\":%d,\"kr\":%lu,\"kt\":%lu,\"kl\":%lu,\"chs\":[",
    (int)S.ch, loTx.hz, loRx.hz, (long)g_toneHz, g_tx ? 1 : 0, (int)g_ks, S.offset, S.nar, S.agc, S.nb,
    S.gdb, txAllowed() ? 1 : 0, clipState(), (unsigned long)g_kRx, (unsigned long)g_kTx, (unsigned long)g_kLate);
  int k = n;
  for (int i = 0; i < NUM_CH && k < (int)sz - 40; i++) {
    const Channel &c = CHANNELS[i];
    k += snprintf(b + k, sz - k, "%s[%.0f,\"%d+%d/%d\"]", i ? "," : "", loHz(c.n, c.b, c.a), c.n, c.b, c.a);
  }
  k += snprintf(b + k, sz - k, "]}");
  return k;
}

static void clRemove(int fd);
static void netTask(void *) {                   // the ONLY task that writes to the sockets
  static AudioFrame fr;
  static char sb[480];
  for (;;) {
    const bool have = xQueueReceive(g_aq, &fr, pdMS_TO_TICKS(20)) == pdTRUE;
    ulTaskNotifyTake(pdTRUE, 0);
    const uint32_t now = millis();
    int fds[MAX_CLIENTS], nf = 0, stale[MAX_CLIENTS], ns = 0;
    xSemaphoreTake(g_clMx, portMAX_DELAY);      // snapshot, never hold the lock while sending
    for (auto &c : g_cl) {
      if (c.fd < 0) continue;
      if ((int32_t)(now - c.lastRx) > CLIENT_STALE_MS) stale[ns++] = c.fd; else fds[nf++] = c.fd;
    }
    xSemaphoreGive(g_clMx);
    if (g_statusReq && nf) {
      g_statusReq = false;
      const int n = buildStatus(sb, sizeof(sb));
      for (int i = 0; i < nf; i++) if (!wsSendTo(fds[i], HTTPD_WS_TYPE_TEXT, (const uint8_t *)sb, n)) g_statusReq = true;
    }
    if (have) for (int i = 0; i < nf; i++) wsSendTo(fds[i], HTTPD_WS_TYPE_BINARY, fr.b, sizeof(fr.b));
    for (int i = 0; i < ns; i++) { httpd_sess_trigger_close(g_httpd, stale[i]); clRemove(stale[i]); }
  }
}

// ================================================== 8. CONTROL / QSK =======
static void txStart() {
  g_rxMute = true;                              // receiver gate closes first
  loSetDrive(true);
  loApply(loTx);                                // carrier on the TX frequency, PA still off
  delayMicroseconds(TX_LEAD_US);
  digitalWrite(PIN_TXEN, HIGH);                 // PA on (Q2 saturates through Rb, hard keyed)
  digitalWrite(PIN_LED, LOW);
  g_tx = true;
  g_kTx = g_kTx + 1;
  g_ks = g_keyPhys ? 2 : 1;
  if (g_ks == 2) requestStatus();               // straight key: the phone needs it for the sidetone; web key: the phone already knows
}

static void txStop() {
  const bool phys = g_ks == 2;
  digitalWrite(PIN_TXEN, LOW);                  // PA off (Q2 turns off)
  delayMicroseconds(TX_TAIL_US);                // LO stays on the TX frequency until Q2 is fully off
  loApply(loRx);
  loSetDrive(false);
  digitalWrite(PIN_LED, HIGH);
  g_tx = false;
  g_ks = 0;
  g_unmuteAt = millis() + RX_HANG_MS;
  if (phys) requestStatus();
}

static void radioTask(void *) {
  uint32_t txStartMs = 0;
  int keyRaw = 0;
  loRetune(); loApply(loRx);
  g_retune = false;
  g_unmuteAt = millis() + 100;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, 1);                // instant on a web key event, else every 1 ms
    const uint32_t now = millis();
    const int rd = digitalRead(PIN_KEY) == LOW;  // straight key, 2-sample (~2 ms) debounce
    if (rd == keyRaw) g_keyPhys = rd; else keyRaw = rd;
    KeyEv ev;                                    // replay one queued web key edge when its time has come
    if (xQueuePeek(g_kq, &ev, 0) == pdTRUE && (int32_t)(now - ev.at) >= 0) {
      xQueueReceive(g_kq, &ev, 0);
      if (ev.down) { g_keyWeb = true; g_keyStamp = now; } else g_keyWeb = false;
    }
    if (g_keyWeb && (int32_t)(now - g_keyStamp) > KEY_WATCHDOG_MS) g_keyWeb = false;   // phone vanished
    const bool anyKey = g_keyWeb || g_keyPhys;
    if (!anyKey) g_txLock = false;

    if (g_retune && !g_tx) {
      g_retune = false;
      g_rxMute = true;
      loRetune(); loApply(loRx);
      g_unmuteAt = millis() + RETUNE_HANG_MS;
      requestStatus();
    }
    const bool want = anyKey && txAllowed() && !g_txLock;
    if (want && !g_tx) { txStart(); txStartMs = millis(); }
    else if (g_tx && (!want || (now - txStartMs) > TX_TIMEOUT_MS)) {
      if ((now - txStartMs) > TX_TIMEOUT_MS) g_txLock = true;                 // key must be released first
      txStop();
    }
    if (!g_tx && g_rxMute && !want && !g_retune && (int32_t)(now - g_unmuteAt) >= 0) g_rxMute = false;
  }
}

// ======================================================= 9. WEB / UI =======
static void clAdd(int fd) {
  int evict = -1;
  xSemaphoreTake(g_clMx, portMAX_DELAY);
  WsClient *slot = nullptr;
  for (auto &c : g_cl) if (c.fd == fd) slot = &c;
  if (!slot) for (auto &c : g_cl) if (c.fd < 0) { slot = &c; break; }
  if (!slot) {                                  // full: replace the least recently heard client
    slot = &g_cl[0];
    for (auto &c : g_cl) if ((int32_t)(c.lastRx - slot->lastRx) < 0) slot = &c;
    evict = slot->fd;
  }
  slot->fd = fd; slot->lastRx = millis();
  const int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));   // small frames go out immediately
  xSemaphoreGive(g_clMx);
  if (evict >= 0) httpd_sess_trigger_close(g_httpd, evict);
  requestStatus();
}
static void clRemove(int fd) {
  xSemaphoreTake(g_clMx, portMAX_DELAY);
  for (auto &c : g_cl) if (c.fd == fd) c.fd = -1;
  xSemaphoreGive(g_clMx);
  if (clCount() == 0) { g_keyWeb = false; g_offOk = false; if (g_kq) xQueueReset(g_kq); }   // nobody left to hold the key
}
static void clSeen(int fd) {                    // IDF 6 does not call the handler at the end of the
  bool known = false;                           // handshake, so clients register on their first frame
  for (auto &c : g_cl) if (c.fd == fd) { c.lastRx = millis(); known = true; }
  if (!known) clAdd(fd);
}

// commands (WebSocket text):  K1/K0 key (K1 repeated while held = dead-man)
//   H<n> TX channel (0..3: 7.023 / 7.030 / 7.055 / 7.114 MHz)   O<Hz> wanted RX tone   A0/A1 AGC   G<dB> manual gain
//   N0/N1 CW filter   B0/B1 noise blanker
//   S status   P heartbeat
static void handleCmd(const char *s) {
  const long v = atol(s + 1);
  switch (s[0]) {
    case 'K': {                                 // K1,<t> / K0,<t>: edge with the phone's timestamp (ms)
      const uint32_t now = millis();
      uint32_t at = now;
      if (s[2] == ',') {
        // Timeline replay: at = phone time + offset + fixed delay.  The offset only ever moves
        // so that the SPACING between edges is kept: a late packet pushes the whole timeline
        // later (never squashes a dit), a faster packet pulls it back by 1 ms per edge only.
        const uint32_t t = strtoul(s + 3, nullptr, 10);
        const int32_t d = (int32_t)(now - t);
        if (!g_offOk) { g_off = d; g_offOk = true; }
        if (d - g_off > KEY_DELAY_MS) { g_off = d - KEY_DELAY_MS; g_kLate = g_kLate + 1; }
        else if (d < g_off) g_off--;
        at = t + (uint32_t)g_off + KEY_DELAY_MS;
        if ((int32_t)(at - now) > KEY_DELAY_MS + 300) { at = now + KEY_DELAY_MS; g_offOk = false; }   // clock sanity
      }
      KeyEv e = { at, (uint8_t)(s[1] == '1') };
      if (e.down) g_kRx = g_kRx + 1;
      g_lastEdge = now;
      if (xQueueSend(g_kq, &e, 0) != pdTRUE) { xQueueReset(g_kq); e.at = now; e.down = 0; xQueueSend(g_kq, &e, 0); }
      if (hRadio) xTaskNotifyGive(hRadio);
      return;
    }
    case 'Y': g_keyStamp = millis(); return;    // key-held keep-alive (dead-man)
    case 'Z': g_kRx = g_kTx = g_kLate = 0; requestStatus(); return;   // zero the key counters
    case 'P': {                                 // heartbeat with the phone clock: re-sync only while idle
      if (s[1]) {
        const uint32_t now = millis();
        const int32_t d = (int32_t)(now - strtoul(s + 1, nullptr, 10));
        const bool idle = !g_keyWeb && uxQueueMessagesWaiting(g_kq) == 0 && (now - g_lastEdge) > 400;
        if (!g_offOk) { g_off = d; g_offOk = true; }
        else if (idle) { if (d < g_off) g_off = d; else g_off++; }   // min filter + 1 ms/s creep (clock drift)
      }
      return;
    }
    case 'S': requestStatus(); return;
    case 'H': if (v >= 0 && v < NUM_CH) { S.ch = (uint8_t)v; g_retune = true; } break;
    case 'O': if (v >= 300 && v <= 1200) { S.offset = v; g_retune = true; } break;
    case 'A': S.agc = s[1] == '1'; break;
    case 'G': setManualGain((int)v); break;
    case 'N': S.nar = s[1] == '1'; break;
    case 'B': S.nb  = s[1] == '1'; break;
    default: return;
  }
  g_prefsDirty = true; g_prefsStamp = millis();
  if (hRadio) xTaskNotifyGive(hRadio);
  requestStatus();
}

extern const char PAGE[] PROGMEM;
// plain HTTP connections (page, captive-portal probes) are closed after the reply,
// so they can never crowd out the WebSocket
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
  if (req->method == HTTP_GET) { clAdd(fd); return ESP_OK; }   // older IDF: end of handshake
  httpd_ws_frame_t f = {};
  esp_err_t r = httpd_ws_recv_frame(req, &f, 0);
  if (r != ESP_OK) return r;
  clSeen(fd);
  uint8_t buf[32];
  if (f.len == 0) return ESP_OK;
  if (f.len >= sizeof(buf)) {                   // not one of ours: read and discard
    size_t left = f.len;
    while (left) { const size_t k = left > sizeof(buf) ? sizeof(buf) : left; f.payload = buf; if (httpd_ws_recv_frame(req, &f, k) != ESP_OK) break; left -= k; }
    return ESP_OK;
  }
  f.payload = buf;
  r = httpd_ws_recv_frame(req, &f, f.len);
  if (r != ESP_OK) return r;
  buf[f.len] = 0;
  if (f.type == HTTPD_WS_TYPE_TEXT) handleCmd((const char *)buf);
  return ESP_OK;
}
// Connectivity checks: answer exactly what each OS expects from a working network,
// so the phone does NOT show a "Sign in to network" captive-portal sheet.
// (Android may still report "no internet" because there is no HTTPS - that is fine.)
static esp_err_t notFound(httpd_req_t *req, httpd_err_code_t) {
  const char *u = req->uri;
  const char *body = nullptr, *type = "text/plain";
  if (strstr(u, "generate_204") || strstr(u, "gen_204")) {                 // Android / Chrome
    httpd_resp_set_status(req, "204 No Content");
    return closeAfter(req, httpd_resp_send(req, NULL, 0));
  }
  if (strstr(u, "hotspot-detect") || strstr(u, "library/test/success")) {  // iOS / macOS
    body = "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>"; type = "text/html";
  } else if (strstr(u, "connecttest.txt")) body = "Microsoft Connect Test";  // Windows
  else if (strstr(u, "ncsi.txt"))         body = "Microsoft NCSI";
  else if (strstr(u, "success.txt"))      body = "success\n";                // Firefox
  else if (strstr(u, "canonical.html")) {
    body = "<meta http-equiv=\"refresh\" content=\"0;url=https://support.mozilla.org/kb/captive-portal\"/>"; type = "text/html";
  }
  if (body) {
    httpd_resp_set_type(req, type);
    return closeAfter(req, httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN));
  }
  httpd_resp_set_status(req, "302 Found");                                // any other address -> the UI
  httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
  return closeAfter(req, httpd_resp_send(req, "", 0));
}
static void onClose(httpd_handle_t, int fd) { clRemove(fd); close(fd); }

static void webStart() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.stack_size = 6144;
  cfg.task_priority = 9;                        // above the DSP (8): key commands are parsed at once, below the radio task (10)
  cfg.max_uri_handlers = 4;
  cfg.max_open_sockets = 9;                     // lwIP has 16; httpd keeps 3 for itself
  cfg.lru_purge_enable = false;                 // probe traffic must never close the WebSocket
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
  prefs.begin("pixie", false);                  // read-write: creates the namespace on first boot
  S.ch     = prefs.getUChar("ch", DEFAULT_CH);
  S.offset = prefs.getShort("off", DEFAULT_OFFSET_HZ);
  S.nar    = prefs.getUChar("nar", 0);
  S.agc    = prefs.getUChar("agc", 1);
  S.nb     = prefs.getUChar("nb", 1);
  S.gdb    = prefs.getShort("gdb", 40);
  prefs.end();
  if (S.ch >= NUM_CH) S.ch = DEFAULT_CH;
  if (S.offset < 300 || S.offset > 1200) S.offset = DEFAULT_OFFSET_HZ;
  setManualGain(S.gdb);
}
static void prefsSave() {
  prefs.begin("pixie", false);
  prefs.putUChar("ch", S.ch); prefs.putShort("off", S.offset);
  prefs.putUChar("nar", S.nar); prefs.putUChar("agc", S.agc); prefs.putUChar("nb", S.nb); prefs.putShort("gdb", S.gdb);
  prefs.end();
}

// ======================================================= SETUP / LOOP ======
void setup() {
  pinMode(PIN_TXEN, OUTPUT); digitalWrite(PIN_TXEN, LOW);      // PA off first
  pinMode(PIN_LED, OUTPUT);  digitalWrite(PIN_LED, HIGH);
  pinMode(PIN_KEY, INPUT_PULLUP);
  Serial.begin(115200);
  prefsLoad();
  g_clMx = xSemaphoreCreateMutex();
  for (auto &c : g_cl) { c.fd = -1; c.lastRx = 0; }
  g_kq = xQueueCreate(64, sizeof(KeyEv));
  g_aq = xQueueCreate(8, sizeof(AudioFrame));   // 160 ms between the DSP and the network
  loInit();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0, MAX_CLIENTS + 1);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_TXPOWER);
  esp_wifi_set_ps(WIFI_PS_NONE);
  dns.start(53, "*", WiFi.softAPIP());          // every name -> the radio (so any typed address opens the UI)
  webStart();
  if (!adcStart()) Serial.println("ADC start failed");         // after WiFi: the PHY start-up resets the SAR ADC

  xTaskCreate(netTask,   "net",   4096, NULL, 6,  &hNet);
  xTaskCreate(audioTask, "audio", 6144, NULL, 8,  &hAudio);
  xTaskCreate(radioTask, "radio", 4096, NULL, 10, &hRadio);
  Serial.printf("GAO 40m QRP WiFi Pixie ready: \"%s\"  http://%s/\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
  static uint32_t t1 = 0;
  dns.processNextRequest();
  const uint32_t now = millis();
  if (now - t1 >= 1000) { t1 = now; requestStatus(); }            // 1 Hz status (TX state, clip flag)
  if (g_prefsDirty && (now - g_prefsStamp) > 4000) { g_prefsDirty = false; prefsSave(); }
  delay(5);
}

// ============================================================ WEB PAGE =====
const char PAGE[] PROGMEM = R"PAGE(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="theme-color" content="#0a1628">
<title>VU3GAO 40m_QRP_Wifi_Pixie</title>
<style>
:root{--bg1:#0a1628;--bg2:#12284a;--panel:#12284a;--panel2:#16345f;--line:#244a7c;--blue:#1e88e5;--blue2:#42a5f5;--blue3:#1565c0;--lite:#90caf9;--text:#e6f0ff;--muted:#8fa8cc;--green:#8fd68f;--red:#e0604a;--amber:#ffc61a;--amber2:#ffe066;--amber3:#e0a800;--ink:#1b1400;--vh:1vh}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%}
body{height:calc(var(--vh)*100);display:flex;flex-direction:column;overflow:hidden;color:var(--text);font-family:Georgia,"Palatino Linotype",serif;
 background:radial-gradient(1200px 600px at 50% -10%,#173a6b 0%,transparent 100%) no-repeat fixed,var(--bg1);
 -webkit-user-select:none;user-select:none;-webkit-touch-callout:none}
button,#rd{font-family:ui-monospace,SFMono-Regular,Consolas,Menlo,monospace}
.rail{flex:0 0 auto;background:linear-gradient(180deg,#173a6b,#0f2444);border-bottom:2px solid var(--blue2);padding-top:env(safe-area-inset-top)}
.rail .in{display:flex;align-items:center;gap:8px;height:42px;max-width:560px;margin:0 auto;padding:0 10px}
.brand{flex:1;min-width:0;font-weight:700;color:var(--lite);letter-spacing:.02em;font-size:clamp(12px,3.7vw,15px);line-height:1.1;white-space:nowrap;overflow:hidden}
.brand small{display:block;color:var(--muted);font-size:10px;letter-spacing:.14em;font-weight:400}
.badge{font:700 12px ui-monospace,Consolas,monospace;letter-spacing:.1em;padding:4px 10px;border-radius:999px;background:#0a1628;border:1px solid var(--line);color:var(--muted)}
.badge.rx{color:#0a1628;background:linear-gradient(180deg,#bfeebf,var(--green));border-color:var(--green)}
.badge.tx{color:var(--ink);background:linear-gradient(180deg,var(--amber2),var(--amber));border-color:var(--amber);box-shadow:0 0 12px var(--amber)}
.gear{width:36px;height:30px;border-radius:8px;border:1px solid var(--blue2);background:#12284a;color:var(--lite);font-size:16px;line-height:1;padding:0}
main{flex:1 1 auto;min-height:0;width:100%;max-width:560px;margin:0 auto;display:flex;flex-direction:column;gap:7px;padding:7px 10px calc(6px + env(safe-area-inset-bottom))}
.panel{flex:0 0 auto;background:linear-gradient(180deg,var(--panel2),var(--panel));border:1px solid var(--line);border-radius:10px;padding:6px 8px 8px;box-shadow:0 6px 16px rgba(0,0,0,.45)}
.disp{position:relative;margin:2px 0 8px;padding:6px 14px 8px;border-radius:9px;text-align:center;
 background:radial-gradient(120% 140% at 50% 0%,#0d1f3b,#07101f 70%);box-shadow:inset 0 2px 14px rgba(0,0,0,.95),inset 0 0 0 1px #1b3a66,0 0 0 1px #0a1628,0 0 0 2px var(--blue2)}
.disp:after{content:"";position:absolute;inset:0;border-radius:9px;pointer-events:none;background:linear-gradient(180deg,rgba(255,255,255,.05),transparent 40%)}
.dtop{display:flex;justify-content:space-between;align-items:center;color:var(--muted);font:600 10.5px ui-monospace,Consolas,monospace;letter-spacing:.18em;text-transform:uppercase}
.dtop .tx{color:var(--red)}
.dtop .on{color:var(--amber)}
.disp.txm{box-shadow:inset 0 2px 14px rgba(0,0,0,.95),inset 0 0 0 1px #6b5200,0 0 0 1px #0a1628,0 0 0 2px var(--amber)}
.disp.txm #rd{color:var(--amber2);text-shadow:0 0 6px rgba(255,198,26,.65),0 0 22px rgba(255,198,26,.4)}
.disp.txm .du{color:var(--amber2)}
.dnum{display:flex;justify-content:center;align-items:baseline;gap:.35em;line-height:1}
#rd{font-family:ui-monospace,SFMono-Regular,Consolas,Menlo,monospace;font-variant-numeric:tabular-nums;font-weight:700;color:var(--lite);
 font-size:min(15vw,calc(var(--vh)*8.2),64px);letter-spacing:.06em;text-shadow:0 0 6px rgba(66,165,245,.6),0 0 22px rgba(66,165,245,.4);padding:2px 0 0}
.du{font:700 min(4.4vw,calc(var(--vh)*2.4),19px) ui-monospace,Consolas,monospace;letter-spacing:.12em;color:var(--lite);opacity:.8}
.row{display:grid;gap:6px}
.r6{grid-template-columns:repeat(6,1fr)}.r4{grid-template-columns:repeat(4,1fr)}.r3{grid-template-columns:repeat(3,1fr)}
button.b{border:1px solid var(--blue2);background:linear-gradient(180deg,var(--blue),var(--blue3));color:#fff;border-radius:8px;height:min(36px,calc(var(--vh)*5.2));min-height:30px;padding:0;font-size:13px;letter-spacing:.03em;touch-action:manipulation}
button.b:active{filter:brightness(1.3)}
button.ch{height:min(54px,calc(var(--vh)*7.5));min-height:44px;line-height:1.2}
button.ch small{display:block;font-size:9.5px;letter-spacing:.16em;opacity:.7}
button.ch b{display:block;font-size:16px;letter-spacing:.03em}
button.b.sel{background:var(--lite);color:#0a1628;font-weight:700;box-shadow:0 0 0 3px rgba(144,202,249,.35)}
.lab{display:flex;justify-content:space-between;align-items:center;gap:8px;color:var(--muted);font:11px ui-monospace,Consolas,monospace;margin:0 0 4px}
.lab b{color:var(--text);font-weight:400}
.meter{height:10px;border-radius:5px;background:#0a1628;border:1px solid var(--line);overflow:hidden;margin-bottom:7px;contain:strict}
.meter i{display:block;height:100%;width:100%;transform:scaleX(0);transform-origin:0 50%;will-change:transform;background:linear-gradient(90deg,var(--blue2),var(--lite),var(--amber))}
.lab b{contain:content}
.sl{display:flex;align-items:center;gap:8px;margin-top:7px;color:var(--muted);font:11px ui-monospace,Consolas,monospace}
.sl span:first-child{width:44px}.sl span:last-child{width:46px;text-align:right;color:var(--text)}
.sl input{flex:1}
input[type=range]{accent-color:var(--blue2);height:22px;margin:0}
#key{position:relative;isolation:isolate;contain:layout paint;flex:1 1 auto;min-height:90px;width:100%;border-radius:18px;border:3px solid var(--blue2);cursor:pointer;
 background:radial-gradient(circle at 50% 30%,#2a78c8,#143a6e 70%);color:var(--text);font-weight:700;font-size:clamp(24px,8vw,42px);letter-spacing:.2em;
 box-shadow:0 6px 0 #0d3b73,0 12px 24px rgba(0,0,0,.6);touch-action:none;-webkit-appearance:none;margin-bottom:6px}
#key:before{content:"";position:absolute;inset:0;border-radius:15px;z-index:-1;pointer-events:none;opacity:0;will-change:opacity;
 background:radial-gradient(circle at 50% 30%,var(--amber2),var(--amber3) 72%,#9a6c00)}
#key small{display:block;font-size:11px;letter-spacing:.14em;color:var(--muted);margin-top:6px;font-weight:400}
#key.on:before{opacity:1}
#key{text-shadow:0 1px 3px rgba(0,0,0,.75)}
#key.off{opacity:.45}
.foot{flex:0 0 auto;height:4.4em;overflow:hidden;contain:strict;color:var(--muted);font:10.5px ui-monospace,Consolas,monospace;text-align:center;line-height:1.45}
.foot b{color:var(--red)}
.foot b.w{color:var(--amber)}
.ov{position:fixed;inset:0;z-index:9;background:rgba(10,22,40,.94);display:flex;flex-direction:column;align-items:center;justify-content:center;gap:14px;text-align:center;padding:24px}
.ov h1{margin:0;color:var(--lite);font-size:clamp(18px,6vw,26px);letter-spacing:.03em}
.ov p{margin:0;color:var(--muted);max-width:330px;font-size:14px;line-height:1.5}
#go{font-size:19px;letter-spacing:.14em;padding:16px 32px;border-radius:14px;border:2px solid var(--lite);color:#0a1628;font-weight:700;background:linear-gradient(180deg,var(--lite),var(--blue2));box-shadow:0 6px 0 #1565c0}
#sheet{display:none;justify-content:flex-end;padding:0}
#sheet .box{width:100%;max-width:560px;background:linear-gradient(180deg,var(--panel2),var(--panel));border-top:2px solid var(--blue2);border-radius:16px 16px 0 0;padding:14px 14px calc(14px + env(safe-area-inset-bottom));text-align:left}
#sheet h2{margin:0 0 6px;color:var(--lite);font:700 14px ui-monospace,Consolas,monospace;letter-spacing:.12em}
#close{margin-top:14px;width:100%}
@media (max-height:500px){body{height:auto;min-height:100%;overflow:auto}#key{flex:none;height:160px}}
</style></head><body>
<div class="ov" id="ov"><h1>VU3GAO 40m_QRP_Wifi_Pixie</h1><p>Tap to start the receiver audio. Keep this page open and the screen on. On iPhone switch the silent switch off.</p><button id="go">START RECEIVER</button></div>
<div class="ov" id="sheet"><div class="box"><h2>SETTINGS</h2>
 <div class="sl"><span>GAIN</span><input type="range" id="gdb" min="0" max="70" step="1" value="40" aria-label="Manual digital gain"><span id="gv">40 dB</span></div>
 <div class="sl"><span>TONE</span><input type="range" id="off" min="400" max="1000" step="10" value="700" aria-label="RX tone and sidetone"><span id="ov1">700 Hz</span></div>
 <p style="margin:10px 0 0;color:var(--muted);font:11px/1.5 ui-monospace,Consolas,monospace">The four channels are the classic 40&nbsp;m crystal CW frequencies 7.023, 7.030, 7.055 and 7.114&nbsp;MHz. TX sits on the channel and the receiver LO is set one tone below it, so you hear stations on the channel frequency. The beat tone lands within a few Hz of the tone set here; the sidetone and CW filter use the exact tone.</p>
  <button class="b" id="close">CLOSE</button></div></div>
<div class="rail"><div class="in"><div class="brand">VU3GAO 40m_QRP_Wifi_Pixie<small>WIFI CW TRANSCEIVER</small></div><span class="badge" id="bd">OFFLINE</span><button class="gear" id="set" aria-label="Settings">&#9881;</button></div></div>
<main>
  <div class="panel">
  <div class="disp" role="status" aria-live="polite">
   <div class="dtop"><span id="dch">CH 2</span><span id="tn">CW &middot; 711 Hz</span></div>
   <div class="dnum"><span id="rd">7.030</span><span class="du">MHz</span></div>
  </div>
  <div class="row r4" id="chs" role="group" aria-label="TX channel"></div>
 </div>
 <div class="panel">
  <div class="lab"><span>AUDIO</span><b id="lat">-</b></div>
  <div class="meter"><i id="mt"></i></div>
  <div class="row r3"><button class="b" id="bA">AGC</button><button class="b" id="bN">CW FILTER</button><button class="b" id="bB">BLANKER</button></div>
  <div class="sl"><span>VOL</span><input type="range" id="vol" min="0" max="100" value="80" aria-label="Volume"><span id="vv">80%</span></div>
  <div class="sl" id="mg" style="display:none"><span>GAIN</span><input type="range" id="gdb2" min="0" max="70" step="1" value="40" aria-label="Manual digital gain"><span id="gv2">40 dB</span></div>
 </div>
 <button id="key" class="off" aria-label="CW key">CW KEY<small>PRESS &amp; HOLD</small></button>
 <div class="foot" id="ft">connecting&hellip;</div>
</main>
<script>
(function(){
var $=function(i){return document.getElementById(i)};
function setVh(){document.documentElement.style.setProperty('--vh',(window.innerHeight/100)+'px')}
setVh();window.addEventListener('resize',setVh);window.addEventListener('orientationchange',function(){setTimeout(setVh,250)});
var st={ch:1,f:7030002,lo:0,tn:700,tx:0,ks:0,off:700,nar:0,agc:1,nb:1,gdb:40,txok:1,clip:0,chs:[]},pendT={},chN=0;
var ws=null,ctx=null,gOut=null,gRx=null,side=null,sg=null,vol=.8,keyDown=false,hb=null;
// jitter buffer: 8 kHz ring, adaptive target (starts at 100 ms, grows after an underrun, relaxes slowly)
var M=32767,ring=new Float32Array(M+1),wr=0,rp=0,playing=false,BASE=800,target=BASE,fillAvg=0,fade=1,lastSeq=-1,peak=0,lastFrameT=0,nextT=0,lastV=0,LEAD=.06;
var CHN=['QRP CALL','QRP CALL','SKCC','ELMER'];
function fmt(f){return (f/1e6).toFixed(3)}               // MHz to 1 kHz, e.g. 7.024
function buildCh(){if(st.chs.length===chN)return;chN=st.chs.length;var g=$('chs');g.innerHTML='';
 st.chs.forEach(function(c,i){var b=document.createElement('button');b.className='b ch';b.id='c'+i;
  b.innerHTML='<small>'+(CHN[i]||'CH '+(i+1))+'</small><b>'+fmt(c[0])+'</b>';b.setAttribute('aria-label','Channel '+(i+1)+', '+fmt(c[0])+' megahertz');
  b.onclick=function(){if(st.tx)return;setLocal('ch',i);if(st.chs[i])setLocal('f',st.chs[i][0]);send('H'+i)};g.appendChild(b)})}
function online(){return ws&&ws.readyState===1}
var drawQ=0,drawLater=0,lastKeyT=0,txShown=false,kSent=0,lastKs=-1;
function reqDraw(){if(drawQ)return;drawQ=1;requestAnimationFrame(function(){drawQ=0;if(keyDown){drawLater=1;return}draw()})}   // max one redraw per frame, never while the key is down
function txOn(){return !!st.tx||keyDown||st.ks===2||Date.now()-lastKeyT<800}   // TX indication holds 0.8 s: no repaint per dit
// write to the DOM only when the value really changes: every write forces style / layout work
function setT(el,v){if(el._t!==v){el._t=v;el.textContent=v}}
function setH(el,v){if(el._h!==v){el._h=v;el.innerHTML=v}}
function setCl(el,v){if(el._c!==v){el._c=v;el.className=v}}
function setD(el,v){if(el._d!==v){el._d=v;el.style.display=v}}
function draw(){buildCh();setT($('rd'),fmt(st.f));setT($('dch'),'CH '+(st.ch+1)+' \u00b7 '+(CHN[st.ch]||''));
 for(var i=0;i<chN;i++)$('c'+i).classList.toggle('sel',st.ch===i);
 var tx=txOn();txShown=tx;
 var tn=$('tn');setCl(tn,st.txok?(tx?'on':''):'tx');$('rd').parentNode.parentNode.classList.toggle('txm',tx&&!!st.txok);setT(tn,st.txok?'CW \u00b7 '+st.tn+' Hz':'TX inhibited');
 $('bA').classList.toggle('sel',!!st.agc);$('bN').classList.toggle('sel',!!st.nar);$('bB').classList.toggle('sel',!!st.nb);
 setD($('mg'),st.agc?'none':'flex');
 var b=$('bd'),on=online();setCl(b,'badge '+(!on?'':tx?'tx':'rx'));setT(b,!on?'OFFLINE':tx?'TX':'RX');
 $('key').classList.toggle('off',!on||!st.txok)}
// ---------- commands ----------
function send(m){if(online()){try{ws.send(m)}catch(e){}}}
function setLocal(k,v){st[k]=v;pendT[k]=Date.now();reqDraw()}
function tog(k,c){var v=st[k]?0:1;setLocal(k,v);send(c+v)}
$('bA').onclick=function(){tog('agc','A')};$('bN').onclick=function(){tog('nar','N')};$('bB').onclick=function(){tog('nb','B')};
$('vol').oninput=function(){vol=this.value/100;$('vv').textContent=this.value+'%'};
function gainUI(v){$('gdb').value=v;$('gdb2').value=v;$('gv').textContent=v+' dB';$('gv2').textContent=v+' dB'}
['gdb','gdb2'].forEach(function(id){$(id).oninput=function(){gainUI(this.value)};$(id).onchange=function(){setLocal('gdb',+this.value);send('G'+this.value)}});
$('off').oninput=function(){$('ov1').textContent=this.value+' Hz'};$('off').onchange=function(){setLocal('off',+this.value);send('O'+this.value)};
$('set').onclick=function(){$('sheet').style.display='flex'};$('close').onclick=function(){$('sheet').style.display='none'};
$('sheet').addEventListener('click',function(e){if(e.target===this)this.style.display='none'});
// ---------- status ----------
function gotStatus(o){var now=Date.now();
 for(var k in o){if(pendT[k]&&now-pendT[k]<1500&&o[k]!==st[k])continue;st[k]=o[k]}
 if(!(pendT.off&&now-pendT.off<1500)){$('off').value=st.off;$('ov1').textContent=st.off+' Hz'}
 if(side&&side.frequency.value!==st.tn)side.frequency.value=st.tn;   // sidetone = the exact received beat tone
 if(!(pendT.gdb&&now-pendT.gdb<1500))gainUI(st.gdb);
 if(st.ks!==lastKs){lastKs=st.ks;sideUpd()}reqDraw()}
// ---------- websocket ----------
function conn(){try{ws=new WebSocket('ws://'+location.host+'/ws')}catch(e){setTimeout(conn,1000);return}
 ws.binaryType='arraybuffer';
 ws.onopen=function(){lastSeq=-1;send('P'+Math.round(performance.now()));kSent=0;send('Z');send('S');reqDraw()};
 ws.onclose=function(){nptr=0;ptrs={};keyOff(true);reqDraw();setTimeout(conn,700)};ws.onerror=function(){try{ws.close()}catch(e){}};
 ws.onmessage=function(e){if(typeof e.data==='string'){try{gotStatus(JSON.parse(e.data))}catch(x){}return}
  var dv=new DataView(e.data);if(e.data.byteLength<6||dv.getUint8(0)!==1)return;
  var seq=dv.getUint8(1),i,j;lastFrameT=Date.now();
  if(lastSeq>=0){var m=(seq-lastSeq-1)&255;if(m>0&&m<4)for(i=0;i<m*160;i++)ring[(wr++)&M]=0}   // lost frames -> silence of the right length
  lastSeq=seq;var n=(e.data.byteLength-4)>>1;for(j=0;j<n;j++)ring[(wr++)&M]=dv.getInt16(4+2*j,true)/32768;
  if(wr-rp>M-2000)rp=wr-target}}
setInterval(function(){send('P'+Math.round(performance.now()))},1000);        // heartbeat + clock sync for the key timing
// ---------- audio: jitter buffer + drift servo + cubic resampler, scheduled buffers ----------
function render(out){var N=out.length,base=8000/ctx.sampleRate,fill=wr-rp,i=0,pk=0;
 if(!playing){if(fill>=target){playing=true;fade=0}else{for(;i<N;i++){lastV*=.96;out[i]=lastV}return}}
 fillAvg+=(fill-fillAvg)*.05;var c=(fillAvg-target)/target*.02;c=c>.008?.008:c<-.008?-.008:c;var step=base*(1+c);
 if(fill>target*4)rp=wr-target;
 if(target>BASE)target-=.2;
 for(;i<N;i++){if(wr-rp<4){playing=false;target=Math.min(target*1.25,3200);break}
  var k=Math.floor(rp),t=rp-k,y0=ring[(k-1)&M],y1=ring[k&M],y2=ring[(k+1)&M],y3=ring[(k+2)&M];
  var v=(((-.5*y0+1.5*y1-1.5*y2+.5*y3)*t+(y0-2.5*y1+2*y2-.5*y3))*t+(-.5*y0+.5*y2))*t+y1;
  if(fade<1){fade+=1/480;if(fade>1)fade=1;v*=fade}
  v=Math.tanh(v*vol*2.2);out[i]=v;lastV=v;var a=v<0?-v:v;if(a>pk)pk=a;rp+=step}
 for(;i<N;i++){lastV*=.96;out[i]=lastV}
 peak=Math.max(peak*.8,pk)}
var pool=[],pi=0;                                // reused AudioBuffers: no allocation / GC pauses on the main thread
function sched(){if(!ctx||ctx.state!=='running')return;var now=ctx.currentTime;
 if(nextT<now+.008)nextT=now+.03;
 if(!pool.length){var n0=Math.round(ctx.sampleRate*.01);for(var q=0;q<16;q++)pool.push(ctx.createBuffer(1,n0,ctx.sampleRate))}
 while(nextT<now+LEAD){var buf=pool[pi];pi=(pi+1)&15;render(buf.getChannelData(0));
  var s=ctx.createBufferSource();s.buffer=buf;s.connect(gRx);s.start(nextT);nextT+=buf.length/ctx.sampleRate}}
function latency(){return ctx?Math.max(0,wr-rp)/8000+Math.max(0,nextT-ctx.currentTime):0}
function startAudio(){if(ctx){if(ctx.state!=='running')ctx.resume();return}
 var AC=window.AudioContext||window.webkitAudioContext;try{ctx=new AC({latencyHint:'interactive'})}catch(e){ctx=new AC()}
 gOut=ctx.createGain();gOut.connect(ctx.destination);gRx=ctx.createGain();gRx.connect(gOut);
 var b=ctx.createBuffer(1,1,ctx.sampleRate),s=ctx.createBufferSource();s.buffer=b;s.connect(ctx.destination);s.start(0);   // unlocks iOS audio
 side=ctx.createOscillator();side.type='sine';side.frequency.value=st.tn;sg=ctx.createGain();sg.gain.value=0;side.connect(sg);sg.connect(gOut);side.start();
 if(ctx.state!=='running')ctx.resume();setInterval(sched,8);
 try{if(navigator.wakeLock)navigator.wakeLock.request('screen').catch(function(){})}catch(e){}}
$('go').onclick=function(){startAudio();$('ov').style.display='none'};
document.addEventListener('visibilitychange',function(){if(document.hidden)keyOff();else if(ctx&&ctx.state!=='running')ctx.resume()});
document.addEventListener('pointerdown',function(){if(ctx&&ctx.state!=='running')ctx.resume()},true);
// ---------- key: local sidetone + receiver ducking (zero latency feel) ----------
// On key-down the received audio still in the jitter buffer is silenced at once; on key-up it
// comes back only when the audio recorded after the key-up reaches the speaker (buffer latency).
function sideUpd(){if(!sg)return;var on=keyDown||st.ks===2,t=ctx.currentTime;sg.gain.cancelScheduledValues(t);sg.gain.setTargetAtTime(on?.28:0,t,.003)}
function duck(on){if(!gRx)return;var t=ctx.currentTime;gRx.gain.cancelScheduledValues(t);
 if(on)gRx.gain.setTargetAtTime(0,t,.002);else gRx.gain.setTargetAtTime(1,t+latency()+.015,.004)}
function tms(e){var t=e&&e.timeStamp;if(!t||t>1e11)t=performance.now();return Math.round(t)}   // event creation time: immune to main-thread delays
function keyOn(t){if(keyDown||!online()||!st.txok)return;keyDown=true;$('key').classList.add('on');sideUpd();send('K1,'+t);kSent++;lastKeyT=Date.now();hb=setInterval(function(){send('Y')},300);duck(true)}
function keyOff(force,t){if(!keyDown)return;keyDown=false;$('key').classList.remove('on');sideUpd();if(!force)send('K0,'+(t||Math.round(performance.now())));clearInterval(hb);lastKeyT=Date.now();duck(false);if(drawLater||!txShown){drawLater=0;reqDraw()}}
// every finger on the key is tracked: the key is down while ANY finger is down (alternating thumbs / fast dits)
var kb=$('key'),ptrs={},nptr=0;
function pDown(e){e.preventDefault();if(!ptrs[e.pointerId]){ptrs[e.pointerId]=1;nptr++}try{kb.setPointerCapture(e.pointerId)}catch(x){}keyOn(tms(e))}
function pUp(e){if(ptrs[e.pointerId]){delete ptrs[e.pointerId];nptr--}if(nptr<=0){nptr=0;ptrs={};keyOff(false,tms(e))}}
kb.addEventListener('pointerdown',pDown);
['pointerup','pointercancel'].forEach(function(n){kb.addEventListener(n,pUp)});
kb.addEventListener('contextmenu',function(e){e.preventDefault()});window.addEventListener('blur',function(){nptr=0;ptrs={};keyOff()});
window.addEventListener('keydown',function(e){if(e.code==='Space'&&!e.repeat){e.preventDefault();keyOn(tms(e))}});window.addEventListener('keyup',function(e){if(e.code==='Space')keyOff(false,tms(e))});
// ---------- status line ----------
setInterval(function(){if(keyDown)return;var now=Date.now(),lab;   // never touch the page in the middle of a dit / dah
 if(!ctx)lab='tap START RECEIVER';
 else if(ctx.state!=='running')lab='tap the screen to enable sound';
 else if(!online())lab='offline \u2013 reconnecting';
 else if(now-lastFrameT>1500)lab='no audio from the radio';
 else if(!playing)lab='buffering\u2026';
 else lab='live \u00b7 '+Math.round(latency()*100)*10+' ms';
 setT($('lat'),lab);$('mt').style.transform='scaleX('+Math.min(1,peak).toFixed(2)+')';   // compositor only, no layout
 var kd='KEY sent '+kSent+' \u00b7 rx '+(st.kr||0)+' \u00b7 keyed '+(st.kt||0)+' \u00b7 late '+(st.kl||0);
 setH($('ft'),(st.clip===2?'<b class="w">ADC input stuck at a rail \u2013 no audio signal connected</b><br>':st.clip?'<b>ADC overload \u2013 signal too strong</b><br>':'')+kd+'<br>192.168.4.1 \u00b7 73 DE VU3GAO');
 reqDraw()},500);
$('ft').addEventListener('click',function(){kSent=0;send('Z')});   // tap the footer: zero the key counters
draw();conn();
})();
</script></body></html>)PAGE";
