#include <Arduino.h>
#include "esp_camera.h"
#include <WiFi.h>
#include "driver/gpio.h"
#include "soc/soc.h"
#include "soc/gpio_periph.h"
#include "soc/io_mux_reg.h"
#include "esp_heap_caps.h"

// ===========================
// Select camera model in board_config.h
// ===========================
#include "board_config.h"

// Wi-Fi setup portal, credential storage, station helpers
#include "wifi_portal.h"

// ===========================
// Behaviour settings
// ===========================
#define CAMERA_XCLK_HZ       8000000      // camera clock: 8 MHz
#define CAMERA_FRAME_SIZE    FRAMESIZE_QVGA // picture size of stream and stills (fixed)
#define CAMERA_JPEG_QUALITY  10           // 10 (best) .. 63 (smallest)

// Optional frame-rate boost for the OV2640 sensor: 1 = double the sensor's INTERNAL clock while the clock
// pin (XCLK) stays at CAMERA_XCLK_HZ. The sensor then runs as if it had a 16 MHz clock (the stock example
// uses 20 MHz), so the frame rate can roughly double. 0 = driver default. If the picture shows rolling
// lines, noise or freezes with 1, set it back to 0.
#define CAMERA_SENSOR_CLOCK_2X 0

// Frame buffers are allocated for at least VGA even when the picture is smaller. The driver reserves only
// width*height/5 bytes per JPEG frame (about 15 KB for QVGA); a detailed QVGA frame at quality 10 can be
// larger than that and would come out cut off. The sensor is switched to CAMERA_FRAME_SIZE right after init.
#define CAMERA_ALLOC_FRAME_SIZE ((CAMERA_FRAME_SIZE) > FRAMESIZE_VGA ? (CAMERA_FRAME_SIZE) : FRAMESIZE_VGA)

#define CONFIG_BUTTON_HOLD_MS 3000        // hold IO0 this long to re-enter Wi-Fi setup mode
#define LOW_HEAP_BYTES        20000       // internal heap below this for ...
#define LOW_HEAP_GRACE_MS     30000       // ... this long -> controlled restart
#define STA_DOWN_RECONNECT_MS 20000       // Wi-Fi lost this long -> force a reconnect
#define STA_DOWN_RESTART_MS   120000      // Wi-Fi lost this long -> restart the board

#if defined(CAMERA_MODEL_AI_THINKER)
#define CONFIG_BUTTON_GPIO 0              // IO0. NOTE: on this board IO0 also carries the camera XCLK clock
#endif

bool startCameraServer();
void setupLedFlash();

static bool g_buttonEnabled = false;

// ---------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------

// Everything the old settings menu used to offer is decided here, once, in "auto" mode.
static void applyAutoSettings(sensor_t *s) {
#define SENSOR_SET(fn, value) \
  do { \
    if (s->fn) s->fn(s, value); \
  } while (0)
  // exposure and gain: automatic
  SENSOR_SET(set_exposure_ctrl, 1);
  SENSOR_SET(set_aec2, 1);  // DSP based auto exposure, copes better with dim light
  SENSOR_SET(set_ae_level, 0);
  SENSOR_SET(set_gain_ctrl, 1);
  SENSOR_SET(set_gainceiling, GAINCEILING_8X);
  // white balance: automatic
  SENSOR_SET(set_whitebal, 1);
  SENSOR_SET(set_awb_gain, 1);
  SENSOR_SET(set_wb_mode, 0);
  // pixel clean-up on, picture controls neutral
  SENSOR_SET(set_bpc, 1);
  SENSOR_SET(set_wpc, 1);
  SENSOR_SET(set_raw_gma, 1);
  SENSOR_SET(set_lenc, 1);
  SENSOR_SET(set_dcw, 1);
  SENSOR_SET(set_brightness, 0);
  SENSOR_SET(set_contrast, 0);
  SENSOR_SET(set_saturation, 0);
  SENSOR_SET(set_special_effect, 0);
  SENSOR_SET(set_colorbar, 0);
  SENSOR_SET(set_hmirror, 0);
  SENSOR_SET(set_vflip, 0);
#undef SENSOR_SET

  // initial OV3660 sensors are flipped vertically and a bit saturated
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }
#if defined(CAMERA_MODEL_M5STACK_WIDE) || defined(CAMERA_MODEL_M5STACK_ESP32CAM)
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
#endif
#if defined(CAMERA_MODEL_ESP32S3_EYE)
  s->set_vflip(s, 1);
#endif
}

static bool initCamera() {
  camera_config_t config = {};
  // XCLK uses its own LEDC channel/timer (low-speed group), far away from the ones the
  // Arduino ledc API hands out first, so the flash LED PWM can never disturb the camera clock.
  config.ledc_channel = LEDC_CHANNEL_7;
  config.ledc_timer = LEDC_TIMER_3;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = CAMERA_XCLK_HZ;
  config.pixel_format = PIXFORMAT_JPEG;  // the web UI only needs JPEG
  config.jpeg_quality = CAMERA_JPEG_QUALITY;

  const bool havePsram = psramFound();
  if (havePsram) {
    config.frame_size = CAMERA_ALLOC_FRAME_SIZE;  // buffer size, see CAMERA_ALLOC_FRAME_SIZE above
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 2;                   // capture the next frame while the current one is being sent
    config.grab_mode = CAMERA_GRAB_LATEST;  // always send the newest frame, never a stale one
  } else {
    config.frame_size = FRAMESIZE_QVGA;  // without PSRAM the frame buffer must fit in internal RAM
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

#if defined(CAMERA_MODEL_ESP_EYE)
  pinMode(13, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);
#endif

  // camera init (a few tries: a marginal power supply or ribbon cable often succeeds on the 2nd attempt)
  esp_err_t err = ESP_FAIL;
  for (int attempt = 1; attempt <= 3; attempt++) {
    err = esp_camera_init(&config);
    if (err == ESP_OK) break;
    Serial.printf("Camera init failed with error 0x%x (attempt %d/3)\n", err, attempt);
    esp_camera_deinit();
    delay(500);
  }
  if (err != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  if (!s) return false;
  // run at the real picture size (the buffers stay sized for CAMERA_ALLOC_FRAME_SIZE), then apply the
  // automatic settings afterwards so a size change can never reset them
  if (havePsram && CAMERA_FRAME_SIZE != CAMERA_ALLOC_FRAME_SIZE) {
    if (s->set_framesize(s, CAMERA_FRAME_SIZE) != 0) {
      Serial.println("Could not switch the camera to the configured picture size");
    }
  }
#if CAMERA_SENSOR_CLOCK_2X
  // CLKRC (sensor bank, register 0x11) bit 7 = internal clock doubler. Must come AFTER set_framesize(),
  // which rewrites CLKRC.
  if (s->id.PID == OV2640_PID && s->set_reg) {
    s->set_reg(s, 0x111, 0x80, 0x80);
  }
#endif
  applyAutoSettings(s);

// Setup LED FLash if LED pin is defined in camera_pins.h
#if defined(LED_GPIO_NUM)
  setupLedFlash();
#endif

  return true;
}

// ---------------------------------------------------------------------------
// IO0 long-press -> Wi-Fi setup mode
//
// On the AI-Thinker board IO0 is wired to the camera XCLK input, so while the camera runs
// the pin is a toggling 8 MHz clock, not an idle-high button line. A pressed button pulls
// it to a *constant* low. So "pressed" = every one of many randomly-timed samples reads low;
// a single high sample proves the clock is running and the button is not pressed.
// ---------------------------------------------------------------------------
#if defined(CONFIG_BUTTON_GPIO)

// busy-wait for a random 0..63 loop iterations
static inline void jitterDelay() {
  volatile uint32_t k = random(64);
  while (k != 0) {
    k = k - 1;
  }
}

static bool buttonHeldLow() {
  for (int i = 0; i < 64; i++) {
    if (gpio_get_level((gpio_num_t)CONFIG_BUTTON_GPIO)) return false;
    // random spacing: never lock the sampling phase to the 8 MHz clock
    jitterDelay();
  }
  return true;
}

// The camera driver configures IO0 as output-only; switch the pad's input buffer back on
// (this does not touch the output, so XCLK keeps running) and check that we can actually
// see the clock toggling. If we can't, the button feature is disabled instead of risking
// false "pressed" readings.
static bool buttonSelfTest() {
  PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[CONFIG_BUTTON_GPIO]);
  int hi = 0, lo = 0;
  for (int i = 0; i < 400; i++) {
    if (gpio_get_level((gpio_num_t)CONFIG_BUTTON_GPIO)) hi++;
    else lo++;
    jitterDelay();
  }
  Serial.printf("IO0 self-test: %d high / %d low samples\n", hi, lo);
  return (hi > 0 && lo > 0);
}

static void enterConfigMode() {
  Serial.println("IO0 long press detected -> Wi-Fi setup mode on next boot. Release the button now.");
  setForcePortalFlag();

  // Fast LED blink = "release now". Never reset while IO0 is held low: that would put the
  // chip into the ROM serial-download mode instead of booting.
  uint32_t t0 = millis();
  int released = 0;
  while ((millis() - t0) < 10000 && released < 5) {
    statusLed(((millis() / 100) % 2) == 0);
    released = buttonHeldLow() ? 0 : released + 1;  // ~100 ms of "not held" = released
    delay(20);
  }
  statusLed(false);
  delay(300);
  ESP.restart();
}

static void pollConfigButton() {
  static bool pressed = false;
  static uint32_t since = 0;
  if (!buttonHeldLow()) {
    pressed = false;
    return;
  }
  if (!pressed) {
    pressed = true;
    since = millis();
    return;
  }
  if ((millis() - since) >= CONFIG_BUTTON_HOLD_MS) {
    enterConfigMode();  // does not return
  }
}

#endif  // CONFIG_BUTTON_GPIO

// ---------------------------------------------------------------------------
// Watchdogs for unattended operation
// ---------------------------------------------------------------------------
static void wifiWatchdog() {
  static uint32_t downSince = 0;
  static bool reconnectTried = false;

  if (WiFi.status() == WL_CONNECTED) {
    downSince = 0;
    reconnectTried = false;
    return;
  }
  uint32_t now = millis();
  if (downSince == 0) {
    downSince = now;
    Serial.println("WiFi connection lost, waiting for auto-reconnect");
    return;
  }
  uint32_t down = now - downSince;
  if (!reconnectTried && down > STA_DOWN_RECONNECT_MS) {
    reconnectTried = true;
    Serial.println("WiFi still down, forcing reconnect");
    WiFi.reconnect();
  } else if (down > STA_DOWN_RESTART_MS) {
    Serial.println("WiFi down for too long, restarting");
    delay(100);
    ESP.restart();
  }
}

static void heapWatchdog() {
  static uint32_t lowSince = 0;
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL) < LOW_HEAP_BYTES) {
    uint32_t now = millis();
    if (lowSince == 0) {
      lowSince = now;
    } else if ((now - lowSince) > LOW_HEAP_GRACE_MS) {
      Serial.println("Internal heap critically low, restarting");
      delay(100);
      ESP.restart();
    }
  } else {
    lowSince = 0;
  }
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  statusLedInit();

  String ssid, pass;
  bool haveCreds = loadCredentials(ssid, pass);
  bool forced = takeForcePortalFlag();

  // First start (nothing saved) or IO0 long press -> setup access point. Never returns.
  // The camera is deliberately NOT started in this mode: more free RAM, calmer radio.
  if (!haveCreds || forced) {
    Serial.println(forced ? "Wi-Fi setup mode requested (IO0 long press)" : "No Wi-Fi saved yet");
    runConfigPortal(haveCreds);
  }

  if (!initCamera()) {
    Serial.println("Camera init failed - restarting in 10 s (check power supply and the camera ribbon cable)");
    delay(10000);
    ESP.restart();
  }

  if (!connectStation(ssid, pass)) {
    Serial.println("Could not join the saved Wi-Fi - opening the setup portal");
    esp_camera_deinit();
    runConfigPortal(true);  // never returns
  }

  startMdns();
  if (!startCameraServer()) {
    Serial.println("Web server could not start - restarting in 5 s");
    delay(5000);
    ESP.restart();
  }

#if defined(CONFIG_BUTTON_GPIO)
  g_buttonEnabled = buttonSelfTest();
  if (g_buttonEnabled) {
    Serial.printf("Hold IO0 for %d s to re-enter Wi-Fi setup mode\n", CONFIG_BUTTON_HOLD_MS / 1000);
  } else {
    Serial.println("IO0 button disabled (could not observe the camera clock on IO0)");
  }
#endif

  Serial.print("Camera Ready! Use 'http://");
  Serial.print(WiFi.localIP());
  Serial.print("' or 'http://");
  Serial.print(DEVICE_HOSTNAME);
  Serial.println(".local' to connect");
}

void loop() {
  // Streaming is handled by the web server tasks; loop() only supervises.
#if defined(CONFIG_BUTTON_GPIO)
  if (g_buttonEnabled) pollConfigButton();
#endif
  wifiWatchdog();
  heapWatchdog();
  delay(50);
}
