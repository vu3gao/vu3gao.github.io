// app_httpd.cpp
// Lean web server for the ESP32-CAM:
//   port 80 : "/" page, "/capture" JPEG still, "/flash" + "/status" flash control
//   port 81 : "/stream" MJPEG live stream (own server, because one blocked stream
//             handler must never stall the page / buttons on port 80)
//
// All camera tuning is done once in the sketch (auto exposure, auto white balance, ...);
// the UI only needs stream, still, save and flash.

#include "Arduino.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_camera.h"
#include "lwip/sockets.h"  // setsockopt / TCP_NODELAY for the stream socket
#include "board_config.h"
#include "camera_index.h"

// ---------------------------------------------------------------------------
// Flash LED
// ---------------------------------------------------------------------------
#define FLASH_PWM_FREQ_HZ  5000
#define FLASH_PWM_BITS     8
#define FLASH_DEFAULT_DUTY 64                       // 0..255, used until the slider is moved
#define FLASH_AUTO_OFF_MS  (5UL * 60UL * 1000UL)    // safety: the LED switches itself off (0 = never)

static volatile uint32_t g_stream_fps10 = 0;  // measured stream frame rate x10 (0 = no stream running)
static volatile bool g_flash_on = false;
static volatile uint8_t g_flash_duty = FLASH_DEFAULT_DUTY;
static bool g_flash_ready = false;
static esp_timer_handle_t g_flash_timer = NULL;

static void flash_apply() {
#if defined(LED_GPIO_NUM)
  if (g_flash_ready) {
    ledcWrite(LED_GPIO_NUM, g_flash_on ? g_flash_duty : 0);
  }
#endif
}

static void flash_timeout_cb(void *) {
  g_flash_on = false;
  flash_apply();
}

static void flash_set_on(bool on) {
  g_flash_on = on;
  flash_apply();
  if (g_flash_timer) {
    esp_timer_stop(g_flash_timer);  // harmless if it is not running
    if (on && FLASH_AUTO_OFF_MS > 0) {
      esp_timer_start_once(g_flash_timer, (uint64_t)FLASH_AUTO_OFF_MS * 1000ULL);
    }
  }
}

static void flash_set_duty(long duty) {
  if (duty < 0) duty = 0;
  if (duty > 255) duty = 255;
  g_flash_duty = (uint8_t)duty;
  if (g_flash_on) {
    flash_apply();
  }
}

// Called once from the sketch after the camera has been initialised.
void setupLedFlash() {
#if defined(LED_GPIO_NUM)
  if (!g_flash_ready) {
    g_flash_ready = ledcAttach(LED_GPIO_NUM, FLASH_PWM_FREQ_HZ, FLASH_PWM_BITS);
    if (g_flash_ready) {
      ledcWrite(LED_GPIO_NUM, 0);
    }
  }
  if (!g_flash_timer) {
    esp_timer_create_args_t args = {};
    args.callback = flash_timeout_cb;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "flash_off";
    esp_timer_create(&args, &g_flash_timer);
  }
#else
  log_i("LED flash is disabled -> LED_GPIO_NUM undefined");
#endif
}

// ---------------------------------------------------------------------------
// HTTP handlers
// ---------------------------------------------------------------------------
static httpd_handle_t camera_httpd = NULL;
static httpd_handle_t stream_httpd = NULL;

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

static esp_err_t favicon_handler(httpd_req_t *req) {
  httpd_resp_set_status(req, "204 No Content");
  return httpd_resp_send(req, NULL, 0);
}

static esp_err_t send_flash_state(httpd_req_t *req) {
  char buf[64];
  uint32_t fps10 = g_stream_fps10;
  int n = snprintf(buf, sizeof(buf), "{\"on\":%d,\"duty\":%u,\"fps\":%u.%u}", g_flash_on ? 1 : 0, (unsigned)g_flash_duty,
                   (unsigned)(fps10 / 10), (unsigned)(fps10 % 10));
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, n);
}

static esp_err_t status_handler(httpd_req_t *req) {
  return send_flash_state(req);
}

static bool query_int(const char *query, const char *key, long lo, long hi, long *out) {
  char val[12];
  if (httpd_query_key_value(query, key, val, sizeof(val)) != ESP_OK) {
    return false;
  }
  char *end = NULL;
  long v = strtol(val, &end, 10);
  if (end == val || *end != 0) {
    return false;
  }
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  *out = v;
  return true;
}

// GET /flash?on=0|1&duty=0..255  (both optional)  ->  {"on":..,"duty":..}
static esp_err_t flash_handler(httpd_req_t *req) {
  if (httpd_req_get_url_query_len(req) > 0) {
    char query[48];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
      httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad query");
      return ESP_OK;
    }
    long v;
    if (query_int(query, "duty", 0, 255, &v)) {
      flash_set_duty(v);
    }
    if (query_int(query, "on", 0, 1, &v)) {
      flash_set_on(v == 1);
    }
  }
  return send_flash_state(req);
}

static esp_err_t capture_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    log_e("Camera capture failed");
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera capture failed");
    return ESP_OK;
  }
  if (fb->format != PIXFORMAT_JPEG) {
    esp_camera_fb_return(fb);
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera is not in JPEG mode");
    return ESP_OK;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);  // always give the buffer back, whatever the send result
  return res;
}

#define STREAM_BOUNDARY "frame1234567890"
// Plain HTTP/1.1 response, ended by closing the connection (no chunked encoding, no Content-Length).
static const char STREAM_HTTP_HEADER[] =
  "HTTP/1.1 200 OK\r\n"
  "Content-Type: multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY "\r\n"
  "Cache-Control: no-store\r\n"
  "Connection: close\r\n"
  "\r\n";
static const char STREAM_PART_FMT[] = "\r\n--" STREAM_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// Writes the whole buffer to the socket; false on error or send timeout (client gone / stalled).
static bool send_all(httpd_req_t *req, const char *buf, size_t len) {
  while (len > 0) {
    int n = httpd_send(req, buf, len);
    if (n <= 0) {
      return false;
    }
    buf += n;
    len -= (size_t)n;
  }
  return true;
}

// Frame rate: the old code wrote every frame as six tiny socket writes (chunked-encoding framing
// around a header chunk and a picture chunk) on a socket with Nagle's algorithm active. Each small
// write could then wait for the browser's delayed ACK (40..200 ms), which capped the stream far below
// what the camera delivers. Now: TCP_NODELAY, no chunked framing, and exactly two writes per frame
// (a ~100 byte part header, then the JPEG).
static esp_err_t stream_handler(httpd_req_t *req) {
  int fd = httpd_req_to_sockfd(req);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));  // failure is harmless: just slower

  if (!send_all(req, STREAM_HTTP_HEADER, sizeof(STREAM_HTTP_HEADER) - 1)) {
    return ESP_FAIL;
  }

  char part[128];
  int failures = 0;
  uint32_t frames = 0, bytes = 0;
  int64_t window_start = esp_timer_get_time();

  for (;;) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      // transient hiccup (e.g. the camera clock was interrupted): retry a few times, then give up
      // so that the browser can reconnect cleanly instead of showing a frozen picture
      if (++failures >= 3) {
        log_e("Camera frame timeout, ending stream");
        break;
      }
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }
    failures = 0;

    if (fb->format != PIXFORMAT_JPEG) {
      esp_camera_fb_return(fb);
      break;
    }

    size_t len = fb->len;
    int hlen = snprintf(part, sizeof(part), STREAM_PART_FMT, (unsigned)len);
    bool ok = send_all(req, part, (size_t)hlen) && send_all(req, (const char *)fb->buf, len);
    esp_camera_fb_return(fb);  // return before looking at the result: no buffer leak on disconnect
    if (!ok) {
      break;  // client went away: the handler returns and the server closes the socket
    }

    frames++;
    bytes += (uint32_t)len;
    int64_t now = esp_timer_get_time();
    if (now - window_start >= 3000000) {  // report every 3 s
      uint32_t ms = (uint32_t)((now - window_start) / 1000);
      g_stream_fps10 = frames * 10000UL / ms;
      Serial.printf("stream: %u.%u fps, %u KB/frame\n", (unsigned)(g_stream_fps10 / 10), (unsigned)(g_stream_fps10 % 10),
                    (unsigned)(bytes / frames / 1024));
      frames = 0;
      bytes = 0;
      window_start = now;
    }
  }
  g_stream_fps10 = 0;
  return ESP_FAIL;  // always: closes the connection, which ends the (length-less) response
}

// ---------------------------------------------------------------------------
// Server start
// ---------------------------------------------------------------------------
static bool register_get(httpd_handle_t server, const char *uri, esp_err_t (*handler)(httpd_req_t *)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = HTTP_GET;
  u.handler = handler;
  u.user_ctx = NULL;
  return httpd_register_uri_handler(server, &u) == ESP_OK;
}

bool startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.max_uri_handlers = 6;
  config.max_open_sockets = 4;      // page + buttons + capture; keeps lwIP sockets for the stream server
  config.lru_purge_enable = true;   // recycle the oldest idle socket instead of refusing new clients
  config.stack_size = 5120;

  if (httpd_start(&camera_httpd, &config) != ESP_OK) {
    log_e("Could not start the web server on port %d", config.server_port);
    camera_httpd = NULL;
    return false;
  }
  bool ok = register_get(camera_httpd, "/", index_handler);
  ok &= register_get(camera_httpd, "/capture", capture_handler);
  ok &= register_get(camera_httpd, "/flash", flash_handler);
  ok &= register_get(camera_httpd, "/status", status_handler);
  ok &= register_get(camera_httpd, "/favicon.ico", favicon_handler);

  // Stream server: one viewer at a time (its single task is busy for as long as a client watches)
  config.server_port = 81;
  config.ctrl_port += 1;
  config.max_uri_handlers = 2;
  config.max_open_sockets = 2;
  if (httpd_start(&stream_httpd, &config) != ESP_OK) {
    log_e("Could not start the stream server on port %d", config.server_port);
    stream_httpd = NULL;
    httpd_stop(camera_httpd);
    camera_httpd = NULL;
    return false;
  }
  ok &= register_get(stream_httpd, "/stream", stream_handler);

  if (!ok) {
    log_e("Could not register all URL handlers");
    httpd_stop(stream_httpd);
    httpd_stop(camera_httpd);
    stream_httpd = camera_httpd = NULL;
    return false;
  }
  return true;
}
