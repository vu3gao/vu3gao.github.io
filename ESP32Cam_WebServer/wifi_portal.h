// wifi_portal.h
// Wi-Fi provisioning for the ESP32-CAM web server:
//   * credentials stored in NVS (Preferences)
//   * setup access point + captive portal with a small blue web UI
//   * station connect / reconnect helpers, mDNS
//
// Header-only on purpose: include it exactly once (from the .ino).
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "board_config.h"

// =====================================================================
// Settings you may want to change
// =====================================================================
#define AP_SSID_PREFIX          "ESP32-CAM-Setup"  // a short unique suffix is appended
#define AP_PASSWORD             "cam12345"         // 8-63 characters, or "" for an open setup network
#define AP_CHANNEL              1
#define AP_MAX_CLIENTS          4
#define DEVICE_HOSTNAME         "esp32cam"         // -> http://esp32cam.local
#define STA_CONNECT_TIMEOUT_MS  20000UL            // how long to wait for the saved Wi-Fi at boot
#define PORTAL_IDLE_RETRY_MS    (5UL * 60UL * 1000UL)  // saved Wi-Fi exists but portal is idle -> reboot and retry

// Small status LED (AI-Thinker: red LED on the back, active LOW)
#if defined(CAMERA_MODEL_AI_THINKER)
#define STATUS_LED_PIN 33
#define STATUS_LED_ON  LOW
#define STATUS_LED_OFF HIGH
#endif

// =====================================================================
// Status LED helpers
// =====================================================================
static inline void statusLedInit() {
#if defined(STATUS_LED_PIN)
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, STATUS_LED_OFF);
#endif
}

static inline void statusLed(bool on) {
#if defined(STATUS_LED_PIN)
  digitalWrite(STATUS_LED_PIN, on ? STATUS_LED_ON : STATUS_LED_OFF);
#else
  (void)on;
#endif
}

// =====================================================================
// Credential storage (NVS)
// =====================================================================
static const char *PREF_NS = "wifi";

static bool loadCredentials(String &ssid, String &pass) {
  Preferences p;
  if (!p.begin(PREF_NS, false)) return false;
  ssid = p.getString("ssid", "");
  pass = p.getString("pass", "");
  p.end();
  return ssid.length() > 0;
}

static bool saveCredentials(const String &ssid, const String &pass) {
  Preferences p;
  if (!p.begin(PREF_NS, false)) return false;
  p.putString("ssid", ssid);
  p.putString("pass", pass);
  // read back: putString() returns 0 both for "empty string" and for "error"
  String s2 = p.getString("ssid", "");
  String p2 = p.getString("pass", "");
  p.end();
  return (s2 == ssid) && (p2 == pass);
}

// One-shot flag: "start the setup portal on the next boot".
static void setForcePortalFlag() {
  Preferences p;
  if (p.begin(PREF_NS, false)) {
    p.putBool("force", true);
    p.end();
  }
}

// Returns true once, then clears itself (so a plain reset returns to normal mode).
static bool takeForcePortalFlag() {
  Preferences p;
  if (!p.begin(PREF_NS, false)) return false;
  bool f = p.getBool("force", false);
  if (f) p.putBool("force", false);
  p.end();
  return f;
}

// =====================================================================
// Station mode
// =====================================================================
static bool connectStation(const String &ssid, const String &pass) {
  WiFi.persistent(false);  // never write Wi-Fi settings to flash behind our back
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DEVICE_HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);  // modem sleep causes stream stutter and dropped connections

  Serial.printf("WiFi connecting to \"%s\"", ssid.c_str());
  WiFi.begin(ssid.c_str(), pass.length() ? pass.c_str() : nullptr);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < STA_CONNECT_TIMEOUT_MS) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) return false;
  Serial.print("WiFi connected, IP: ");
  Serial.println(WiFi.localIP());
  return true;
}

static void startMdns() {
  if (MDNS.begin(DEVICE_HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("mDNS: http://%s.local\n", DEVICE_HOSTNAME);
  } else {
    Serial.println("mDNS failed to start (not critical)");
  }
}

// =====================================================================
// Setup portal
// =====================================================================
#define PORTAL_MAX_NETS 20

struct PortalNet {
  String ssid;
  int32_t rssi;
  bool open;
};

static PortalNet g_nets[PORTAL_MAX_NETS];
static int g_netCount = 0;
static String g_apName;
static String g_savedSsid;
static WebServer *g_srv = nullptr;
static uint32_t g_rebootAt = 0;
static uint32_t g_lastActivity = 0;

static const char PORTAL_CSS[] PROGMEM = R"CSS(
:root{--bg1:#0a1628;--bg2:#12284a;--blue:#1e88e5;--blue2:#42a5f5;--blue3:#1565c0;--text:#e6f0ff;--muted:#8fa8cc;--line:#244a7c}
*{box-sizing:border-box}
body{margin:0;min-height:100vh;display:flex;align-items:center;justify-content:center;padding:16px;
font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Arial,sans-serif;color:var(--text);
background:radial-gradient(1200px 600px at 50% -10%,#173a6b 0%,var(--bg1) 60%)}
.card{width:100%;max-width:420px;background:var(--bg2);border:1px solid var(--line);border-radius:16px;overflow:hidden;
box-shadow:0 12px 40px rgba(0,0,0,.45)}
.head{padding:22px 22px 18px;background:linear-gradient(135deg,var(--blue3),var(--blue))}
.head h1{margin:0;font-size:20px;color:#fff}
.head p{margin:4px 0 0;font-size:13px;color:#d6e8ff}
.body{padding:6px 22px 22px}
label{display:block;margin:16px 0 6px;font-size:13px;color:var(--muted)}
input,select{width:100%;height:44px;padding:0 12px;font-size:16px;color:var(--text);background:#0d1f3b;
border:1px solid var(--line);border-radius:10px;outline:0}
input:focus,select:focus{border-color:var(--blue2);box-shadow:0 0 0 3px rgba(66,165,245,.25)}
.pw{display:flex;gap:8px}
button{height:44px;border:0;border-radius:10px;font-size:15px;color:#fff;background:var(--blue);cursor:pointer}
.pw button{flex:0 0 76px}
button:hover{background:var(--blue2)}
button:active{background:var(--blue3)}
button:disabled{background:#4a6a96;cursor:default}
button.primary{width:100%;margin-top:22px;font-size:16px;font-weight:600}
.hint{margin:16px 0 0;font-size:12px;line-height:1.55;color:var(--muted)}
.ok{font-size:46px;line-height:1;text-align:center;margin:18px 0 6px;color:var(--blue2)}
.msg{font-size:15px;line-height:1.6}
.err{color:#ffb4b4}
.foot{margin-top:18px;font-size:11px;color:var(--muted);text-align:center}
a{color:#64b5f6}
)CSS";

static const char PORTAL_JS[] PROGMEM = R"JS(
(function(){
var $=function(i){return document.getElementById(i)};
var pick=$('pick'),ssid=$('ssid'),pass=$('pass'),eye=$('eye'),form=$('f'),go=$('go');
if(pick){pick.onchange=function(){if(pick.value){ssid.value=pick.value;pass.focus();}};}
eye.onclick=function(){var h=pass.type==='password';pass.type=h?'text':'password';eye.textContent=h?'Hide':'Show';};
form.onsubmit=function(){
  var p=pass.value;
  if(p.length>0&&p.length<8){alert('A Wi-Fi password needs 8 to 63 characters.');return false;}
  go.disabled=true;go.textContent='Saving...';return true;
};
window.addEventListener('pageshow',function(){go.disabled=false;go.textContent='Save Wi-Fi settings';});
})();
)JS";

static String htmlEscape(const String &in) {
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    switch (c) {
      case '&':  out += "&amp;"; break;
      case '<':  out += "&lt;"; break;
      case '>':  out += "&gt;"; break;
      case '"':  out += "&quot;"; break;
      case '\'': out += "&#39;"; break;
      default:   out += c; break;
    }
  }
  return out;
}

static const char *rssiLabel(int32_t rssi) {
  if (rssi >= -60) return "Strong";
  if (rssi >= -75) return "Good";
  return "Weak";
}

static String pageBegin(const char *subtitle) {
  String p;
  p.reserve(7000);
  p += F("<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
         "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
         "<title>ESP32-CAM Wi-Fi Setup</title><style>");
  p += FPSTR(PORTAL_CSS);
  p += F("</style></head><body><div class=\"card\"><div class=\"head\"><h1>ESP32-CAM Wi-Fi Setup</h1><p>");
  p += subtitle;
  p += F("</p></div><div class=\"body\">");
  return p;
}

static void pageEnd(String &p) {
  p += F("<div class=\"foot\">");
  p += g_apName;
  p += F(" &middot; 192.168.4.1</div></div></div></body></html>");
}

static void sendPage(int code, String &p) {
  g_srv->sendHeader("Cache-Control", "no-store");
  g_srv->send(code, "text/html", p);
}

static void handleRoot() {
  g_lastActivity = millis();
  String p = pageBegin("Connect your camera to your Wi-Fi network");
  p += F("<form method=\"POST\" action=\"/save\" id=\"f\">");

  if (g_netCount > 0) {
    p += F("<label for=\"pick\">Available networks</label><select id=\"pick\">"
           "<option value=\"\">Select a network...</option>");
    for (int i = 0; i < g_netCount; i++) {
      String e = htmlEscape(g_nets[i].ssid);
      p += F("<option value=\"");
      p += e;
      p += F("\">");
      p += e;
      p += F(" &middot; ");
      p += rssiLabel(g_nets[i].rssi);
      if (g_nets[i].open) p += F(" &middot; Open");
      p += F("</option>");
    }
    p += F("</select>");
  }

  p += F("<label for=\"ssid\">Network name (SSID)</label>"
         "<input id=\"ssid\" name=\"ssid\" maxlength=\"32\" placeholder=\"Wi-Fi name\" "
         "autocomplete=\"off\" autocapitalize=\"none\" spellcheck=\"false\" required value=\"");
  p += htmlEscape(g_savedSsid);
  p += F("\"><label for=\"pass\">Password</label><div class=\"pw\">"
         "<input id=\"pass\" name=\"pass\" type=\"password\" maxlength=\"63\" "
         "placeholder=\"Leave empty for an open network\" autocomplete=\"off\">"
         "<button type=\"button\" id=\"eye\">Show</button></div>"
         "<button class=\"primary\" type=\"submit\" id=\"go\">Save Wi-Fi settings</button></form>"
         "<p class=\"hint\">The ESP32 supports 2.4 GHz networks only. "
         "After saving you will be asked to reboot the board.</p><script>");
  p += FPSTR(PORTAL_JS);
  p += F("</script>");
  pageEnd(p);
  sendPage(200, p);
}

static void handleSave() {
  g_lastActivity = millis();
  String ssid = g_srv->arg("ssid");
  String pass = g_srv->arg("pass");
  ssid.trim();

  const char *err = nullptr;
  if (ssid.length() == 0 || ssid.length() > 32) {
    err = "The network name must be 1 to 32 characters.";
  } else if (pass.length() != 0 && (pass.length() < 8 || pass.length() > 63)) {
    err = "The password must be 8 to 63 characters (or empty for an open network).";
  } else if (!saveCredentials(ssid, pass)) {
    err = "Could not store the settings in flash. Please try again.";
  }

  if (err) {
    String p = pageBegin("Something needs attention");
    p += F("<p class=\"msg err\">");
    p += err;
    p += F("</p><form method=\"GET\" action=\"/\"><button class=\"primary\" type=\"submit\">Go back</button></form>");
    pageEnd(p);
    sendPage(400, p);
    return;
  }

  Serial.printf("[portal] saved Wi-Fi \"%s\"\n", ssid.c_str());
  g_savedSsid = ssid;

  String p = pageBegin("Settings saved");
  p += F("<div class=\"ok\">&#10003;</div><p class=\"msg\"><b>Saved.</b><br>"
         "Please reboot the board so it can join <b>");
  p += htmlEscape(ssid);
  p += F("</b>.</p><form method=\"POST\" action=\"/reboot\"><button class=\"primary\" type=\"submit\">Reboot now</button></form>"
         "<p class=\"hint\">You can also press the RESET button instead. After the reboot, reconnect your phone or "
         "computer to your normal Wi-Fi and open <b>http://" DEVICE_HOSTNAME ".local</b> "
         "(or look for the board's IP address in your router). If the board cannot join the network, "
         "this setup network reappears after about half a minute.</p>");
  pageEnd(p);
  sendPage(200, p);
}

static void handleReboot() {
  g_lastActivity = millis();
  String p = pageBegin("Rebooting");
  p += F("<div class=\"ok\">&#8635;</div><p class=\"msg\"><b>Rebooting...</b><br>"
         "This setup network will disappear. Reconnect to your normal Wi-Fi and open "
         "<b>http://" DEVICE_HOSTNAME ".local</b>.</p>");
  pageEnd(p);
  sendPage(200, p);
  g_rebootAt = millis() + 1500;  // restart from the main loop, after the page has been delivered
  if (g_rebootAt == 0) g_rebootAt = 1;
}

// Captive portal: every unknown URL (connectivity checks of Android, iOS, Windows...) lands on the form.
static void handleNotFound() {
  g_lastActivity = millis();
  if (g_srv->uri() == "/favicon.ico") {
    g_srv->send(404, "text/plain", "");
    return;
  }
  String url = String("http://") + WiFi.softAPIP().toString() + "/";
  g_srv->sendHeader("Cache-Control", "no-store");
  g_srv->sendHeader("Location", url, true);
  g_srv->send(302, "text/plain", "");
}

// Scan BEFORE the access point is started: scanning while the AP is up makes the radio hop
// channels and drops connected clients, which is exactly the kind of instability we avoid.
static void portalScanNetworks() {
  g_netCount = 0;
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(true, false);
  delay(200);
  WiFi.mode(WIFI_STA);
  delay(100);

  Serial.println("[portal] scanning for Wi-Fi networks...");
  int n = WiFi.scanNetworks(false, false);  // blocking, hidden networks are not listed
  if (n > 0) {
    for (int i = 0; i < n; i++) {
      String s = WiFi.SSID(i);
      if (s.length() == 0) continue;
      int32_t rssi = WiFi.RSSI(i);
      bool open = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);

      int found = -1;
      for (int j = 0; j < g_netCount; j++) {
        if (g_nets[j].ssid == s) { found = j; break; }
      }
      if (found >= 0) {
        if (rssi > g_nets[found].rssi) {
          g_nets[found].rssi = rssi;
          g_nets[found].open = open;
        }
        continue;
      }
      if (g_netCount < PORTAL_MAX_NETS) {
        PortalNet &e = g_nets[g_netCount++];
        e.ssid = s;
        e.rssi = rssi;
        e.open = open;
      }
    }
    // strongest first
    for (int a = 0; a < g_netCount - 1; a++) {
      for (int b = a + 1; b < g_netCount; b++) {
        if (g_nets[b].rssi > g_nets[a].rssi) {
          PortalNet tmp = g_nets[a];
          g_nets[a] = g_nets[b];
          g_nets[b] = tmp;
        }
      }
    }
  }
  WiFi.scanDelete();
  Serial.printf("[portal] %d network(s) listed\n", g_netCount);
}

// Starts the setup access point + portal and never returns (the board restarts to leave it).
// autoRetry = true when a saved network exists: if nobody uses the portal for PORTAL_IDLE_RETRY_MS
// the board reboots and tries the saved network again (e.g. after a router power cut).
static void runConfigPortal(bool autoRetry) {
  Serial.println("[portal] starting Wi-Fi setup mode");

  String tmpPass;
  loadCredentials(g_savedSsid, tmpPass);
  tmpPass = "";

  portalScanNetworks();

  // Clean radio state, then bring up the access point.
  WiFi.mode(WIFI_OFF);
  delay(200);
  WiFi.mode(WIFI_AP);

  uint64_t mac = ESP.getEfuseMac();
  char suffix[8];
  snprintf(suffix, sizeof(suffix), "%02X%02X", (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  g_apName = String(AP_SSID_PREFIX) + "-" + suffix;

  bool ok = false;
  for (int i = 0; i < 3 && !ok; i++) {
    if (strlen(AP_PASSWORD) >= 8) {
      ok = WiFi.softAP(g_apName.c_str(), AP_PASSWORD, AP_CHANNEL, 0, AP_MAX_CLIENTS);
    } else {
      ok = WiFi.softAP(g_apName.c_str(), (const char *)nullptr, AP_CHANNEL, 0, AP_MAX_CLIENTS);
    }
    if (!ok) {
      Serial.println("[portal] softAP failed, retrying");
      delay(500);
    }
  }
  if (!ok) {
    Serial.println("[portal] could not start the access point - restarting");
    delay(1000);
    ESP.restart();
  }
  delay(300);  // give the AP network interface and DHCP server a moment

  IPAddress apIP = WiFi.softAPIP();

  static DNSServer dns;
  static WebServer server(80);
  g_srv = &server;

  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", apIP);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/reboot", HTTP_POST, handleReboot);
  server.onNotFound(handleNotFound);
  server.begin();

  Serial.printf("[portal] connect to Wi-Fi \"%s\"%s%s\n", g_apName.c_str(),
                strlen(AP_PASSWORD) >= 8 ? ", password: " : " (open network)",
                strlen(AP_PASSWORD) >= 8 ? AP_PASSWORD : "");
  Serial.printf("[portal] then open http://%s/ (a sign-in page usually opens by itself)\n", apIP.toString().c_str());

  g_lastActivity = millis();
  uint32_t lastStaPoll = 0;

  for (;;) {
    dns.processNextRequest();
    server.handleClient();

    uint32_t now = millis();
    statusLed((now % 1500) < 150);  // short blink = setup mode

    if (g_rebootAt && (int32_t)(now - g_rebootAt) >= 0) {
      Serial.println("[portal] rebooting");
      delay(100);
      ESP.restart();
    }

    if (now - lastStaPoll > 1000) {
      lastStaPoll = now;
      if (WiFi.softAPgetStationNum() > 0) g_lastActivity = now;  // someone is connected: stay up
    }

    if (autoRetry && (now - g_lastActivity) > PORTAL_IDLE_RETRY_MS) {
      Serial.println("[portal] idle - restarting to retry the saved Wi-Fi");
      delay(100);
      ESP.restart();
    }

    delay(2);
  }
}
