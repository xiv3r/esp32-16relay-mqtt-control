/*
 * ============================================================================
 * ESP32 16-Channel Relay Controller 
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <AsyncMqttClient.h>
#include <ArduinoJson.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <nvs_flash.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stddef.h>

#if ARDUINOJSON_VERSION_MAJOR >= 7
#error "ArduinoJson v6.x is required (StaticJsonDocument not present in v7)"
#endif

// ======================================================
// Section: Compile-Time Constants
// ======================================================
static const char* FW_VERSION            = "1.0.0";
static const uint8_t NUM_RELAYS          = 16;
static const int8_t  BOOT_BUTTON_PIN     = 0;
static const uint64_t FACTORY_RESET_HOLD_MS = 5000ULL;

static const char* NVS_NAMESPACE         = "esp32rly";
static const char* NVS_KEY_A             = "cfgA";
static const char* NVS_KEY_B             = "cfgB";

static const uint32_t CONFIG_MAGIC       = 0xE55A16A5u;
static const uint16_t CONFIG_VERSION     = 1;

static const uint16_t DNS_PORT           = 53;
static const uint16_t HTTP_PORT          = 80;

static const uint64_t MQTT_RECONNECT_INTERVAL_MS  = 5000ULL;
static const uint64_t MQTT_CONNECT_TIMEOUT_MS     = 30000ULL;
static const uint64_t WIFI_RECONNECT_INTERVAL_MS  = 15000ULL;
static const uint64_t CONFIG_MIN_WRITE_GAP_MS     = 10000ULL;
static const uint64_t SCAN_TIMEOUT_MS             = 20000ULL;

static const char* DEFAULT_AP_SSID       = "ESP32_16CH_RELAY";
static const char* DEFAULT_AP_PASS       = "12345678";
static const char* DEFAULT_HOSTNAME      = "esp32-16ch";
static const char* DEFAULT_MQTT_TOPIC    = "esp32_16ch";
static const uint16_t DEFAULT_MQTT_PORT  = 1883;

static const uint8_t ALLOWED_PINS[] = {23,32,33,25,26,27,14,13,1,3,19,18,5,4,2,15};
static const uint8_t ALLOWED_PINS_COUNT = 16;
static const uint8_t DEFAULT_RELAY_PINS[16] = {23,32,33,25,26,27,14,13,1,3,19,18,5,4,2,15};

// ======================================================
// Section: Packed Persistent Configuration
// ======================================================
struct DeviceConfig {
  uint32_t magic;
  uint32_t seq;
  uint16_t version;
  uint16_t mqtt_port;
  uint8_t  ap_enabled;
  uint8_t  mqtt_enabled;
  char     sta_ssid[33];
  char     sta_pass[65];
  char     hostname[33];
  char     ap_ssid[33];
  char     ap_pass[65];
  char     mqtt_host[65];
  char     mqtt_user[33];
  char     mqtt_pass[65];
  char     mqtt_client_id[33];
  char     mqtt_base_topic[65];
  uint8_t  relay_pins[16];
  uint8_t  relay_inverted[16];
  uint8_t  relay_default[16];
  uint32_t crc;
};

// ======================================================
// Section: Global State
// ======================================================
static DeviceConfig      g_cfg;
static bool              g_configDirty       = false;
static uint64_t          g_lastConfigWrite   = 0;
static uint32_t          g_configSeq         = 0;

static uint8_t           g_relayLevel[NUM_RELAYS];
static bool              g_relayInit         = false;

static AsyncMqttClient   g_mqtt;
static WebServer         g_server(HTTP_PORT);
static DNSServer         g_dns;

static bool              g_dnsStarted        = false;
static bool              g_apRunning         = false;
static bool              g_staConnected      = false;
static bool              g_staConfigured     = false;
static bool              g_mqttConnected     = false;
static bool              g_mqttConnecting    = false;
static uint64_t          g_mqttConnectingSince = 0;
static uint64_t          g_lastMqttAttempt   = 0;
static uint64_t          g_lastWifiAttempt   = 0;

static bool              g_bootHeld          = false;
static uint64_t          g_bootHoldStart     = 0;
static bool              g_factoryResetArmed = false;

static bool              g_scanRunning       = false;
static uint64_t          g_scanStart         = 0;
static int16_t           g_scanCachedCount   = -1;

static uint64_t          g_bootTime          = 0;

static char              g_topicBuf[128];
static char              g_payloadBuf[64];

// ======================================================
// Section: Forward Declarations
// ======================================================
static uint64_t nowMs();
static uint32_t crc32_calc(const uint8_t* data, size_t len);
static void      setDefaults(DeviceConfig& c);
static bool      validateConfig(const DeviceConfig& c);
static void      loadConfig();
static void      saveConfigNow();
static void      markConfigDirty();

static void      initRelays();
static void      applyRelayConfig(const DeviceConfig& oldCfg, const DeviceConfig& newCfg);
static void      setRelayLevel(uint8_t idx, uint8_t level);
static void      setRelayLogical(uint8_t idx, bool on);
static bool      isRelayLogicalOn(uint8_t idx);
static void      publishRelayState(uint8_t idx);
static void      publishAllRelayStates();

static void      startWiFi();
static void      startAP();
static void      stopAP();
static void      wifiTick();
static void      onWiFiEvent(WiFiEvent_t event);

static void      mqttConfigure();
static void      mqttTick();
static void      onMqttConnect(bool sessionPresent);
static void      onMqttDisconnect(AsyncMqttClientDisconnectReason reason);
static void      onMqttMessage(char* topic, char* payload,
                               AsyncMqttClientMessageProperties props,
                               size_t len, size_t index, size_t total);

static void      setupWebServer();
static void      handleRoot();
static void      handleStatus();
static void      handleGetConfig();
static void      handlePostConfig();
static void      handleRelaySet();
static void      handleWifiScanStart();
static void      handleWifiScanPoll();
static void      handleFactoryReset();
static void      handleReboot();
static void      handleNotFound();
static void      sendJson(StaticJsonDocument<4096>& doc);
static void      sendError(int code, const char* msg);

static void      factoryResetNow();

// ======================================================
// Section: 64-Bit Time Helper (never wraps for multi-year)
// ======================================================
static uint64_t nowMs() {
  return (uint64_t)(esp_timer_get_time() / 1000ULL);
}

// ======================================================
// Section: CRC32 (IEEE 802.3)  1�7 used for config integrity
// ======================================================
static uint32_t crc32_calc(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc >> 1) ^ (0xEDB88320u & (~((crc & 1u) - 1u)));
    }
  }
  return ~crc;
}

// ======================================================
// Section: Config Defaults & Validation
// ======================================================
static void setDefaults(DeviceConfig& c) {
  memset(&c, 0, sizeof(DeviceConfig));
  c.magic   = CONFIG_MAGIC;
  c.version = CONFIG_VERSION;
  c.seq     = 0;

  strncpy(c.hostname, DEFAULT_HOSTNAME, sizeof(c.hostname) - 1);
  strncpy(c.ap_ssid,  DEFAULT_AP_SSID, sizeof(c.ap_ssid)  - 1);
  strncpy(c.ap_pass,  DEFAULT_AP_PASS, sizeof(c.ap_pass)  - 1);
  c.ap_enabled = 1;

  strncpy(c.mqtt_base_topic, DEFAULT_MQTT_TOPIC, sizeof(c.mqtt_base_topic) - 1);
  c.mqtt_port    = DEFAULT_MQTT_PORT;
  c.mqtt_enabled = 0;

  uint32_t rnd = esp_random();
  snprintf(c.mqtt_client_id, sizeof(c.mqtt_client_id),
           "esp32-16ch-%06X", (unsigned)(rnd & 0xFFFFFFu));

  for (uint8_t i = 0; i < NUM_RELAYS; i++) {
    c.relay_pins[i]     = DEFAULT_RELAY_PINS[i];
    c.relay_inverted[i] = 0;
    c.relay_default[i]  = 0;
  }
  c.crc = crc32_calc((const uint8_t*)&c, sizeof(DeviceConfig) - sizeof(uint32_t));
}

static bool validateConfig(const DeviceConfig& c) {
  if (c.magic   != CONFIG_MAGIC)   return false;
  if (c.version != CONFIG_VERSION) return false;
  uint32_t want = crc32_calc((const uint8_t*)&c, sizeof(DeviceConfig) - sizeof(uint32_t));
  return want == c.crc;
}

// ======================================================
// Section: Config Load (dual-bank, seq-based)
// ======================================================
static bool loadBank(const char* key, DeviceConfig& out) {
  Preferences p;
  if (!p.begin(NVS_NAMESPACE, true)) return false;
  size_t len = p.getBytesLength(key);
  bool ok = false;
  if (len == sizeof(DeviceConfig)) {
    size_t rd = p.getBytes(key, &out, sizeof(DeviceConfig));
    if (rd == sizeof(DeviceConfig) && validateConfig(out)) ok = true;
  }
  p.end();
  return ok;
}

static void loadConfig() {
  DeviceConfig a, b;
  bool oka = loadBank(NVS_KEY_A, a);
  bool okb = loadBank(NVS_KEY_B, b);

  if (oka && okb) {
    g_cfg = ((int32_t)(a.seq - b.seq) > 0) ? a : b;
  } else if (oka) {
    g_cfg = a;
  } else if (okb) {
    g_cfg = b;
  } else {
    setDefaults(g_cfg);
    g_configSeq     = 1;
    g_configDirty   = true;
    return;
  }
  g_configSeq = g_cfg.seq;
}

static void markConfigDirty() {
  g_configDirty = true;
}

// ======================================================
// Section: Config Save (wear-throttled, alternating banks)
// ======================================================
static void saveConfigNow() {
  if (!g_configDirty) return;
  uint64_t t = nowMs();
  if (g_lastConfigWrite != 0 && (t - g_lastConfigWrite) < CONFIG_MIN_WRITE_GAP_MS) {
    return;
  }

  g_configSeq++;
  g_cfg.seq = g_configSeq;
  g_cfg.crc = crc32_calc((const uint8_t*)&g_cfg, sizeof(DeviceConfig) - sizeof(uint32_t));

  const char* key = (g_configSeq & 1u) ? NVS_KEY_A : NVS_KEY_B;

  Preferences p;
  if (p.begin(NVS_NAMESPACE, false)) {
    size_t wr = p.putBytes(key, &g_cfg, sizeof(DeviceConfig));
    p.end();
    if (wr == sizeof(DeviceConfig)) {
      g_lastConfigWrite = t;
      g_configDirty     = false;
    }
  }
}

// ======================================================
// Section: Relay Control
// ======================================================
static bool isRelayLogicalOn(uint8_t idx) {
  if (idx >= NUM_RELAYS) return false;
  if (g_cfg.relay_inverted[idx]) return g_relayLevel[idx] == LOW;
  return g_relayLevel[idx] == HIGH;
}

static void setRelayLevel(uint8_t idx, uint8_t level) {
  if (idx >= NUM_RELAYS) return;
  uint8_t pin = g_cfg.relay_pins[idx];
  if (pin == 0xFF) return;
  digitalWrite(pin, level);
  g_relayLevel[idx] = level;
  publishRelayState(idx);
}

static void setRelayLogical(uint8_t idx, bool on) {
  if (idx >= NUM_RELAYS) return;
  uint8_t level;
  if (g_cfg.relay_inverted[idx]) {
    level = on ? LOW : HIGH;
  } else {
    level = on ? HIGH : LOW;
  }
  setRelayLevel(idx, level);
}

static void initRelays() {
  for (uint8_t i = 0; i < NUM_RELAYS; i++) {
    uint8_t pin = g_cfg.relay_pins[i];
    if (pin == 0xFF) continue;
    pinMode(pin, OUTPUT);
    uint8_t def   = g_cfg.relay_default[i] ? 1 : 0;
    uint8_t level = g_cfg.relay_inverted[i]
                      ? (def ? LOW : HIGH)
                      : (def ? HIGH : LOW);
    digitalWrite(pin, level);
    g_relayLevel[i] = level;
  }
  g_relayInit = true;
}

static void applyRelayConfig(const DeviceConfig& oldCfg, const DeviceConfig& newCfg) {
  for (uint8_t i = 0; i < NUM_RELAYS; i++) {
    uint8_t oldPin = oldCfg.relay_pins[i];
    uint8_t newPin = newCfg.relay_pins[i];
    if (oldPin == newPin) continue;
    if (oldPin != 0xFF) {
      digitalWrite(oldPin, LOW);
      pinMode(oldPin, INPUT);
    }
    if (newPin != 0xFF) {
      pinMode(newPin, OUTPUT);
      uint8_t def   = newCfg.relay_default[i] ? 1 : 0;
      uint8_t level = newCfg.relay_inverted[i]
                        ? (def ? LOW : HIGH)
                        : (def ? HIGH : LOW);
      digitalWrite(newPin, level);
      g_relayLevel[i] = level;
    }
  }
}

static void publishRelayState(uint8_t idx) {
  if (!g_mqttConnected) return;
  if (idx >= NUM_RELAYS) return;
  snprintf(g_topicBuf, sizeof(g_topicBuf), "%s/relay/%u/state",
           g_cfg.mqtt_base_topic, (unsigned)(idx + 1));
  const char* payload = isRelayLogicalOn(idx) ? "ON" : "OFF";
  g_mqtt.publish(g_topicBuf, 0, true, payload);
}

static void publishAllRelayStates() {
  for (uint8_t i = 0; i < NUM_RELAYS; i++) publishRelayState(i);
}

// ======================================================
// Section: WiFi Manager
// ======================================================
static void onWiFiEvent(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      g_staConnected = true;
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      g_staConnected = false;
      break;
    default:
      break;
  }
}

static void startAP() {
  if (!g_cfg.ap_enabled) return;
  if (g_apRunning) return;

  const char* ssid = strlen(g_cfg.ap_ssid) ? g_cfg.ap_ssid : DEFAULT_AP_SSID;
  const char* pass = strlen(g_cfg.ap_pass) ? g_cfg.ap_pass : DEFAULT_AP_PASS;
  WiFi.softAP(ssid, pass);
  delay(50);

  if (!g_dnsStarted) {
    g_dns.setErrorReplyCode(DNSReplyCode::NoError);
    g_dns.start(DNS_PORT, "*", WiFi.softAPIP());
    g_dnsStarted = true;
  }
  g_apRunning = true;
}

static void stopAP() {
  if (!g_apRunning) return;
  if (g_dnsStarted) { g_dns.stop(); g_dnsStarted = false; }
  WiFi.softAPdisconnect(true);
  g_apRunning = false;
}

static void startWiFi() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.onEvent(onWiFiEvent);

  g_staConfigured = strlen(g_cfg.sta_ssid) > 0;

  if (g_cfg.ap_enabled) {
    WiFi.mode(g_staConfigured ? WIFI_AP_STA : WIFI_AP);
    startAP();
  } else {
    WiFi.mode(WIFI_STA);
  }

  if (strlen(g_cfg.hostname)) WiFi.setHostname(g_cfg.hostname);

  if (g_staConfigured) {
    WiFi.begin(g_cfg.sta_ssid, g_cfg.sta_pass);
    g_lastWifiAttempt = nowMs();
  }
}

static void wifiTick() {
  if (!g_staConfigured) return;
  if (g_staConnected)  return;

  uint64_t t = nowMs();
  if (g_lastWifiAttempt != 0 && (t - g_lastWifiAttempt) < WIFI_RECONNECT_INTERVAL_MS) {
    return;
  }
  g_lastWifiAttempt = t;
  WiFi.disconnect(false, false);
  WiFi.begin(g_cfg.sta_ssid, g_cfg.sta_pass);
}

// ======================================================
// Section: MQTT Manager
// ======================================================
static void mqttConfigure() {
  g_mqtt.onConnect(onMqttConnect);
  g_mqtt.onDisconnect(onMqttDisconnect);
  g_mqtt.onMessage(onMqttMessage);
  g_mqtt.setClientId(g_cfg.mqtt_client_id);
}

static void mqttTick() {
  if (!g_cfg.mqtt_enabled)   return;
  if (!g_staConnected)       return;
  if (g_mqttConnected)       return;

  uint64_t t = nowMs();

  if (g_mqttConnecting && (t - g_mqttConnectingSince) > MQTT_CONNECT_TIMEOUT_MS) {
    g_mqtt.disconnect(true);
    g_mqttConnecting = false;
  }
  if (g_mqttConnecting) return;

  if (g_lastMqttAttempt != 0 && (t - g_lastMqttAttempt) < MQTT_RECONNECT_INTERVAL_MS) {
    return;
  }
  g_lastMqttAttempt      = t;
  g_mqttConnecting       = true;
  g_mqttConnectingSince  = t;

  g_mqtt.setServer(g_cfg.mqtt_host, g_cfg.mqtt_port);
  if (strlen(g_cfg.mqtt_user)) {
    g_mqtt.setCredentials(g_cfg.mqtt_user, g_cfg.mqtt_pass);
  } else {
    g_mqtt.setCredentials("", "");
  }

  snprintf(g_topicBuf, sizeof(g_topicBuf), "%s/availability", g_cfg.mqtt_base_topic);
  g_mqtt.setWill(g_topicBuf, 0, true, "offline");

  g_mqtt.connect();
}

static void onMqttConnect(bool sessionPresent) {
  (void)sessionPresent;
  g_mqttConnected  = true;
  g_mqttConnecting = false;

  snprintf(g_topicBuf, sizeof(g_topicBuf), "%s/relay/+/set", g_cfg.mqtt_base_topic);
  g_mqtt.subscribe(g_topicBuf, 0);

  snprintf(g_topicBuf, sizeof(g_topicBuf), "%s/relay/all/set", g_cfg.mqtt_base_topic);
  g_mqtt.subscribe(g_topicBuf, 0);

  snprintf(g_topicBuf, sizeof(g_topicBuf), "%s/availability", g_cfg.mqtt_base_topic);
  g_mqtt.publish(g_topicBuf, 0, true, "online");

  publishAllRelayStates();
}

static void onMqttDisconnect(AsyncMqttClientDisconnectReason reason) {
  (void)reason;
  g_mqttConnected  = false;
  g_mqttConnecting = false;
}

static bool payloadEqIC(const char* p, size_t len, const char* s) {
  size_t sl = strlen(s);
  if (sl != len) return false;
  for (size_t i = 0; i < len; i++) {
    char a = p[i];
    char b = s[i];
    if (a >= 'a' && a <= 'z') a -= 32;
    if (b >= 'a' && b <= 'z') b -= 32;
    if (a != b) return false;
  }
  return true;
}

static bool payloadIsOn(const char* p, size_t l) {
  return payloadEqIC(p, l, "ON")  || payloadEqIC(p, l, "1") ||
         payloadEqIC(p, l, "TRUE")|| payloadEqIC(p, l, "HIGH");
}
static bool payloadIsOff(const char* p, size_t l) {
  return payloadEqIC(p, l, "OFF") || payloadEqIC(p, l, "0") ||
         payloadEqIC(p, l, "FALSE")|| payloadEqIC(p, l, "LOW");
}
static bool payloadIsToggle(const char* p, size_t l) {
  return payloadEqIC(p, l, "TOGGLE") || payloadEqIC(p, l, "T");
}

static void onMqttMessage(char* topic, char* payload,
                          AsyncMqttClientMessageProperties props,
                          size_t len, size_t index, size_t total) {
  (void)props; (void)index; (void)total;
  if (!topic || !payload) return;

  size_t baseLen = strlen(g_cfg.mqtt_base_topic);
  if (strncmp(topic, g_cfg.mqtt_base_topic, baseLen) != 0) return;
  if (topic[baseLen] != '/') return;

  const char* rest = topic + baseLen + 1;
  if (strncmp(rest, "relay/", 6) != 0) return;
  rest += 6;

  if (strncmp(rest, "all/set", 7) == 0) {
    for (uint8_t i = 0; i < NUM_RELAYS; i++) {
      if      (payloadIsOn(payload, len))     setRelayLogical(i, true);
      else if (payloadIsOff(payload, len))    setRelayLogical(i, false);
      else if (payloadIsToggle(payload, len)) setRelayLogical(i, !isRelayLogicalOn(i));
    }
    return;
  }

  int n = 0;
  int d = 0;
  while (*rest >= '0' && *rest <= '9' && d < 2) {
    n = n * 10 + (*rest - '0');
    rest++;
    d++;
  }
  if (strcmp(rest, "/set") != 0) return;
  if (n < 1 || n > NUM_RELAYS) return;
  uint8_t idx = (uint8_t)(n - 1);

  if      (payloadIsOn(payload, len))     setRelayLogical(idx, true);
  else if (payloadIsOff(payload, len))    setRelayLogical(idx, false);
  else if (payloadIsToggle(payload, len)) setRelayLogical(idx, !isRelayLogicalOn(idx));
}

// ======================================================
// Section: Embedded Web UI (HTML + CSS + JS)
// ======================================================
static const char INDEX_HTML[] PROGMEM = R"HTMLEOF(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0ea5e9">
<title>ESP32 16CH Relay</title>
<style>
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
html,body{height:100%;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;background:#0f172a;color:#e2e8f0;font-size:15px}
.app{display:flex;height:100vh;height:100dvh;overflow:hidden}
.sb{width:220px;background:#111c33;border-right:1px solid #1e293b;display:flex;flex-direction:column;flex-shrink:0}
.brand{padding:18px 16px;border-bottom:1px solid #1e293b;text-align:center;color:#38bdf8;font-weight:700;letter-spacing:.5px}
.brand span{display:block;font-size:16px}
.brand small{display:block;font-size:11px;color:#94a3b8;letter-spacing:2px;margin-top:2px}
nav{flex:1;overflow-y:auto;padding:8px 0}
nav a{display:flex;align-items:center;gap:10px;padding:12px 16px;color:#cbd5e1;text-decoration:none;cursor:pointer;font-size:14px;border-left:3px solid transparent;transition:background .12s}
nav a:hover{background:#1e293b}
nav a.active{background:#0ea5e9;color:#fff;border-left-color:#38bdf8}
nav a .ic{font-size:18px;width:22px;text-align:center}
.main{flex:1;overflow-y:auto;padding:24px;position:relative}
.pg{display:none;max-width:1100px;margin:0 auto}
.pg.active{display:block}
h1{font-size:22px;margin-bottom:16px;font-weight:700;color:#f1f5f9}
h2{font-size:16px;margin:22px 0 12px;color:#cbd5e1;font-weight:600}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(180px,1fr));gap:12px;margin-bottom:16px}
.card{background:#111c33;border:1px solid #1e293b;border-radius:10px;padding:14px}
.card .lbl{font-size:11px;color:#94a3b8;text-transform:uppercase;letter-spacing:1px;margin-bottom:6px}
.card .val{font-size:18px;font-weight:600;color:#f1f5f9;word-break:break-word}
.card .val.ok{color:#22c55e}
.card .val.err{color:#ef4444}
.card .val.warn{color:#f59e0b}
.relay-grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(240px,1fr));gap:10px}
.relay-card{background:#111c33;border:1px solid #1e293b;border-radius:10px;padding:12px}
.relay-hdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.relay-name{font-weight:600;font-size:14px}
.relay-led{width:14px;height:14px;border-radius:50%;background:#334155;transition:all .15s;box-shadow:0 0 0 2px rgba(0,0,0,.3)}
.relay-led.on{background:#22c55e;box-shadow:0 0 8px #22c55e}
.relay-btns{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:8px}
.btn{border:0;padding:9px 12px;border-radius:8px;cursor:pointer;font-size:13px;font-weight:600;color:#fff;background:#334155;transition:filter .12s}
.btn:hover{filter:brightness(1.15)}
.btn:active{transform:translateY(1px)}
.btn.primary{background:#0ea5e9}
.btn.success{background:#22c55e}
.btn.warn{background:#f59e0b}
.btn.danger{background:#ef4444}
.btn.block{width:100%;padding:11px}
.form-card{background:#111c33;border:1px solid #1e293b;border-radius:10px;padding:16px;max-width:560px}
.form-card label{display:block;margin-bottom:12px;font-size:13px;color:#cbd5e1}
.form-card label.checkbox{display:flex;align-items:center;gap:8px;cursor:pointer}
.form-card input[type=text],.form-card input[type=password],.form-card input[type=number],.form-card select{width:100%;margin-top:6px;padding:10px;border-radius:8px;border:1px solid #334155;background:#0b1524;color:#f1f5f9;font-size:14px;font-family:inherit}
.form-card input:focus,.form-card select:focus{outline:0;border-color:#0ea5e9}
.form-row{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.scan-res{max-height:220px;overflow-y:auto;margin:8px 0 12px;border:1px solid #1e293b;border-radius:8px}
.scan-item{display:flex;justify-content:space-between;align-items:center;padding:8px 10px;border-bottom:1px solid #1e293b;font-size:13px;cursor:pointer}
.scan-item:last-child{border-bottom:0}
.scan-item:hover{background:#1e293b}
.scan-item .rssi{color:#94a3b8;font-size:12px}
.scan-empty{padding:14px;text-align:center;color:#94a3b8;font-size:13px}
.toast{position:fixed;top:16px;right:16px;background:#0ea5e9;color:#fff;padding:12px 18px;border-radius:10px;box-shadow:0 10px 30px rgba(0,0,0,.4);opacity:0;transform:translateY(-10px);transition:all .25s;pointer-events:none;z-index:9999;font-size:14px;font-weight:500}
.toast.show{opacity:1;transform:translateY(0)}
.toast.err{background:#ef4444}
.toast.ok{background:#22c55e}
.help{font-size:12px;color:#94a3b8;margin-top:8px;line-height:1.5}
.help code{background:#0b1524;padding:2px 6px;border-radius:4px;color:#38bdf8;font-size:11px}
.row-btns{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px}
.relay-edit{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:8px;font-size:12px}
.relay-edit label{display:block;color:#94a3b8;margin-bottom:0}
.relay-edit select{width:100%;padding:6px;border-radius:6px;border:1px solid #334155;background:#0b1524;color:#f1f5f9;font-size:12px}
.relay-edit .chk{display:flex;align-items:center;gap:6px;color:#94a3b8}
@media (max-width:768px){
  .sb{width:64px}
  .brand span{font-size:10px}
  .brand small{font-size:8px;letter-spacing:1px}
  .brand{padding:12px 4px}
  nav a{padding:12px 4px;justify-content:center;flex-direction:column;gap:2px;font-size:10px}
  nav a .ic{font-size:20px}
  nav a .lb{display:none}
  .main{padding:12px}
  h1{font-size:18px}
  .grid{grid-template-columns:repeat(2,1fr);gap:8px}
  .card{padding:10px}
  .card .val{font-size:15px}
  .form-row{grid-template-columns:1fr}
  .relay-grid{grid-template-columns:1fr}
}
</style>
</head>
<body>
<div class="app">
<aside class="sb">
<div class="brand"><span>ESP32</span><small>16CH</small></div>
<nav id="nav">
<a data-p="dashboard" class="active"><span class="ic">📊</span><span class="lb">Dashboard</span></a>
<a data-p="relays"><span class="ic">🔌</span><span class="lb">Relays</span></a>
<a data-p="wifi-sta"><span class="ic">📶</span><span class="lb">WiFi Station</span></a>
<a data-p="wifi-ap"><span class="ic">📡</span><span class="lb">WiFi AP</span></a>
<a data-p="mqtt"><span class="ic">☁️</span><span class="lb">MQTT</span></a>
<a data-p="system"><span class="ic">⚙️</span><span class="lb">System</span></a>
</nav>
</aside>
<main class="main">
<div id="toast" class="toast"></div>

<section class="pg active" id="pg-dashboard">
<h1>Dashboard</h1>
<div class="grid">
<div class="card"><div class="lbl">Firmware</div><div class="val" id="d-fw">-</div></div>
<div class="card"><div class="lbl">Uptime</div><div class="val" id="d-uptime">-</div></div>
<div class="card"><div class="lbl">Free Heap</div><div class="val" id="d-heap">-</div></div>
<div class="card"><div class="lbl">WiFi</div><div class="val" id="d-wifi">-</div></div>
<div class="card"><div class="lbl">MQTT</div><div class="val" id="d-mqtt">-</div></div>
<div class="card"><div class="lbl">Relays ON</div><div class="val" id="d-relays">-</div></div>
</div>
<h2>Quick Relay Control</h2>
<div class="relay-grid" id="d-relay-grid"></div>
</section>

<section class="pg" id="pg-relays">
<h1>Relays</h1>
<div class="relay-grid" id="relay-grid"></div>
<div class="row-btns" style="margin-top:16px">
<button class="btn success" id="all-on">All ON</button>
<button class="btn danger" id="all-off">All OFF</button>
<button class="btn primary" id="save-relays">Save Relay Configuration</button>
</div>
</section>

<section class="pg" id="pg-wifi-sta">
<h1>WiFi Station</h1>
<div class="form-card">
<label>SSID<input type="text" id="sta-ssid" maxlength="32" autocomplete="off"></label>
<label>Password<input type="password" id="sta-pass" maxlength="64" autocomplete="new-password"></label>
<label>Hostname<input type="text" id="sta-host" maxlength="32" autocomplete="off"></label>
<div class="row-btns">
<button class="btn" id="sta-scan">Scan Networks</button>
<button class="btn primary" id="sta-save">Save & Connect</button>
</div>
<div class="scan-res" id="sta-scan-res"><div class="scan-empty">Tap "Scan Networks" to begin</div></div>
<div class="help" id="sta-info">-</div>
</div>
</section>

<section class="pg" id="pg-wifi-ap">
<h1>WiFi Access Point</h1>
<div class="form-card">
<label class="checkbox"><input type="checkbox" id="ap-enabled"> Enable Access Point</label>
<label>AP SSID<input type="text" id="ap-ssid" maxlength="32" autocomplete="off"></label>
<label>AP Password (8-63 chars)<input type="password" id="ap-pass" maxlength="64" autocomplete="new-password"></label>
<button class="btn primary block" id="ap-save">Save AP Settings</button>
<div class="help">AP IP: <code>192.168.4.1</code>  1�7 captive portal auto-redirects.</div>
</div>
</section>

<section class="pg" id="pg-mqtt">
<h1>MQTT Settings</h1>
<div class="form-card">
<label class="checkbox"><input type="checkbox" id="mqtt-enabled"> Enable MQTT</label>
<label>Broker Host<input type="text" id="mqtt-host" maxlength="64" autocomplete="off"></label>
<div class="form-row">
<label>Port<input type="number" id="mqtt-port" min="1" max="65535"></label>
<label>Client ID<input type="text" id="mqtt-client" maxlength="32" autocomplete="off"></label>
</div>
<label>Username<input type="text" id="mqtt-user" maxlength="32" autocomplete="off"></label>
<label>Password<input type="password" id="mqtt-pass" maxlength="64" autocomplete="new-password"></label>
<label>Base Topic<input type="text" id="mqtt-topic" maxlength="64" autocomplete="off"></label>
<button class="btn primary block" id="mqtt-save">Save MQTT Settings</button>
<div class="help">
Command: <code>&lt;base&gt;/relay/N/set</code> N=1..16 payload ON/OFF/TOGGLE<br>
Broadcast: <code>&lt;base&gt;/relay/all/set</code><br>
State: <code>&lt;base&gt;/relay/N/state</code> (retained)<br>
Availability: <code>&lt;base&gt;/availability</code> (retained)
</div>
</div>
</section>

<section class="pg" id="pg-system">
<h1>System</h1>
<div class="form-card">
<div id="sys-info" class="help" style="margin-bottom:16px"></div>
<div class="row-btns">
<button class="btn warn" id="sys-reboot">Reboot</button>
<button class="btn danger" id="sys-factory">Factory Reset</button>
</div>
<div class="help" style="margin-top:16px">
Hold GPIO0 (boot) for 5 seconds to force factory reset and reboot.
</div>
</div>
</section>

</main>
</div>
<script>
(function(){
var api={
 get:function(u){return fetch(u,{cache:'no-store'}).then(function(r){return r.json();});},
 post:function(u,d){return fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(d||{})}).then(function(r){return r.json();});}
};
var toastTimer=null;
function toast(msg,cls){
 var t=document.getElementById('toast');
 t.className='toast show '+(cls||'');
 t.textContent=msg;
 clearTimeout(toastTimer);
 toastTimer=setTimeout(function(){t.className='toast';},2500);
}
function fmtUp(s){
 s=Math.floor(s/1000);var d=Math.floor(s/86400);s-=d*86400;
 var h=Math.floor(s/3600);s-=h*3600;var m=Math.floor(s/60);s-=m*60;
 var p='';if(d)p+=d+'d ';if(h||d)p+=h+'h ';p+=m+'m '+s+'s';return p;
}
function fmtHeap(b){return (b/1024).toFixed(1)+' KB';}

var pages=['dashboard','relays','wifi-sta','wifi-ap','mqtt','system'];
function showPage(name){
 pages.forEach(function(p){
  document.getElementById('pg-'+p).classList.toggle('active',p===name);
 });
 document.querySelectorAll('#nav a').forEach(function(a){
  a.classList.toggle('active',a.dataset.p===name);
 });
 if(name==='dashboard')loadDashboard();
 if(name==='relays')loadRelays();
 if(name==='wifi-sta')loadSta();
 if(name==='wifi-ap')loadAp();
 if(name==='mqtt')loadMqtt();
 if(name==='system')loadSystem();
}
document.querySelectorAll('#nav a').forEach(function(a){
 a.addEventListener('click',function(){showPage(a.dataset.p);});
});

var curCfg=null;
var dashTimer=null;

function loadDashboard(){
 api.get('/api/status').then(function(s){
  document.getElementById('d-fw').textContent=s.firmware||'-';
  document.getElementById('d-uptime').textContent=fmtUp(s.uptime_ms||0);
  var heapEl=document.getElementById('d-heap');
  heapEl.textContent=fmtHeap(s.free_heap||0);
  heapEl.className='val '+(s.free_heap>50000?'ok':s.free_heap>20000?'warn':'err');
  var w=s.wifi||{};
  var wEl=document.getElementById('d-wifi');
  if(w.sta_connected){wEl.textContent=w.sta_ip;wEl.className='val ok';}
  else if(w.ap_running){wEl.textContent='AP '+(w.ap_ssid||'');wEl.className='val warn';}
  else{wEl.textContent='Down';wEl.className='val err';}
  var m=s.mqtt||{};
  var mEl=document.getElementById('d-mqtt');
  if(m.connected){mEl.textContent='Connected';mEl.className='val ok';}
  else if(m.enabled){mEl.textContent='Enabled';mEl.className='val warn';}
  else{mEl.textContent='Disabled';mEl.className='val';}
  var rs=s.relays||[];
  var on=rs.filter(function(x){return x.s===1;}).length;
  document.getElementById('d-relays').textContent=on+' / 16';
  var g=document.getElementById('d-relay-grid');
  if(rs.length===16&&(!g.dataset.ready)){
   var h='';
   for(var i=0;i<16;i++){
    h+='<div class="relay-card"><div class="relay-hdr"><span class="relay-name">CH'+(i+1)+'</span><span class="relay-led" id="dl-'+i+'"></span></div><div class="relay-btns"><button class="btn success" data-i="'+i+'" data-v="1">HIGH</button><button class="btn" data-i="'+i+'" data-v="0">LOW</button></div></div>';
   }
   g.innerHTML=h;
   g.dataset.ready='1';
   g.querySelectorAll('button').forEach(function(b){
    b.addEventListener('click',function(){
     api.post('/api/relay/set',{idx:parseInt(b.dataset.i)+1,level:parseInt(b.dataset.v)}).then(function(r){
      if(r.ok)loadDashboard();else toast(r.error||'Failed','err');
     });
    });
   });
  }
  rs.forEach(function(x,i){
   var el=document.getElementById('dl-'+i);
   if(el)el.classList.toggle('on',x.s===1);
  });
 });
}
setInterval(function(){
 if(document.getElementById('pg-dashboard').classList.contains('active'))loadDashboard();
},3000);

function loadRelays(){
 api.get('/api/config').then(function(r){
  if(!r.ok){toast('Config load failed','err');return;}
  curCfg=r.config;
  var pins=curCfg.relay_pins,inv=curCfg.relay_inverted,def=curCfg.relay_default;
  var g=document.getElementById('relay-grid');
  var html='';
  for(var i=0;i<16;i++){
   html+='<div class="relay-card"><div class="relay-hdr"><span class="relay-name">CH'+(i+1)+'</span><span class="relay-led" id="rl-'+i+'"></span></div>';
   html+='<div class="relay-btns"><button class="btn success" data-i="'+i+'" data-v="1">HIGH</button><button class="btn" data-i="'+i+'" data-v="0">LOW</button></div>';
   html+='<div class="relay-edit">';
   html+='<label>Pin<select id="rp-'+i+'">';
   var opts=[23,32,33,25,26,27,14,13,1,3,19,18,5,4,2,15];
   opts.forEach(function(p){html+='<option value="'+p+'"'+(pins[i]===p?' selected':'')+'>GPIO'+p+'</option>';});
   html+='</select></label>';
   html+='<label class="chk"><input type="checkbox" id="ri-'+i+'"'+(inv[i]?' checked':'')+'> Inverted</label>';
   html+='<label class="chk"><input type="checkbox" id="rd-'+i+'"'+(def[i]?' checked':'')+'> Default ON</label>';
   html+='</div></div>';
  }
  g.innerHTML=html;
  g.querySelectorAll('.relay-btns button').forEach(function(b){
   b.addEventListener('click',function(){
    api.post('/api/relay/set',{idx:parseInt(b.dataset.i)+1,level:parseInt(b.dataset.v)}).then(function(r){
     if(r.ok)refreshRelayLeds();else toast(r.error||'Failed','err');
    });
   });
  });
  refreshRelayLeds();
 });
}
function refreshRelayLeds(){
 api.get('/api/status').then(function(s){
  (s.relays||[]).forEach(function(x,i){
   var el=document.getElementById('rl-'+i);
   if(el)el.classList.toggle('on',x.s===1);
  });
 });
}
document.getElementById('all-on').addEventListener('click',function(){
 api.post('/api/relay/set',{idx:0,level:1}).then(function(r){if(r.ok)refreshRelayLeds();else toast(r.error,'err');});
});
document.getElementById('all-off').addEventListener('click',function(){
 api.post('/api/relay/set',{idx:0,level:0}).then(function(r){if(r.ok)refreshRelayLeds();else toast(r.error,'err');});
});
document.getElementById('save-relays').addEventListener('click',function(){
 var pins=[],inv=[],def=[];
 for(var i=0;i<16;i++){
  pins.push(parseInt(document.getElementById('rp-'+i).value));
  inv.push(document.getElementById('ri-'+i).checked?1:0);
  def.push(document.getElementById('rd-'+i).checked?1:0);
 }
 var seen={},dup=false;
 pins.forEach(function(p){if(seen[p])dup=true;seen[p]=1;});
 if(dup){toast('Duplicate GPIO assignment','err');return;}
 api.post('/api/config',{relay_pins:pins,relay_inverted:inv,relay_default:def}).then(function(r){
  if(r.ok){toast('Saved','ok');}else toast(r.error||'Failed','err');
 });
});

function loadSta(){
 api.get('/api/config').then(function(r){
  if(!r.ok){toast('Config load failed','err');return;}
  curCfg=r.config;
  document.getElementById('sta-ssid').value=curCfg.sta_ssid||'';
  document.getElementById('sta-pass').value=curCfg.sta_pass||'';
  document.getElementById('sta-host').value=curCfg.hostname||'';
  api.get('/api/status').then(function(s){
   var w=s.wifi||{};
   var info=document.getElementById('sta-info');
   if(w.sta_connected){info.innerHTML='Connected to <b>'+(w.sta_ssid||'')+'</b> · IP <b>'+w.sta_ip+'</b> · RSSI '+w.rssi+' dBm';}
   else{info.textContent='Not connected';}
  });
 });
}
document.getElementById('sta-save').addEventListener('click',function(){
 var body={
  sta_ssid:document.getElementById('sta-ssid').value,
  sta_pass:document.getElementById('sta-pass').value,
  hostname:document.getElementById('sta-host').value
 };
 api.post('/api/config',body).then(function(r){
  if(r.ok)toast('Saved · reconnecting','ok');else toast(r.error||'Failed','err');
 });
});
document.getElementById('sta-scan').addEventListener('click',function(){
 var res=document.getElementById('sta-scan-res');
 res.innerHTML='<div class="scan-empty">Scanning 1�7</div>';
 api.post('/api/wifi/scan',{}).then(function(r){
  if(!r.ok){res.innerHTML='<div class="scan-empty">Scan failed</div>';return;}
  var poll=setInterval(function(){
   api.get('/api/wifi/scan').then(function(s){
    if(s.status==='running')return;
    clearInterval(poll);
    if(s.status!=='done'){res.innerHTML='<div class="scan-empty">Scan failed</div>';return;}
    if(!s.networks||!s.networks.length){res.innerHTML='<div class="scan-empty">No networks</div>';return;}
    var h='';
    s.networks.sort(function(a,b){return b.rssi-a.rssi;}).forEach(function(n){
     h+='<div class="scan-item" data-ssid="'+encodeURIComponent(n.ssid)+'"><span>'+escapeHtml(n.ssid)+'</span><span class="rssi">'+n.rssi+' dBm</span></div>';
    });
    res.innerHTML=h;
    res.querySelectorAll('.scan-item').forEach(function(el){
     el.addEventListener('click',function(){
      document.getElementById('sta-ssid').value=decodeURIComponent(el.dataset.ssid);
     });
    });
   });
  },600);
 });
});
function escapeHtml(s){return String(s).replace(/[&<>"']/g,function(c){return({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'})[c];});}

function loadAp(){
 api.get('/api/config').then(function(r){
  if(!r.ok)return;
  curCfg=r.config;
  document.getElementById('ap-enabled').checked=!!curCfg.ap_enabled;
  document.getElementById('ap-ssid').value=curCfg.ap_ssid||'';
  document.getElementById('ap-pass').value=curCfg.ap_pass||'';
 });
}
document.getElementById('ap-save').addEventListener('click',function(){
 api.post('/api/config',{
  ap_enabled:document.getElementById('ap-enabled').checked?1:0,
  ap_ssid:document.getElementById('ap-ssid').value,
  ap_pass:document.getElementById('ap-pass').value
 }).then(function(r){
  if(r.ok)toast('Saved','ok');else toast(r.error||'Failed','err');
 });
});

function loadMqtt(){
 api.get('/api/config').then(function(r){
  if(!r.ok)return;
  curCfg=r.config;
  document.getElementById('mqtt-enabled').checked=!!curCfg.mqtt_enabled;
  document.getElementById('mqtt-host').value=curCfg.mqtt_host||'';
  document.getElementById('mqtt-port').value=curCfg.mqtt_port||1883;
  document.getElementById('mqtt-client').value=curCfg.mqtt_client_id||'';
  document.getElementById('mqtt-user').value=curCfg.mqtt_user||'';
  document.getElementById('mqtt-pass').value=curCfg.mqtt_pass||'';
  document.getElementById('mqtt-topic').value=curCfg.mqtt_base_topic||'';
 });
}
document.getElementById('mqtt-save').addEventListener('click',function(){
 api.post('/api/config',{
  mqtt_enabled:document.getElementById('mqtt-enabled').checked?1:0,
  mqtt_host:document.getElementById('mqtt-host').value,
  mqtt_port:parseInt(document.getElementById('mqtt-port').value)||1883,
  mqtt_client_id:document.getElementById('mqtt-client').value,
  mqtt_user:document.getElementById('mqtt-user').value,
  mqtt_pass:document.getElementById('mqtt-pass').value,
  mqtt_base_topic:document.getElementById('mqtt-topic').value
 }).then(function(r){
  if(r.ok)toast('Saved','ok');else toast(r.error||'Failed','err');
 });
});

function loadSystem(){
 api.get('/api/status').then(function(s){
  var h='';
  h+='Firmware: '+s.firmware+'<br>';
  h+='Uptime: '+fmtUp(s.uptime_ms||0)+'<br>';
  h+='Free heap: '+fmtHeap(s.free_heap||0)+'<br>';
  h+='Min free heap: '+fmtHeap(s.min_free_heap||0)+'<br>';
  h+='WiFi mode: '+(s.wifi&&s.wifi.mode||'-')+'<br>';
  h+='STA IP: '+(s.wifi&&s.wifi.sta_ip||'-')+'<br>';
  h+='AP IP: '+(s.wifi&&s.wifi.ap_ip||'-')+'<br>';
  h+='MQTT: '+(s.mqtt&&s.mqtt.connected?'connected':'disconnected');
  document.getElementById('sys-info').innerHTML=h;
 });
}
document.getElementById('sys-reboot').addEventListener('click',function(){
 if(confirm('Reboot now?'))api.post('/api/reboot',{}).then(function(){toast('Rebooting 1�7','ok');});
});
document.getElementById('sys-factory').addEventListener('click',function(){
 if(confirm('Factory reset? All settings will be erased.'))api.post('/api/factory-reset',{}).then(function(){toast('Resetting 1�7','ok');});
});

showPage('dashboard');
})();
</script>
</body>
</html>
)HTMLEOF";

// ======================================================
// Section: Web Handlers  1�7 Common helpers
// ======================================================
static void sendJson(StaticJsonDocument<4096>& doc) {
  char out[4096];
  size_t n = serializeJson(doc, out, sizeof(out));
  if (n == 0) { g_server.send(500, "application/json", "{\"ok\":false,\"error\":\"serialize\"}"); return; }
  g_server.sendHeader("Cache-Control", "no-cache");
  g_server.send(200, "application/json", out);
}

static void sendError(int code, const char* msg) {
  StaticJsonDocument<256> d;
  d["ok"]    = false;
  d["error"] = msg;
  char out[256];
  serializeJson(d, out, sizeof(out));
  g_server.send(code, "application/json", out);
}

// ======================================================
// Section: Web Handlers  1�7 Root & Status
// ======================================================
static void handleRoot() {
  g_server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  g_server.sendHeader("Pragma", "no-cache");
  g_server.sendHeader("Expires", "0");
  g_server.send_P(200, "text/html", INDEX_HTML);
}

static void handleStatus() {
  StaticJsonDocument<2048> d;
  d["ok"]       = true;
  d["firmware"] = FW_VERSION;
  d["uptime_ms"] = (uint64_t)(nowMs() - g_bootTime);
  d["free_heap"] = (uint32_t)ESP.getFreeHeap();
  d["min_free_heap"] = (uint32_t)ESP.getMinFreeHeap();

  JsonObject w = d.createNestedObject("wifi");
  w["mode"]         = g_apRunning && g_staConfigured ? "AP+STA" :
                      g_apRunning ? "AP" : "STA";
  w["sta_connected"] = g_staConnected;
  if (g_staConnected) {
    w["sta_ssid"] = WiFi.SSID();
    w["sta_ip"]   = WiFi.localIP().toString();
    w["rssi"]     = WiFi.RSSI();
  }
  w["ap_running"] = g_apRunning;
  if (g_apRunning) {
    w["ap_ssid"] = g_cfg.ap_ssid;
    w["ap_ip"]   = WiFi.softAPIP().toString();
  }

  JsonObject m = d.createNestedObject("mqtt");
  m["enabled"]   = g_cfg.mqtt_enabled != 0;
  m["connected"] = g_mqttConnected;
  m["host"]      = g_cfg.mqtt_host;
  m["port"]      = g_cfg.mqtt_port;

  JsonArray ra = d.createNestedArray("relays");
  for (uint8_t i = 0; i < NUM_RELAYS; i++) {
    JsonObject r = ra.createNestedObject();
    r["n"] = (uint8_t)(i + 1);
    r["s"] = isRelayLogicalOn(i) ? 1 : 0;
    r["l"] = g_relayLevel[i] == HIGH ? 1 : 0;
  }

  sendJson(d);
}

// ======================================================
// Section: Web Handlers  1�7 Config GET
// ======================================================
static void handleGetConfig() {
  StaticJsonDocument<4096> d;
  d["ok"] = true;
  JsonObject c = d.createNestedObject("config");
  c["sta_ssid"] = g_cfg.sta_ssid;
  c["sta_pass"] = g_cfg.sta_pass;
  c["hostname"] = g_cfg.hostname;
  c["ap_ssid"]  = g_cfg.ap_ssid;
  c["ap_pass"]  = g_cfg.ap_pass;
  c["ap_enabled"] = g_cfg.ap_enabled != 0;
  c["mqtt_host"]  = g_cfg.mqtt_host;
  c["mqtt_port"]  = g_cfg.mqtt_port;
  c["mqtt_user"]  = g_cfg.mqtt_user;
  c["mqtt_pass"]  = g_cfg.mqtt_pass;
  c["mqtt_client_id"]   = g_cfg.mqtt_client_id;
  c["mqtt_base_topic"]  = g_cfg.mqtt_base_topic;
  c["mqtt_enabled"]     = g_cfg.mqtt_enabled != 0;
  JsonArray pins = c.createNestedArray("relay_pins");
  JsonArray inv  = c.createNestedArray("relay_inverted");
  JsonArray def  = c.createNestedArray("relay_default");
  for (uint8_t i = 0; i < NUM_RELAYS; i++) {
    pins.add(g_cfg.relay_pins[i]);
    inv.add(g_cfg.relay_inverted[i]);
    def.add(g_cfg.relay_default[i]);
  }
  sendJson(d);
}

// ======================================================
// Section: Web Handlers  1�7 Config POST (with validation)
// ======================================================
static bool pinAllowed(uint8_t p) {
  for (uint8_t i = 0; i < ALLOWED_PINS_COUNT; i++) if (ALLOWED_PINS[i] == p) return true;
  return false;
}

static void handlePostConfig() {
  String body = g_server.arg("plain");
  StaticJsonDocument<4096> doc;
  DeserializationError err = deserializeJson(doc, body);
  if (err) { sendError(400, "bad json"); return; }

  DeviceConfig newCfg = g_cfg;

  /* WIFI STA */
  if (doc.containsKey("sta_ssid")) {
    strncpy(newCfg.sta_ssid, doc["sta_ssid"] | "", sizeof(newCfg.sta_ssid) - 1);
    newCfg.sta_ssid[sizeof(newCfg.sta_ssid)-1] = 0;
  }
  if (doc.containsKey("sta_pass")) {
    strncpy(newCfg.sta_pass, doc["sta_pass"] | "", sizeof(newCfg.sta_pass) - 1);
    newCfg.sta_pass[sizeof(newCfg.sta_pass)-1] = 0;
  }
  if (doc.containsKey("hostname")) {
    strncpy(newCfg.hostname, doc["hostname"] | "", sizeof(newCfg.hostname) - 1);
    newCfg.hostname[sizeof(newCfg.hostname)-1] = 0;
  }
  /* WIFI AP */
  if (doc.containsKey("ap_enabled")) newCfg.ap_enabled = doc["ap_enabled"].as<uint8_t>() ? 1 : 0;
  if (doc.containsKey("ap_ssid")) {
    strncpy(newCfg.ap_ssid, doc["ap_ssid"] | "", sizeof(newCfg.ap_ssid) - 1);
    newCfg.ap_ssid[sizeof(newCfg.ap_ssid)-1] = 0;
  }
  if (doc.containsKey("ap_pass")) {
    strncpy(newCfg.ap_pass, doc["ap_pass"] | "", sizeof(newCfg.ap_pass) - 1);
    newCfg.ap_pass[sizeof(newCfg.ap_pass)-1] = 0;
  }
  if (newCfg.ap_enabled) {
    if (strlen(newCfg.ap_ssid) == 0) { sendError(400, "ap_ssid empty"); return; }
    if (strlen(newCfg.ap_pass) < 8 && strlen(newCfg.ap_pass) > 0) {
      sendError(400, "ap_pass must be 8+ or empty"); return;
    }
  }
  /* MQTT */
  if (doc.containsKey("mqtt_enabled")) newCfg.mqtt_enabled = doc["mqtt_enabled"].as<uint8_t>() ? 1 : 0;
  if (doc.containsKey("mqtt_host")) {
    strncpy(newCfg.mqtt_host, doc["mqtt_host"] | "", sizeof(newCfg.mqtt_host) - 1);
    newCfg.mqtt_host[sizeof(newCfg.mqtt_host)-1] = 0;
  }
  if (doc.containsKey("mqtt_port")) {
    uint32_t p = doc["mqtt_port"].as<uint32_t>();
    if (p < 1 || p > 65535) { sendError(400, "invalid mqtt_port"); return; }
    newCfg.mqtt_port = (uint16_t)p;
  }
  if (doc.containsKey("mqtt_user")) {
    strncpy(newCfg.mqtt_user, doc["mqtt_user"] | "", sizeof(newCfg.mqtt_user) - 1);
    newCfg.mqtt_user[sizeof(newCfg.mqtt_user)-1] = 0;
  }
  if (doc.containsKey("mqtt_pass")) {
    strncpy(newCfg.mqtt_pass, doc["mqtt_pass"] | "", sizeof(newCfg.mqtt_pass) - 1);
    newCfg.mqtt_pass[sizeof(newCfg.mqtt_pass)-1] = 0;
  }
  if (doc.containsKey("mqtt_client_id")) {
    strncpy(newCfg.mqtt_client_id, doc["mqtt_client_id"] | "", sizeof(newCfg.mqtt_client_id) - 1);
    newCfg.mqtt_client_id[sizeof(newCfg.mqtt_client_id)-1] = 0;
    if (strlen(newCfg.mqtt_client_id) == 0) {
      uint32_t rnd = esp_random();
      snprintf(newCfg.mqtt_client_id, sizeof(newCfg.mqtt_client_id),
               "esp32-16ch-%06X", (unsigned)(rnd & 0xFFFFFFu));
    }
  }
  if (doc.containsKey("mqtt_base_topic")) {
    strncpy(newCfg.mqtt_base_topic, doc["mqtt_base_topic"] | "", sizeof(newCfg.mqtt_base_topic) - 1);
    newCfg.mqtt_base_topic[sizeof(newCfg.mqtt_base_topic)-1] = 0;
    if (strlen(newCfg.mqtt_base_topic) == 0) {
      strncpy(newCfg.mqtt_base_topic, DEFAULT_MQTT_TOPIC, sizeof(newCfg.mqtt_base_topic) - 1);
    }
  }

  /* Relays */
  if (doc.containsKey("relay_pins")) {
    JsonArray a = doc["relay_pins"].as<JsonArray>();
    if (a.size() != NUM_RELAYS) { sendError(400, "relay_pins must have 16 entries"); return; }
    uint8_t seen[40] = {0};
    for (uint8_t i = 0; i < NUM_RELAYS; i++) {
      uint8_t p = (uint8_t)(a[i] | 0);
      if (!pinAllowed(p)) { sendError(400, "invalid relay pin"); return; }
      if (p < sizeof(seen) && seen[p]) { sendError(400, "duplicate relay pin"); return; }
      if (p < sizeof(seen)) seen[p] = 1;
      newCfg.relay_pins[i] = p;
    }
  }
  if (doc.containsKey("relay_inverted")) {
    JsonArray a = doc["relay_inverted"].as<JsonArray>();
    if (a.size() != NUM_RELAYS) { sendError(400, "relay_inverted must have 16 entries"); return; }
    for (uint8_t i = 0; i < NUM_RELAYS; i++) newCfg.relay_inverted[i] = a[i].as<uint8_t>() ? 1 : 0;
  }
  if (doc.containsKey("relay_default")) {
    JsonArray a = doc["relay_default"].as<JsonArray>();
    if (a.size() != NUM_RELAYS) { sendError(400, "relay_default must have 16 entries"); return; }
    for (uint8_t i = 0; i < NUM_RELAYS; i++) newCfg.relay_default[i] = a[i].as<uint8_t>() ? 1 : 0;
  }

  /* Detect what changed */
  bool wifiChanged   = strcmp(g_cfg.sta_ssid, newCfg.sta_ssid) != 0 ||
                       strcmp(g_cfg.sta_pass, newCfg.sta_pass) != 0;
  bool hostChanged   = strcmp(g_cfg.hostname, newCfg.hostname) != 0;
  bool apChanged     = g_cfg.ap_enabled != newCfg.ap_enabled ||
                       strcmp(g_cfg.ap_ssid, newCfg.ap_ssid) != 0 ||
                       strcmp(g_cfg.ap_pass, newCfg.ap_pass) != 0;
  bool mqttChanged   = g_cfg.mqtt_enabled != newCfg.mqtt_enabled ||
                       strcmp(g_cfg.mqtt_host, newCfg.mqtt_host) != 0 ||
                       g_cfg.mqtt_port != newCfg.mqtt_port ||
                       strcmp(g_cfg.mqtt_user, newCfg.mqtt_user) != 0 ||
                       strcmp(g_cfg.mqtt_pass, newCfg.mqtt_pass) != 0 ||
                       strcmp(g_cfg.mqtt_client_id, newCfg.mqtt_client_id) != 0 ||
                       strcmp(g_cfg.mqtt_base_topic, newCfg.mqtt_base_topic) != 0;
  bool relayChanged  = memcmp(g_cfg.relay_pins, newCfg.relay_pins, NUM_RELAYS) != 0;

  /* Apply relay pin changes first */
  if (relayChanged) {
    applyRelayConfig(g_cfg, newCfg);
  }

  g_cfg = newCfg;
  markConfigDirty();

  /* Restart services on change */
  if (mqttChanged) {
    if (g_mqttConnected || g_mqttConnecting) {
      g_mqtt.disconnect(true);
      g_mqttConnected  = false;
      g_mqttConnecting = false;
    }
    g_lastMqttAttempt = 0;
  }

  if (apChanged) {
    stopAP();
    if (g_cfg.ap_enabled) {
      if (strlen(g_cfg.ap_ssid) == 0) strncpy(g_cfg.ap_ssid, DEFAULT_AP_SSID, sizeof(g_cfg.ap_ssid) - 1);
      if (strlen(g_cfg.ap_pass) == 0) strncpy(g_cfg.ap_pass, DEFAULT_AP_PASS, sizeof(g_cfg.ap_pass) - 1);
      WiFi.mode(g_staConfigured ? WIFI_AP_STA : WIFI_AP);
      startAP();
    } else {
      WiFi.mode(g_staConfigured ? WIFI_STA : WIFI_AP);
    }
  }

  if (hostChanged && strlen(g_cfg.hostname)) {
    WiFi.setHostname(g_cfg.hostname);
  }

  if (wifiChanged) {
    g_staConfigured = strlen(g_cfg.sta_ssid) > 0;
    g_staConnected  = false;
    WiFi.disconnect(false, false);
    if (g_staConfigured) {
      WiFi.mode(g_apRunning ? WIFI_AP_STA : WIFI_STA);
      WiFi.begin(g_cfg.sta_ssid, g_cfg.sta_pass);
      g_lastWifiAttempt = nowMs();
    } else {
      WiFi.mode(g_apRunning ? WIFI_AP : WIFI_STA);
    }
  }

  StaticJsonDocument<128> r;
  r["ok"] = true;
  sendJson(reinterpret_cast<StaticJsonDocument<4096>&>(r));
}

// ======================================================
// Section: Web Handlers  1�7 Relay Set
// ======================================================
static void handleRelaySet() {
  String body = g_server.arg("plain");
  StaticJsonDocument<256> doc;
  if (deserializeJson(doc, body)) { sendError(400, "bad json"); return; }

  int idx   = doc["idx"]   | 0;
  int level = doc["level"] | 0;
  uint8_t pinLevel = level ? HIGH : LOW;

  if (idx == 0) {
    for (uint8_t i = 0; i < NUM_RELAYS; i++) setRelayLevel(i, pinLevel);
  } else if (idx >= 1 && idx <= NUM_RELAYS) {
    setRelayLevel((uint8_t)(idx - 1), pinLevel);
  } else {
    sendError(400, "invalid idx");
    return;
  }

  StaticJsonDocument<128> r;
  r["ok"] = true;
  char out[64];
  serializeJson(r, out, sizeof(out));
  g_server.send(200, "application/json", out);
}

// ======================================================
// Section: Web Handlers  1�7 WiFi Scan (non-blocking)
// ======================================================
static void handleWifiScanStart() {
  if (g_scanRunning) { 
    StaticJsonDocument<64> r; r["ok"] = true; r["status"] = "running";
    char out[64]; serializeJson(r, out, sizeof(out));
    g_server.send(200, "application/json", out); return;
  }
  g_scanCachedCount = -1;
  WiFi.scanNetworks(true, false);
  g_scanRunning = true;
  g_scanStart   = nowMs();
  StaticJsonDocument<64> r; r["ok"] = true; r["status"] = "started";
  char out[64]; serializeJson(r, out, sizeof(out));
  g_server.send(200, "application/json", out);
}

static void handleWifiScanPoll() {
  StaticJsonDocument<2048> d;
  d["ok"] = true;

  if (g_scanRunning) {
    int16_t n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) {
      if ((nowMs() - g_scanStart) > SCAN_TIMEOUT_MS) {
        WiFi.scanDelete();
        g_scanRunning = false;
        d["status"] = "failed";
      } else {
        d["status"] = "running";
      }
    } else if (n == WIFI_SCAN_FAILED) {
      g_scanRunning = false;
      d["status"] = "failed";
    } else {
      g_scanRunning     = false;
      g_scanCachedCount = n;
      d["status"] = "done";
      JsonArray arr = d.createNestedArray("networks");
      for (int16_t i = 0; i < n; i++) {
        JsonObject o = arr.createNestedObject();
        o["ssid"] = WiFi.SSID(i);
        o["rssi"] = WiFi.RSSI(i);
        o["enc"]  = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN) ? 1 : 0;
      }
      WiFi.scanDelete();
    }
  } else {
    d["status"] = "idle";
  }

  sendJson(reinterpret_cast<StaticJsonDocument<4096>&>(d));
}

// ======================================================
// Section: Web Handlers  1�7 System
// ======================================================
static void handleFactoryReset() {
  StaticJsonDocument<64> r; r["ok"] = true;
  char out[32]; serializeJson(r, out, sizeof(out));
  g_server.send(200, "application/json", out);
  g_factoryResetArmed = true;
}

static void handleReboot() {
  StaticJsonDocument<64> r; r["ok"] = true;
  char out[32]; serializeJson(r, out, sizeof(out));
  g_server.send(200, "application/json", out);
  delay(100);
  ESP.restart();
}

static void handleNotFound() {
  if (g_apRunning && !g_staConnected) {
    g_server.sendHeader("Location", "http://192.168.4.1/", true);
    g_server.send(302, "text/plain", "");
    return;
  }
  g_server.sendHeader("Location", "/", true);
  g_server.send(302, "text/plain", "");
}

// ======================================================
// Section: Web Server Wiring
// ======================================================
static void setupWebServer() {
  g_server.on("/",                        HTTP_GET,  handleRoot);
  g_server.on("/api/status",              HTTP_GET,  handleStatus);
  g_server.on("/api/config",              HTTP_GET,  handleGetConfig);
  g_server.on("/api/config",              HTTP_POST, handlePostConfig);
  g_server.on("/api/relay/set",           HTTP_POST, handleRelaySet);
  g_server.on("/api/wifi/scan",           HTTP_POST, handleWifiScanStart);
  g_server.on("/api/wifi/scan",           HTTP_GET,  handleWifiScanPoll);
  g_server.on("/api/factory-reset",       HTTP_POST, handleFactoryReset);
  g_server.on("/api/reboot",              HTTP_POST, handleReboot);
  g_server.onNotFound(handleNotFound);
  g_server.begin();
}

// ======================================================
// Section: Factory Reset  1�7 GPIO0 boot button
// ======================================================
static void factoryResetNow() {
  if (g_mqttConnected || g_mqttConnecting) {
    g_mqtt.disconnect(true);
  }
  stopAP();
  WiFi.disconnect(true, true);

  Preferences p;
  if (p.begin(NVS_NAMESPACE, false)) {
    p.clear();
    p.end();
  }
  nvs_flash_erase();
  nvs_flash_init();

  delay(150);
  ESP.restart();
}

static void bootButtonTick() {
  bool pressed = (digitalRead(BOOT_BUTTON_PIN) == LOW);
  uint64_t t   = nowMs();
  if (pressed && !g_bootHeld) {
    g_bootHeld      = true;
    g_bootHoldStart = t;
  } else if (!pressed) {
    g_bootHeld = false;
  } else if (g_bootHeld) {
    if ((t - g_bootHoldStart) >= FACTORY_RESET_HOLD_MS) {
      factoryResetNow();
    }
  }
}

// ======================================================
// Section: Setup
// ======================================================
void setup() {
  g_bootTime = nowMs();

  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);

  loadConfig();

  initRelays();

  startWiFi();

  mqttConfigure();

  setupWebServer();
}

// ======================================================
// Section: Loop (fully non-blocking)
// ======================================================
void loop() {
  bootButtonTick();

  wifiTick();
  mqttTick();

  if (g_dnsStarted) g_dns.processNextRequest();

  g_server.handleClient();

  if (g_configDirty) saveConfigNow();

  if (g_factoryResetArmed) {
    g_factoryResetArmed = false;
    g_server.stop();
    delay(50);
    factoryResetNow();
  }
}
