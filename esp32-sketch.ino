// ======================================================
//  ESP32 16CH RELAY w/ MQTT CONTROL
// ======================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define FW_NAME            "ESP32_16CH_RELAY"
#define FW_VERSION         "1.0.0"
#define RELAY_COUNT        16
#define RELAY_NAME_LEN     24
#define NVS_NAMESPACE      "r16cfg"
#define NVS_KEY_A          "cfgA"
#define NVS_KEY_B          "cfgB"
#define CFG_MAGIC          0x524C3136UL
#define CFG_VERSION        4
#define AP_DEFAULT_SSID    "ESP32_16CH_RELAY"
#define AP_DEFAULT_PASS    "12345678"
#define AP_DEFAULT_IP      192,168,4,1
#define BOOT_BUTTON_PIN    0
#define BOOT_HOLD_MS       5000ULL

// ======================================================
// SECTION: GPIO Pin Universe For Relay Channels
// ======================================================

static const uint8_t kDefaultPins[RELAY_COUNT] = {
  23, 32, 33, 25, 26, 27, 14, 13, 1, 3, 19, 18, 5, 4, 2, 15
};
static const uint8_t kAllowedPins[] = {
  23, 32, 33, 25, 26, 27, 14, 13, 1, 3, 19, 18, 5, 4, 2, 15
};
static const uint8_t kAllowedPinCount = (uint8_t)(sizeof(kAllowedPins) / sizeof(kAllowedPins[0]));

// ======================================================
// SECTION: Persistent Configuration Record
// ======================================================

#pragma pack(push, 1)
struct ConfigData {
  uint32_t magic;
  uint16_t version;
  uint16_t length;
  uint32_t seq;
  uint32_t crc;
  char     hostname[32];
  uint8_t  staEnabled;
  char     staSsid[33];
  char     staPass[65];
  uint8_t  apEnabled;
  char     apSsid[33];
  char     apPass[65];
  uint8_t  apChannel;
  uint8_t  apHidden;
  uint8_t  mqttEnabled;
  char     mqttHost[64];
  uint16_t mqttPort;
  char     mqttUser[33];
  char     mqttPass[65];
  char     mqttClientId[40];
  char     mqttBase[40];
  uint8_t  mqttRetain;
  uint16_t mqttKeepAlive;
  uint8_t  restoreState;
  uint8_t  pins[RELAY_COUNT];
  char     names[RELAY_COUNT][RELAY_NAME_LEN];
  uint8_t  states[RELAY_COUNT];
  uint8_t  activeLow;
  uint8_t  reserved[7];
};
#pragma pack(pop)

// ======================================================
// SECTION: Global Runtime Objects
// ======================================================

static ConfigData   g_cfg;
static Preferences  g_prefs;
static WebServer    g_server(80);
static DNSServer    g_dns;
static WiFiClient   g_mqtt;

static bool     g_relayOn[RELAY_COUNT];
static uint64_t g_relayChanges[RELAY_COUNT];
static uint64_t g_relayLastMs[RELAY_COUNT];
static uint64_t g_eventCounter = 0;

static char     g_json[4096];
static int      g_jsonLen = 0;

static bool     g_cfgDirty = false;
static uint64_t g_cfgDirtyAt = 0;
static uint64_t g_cfgLastSave = 0;
static uint32_t g_cfgSeq = 0;

static bool     g_stateDirty = false;
static uint64_t g_stateDirtyAt = 0;

static bool     g_netReconfig = false;
static uint64_t g_netReconfigAt = 0;

static bool     g_rebootPending = false;
static bool     g_factoryPending = false;
static uint64_t g_rebootAt = 0;

static uint64_t g_wifiNextAttempt = 0;

#define NVS_KEY_TOKEN      "apiTok"
static char g_apiToken[33] = {0};

static uint64_t g_bootPressAt = 0;
static bool     g_bootHeld = false;
static bool     g_bootTriggered = false;

// ======================================================
// SECTION: 64 Bit Monotonic Clock
// ======================================================

static uint64_t millis64() {
  static uint32_t lastLow = 0;
  static uint64_t highPart = 0;
  uint32_t low = (uint32_t)millis();
  if (low < lastLow) {
    highPart += 0x100000000ULL;
  }
  lastLow = low;
  return highPart + (uint64_t)low;
}

// ======================================================
// SECTION: Safe String Helpers
// ======================================================

static void copyStr(char* dst, const char* src, size_t cap) {
  if (cap == 0) return;
  size_t i = 0;
  if (src != NULL) {
    while (i + 1 < cap && src[i] != 0) {
      dst[i] = src[i];
      i++;
    }
  }
  dst[i] = 0;
}

static bool equalsIgnoreCase(const char* a, const char* b) {
  if (a == NULL || b == NULL) return false;
  while (*a && *b) {
    char ca = *a;
    char cb = *b;
    if (ca >= 'a' && ca <= 'z') ca = (char)(ca - 32);
    if (cb >= 'a' && cb <= 'z') cb = (char)(cb - 32);
    if (ca != cb) return false;
    a++;
    b++;
  }
  return (*a == 0 && *b == 0);
}

static size_t utf8SeqLen(const unsigned char* s) {
  unsigned char c = s[0];
  size_t n = 0;
  if (c >= 0xC2 && c <= 0xDF) n = 2;
  else if (c >= 0xE0 && c <= 0xEF) n = 3;
  else if (c >= 0xF0 && c <= 0xF4) n = 4;
  else return 0;
  for (size_t i = 1; i < n; i++) {
    if ((s[i] & 0xC0) != 0x80) return 0;
  }
  return n;
}

static void jsonEscape(const char* src, char* dst, size_t cap) {
  if (cap == 0) return;
  size_t o = 0;
  const size_t slen = (src == NULL) ? 0 : strlen(src);
  for (size_t i = 0; src != NULL && src[i] != 0; i++) {
    char c = src[i];
    unsigned char uc = (unsigned char)c;
    if (uc >= 0x80) {
      size_t n = utf8SeqLen((const unsigned char*)src + i);
      if (n == 0 || i + n > slen) {
        if (o + 6 >= cap) break;
        memcpy(dst + o, "\\ufffd", 6);
        o += 6;
        continue;
      }
      if (o + n + 1 >= cap) break;
      memcpy(dst + o, src + i, n);
      o += n;
      i += n - 1;
      continue;
    }
    if (c == '"' || c == '\\') {
      if (o + 3 >= cap) break;
      dst[o++] = '\\';
      dst[o++] = c;
    } else if ((uint8_t)c < 0x20) {
      if (o + 7 >= cap) break;
      int n = snprintf(dst + o, cap - o, "\\u%04x", (unsigned)(uint8_t)c);
      if (n > 0) o += (size_t)n;
    } else {
      if (o + 2 >= cap) break;
      dst[o++] = c;
    }
  }
  dst[o] = 0;
}

// ======================================================
// SECTION: CRC32 For Configuration Integrity
// ======================================================

static uint32_t crc32Update(uint32_t crc, const uint8_t* data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int k = 0; k < 8; k++) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (uint32_t)(-(int32_t)(crc & 1)));
    }
  }
  return ~crc;
}

static uint32_t configCrc(ConfigData* c) {
  uint32_t keep = c->crc;
  c->crc = 0;
  uint32_t v = crc32Update(0, (const uint8_t*)c, sizeof(ConfigData));
  c->crc = keep;
  return v;
}

// ======================================================
// SECTION: Configuration Defaults And Sanitizing
// ======================================================

static void setDefaults() {
  memset(&g_cfg, 0, sizeof(ConfigData));
  g_cfg.magic = CFG_MAGIC;
  g_cfg.version = CFG_VERSION;
  g_cfg.length = (uint16_t)sizeof(ConfigData);

  copyStr(g_cfg.hostname, "esp32-relay", sizeof(g_cfg.hostname));

  g_cfg.staEnabled = 0;
  g_cfg.staSsid[0] = 0;
  g_cfg.staPass[0] = 0;

  g_cfg.apEnabled = 1;
  copyStr(g_cfg.apSsid, AP_DEFAULT_SSID, sizeof(g_cfg.apSsid));
  copyStr(g_cfg.apPass, AP_DEFAULT_PASS, sizeof(g_cfg.apPass));
  g_cfg.apChannel = 6;
  g_cfg.apHidden = 0;

  g_cfg.mqttEnabled = 0;
  g_cfg.mqttHost[0] = 0;
  g_cfg.mqttPort = 1883;
  g_cfg.mqttUser[0] = 0;
  g_cfg.mqttPass[0] = 0;
  copyStr(g_cfg.mqttBase, "esp32relay", sizeof(g_cfg.mqttBase));
  g_cfg.mqttRetain = 1;
  g_cfg.mqttKeepAlive = 60;

  uint8_t mac[6] = {0, 0, 0, 0, 0, 0};
  WiFi.macAddress(mac);
  snprintf(g_cfg.mqttClientId, sizeof(g_cfg.mqttClientId),
           "esp32relay-%02X%02X%02X", mac[3], mac[4], mac[5]);

  g_cfg.restoreState = 0;

  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    g_cfg.pins[i] = kDefaultPins[i];
    snprintf(g_cfg.names[i], RELAY_NAME_LEN, "Relay %u", (unsigned)(i + 1));
    g_cfg.states[i] = 0;
  }

  g_cfg.activeLow = 1;
}

static bool pinAllowed(uint8_t pin) {
  for (uint8_t i = 0; i < kAllowedPinCount; i++) {
    if (kAllowedPins[i] == pin) return true;
  }
  return false;
}

static inline uint8_t relayLevelOn()  { return (g_cfg.activeLow != 0) ? LOW  : HIGH; }
static inline uint8_t relayLevelOff() { return (g_cfg.activeLow != 0) ? HIGH : LOW;  }

static void sanitizeConfig() {
  if (g_cfg.activeLow > 1) g_cfg.activeLow = 0;

  g_cfg.magic = CFG_MAGIC;
  g_cfg.version = CFG_VERSION;
  g_cfg.length = (uint16_t)sizeof(ConfigData);

  if (g_cfg.hostname[0] == 0) {
    copyStr(g_cfg.hostname, "esp32-relay", sizeof(g_cfg.hostname));
  }
  for (size_t i = 0; g_cfg.hostname[i] != 0; i++) {
    char c = g_cfg.hostname[i];
    bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '-';
    if (!ok) g_cfg.hostname[i] = '-';
  }

  if (g_cfg.apSsid[0] == 0) {
    copyStr(g_cfg.apSsid, AP_DEFAULT_SSID, sizeof(g_cfg.apSsid));
  }
  size_t apl = strlen(g_cfg.apPass);
  if (apl > 0 && apl < 8) {
    copyStr(g_cfg.apPass, AP_DEFAULT_PASS, sizeof(g_cfg.apPass));
  }
  if (g_cfg.apChannel < 1 || g_cfg.apChannel > 13) g_cfg.apChannel = 6;

  if (g_cfg.mqttPort == 0) g_cfg.mqttPort = 1883;
  if (g_cfg.mqttKeepAlive < 10) g_cfg.mqttKeepAlive = 10;
  if (g_cfg.mqttKeepAlive > 3600) g_cfg.mqttKeepAlive = 3600;

  if (g_cfg.mqttBase[0] == 0) {
    copyStr(g_cfg.mqttBase, "esp32relay", sizeof(g_cfg.mqttBase));
  }
  size_t bl = strlen(g_cfg.mqttBase);
  while (bl > 0 && g_cfg.mqttBase[bl - 1] == '/') {
    g_cfg.mqttBase[bl - 1] = 0;
    bl--;
  }
  if (bl == 0) copyStr(g_cfg.mqttBase, "esp32relay", sizeof(g_cfg.mqttBase));

  if (g_cfg.mqttClientId[0] == 0) {
    uint8_t mac[6] = {0, 0, 0, 0, 0, 0};
    WiFi.macAddress(mac);
    snprintf(g_cfg.mqttClientId, sizeof(g_cfg.mqttClientId),
             "esp32relay-%02X%02X%02X", mac[3], mac[4], mac[5]);
  }
  if (g_cfg.mqttUser[0] == 0 && g_cfg.mqttPass[0] != 0) {
    g_cfg.mqttPass[0] = 0;
  }

  bool used[kAllowedPinCount];
  memset(used, 0, sizeof(used));
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    uint8_t pin = g_cfg.pins[i];
    int slot = -1;
    for (uint8_t k = 0; k < kAllowedPinCount; k++) {
      if (kAllowedPins[k] == pin) { slot = (int)k; break; }
    }
    if (slot >= 0 && !used[slot]) {
      used[slot] = true;
    } else {
      g_cfg.pins[i] = 0;         
    }
    g_cfg.names[i][RELAY_NAME_LEN - 1] = 0;
    if (g_cfg.names[i][0] == 0) {
      snprintf(g_cfg.names[i], RELAY_NAME_LEN, "Relay %u", (unsigned)(i + 1));
    }
  }
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    if (g_cfg.pins[i] != 0) continue;
    int pref = -1;
    for (uint8_t k = 0; k < kAllowedPinCount; k++) {
      if (kAllowedPins[k] == kDefaultPins[i]) { pref = (int)k; break; }
    }
    if (pref >= 0 && !used[pref]) {
      used[pref] = true;
      g_cfg.pins[i] = kDefaultPins[i];
      continue;
    }
    for (uint8_t k = 0; k < kAllowedPinCount; k++) {
      if (!used[k]) { used[k] = true; g_cfg.pins[i] = kAllowedPins[k]; break; }
    }
  }
}

// ======================================================
// SECTION: NVS Persistence With Dual Slot Wear Leveling
// ======================================================

static void sanitizeToken(char* t) {
  size_t i = 0;
  for (; t[i] != 0; i++) {
    char c = t[i];
    bool keep = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                (c >= '0' && c <= '9') || c == '-' || c == '_';
    if (!keep) { t[i] = 0; break; }
  }
}

static void loadApiToken() {
  g_apiToken[0] = 0;
  if (!g_prefs.begin(NVS_NAMESPACE, true)) return;
  String t = g_prefs.getString(NVS_KEY_TOKEN, "");
  g_prefs.end();
  copyStr(g_apiToken, t.c_str(), sizeof(g_apiToken));
  sanitizeToken(g_apiToken);
}

static bool saveApiToken() {
  if (!g_prefs.begin(NVS_NAMESPACE, false)) return false;
  bool ok;
  if (g_apiToken[0] == 0) {
    ok = g_prefs.remove(NVS_KEY_TOKEN);
  } else {
    ok = (g_prefs.putString(NVS_KEY_TOKEN, g_apiToken) == strlen(g_apiToken));
  }
  g_prefs.end();
  return ok;
}

static bool readSlot(const char* key, ConfigData* out) {
  if (!g_prefs.begin(NVS_NAMESPACE, true)) return false;
  size_t avail = g_prefs.getBytesLength(key);
  bool ok = false;
  if (avail == sizeof(ConfigData)) {
    size_t got = g_prefs.getBytes(key, out, sizeof(ConfigData));
    if (got == sizeof(ConfigData) &&
        out->magic == CFG_MAGIC &&
        out->version == CFG_VERSION &&
        out->length == (uint16_t)sizeof(ConfigData) &&
        out->crc == configCrc(out)) {
      ok = true;
    }
  }
  g_prefs.end();
  return ok;
}

static bool saveConfigNow() {
  g_cfg.magic = CFG_MAGIC;
  g_cfg.version = CFG_VERSION;
  g_cfg.length = (uint16_t)sizeof(ConfigData);
  g_cfgSeq++;
  if (g_cfgSeq == 0) g_cfgSeq = 1;
  g_cfg.seq = g_cfgSeq;
  g_cfg.crc = configCrc(&g_cfg);

  if (!g_prefs.begin(NVS_NAMESPACE, false)) return false;
  const char* key = (g_cfg.seq & 1U) ? NVS_KEY_A : NVS_KEY_B;
  size_t written = g_prefs.putBytes(key, &g_cfg, sizeof(ConfigData));
  g_prefs.end();

  if (written != sizeof(ConfigData)) return false;

  g_cfgDirty = false;
  g_stateDirty = false;
  g_cfgLastSave = millis64();
  return true;
}

static void loadConfig() {
  ConfigData a;
  ConfigData b;
  bool oka = readSlot(NVS_KEY_A, &a);
  bool okb = readSlot(NVS_KEY_B, &b);

  if (oka && okb) {
    g_cfg = (a.seq > b.seq) ? a : b;
  } else if (oka) {
    g_cfg = a;
  } else if (okb) {
    g_cfg = b;
  } else {
    setDefaults();
    g_cfgSeq = 0;
    saveConfigNow();
    return;
  }
  g_cfgSeq = g_cfg.seq;
  sanitizeConfig();
}

static void markConfigDirty() {
  g_cfgDirty = true;
  g_cfgDirtyAt = millis64();
}

static void markStateDirty() {
  if (g_cfg.restoreState == 0) return;
  g_stateDirty = true;
  g_stateDirtyAt = millis64();
}

// ======================================================
// SECTION: Relay Hardware Control
// ======================================================

static void relayApplyPin(uint8_t ch) {
  uint8_t pin = g_cfg.pins[ch];
  pinMode(pin, OUTPUT);
  digitalWrite(pin, g_relayOn[ch] ? relayLevelOn() : relayLevelOff());
}

static void relayInitAll() {
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    g_relayOn[i] = (g_cfg.restoreState != 0) ? (g_cfg.states[i] != 0) : false;
    if ((g_cfg.states[i] != 0) != g_relayOn[i]) {
      g_cfg.states[i] = g_relayOn[i] ? 1 : 0;
      g_cfgDirty = true;
      g_cfgDirtyAt = millis64();
    }
    g_relayChanges[i] = 0;
    g_relayLastMs[i] = millis64();
    relayApplyPin(i);
  }
}

static void mqttPublishState(uint8_t ch);
static void mqttPublishName(uint8_t ch);

static bool relaySet(uint8_t ch, bool on) {
  if (ch >= RELAY_COUNT) return false;
  if (g_relayOn[ch] == on) {
    mqttPublishState(ch);
    return false;
  }
  g_relayOn[ch] = on;
  digitalWrite(g_cfg.pins[ch], on ? relayLevelOn() : relayLevelOff());
  g_relayChanges[ch]++;
  g_relayLastMs[ch] = millis64();
  g_eventCounter++;
  g_cfg.states[ch] = on ? 1 : 0;
  mqttPublishState(ch);
  markStateDirty();
  return true;
}

static uint8_t relaySetAll(bool on) {
  uint8_t changed = 0;
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    if (relaySet(i, on)) changed++;
  }
  return changed;
}

// ======================================================
// SECTION: MQTT Client State Machine
// ======================================================

enum {
  MQTT_ST_DISABLED = 0,
  MQTT_ST_IDLE,
  MQTT_ST_CONNACK,
  MQTT_ST_SUBACK,
  MQTT_ST_READY
};

enum {
  MQTT_RX_TYPE = 0,
  MQTT_RX_LEN,
  MQTT_RX_BODY,
  MQTT_RX_SKIP
};

static uint8_t  g_mqttState = MQTT_ST_DISABLED;
static uint64_t g_mqttNextAttempt = 0;
static uint64_t g_mqttDeadline = 0;
static uint64_t g_mqttLastTx = 0;
static uint64_t g_mqttLastRx = 0;
static uint32_t g_mqttBackoff = 2000;
static uint16_t g_mqttPacketId = 1;

static uint8_t  g_rxType = 0;
static uint32_t g_rxRemaining = 0;
static uint32_t g_rxMultiplier = 1;
static uint8_t  g_rxLenBytes = 0;
static uint32_t g_rxIndex = 0;
static uint8_t  g_rxState = MQTT_RX_TYPE;
static uint32_t g_rxAckId = 0;      
static uint32_t g_rxBodyLen = 0;    
static uint8_t  g_rxBuf[600];
static uint8_t  g_txBuf[800];

static uint8_t mqttEncodeRemaining(uint8_t* out, uint32_t len) {
  uint8_t i = 0;
  do {
    uint8_t b = (uint8_t)(len & 0x7F);
    len >>= 7;
    if (len > 0) b |= 0x80;
    out[i++] = b;
  } while (len > 0 && i < 4);
  return i;
}

static bool mqttWritePacket(uint8_t header, const uint8_t* body, uint32_t len) {
  if (!g_mqtt.connected()) return false;
  uint8_t fh[6];
  fh[0] = header;
  uint8_t n = (uint8_t)(1 + mqttEncodeRemaining(fh + 1, len));
  if (g_mqtt.write(fh, n) != n) return false;
  if (len > 0 && g_mqtt.write(body, len) != len) return false;
  g_mqttLastTx = millis64();
  return true;
}

static void mqttReset() {
  g_mqtt.stop();
  g_rxState = MQTT_RX_TYPE;
  g_rxIndex = 0;
  g_rxRemaining = 0;
  g_rxMultiplier = 1;
  g_rxLenBytes = 0;
}

static void mqttScheduleRetry(uint64_t now) {
  g_mqttState = MQTT_ST_IDLE;
  g_mqttNextAttempt = now + g_mqttBackoff;
  if (g_mqttBackoff < 30000) g_mqttBackoff *= 2;
  if (g_mqttBackoff > 30000) g_mqttBackoff = 30000;
}

static bool mqttSendConnect() {
  uint8_t* b = g_txBuf;
  uint32_t p = 0;
  b[p++] = 0x00; b[p++] = 0x04;
  memcpy(b + p, "MQTT", 4); p += 4;
  b[p++] = 0x04;

  char willTopic[96];
  snprintf(willTopic, sizeof(willTopic), "%s/availability", g_cfg.mqttBase);

  uint8_t flags = 0x02 | 0x04 | 0x20;
  if (g_cfg.mqttUser[0]) {
    flags |= 0x80;
    if (g_cfg.mqttPass[0]) flags |= 0x40;
  }
  b[p++] = flags;

  uint16_t ka = g_cfg.mqttKeepAlive;
  b[p++] = (uint8_t)(ka >> 8);
  b[p++] = (uint8_t)(ka & 0xFF);

  const char* cid = g_cfg.mqttClientId[0] ? g_cfg.mqttClientId : "esp32relay";
  uint32_t l = (uint32_t)strlen(cid);
  b[p++] = (uint8_t)(l >> 8); b[p++] = (uint8_t)(l & 0xFF);
  memcpy(b + p, cid, l); p += l;

  l = (uint32_t)strlen(willTopic);
  b[p++] = (uint8_t)(l >> 8); b[p++] = (uint8_t)(l & 0xFF);
  memcpy(b + p, willTopic, l); p += l;

  const char* wm = "offline";
  l = 7;
  b[p++] = (uint8_t)(l >> 8); b[p++] = (uint8_t)(l & 0xFF);
  memcpy(b + p, wm, l); p += l;

  if (flags & 0x80) {
    l = (uint32_t)strlen(g_cfg.mqttUser);
    b[p++] = (uint8_t)(l >> 8); b[p++] = (uint8_t)(l & 0xFF);
    memcpy(b + p, g_cfg.mqttUser, l); p += l;
  }
  if (flags & 0x40) {
    l = (uint32_t)strlen(g_cfg.mqttPass);
    b[p++] = (uint8_t)(l >> 8); b[p++] = (uint8_t)(l & 0xFF);
    memcpy(b + p, g_cfg.mqttPass, l); p += l;
  }
  return mqttWritePacket(0x10, b, p);
}

static bool mqttSendSubscribe() {
  uint8_t* b = g_txBuf;
  uint32_t p = 0;
  uint16_t pid = g_mqttPacketId++;
  if (g_mqttPacketId == 0) g_mqttPacketId = 1;
  b[p++] = (uint8_t)(pid >> 8);
  b[p++] = (uint8_t)(pid & 0xFF);

  char f1[96];
  char f2[96];
  snprintf(f1, sizeof(f1), "%s/relay/+/set", g_cfg.mqttBase);
  snprintf(f2, sizeof(f2), "%s/cmd", g_cfg.mqttBase);

  const char* filters[2];
  filters[0] = f1;
  filters[1] = f2;

  for (uint8_t i = 0; i < 2; i++) {
    uint32_t l = (uint32_t)strlen(filters[i]);
    b[p++] = (uint8_t)(l >> 8);
    b[p++] = (uint8_t)(l & 0xFF);
    memcpy(b + p, filters[i], l);
    p += l;
    b[p++] = 0x00;
  }
  return mqttWritePacket(0x82, b, p);
}

static bool mqttPublish(const char* topic, const char* payload, bool retain) {
  if (g_mqttState != MQTT_ST_READY || !g_mqtt.connected()) return false;
  uint32_t tl = (uint32_t)strlen(topic);
  uint32_t pl = (uint32_t)strlen(payload);
  if (2 + tl + pl > sizeof(g_txBuf)) return false;
  uint8_t* b = g_txBuf;
  uint32_t p = 0;
  b[p++] = (uint8_t)(tl >> 8);
  b[p++] = (uint8_t)(tl & 0xFF);
  memcpy(b + p, topic, tl); p += tl;
  memcpy(b + p, payload, pl); p += pl;
  return mqttWritePacket((uint8_t)(0x30 | (retain ? 0x01 : 0x00)), b, p);
}

static void mqttPublishState(uint8_t ch) {
  if (ch >= RELAY_COUNT) return;
  char t[96];
  snprintf(t, sizeof(t), "%s/relay/%u/state", g_cfg.mqttBase, (unsigned)ch);
  mqttPublish(t, g_relayOn[ch] ? "ON" : "OFF", g_cfg.mqttRetain != 0);
}

static void mqttPublishName(uint8_t ch) {
  if (ch >= RELAY_COUNT) return;
  char t[96];
  snprintf(t, sizeof(t), "%s/relay/%u/name", g_cfg.mqttBase, (unsigned)ch);
  mqttPublish(t, g_cfg.names[ch], g_cfg.mqttRetain != 0);
}

static void mqttPublishAvailability(const char* v) {
  char t[96];
  snprintf(t, sizeof(t), "%s/availability", g_cfg.mqttBase);
  mqttPublish(t, v, true);
}

static void mqttOnReady() {
  g_mqttBackoff = 2000;
  mqttPublishAvailability("online");
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    mqttPublishState(i);
    mqttPublishName(i);
  }
}

static void mqttApplyAction(uint8_t ch, const char* act) {
  if (equalsIgnoreCase(act, "ON") || equalsIgnoreCase(act, "1") ||
      equalsIgnoreCase(act, "TRUE") || equalsIgnoreCase(act, "OPEN")) {
    if (ch == 0xFF) relaySetAll(true); else relaySet(ch, true);
  } else if (equalsIgnoreCase(act, "OFF") || equalsIgnoreCase(act, "0") ||
             equalsIgnoreCase(act, "FALSE") || equalsIgnoreCase(act, "CLOSE")) {
    if (ch == 0xFF) relaySetAll(false); else relaySet(ch, false);
  } else if (equalsIgnoreCase(act, "TOGGLE")) {
    if (ch == 0xFF) {
      for (uint8_t i = 0; i < RELAY_COUNT; i++) relaySet(i, !g_relayOn[i]);
    } else {
      relaySet(ch, !g_relayOn[ch]);
    }
  } else if (equalsIgnoreCase(act, "STATUS")) {
    if (ch == 0xFF) {
      for (uint8_t i = 0; i < RELAY_COUNT; i++) mqttPublishState(i);
    } else {
      mqttPublishState(ch);
    }
  }
}

static void mqttHandleRelayTopic(const char* topic, const char* payload) {
  char prefix[64];
  snprintf(prefix, sizeof(prefix), "%s/relay/", g_cfg.mqttBase);
  size_t plen = strlen(prefix);
  if (strncmp(topic, prefix, plen) != 0) return;

  const char* rest = topic + plen;
  char chbuf[16];
  uint8_t n = 0;
  while (*rest != 0 && *rest != '/' && n < 15) {
    chbuf[n++] = *rest++;
  }
  chbuf[n] = 0;
  if (n == 0) return;
  if (strcmp(rest, "/set") != 0) return;

  uint8_t ch = 0xFF;
  if (!equalsIgnoreCase(chbuf, "all")) {
    int v = atoi(chbuf);
    if (v < 0 || v >= RELAY_COUNT) return;
    ch = (uint8_t)v;
  }
  mqttApplyAction(ch, payload);
}

static void mqttHandleCmdTopic(const char* payload) {
  const char* colon = strchr(payload, ':');
  if (colon == NULL) return;
  size_t n = (size_t)(colon - payload);
  if (n == 0 || n > 7) return;
  char chbuf[8];
  memcpy(chbuf, payload, n);
  chbuf[n] = 0;
  uint8_t ch = 0xFF;
  if (!equalsIgnoreCase(chbuf, "all")) {
    int v = atoi(chbuf);
    if (v < 0 || v >= RELAY_COUNT) return;
    ch = (uint8_t)v;
  }
  mqttApplyAction(ch, colon + 1);
}

static void mqttHandlePublish() {
  g_rxAckId = 0;
  const uint32_t rxn = (g_rxBodyLen < sizeof(g_rxBuf)) ? g_rxBodyLen : sizeof(g_rxBuf);
  if (rxn < 2) return;
  uint32_t tl = ((uint32_t)g_rxBuf[0] << 8) | (uint32_t)g_rxBuf[1];
  if (2 + tl > rxn) return;
  char topic[128];
  uint32_t c = tl;
  if (c > sizeof(topic) - 1) c = sizeof(topic) - 1;
  memcpy(topic, g_rxBuf + 2, c);
  topic[c] = 0;

  uint8_t qos = (uint8_t)((g_rxType >> 1) & 0x03);
  uint32_t poff = 2 + tl;
  if (qos > 0 && rxn >= poff + 2) {
    g_rxAckId = ((uint32_t)g_rxBuf[poff] << 8) | (uint32_t)g_rxBuf[poff + 1];
    poff += 2;
  }
  uint32_t plen = (rxn > poff) ? (rxn - poff) : 0;
  char payload[80];
  uint32_t pc = plen;
  if (pc > sizeof(payload) - 1) pc = sizeof(payload) - 1;
  memcpy(payload, g_rxBuf + poff, pc);
  payload[pc] = 0;

  char cmdTopic[64];
  snprintf(cmdTopic, sizeof(cmdTopic), "%s/cmd", g_cfg.mqttBase);
  if (strcmp(topic, cmdTopic) == 0) {
    mqttHandleCmdTopic(payload);
  } else {
    mqttHandleRelayTopic(topic, payload);
  }

  if (g_rxAckId != 0) {
    uint8_t ack[4];
    ack[0] = 0x40;
    ack[1] = 0x02;
    ack[2] = (uint8_t)(g_rxAckId >> 8);
    ack[3] = (uint8_t)(g_rxAckId & 0xFF);
    if (g_mqtt.connected()) {
      g_mqtt.write(ack, 4);
      g_mqttLastTx = millis64();
    }
    g_rxAckId = 0;
  }
}

static void mqttHandlePacket(uint64_t now) {
  uint8_t type = (uint8_t)(g_rxType & 0xF0);
  if (type == 0x20) {
    if (g_rxIndex >= 2 && g_rxBuf[1] == 0x00) {
      if (mqttSendSubscribe()) {
        g_mqttState = MQTT_ST_SUBACK;
        g_mqttDeadline = now + 8000;
      } else {
        mqttReset();
        mqttScheduleRetry(now);
      }
    } else {
      mqttReset();
      mqttScheduleRetry(now);
    }
  } else if (type == 0x90) {
    if (g_mqttState == MQTT_ST_SUBACK) {
      bool ok = (g_rxIndex >= 4);
      if (ok) {
        for (uint32_t i = 2; i < g_rxIndex; i++) {
          if (g_rxBuf[i] == 0x80) { ok = false; break; }
        }
      }
      if (!ok) {
        mqttReset();
        mqttScheduleRetry(now);
      } else {
        g_mqttState = MQTT_ST_READY;
        mqttOnReady();
      }
    }
  } else if (type == 0x30) {
    mqttHandlePublish();
  } else if (type == 0xD0) {
    g_mqttLastRx = now;
  }
}

static void mqttPumpRx(uint64_t now) {
  uint16_t guard = 0;
  while (g_mqtt.connected() && g_mqtt.available() > 0 && guard < 1200) {
    int v = g_mqtt.read();
    if (v < 0) break;
    guard++;
    uint8_t b = (uint8_t)v;
    if (g_rxState == MQTT_RX_TYPE) {
      g_rxType = b;
      g_rxRemaining = 0;
      g_rxMultiplier = 1;
      g_rxLenBytes = 0;
      g_rxIndex = 0;
      g_rxState = MQTT_RX_LEN;
    } else if (g_rxState == MQTT_RX_LEN) {
      if (g_rxLenBytes >= 4) {
        mqttReset();
        mqttScheduleRetry(now);
        break;
      }
      g_rxLenBytes++;
      g_rxRemaining += (uint32_t)(b & 0x7F) * g_rxMultiplier;
      if (g_rxMultiplier < 2097152UL) g_rxMultiplier *= 128UL;
      if ((b & 0x80) == 0) {
        if (g_rxRemaining == 0) {
          g_rxBodyLen = 0;
          mqttHandlePacket(now);
          g_rxState = MQTT_RX_TYPE;
        } else if (g_rxRemaining > sizeof(g_rxBuf)) {
          g_rxIndex = 0;
          g_rxState = MQTT_RX_SKIP;
        } else {
          g_rxIndex = 0;
          g_rxBodyLen = g_rxRemaining;
          g_rxAckId = 0;
          g_rxState = MQTT_RX_BODY;
        }
      }
    } else if (g_rxState == MQTT_RX_BODY) {
      g_rxBuf[g_rxIndex++] = b;
      if (g_rxIndex >= g_rxRemaining) {
        mqttHandlePacket(now);
        g_rxState = MQTT_RX_TYPE;
      }
    } else {
      g_rxIndex++;
      if (g_rxIndex >= g_rxRemaining) g_rxState = MQTT_RX_TYPE;
    }
  }
  if (guard > 0) {
    g_mqttLastRx = now;
  }
}

static bool parseIpLiteral(const char* s, IPAddress* out) {
  int a = 0, b = 0, c = 0, d = 0, n = -1;
  if (sscanf(s, "%d.%d.%d.%d%n", &a, &b, &c, &d, &n) != 4) return false;
  if (n < 0) return false;
  while (s[n] == ' ' || s[n] == '\t' || s[n] == '\r' || s[n] == '\n') n++;
  if (s[n] != 0) return false;
  if (a < 0 || a > 255 || b < 0 || b > 255 || c < 0 || c > 255 || d < 0 || d > 255) return false;
  *out = IPAddress((uint8_t)a, (uint8_t)b, (uint8_t)c, (uint8_t)d);
  return true;
}

static void mqttTryConnect(uint64_t now) {
  IPAddress ip;
  if (!parseIpLiteral(g_cfg.mqttHost, &ip)) {
    if (!WiFi.hostByName(g_cfg.mqttHost, ip)) {
      mqttScheduleRetry(now);
      return;
    }
  }
  if (!g_mqtt.connect(ip, g_cfg.mqttPort, 1200)) {
    mqttScheduleRetry(now);
    return;
  }
  g_mqtt.setNoDelay(true);
  g_mqttLastTx = now;
  g_mqttLastRx = now;
  if (!mqttSendConnect()) {
    mqttReset();
    mqttScheduleRetry(now);
    return;
  }
  g_mqttState = MQTT_ST_CONNACK;
  g_mqttDeadline = now + 8000;
}

static void mqttLoop(uint64_t now) {
  if (g_cfg.mqttEnabled == 0 || g_cfg.mqttHost[0] == 0) {
    if (g_mqttState != MQTT_ST_DISABLED) {
      mqttReset();
      g_mqttState = MQTT_ST_DISABLED;
    }
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    if (g_mqttState != MQTT_ST_IDLE || g_mqtt.connected()) {
      mqttReset();
      g_mqttState = MQTT_ST_IDLE;
      g_mqttNextAttempt = now + 5000;
    }
    return;
  }

  switch (g_mqttState) {
    case MQTT_ST_DISABLED:
      g_mqttState = MQTT_ST_IDLE;
      g_mqttNextAttempt = now;
      break;

    case MQTT_ST_IDLE:
      if (now >= g_mqttNextAttempt) mqttTryConnect(now);
      break;

    case MQTT_ST_CONNACK:
    case MQTT_ST_SUBACK:
    case MQTT_ST_READY:
      if (!g_mqtt.connected()) {
        mqttReset();
        mqttScheduleRetry(now);
        break;
      }
      mqttPumpRx(now);
      if (g_mqttState == MQTT_ST_READY) {
        uint64_t ka = (uint64_t)g_cfg.mqttKeepAlive * 1000ULL;
        if (ka < 15000ULL) ka = 15000ULL;
        if ((now - g_mqttLastTx) >= (ka / 2)) {
          mqttWritePacket(0xC0, NULL, 0);
        }
        if ((now - g_mqttLastRx) >= (ka * 3ULL)) {
          mqttReset();
          mqttScheduleRetry(now);
        }
      } else if (now > g_mqttDeadline) {
        mqttReset();
        mqttScheduleRetry(now);
      }
      break;

    default:
      g_mqttState = MQTT_ST_IDLE;
      break;
  }
}

// ======================================================
// SECTION: Network Management And Captive Portal
// ======================================================
static void refreshMdns() {
  MDNS.end();
  if (g_cfg.hostname[0] != 0) {
    if (MDNS.begin(g_cfg.hostname)) {
      MDNS.addService("http", "tcp", 80);
    }
  }
}

static void applyNetworkConfig() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);

  if (g_cfg.apEnabled != 0 && g_cfg.staEnabled != 0) {
    WiFi.mode(WIFI_AP_STA);
  } else if (g_cfg.apEnabled != 0) {
    WiFi.mode(WIFI_AP);
  } else if (g_cfg.staEnabled != 0) {
    WiFi.mode(WIFI_STA);
  } else {
    WiFi.mode(WIFI_OFF);
  }

  if (g_cfg.apEnabled != 0) {
    WiFi.softAPConfig(IPAddress(AP_DEFAULT_IP), IPAddress(AP_DEFAULT_IP), IPAddress(255, 255, 255, 0));
    const char* apPass = (strlen(g_cfg.apPass) >= 8) ? g_cfg.apPass : NULL;
    bool apOk = WiFi.softAP(g_cfg.apSsid, apPass, g_cfg.apChannel, g_cfg.apHidden != 0, 4);
    if (!apOk) {
      Serial.printf("[AP] softAP failed ssid=%s ch=%u\n", g_cfg.apSsid, (unsigned)g_cfg.apChannel);
    }
    g_dns.stop();
    g_dns.start(53, "*", WiFi.softAPIP());
  } else {
    g_dns.stop();
    WiFi.softAPdisconnect(false);
  }

  g_wifiNextAttempt = 0;

  if (g_cfg.staEnabled != 0 && g_cfg.staSsid[0] != 0) {
    WiFi.setHostname(g_cfg.hostname);
    WiFi.begin(g_cfg.staSsid, g_cfg.staPass);
  } else {
    WiFi.disconnect(false, false);
  }

  WiFi.setSleep(false);
  refreshMdns();
}

static void wifiLoop(uint64_t now) {
  static bool wasConnected = false;

  bool connected = (WiFi.status() == WL_CONNECTED);
  if (connected && !wasConnected) {
    refreshMdns();
    g_mqttBackoff = 2000;
    g_mqttNextAttempt = now;
  }
  wasConnected = connected;

  if (g_cfg.staEnabled == 0 || g_cfg.staSsid[0] == 0) {
    g_wifiNextAttempt = 0;
    return;
  }
  if (connected) {
    g_wifiNextAttempt = 0;
    return;
  }
  if (g_wifiNextAttempt != 0 && now < g_wifiNextAttempt) return;
  WiFi.begin(g_cfg.staSsid, g_cfg.staPass);
  g_wifiNextAttempt = now + 15000ULL;
}

// ======================================================
// SECTION: JSON Response Helpers
// ======================================================
static void jsonReset() {
  g_jsonLen = 0;
  if (sizeof(g_json) > 0) g_json[0] = 0;
}

static void jsonAdd(const char* fmt, ...) {
  if (g_jsonLen >= (int)sizeof(g_json) - 1) return;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(g_json + g_jsonLen, sizeof(g_json) - (size_t)g_jsonLen, fmt, ap);
  va_end(ap);
  if (n > 0) {
    g_jsonLen += n;
    if (g_jsonLen >= (int)sizeof(g_json)) g_jsonLen = (int)sizeof(g_json) - 1;
    g_json[g_jsonLen] = 0;
  }
}

static void sendJsonOk() {
  g_server.send(200, "application/json", "{\"ok\":1}");
}

static void sendJsonError(const char* msg) {
  char buf[160];
  char esc[120];
  jsonEscape(msg, esc, sizeof(esc));
  snprintf(buf, sizeof(buf), "{\"ok\":0,\"error\":\"%s\"}", esc);
  g_server.send(200, "application/json", buf);
}

static bool argUInt(const char* name, int minV, int maxV, int* out) {
  String s = g_server.arg(name);
  const char* p = s.c_str();
  if (p == NULL || *p == 0) return false;
  long v = 0;
  for (const char* q = p; *q; q++) {
    if (*q < '0' || *q > '9') return false;
    v = v * 10 + (*q - '0');
    if (v > 1000000L) return false;
  }
  if (v < minV || v > maxV) return false;
  *out = (int)v;
  return true;
}

static bool authOk() {
  if (g_apiToken[0] == 0) return true;
  const String h = g_server.header("X-Auth-Token");
  if (strcmp(h.c_str(), g_apiToken) == 0) return true;
  const String c = g_server.header("Cookie");
  const char* p = c.c_str();
  const char* key = "r16token=";
  size_t klen = strlen(key);
  for (const char* q = p; q != NULL && *q; q++) {
    if (strncmp(q, key, klen) == 0) {
      const char* v = q + klen;
      size_t n = 0;
      while (v[n] != 0 && v[n] != ';' && n < sizeof(g_apiToken) - 1) n++;
      char got[sizeof(g_apiToken)];
      memcpy(got, v, n);
      got[n] = 0;
      return (strcmp(got, g_apiToken) == 0);
    }
  }
  return false;
}

static bool csrfOk() {
  if (!authOk()) {
    g_server.send(401, "application/json", "{\"ok\":0,\"error\":\"unauthorized\",\"auth\":1}");
    return false;
  }
  if (g_server.method() != HTTP_POST) return true;
  const String h = g_server.header("X-Requested-With");
  if (h == "fetch") return true;
  sendJsonError("forbidden");
  return false;
}

static bool getGuardOk() {
  if (!authOk()) {
    g_server.send(401, "application/json", "{\"ok\":0,\"error\":\"unauthorized\",\"auth\":1}");
    return false;
  }
  return true;
}

// ======================================================
// SECTION: Embedded Web Application Markup
// ======================================================

static const char HTML_HEAD[] PROGMEM = R"RAWH1(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0a101c">
<title>ESP32 16CH Relay Controller</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
:root{--bg:#0a101c;--bg2:#0f1729;--card:#141f33;--card2:#1a2842;--line:#243450;--txt:#e6edf8;--muted:#8fa2c2;--acc:#3b82f6;--acc2:#1d4ed8;--ok:#22c55e;--warn:#f59e0b;--err:#ef4444;--rad:14px}
html,body{height:100%;margin:0}
body{background:var(--bg);color:var(--txt);font:15px/1.45 -apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Helvetica,Arial,sans-serif;overflow:hidden}
#app{display:flex;height:100%;width:100%}
#overlay{position:fixed;inset:0;background:rgba(0,0,0,.55);opacity:0;pointer-events:none;transition:opacity .2s;z-index:45}
#overlay.show{opacity:1;pointer-events:auto}
#sidebar{width:252px;flex:0 0 252px;background:var(--bg2);border-right:1px solid var(--line);display:flex;flex-direction:column;z-index:50}
.brand{display:flex;align-items:center;gap:12px;padding:18px 16px;border-bottom:1px solid var(--line)}
.brand .dot{width:12px;height:12px;border-radius:50%;background:var(--ok);box-shadow:0 0 12px var(--ok);flex:0 0 auto}
.brand b{display:block;font-size:15px;letter-spacing:.3px}
.brand small{color:var(--muted);font-size:11px;letter-spacing:.8px;text-transform:uppercase}
nav{display:flex;flex-direction:column;gap:3px;padding:12px;overflow-y:auto}
nav button{all:unset;display:block;padding:11px 13px;border-radius:10px;color:var(--muted);cursor:pointer;font-size:14.5px;font-weight:500;transition:background .15s,color .15s}
nav button:hover{background:var(--card);color:var(--txt)}
nav button.active{background:var(--acc);color:#fff}
.sidefoot{margin-top:auto;padding:14px 18px;color:var(--muted);font-size:12px;border-top:1px solid var(--line)}
main{flex:1;display:flex;flex-direction:column;min-width:0;height:100%}
header{display:flex;align-items:center;gap:12px;padding:12px 16px;border-bottom:1px solid var(--line);background:rgba(15,23,41,.9)}
.htitle{font-weight:700;font-size:17px;flex:1;min-width:0;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.iconbtn{display:none;all:unset;width:38px;height:38px;border-radius:10px;background:var(--card);color:var(--txt);text-align:center;line-height:38px;font-size:20px;cursor:pointer;flex:0 0 auto}
.hpills{display:flex;gap:8px}
.pill{font-size:12px;padding:6px 11px;border-radius:999px;background:var(--card);color:var(--muted);border:1px solid var(--line);white-space:nowrap}
.pill.ok{color:#08170f;background:var(--ok);border-color:var(--ok);font-weight:700}
.pill.bad{color:#260808;background:var(--err);border-color:var(--err);font-weight:700}
.pill.warn{color:#261a05;background:var(--warn);border-color:var(--warn);font-weight:700}
.scroll{flex:1;overflow-y:auto;-webkit-overflow-scrolling:touch;padding:18px}
.view{display:none}
.view.active{display:block}
h3.sec{font-size:13px;text-transform:uppercase;letter-spacing:.9px;color:var(--muted);margin:22px 0 10px}
h3.sec:first-child{margin-top:0}
.cards{display:grid;grid-template-columns:repeat(auto-fill,minmax(170px,1fr));gap:12px}
.card{background:var(--card);border:1px solid var(--line);border-radius:var(--rad);padding:14px 16px}
.card .k{font-size:11.5px;text-transform:uppercase;letter-spacing:.8px;color:var(--muted);margin-bottom:6px}
.card .v{font-size:17px;font-weight:700;word-break:break-all}
.dashgrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(160px,1fr));gap:12px}
.relaygrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(190px,1fr));gap:14px}
.relaycard{background:var(--card);border:1px solid var(--line);border-radius:var(--rad);padding:14px;transition:border-color .15s,box-shadow .15s}
.relaycard.active{border-color:var(--ok);box-shadow:0 0 0 1px var(--ok) inset}
.relaycard .rname{font-weight:600;font-size:15px;word-break:break-word}
.relaycard .rpin{color:var(--muted);font-size:12px;margin-top:2px}
.relaycard .rhead{display:flex;align-items:center;gap:8px;margin-bottom:2px}
.relaycard .rnum{width:24px;height:24px;border-radius:7px;background:var(--card2);color:var(--muted);font-size:12px;display:flex;align-items:center;justify-content:center;flex:0 0 auto}
.relaycard .rstate{margin-top:10px;font-size:12px;font-weight:700;letter-spacing:.6px;color:var(--muted)}
.relaycard .rstate.on{color:var(--ok)}
.relaycard .rbtns{display:flex;gap:8px;margin-top:10px}
.switch{position:relative;width:52px;height:30px;border-radius:15px;background:#2a3a58;transition:background .18s;cursor:pointer;margin-top:12px;flex:0 0 auto}
.switch.on{background:var(--ok)}
.switch::after{content:"";position:absolute;top:3px;left:3px;width:24px;height:24px;border-radius:50%;background:#fff;transition:left .18s}
.switch.on::after{left:25px}
.btn{all:unset;display:inline-flex;align-items:center;justify-content:center;gap:6px;padding:10px 16px;border-radius:10px;background:var(--card2);color:var(--txt);font-size:14px;font-weight:600;cursor:pointer;border:1px solid var(--line);transition:background .15s,opacity .15s;text-align:center}
.btn:hover{background:#22334f}
.btn:active{opacity:.75}
.btn.sm{padding:7px 12px;font-size:12.5px}
.btn.primary{background:var(--acc);border-color:var(--acc);color:#fff}
.btn.primary:hover{background:var(--acc2)}
.btn.ok{background:var(--ok);border-color:var(--ok);color:#06210f}
.btn.danger{background:var(--err);border-color:var(--err);color:#fff}
.btn.warn{background:var(--warn);border-color:var(--warn);color:#241804}
.btn.block{width:100%}
.btn:disabled{opacity:.45;cursor:default}
.relaycard .rbtns .btn{flex:1}
.form{background:var(--card);border:1px solid var(--line);border-radius:var(--rad);padding:18px;max-width:760px}
.row{display:flex;flex-direction:column;gap:6px;margin-bottom:14px}
.row label{font-size:12.5px;color:var(--muted);text-transform:uppercase;letter-spacing:.7px}
.inp{width:100%;padding:11px 12px;border-radius:10px;background:var(--bg2);border:1px solid var(--line);color:var(--txt);font-size:14.5px;outline:none}
.inp:focus{border-color:var(--acc)}
select.inp{appearance:none}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:14px}
.actions{display:flex;gap:10px;flex-wrap:wrap;margin-top:6px}
.tablewrap{overflow-x:auto;background:var(--card);border:1px solid var(--line);border-radius:var(--rad)}
table{width:100%;border-collapse:collapse;min-width:620px}
th,td{padding:10px 12px;text-align:left;font-size:14px;border-bottom:1px solid var(--line);vertical-align:middle}
th{font-size:11.5px;text-transform:uppercase;letter-spacing:.8px;color:var(--muted);background:var(--card2)}
tr:last-child td{border-bottom:none}
td.act{display:flex;gap:6px;flex-wrap:wrap}
.scanlist{margin-top:14px;display:flex;flex-direction:column;gap:8px;max-height:300px;overflow-y:auto}
.scanitem{display:flex;justify-content:space-between;align-items:center;gap:10px;padding:10px 12px;border-radius:10px;background:var(--bg2);border:1px solid var(--line);cursor:pointer}
.scanitem:hover{border-color:var(--acc)}
.scanitem .si-name{font-weight:600;word-break:break-all}
.scanitem .si-meta{color:var(--muted);font-size:12px;white-space:nowrap}
.modal{position:fixed;inset:0;background:rgba(4,8,16,.72);display:none;align-items:center;justify-content:center;padding:20px;z-index:80}
.modal.show{display:flex}
.modal .box{background:var(--card);border:1px solid var(--line);border-radius:16px;padding:20px;width:100%;max-width:420px}
.modal .box h4{margin:0 0 14px;font-size:16px}
.toast{position:fixed;left:50%;bottom:26px;transform:translate(-50%,26px);background:var(--card2);color:var(--txt);border:1px solid var(--line);padding:12px 20px;border-radius:12px;font-size:14px;opacity:0;pointer-events:none;transition:opacity .2s,transform .2s;z-index:90;max-width:88vw;text-align:center}
.toast.show{opacity:1;transform:translate(-50%,0)}
.toast.ok{border-color:var(--ok)}
.toast.err{border-color:var(--err)}
.badge{display:inline-block;padding:3px 9px;border-radius:999px;font-size:11.5px;font-weight:700;letter-spacing:.4px}
.badge.on{background:rgba(34,197,94,.18);color:var(--ok)}
.badge.off{background:rgba(239,68,68,.18);color:var(--err)}
.hint{color:var(--muted);font-size:12.5px;margin-top:6px}
@media (max-width:860px){
#sidebar{position:fixed;left:0;top:0;bottom:0;transform:translateX(-100%);transition:transform .22s ease;width:272px;flex:none}
#sidebar.open{transform:none}
.iconbtn{display:block}
.scroll{padding:14px}
.cards{grid-template-columns:repeat(auto-fill,minmax(140px,1fr))}
.grid2{grid-template-columns:1fr}
header{padding:10px 12px}
.hpills{display:none}
}
</style>
</head>
<body>
)RAWH1";

static const char HTML_BODY[] PROGMEM = R"RAWH2(<div id="app">
<div id="overlay"></div>
<aside id="sidebar">
<div class="brand"><span class="dot"></span><div><b>ESP32 16CH</b><small>Relay Controller</small></div></div>
<nav>
<button data-view="dashboard" class="active">Dashboard</button>
<button data-view="relays">Relay Control</button>
<button data-view="relaysettings">Relay Settings</button>
<button data-view="wifi">WiFi Station</button>
<button data-view="ap">WiFi Access Point</button>
<button data-view="mqtt">MQTT Settings</button>
<button data-view="system">System</button>
</nav>
<div class="sidefoot"><small id="sideNote">v1.0.0</small></div>
</aside>
<main>
<header>
<button id="menuBtn" class="iconbtn">&#9776;</button>
<div class="htitle" id="pageTitle">Dashboard</div>
<div class="hpills"><span class="pill" id="pillWifi">WiFi</span><span class="pill" id="pillMqtt">MQTT</span></div>
</header>
<div class="scroll">

<section class="view active" id="view-dashboard">
<h3 class="sec">Device Status</h3>
<div class="cards">
<div class="card"><div class="k">Uptime</div><div class="v" id="dUptime">-</div></div>
<div class="card"><div class="k">Free Heap</div><div class="v" id="dHeap">-</div></div>
<div class="card"><div class="k">WiFi Mode</div><div class="v" id="dMode">-</div></div>
<div class="card"><div class="k">Station IP</div><div class="v" id="dIp">-</div></div>
<div class="card"><div class="k">Signal</div><div class="v" id="dRssi">-</div></div>
<div class="card"><div class="k">MQTT</div><div class="v" id="dMqtt">-</div></div>
<div class="card"><div class="k">Active Relays</div><div class="v" id="dActive">-</div></div>
<div class="card"><div class="k">Hostname</div><div class="v" id="dHost">-</div></div>
</div>
<h3 class="sec">Relay Overview</h3>
<div class="dashgrid" id="dashGrid"></div>
</section>

<section class="view" id="view-relays">
<h3 class="sec">Manual Control</h3>
<div class="actions" style="margin-bottom:16px">
<button class="btn ok" id="allOn">All ON</button>
<button class="btn danger" id="allOff">All OFF</button>
</div>
<div class="relaygrid" id="relayGrid"></div>
<div class="hint">Double tap a relay name to edit it. Picking a GPIO that another channel already uses swaps the two channels.</div>
</section>

<section class="view" id="view-relaysettings">
<h3 class="sec">Channel Configuration</h3>
<div class="tablewrap">
<table id="pinTable">
<thead><tr><th>#</th><th>Name</th><th>GPIO</th><th>Test (logical)</th></tr></thead>
<tbody></tbody>
</table>
</div>
<div class="actions" style="margin-top:16px">
<button class="btn warn" id="resetPins">Restore Default GPIO Map</button>
</div>
<h3 class="sec">Relay Output Polarity</h3>
<div class="form">
<div class="row">
<label>Global Active Level</label>
<select class="inp" id="activeLevel">
<option value="0">Active High (ON = pin HIGH)</option>
<option value="1">Active Low (ON = pin LOW)</option>
</select>
<div class="hint">Applies to all 16 channels. Switching polarity turns all relays OFF first, then re-applies. Use for opto-isolated or transistor relay boards that energize on LOW.</div>
</div>
<div class="actions">
<button class="btn primary" id="activeSave">Apply Polarity</button>
</div>
</div>
</section>

<section class="view" id="view-wifi">
<h3 class="sec">WiFi Station</h3>
<div class="form">
<div class="row">
<label>Station Enabled</label>
<select class="inp" id="staEnabled"><option value="0">Disabled</option><option value="1">Enabled</option></select>
</div>
<div class="row">
<label>Hostname</label>
<input class="inp" id="staHost" maxlength="31" placeholder="esp32-relay">
<div class="hint">Letters, digits and hyphens only. Changing it briefly reconnects the station.</div>
</div>
<div class="row">
<label>Available Networks</label>
<button class="btn primary" id="scanBtn">Scan Networks</button>
<div class="scanlist" id="scanList"></div>
</div>
<div class="row">
<label>SSID</label>
<input class="inp" id="staSsid" maxlength="32" placeholder="Network name">
</div>
<div class="row">
<label>Password</label>
<input class="inp" id="staPass" type="password" maxlength="64" placeholder="Password" autocomplete="new-password">
</div>
<div class="actions">
<button class="btn primary" id="staSave">Save Station Settings</button>
</div>
</div>
</section>

<section class="view" id="view-ap">
<h3 class="sec">WiFi Access Point</h3>
<div class="form">
<div class="row">
<label>Access Point Enabled</label>
<select class="inp" id="apEnabled"><option value="0">Disabled</option><option value="1">Enabled</option></select>
</div>
<div class="row">
<label>AP SSID</label>
<input class="inp" id="apSsid" maxlength="32">
</div>
<div class="row">
<label>AP Password</label>
<input class="inp" id="apPass" type="password" maxlength="64" autocomplete="new-password">
<div class="hint">Leave empty for an open network, otherwise use at least 8 characters. When a password is already set, leave empty to keep it.</div>
</div>
<div class="row">
<label>Open Network</label>
<select class="inp" id="apClearPass"><option value="0">No - keep the password</option><option value="1">Yes - remove the password</option></select>
<div class="hint">Removes an existing password so the access point becomes open. Anyone nearby could then control the relays.</div>
</div>
<div class="grid2">
<div class="row"><label>Channel</label><input class="inp" id="apChannel" type="number" min="1" max="13"></div>
<div class="row"><label>Hidden</label><select class="inp" id="apHidden"><option value="0">No</option><option value="1">Yes</option></select></div>
</div>
<div class="actions">
<button class="btn primary" id="apSave">Save Access Point Settings</button>
</div>
<div class="hint">Captive portal redirects every request to http://192.168.4.1/. Maximum 4 concurrent AP clients. Changing the channel restarts the AP and may also re-associate the Station link (shared radio).</div>
</div>
</section>

<section class="view" id="view-mqtt">
<h3 class="sec">MQTT Broker</h3>
<div class="form">
<div class="row">
<label>MQTT Enabled</label>
<select class="inp" id="mqEnabled"><option value="0">Disabled</option><option value="1">Enabled</option></select>
</div>
<div class="grid2">
<div class="row"><label>Broker Host</label><input class="inp" id="mqHost" maxlength="63" placeholder="192.168.1.10"></div>
<div class="row"><label>Broker Port</label><input class="inp" id="mqPort" type="number" min="1" max="65535"></div>
</div>
<div class="grid2">
<div class="row"><label>Username</label><input class="inp" id="mqUser" maxlength="32"></div>
<div class="row"><label>Password</label><input class="inp" id="mqPass" type="password" maxlength="64" autocomplete="new-password"></div>
</div>
<div class="row"><label>Client ID</label><input class="inp" id="mqClient" maxlength="39"></div>
<div class="row"><label>Base Topic</label><input class="inp" id="mqBase" maxlength="39"></div>
<div class="grid2">
<div class="row"><label>Keep Alive Seconds</label><input class="inp" id="mqKeep" type="number" min="10" max="3600"></div>
<div class="row"><label>Retain State</label><select class="inp" id="mqRetain"><option value="0">No</option><option value="1">Yes</option></select></div>
</div>
<div class="actions">
<button class="btn primary" id="mqSave">Save MQTT Settings</button>
</div>
<div class="hint" id="mqHint">Command topics: BASE/relay/N/set with ON, OFF, TOGGLE, STATUS. Also BASE/cmd with N:ACTION or all:ACTION.</div>
</div>
</section>

<section class="view" id="view-system">
<h3 class="sec">System</h3>
<div class="cards">
<div class="card"><div class="k">Firmware</div><div class="v" id="sysFw">-</div></div>
<div class="card"><div class="k">Uptime</div><div class="v" id="sysUp">-</div></div>
<div class="card"><div class="k">Free Heap</div><div class="v" id="sysHeap">-</div></div>
<div class="card"><div class="k">Config Revision</div><div class="v" id="sysSeq">-</div></div>
</div>
<h3 class="sec">Maintenance</h3>
<div class="form">
<div class="row">
<label>Restore Relay State After Reboot</label>
<select class="inp" id="restoreState"><option value="0">Disabled</option><option value="1">Enabled</option></select>
<div class="hint">When enabled the relay state is written to flash at most once per hour to protect the storage.</div>
</div>
<div class="actions">
<button class="btn primary" id="restoreSave">Save Persistence Setting</button>
</div>
<h3 class="sec">Access Control</h3>
<div class="card">
<div class="row">
<label>API Token</label>
<input class="inp" id="apiToken" type="password" maxlength="32" autocomplete="new-password" placeholder="Leave empty to keep current token">
<div class="hint">8-32 characters (letters, digits, hyphen, underscore). When set, every API call must send it as the <b>X-Auth-Token</b> header or the <b>r16token</b> cookie, and the browser session is signed in automatically. Leave empty to keep the current token; use Factory Reset to clear it.</div>
</div>
<div class="actions">
<button class="btn primary" id="tokenSave">Save Token</button>
<button class="btn" id="tokenClear">Remove Token</button>
</div>
<div class="hint" id="tokenState">-</div>
</div>
<div class="actions" style="margin-top:22px">
<button class="btn warn" id="rebootBtn">Reboot Device</button>
<button class="btn danger" id="factoryBtn">Factory Reset</button>
</div>
<div class="hint">Hold the BOOT button (GPIO0) for 5 seconds to perform a factory reset at any time.</div>
</div>
</section>

</div>
</main>
</div>
<div class="modal" id="modal">
<div class="box">
<h4 id="modalTitle">Rename Relay</h4>
<input class="inp" id="modalInput" maxlength="23">
<div class="actions" style="margin-top:16px">
<button class="btn primary" id="modalSave">Save</button>
<button class="btn" id="modalCancel">Cancel</button>
</div>
</div>
</div>
<div class="toast" id="toast" role="status" aria-live="polite"></div>
)RAWH2";

static const char HTML_SCRIPT[] PROGMEM = R"RAWH3(<script>
(function(){
'use strict';
var $=function(s,r){return (r||document).querySelector(s);};
var $$=function(s,r){return Array.prototype.slice.call((r||document).querySelectorAll(s));};
var STATUS=null,CFG=null,ALLOWED=[],curView='dashboard',scanTimer=null,renameCh=-1,tapCh=-1,tapTime=0,formDirty=false;
var titles={dashboard:'Dashboard',relays:'Relay Control',relaysettings:'Relay Settings',wifi:'WiFi Station',ap:'WiFi Access Point',mqtt:'MQTT Settings',system:'System'};

function enc(p){var o=[];for(var k in p){if(Object.prototype.hasOwnProperty.call(p,k)){o.push(encodeURIComponent(k)+'='+encodeURIComponent(p[k]));}}return o.join('&');}
function cookieTok(){var m=document.cookie.match(/(?:^|; )r16token=([^;]*)/);return m?decodeURIComponent(m[1]):'';}
function setCookieTok(t){document.cookie='r16token='+encodeURIComponent(t)+';path=/;max-age='+(t?31536000:0)+';SameSite=Lax';}
function api(path,params){var opt={method:params?'POST':'GET',cache:'no-store'};var h={'X-Requested-With':'fetch'};var t=cookieTok();if(t){h['X-Auth-Token']=t;}if(params){h['Content-Type']='application/x-www-form-urlencoded';opt.body=enc(params);}opt.headers=h;return fetch(path,opt).then(function(r){if(r.status===401){return {ok:0,error:'unauthorized',auth:1,status:401};}return r.json();});}
function esc(s){return String(s==null?'':s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;');}
function failMsg(r,fallback){if(r&&r.auth){return 'Unauthorized: open System and enter the API token';}return (r&&r.error)||fallback;}
function toast(msg,kind){var t=$('#toast');t.textContent=msg;t.className='toast show'+(kind?' '+kind:'');clearTimeout(t._h);t._h=setTimeout(function(){t.className='toast';},2600);}
function fmtUp(sec){sec=Math.floor(sec||0);var d=Math.floor(sec/86400),h=Math.floor(sec%86400/3600),m=Math.floor(sec%3600/60),s=sec%60,o='';if(d)o+=d+'d ';if(d||h)o+=h+'h ';if(d||h||m)o+=m+'m ';o+=s+'s';return o;}
function fmtBytes(b){if(b>=1048576)return (b/1048576).toFixed(1)+' MB';if(b>=1024)return (b/1024).toFixed(1)+' KB';return b+' B';}
function refreshTokenState(){
var t=cookieTok();
var el=$('#tokenState');
if(el)el.textContent=t?('Signed in with token ending '+t.slice(-4)):'No token set - the API is open to anyone on this network';
}
function openSidebar(){$('#sidebar').classList.add('open');$('#overlay').classList.add('show');}
function closeSidebar(){$('#sidebar').classList.remove('open');$('#overlay').classList.remove('show');}

function go(v){
curView=v;
tapCh=-1;tapTime=0;formDirty=false;
clearTimeout(scanTimer);scanTimer=null;
var sl=$('#scanList');if(sl)sl.innerHTML='';
$$('#sidebar nav button').forEach(function(b){b.classList.toggle('active',b.getAttribute('data-view')===v);});
$$('.view').forEach(function(s){s.classList.toggle('active',s.id==='view-'+v);});
$('#pageTitle').textContent=titles[v]||v;
closeSidebar();
if(v!=='dashboard'&&v!=='relays'){loadConfig();}
}

function buildGrids(){
var dg=$('#dashGrid');dg.innerHTML='';
var rg=$('#relayGrid');rg.innerHTML='';
for(var i=0;i<16;i++){
var d=document.createElement('div');
d.className='relaycard';d.setAttribute('data-ch',i);
d.innerHTML='<div class="rname" data-name="'+i+'">Relay '+(i+1)+'</div><div class="rpin">GPIO -</div><div class="switch" data-sw="'+i+'" role="switch" tabindex="0" aria-checked="false" aria-label="Relay '+(i+1)+'"></div>';
dg.appendChild(d);
var r=document.createElement('div');
r.className='relaycard';r.setAttribute('data-ch',i);
r.innerHTML='<div class="rhead"><span class="rnum">'+(i+1)+'</span><span class="rname" data-name="'+i+'">Relay '+(i+1)+'</span></div>'
+'<div class="rpin">GPIO -</div>'
+'<div class="rbtns"><button class="btn ok" data-on="'+i+'">ON</button><button class="btn" data-off="'+i+'">OFF</button></div>'
+'<div class="rstate">OFF</div>';
rg.appendChild(r);
}
}

function updateRelays(){
if(!STATUS)return;
var rs=STATUS.relays,active=0;
for(var a=0;a<rs.length;a++){if(rs[a]&&rs[a].s)active++;}
$$('[data-ch]').forEach(function(card){
var i=parseInt(card.getAttribute('data-ch'),10),r=rs[i];
if(!r)return;
card.querySelectorAll('[data-name]').forEach(function(n){n.textContent=r.n;});
var pn=card.querySelector('.rpin');if(pn)pn.textContent='GPIO '+r.p;
var sw=card.querySelector('.switch');if(sw){sw.classList.toggle('on',!!r.s);sw.setAttribute('aria-checked',r.s?'true':'false');}
var st=card.querySelector('.rstate');if(st){st.textContent=r.s?'ON':'OFF';st.className='rstate '+(r.s?'on':'');}
card.classList.toggle('active',!!r.s);
});
$('#dActive').textContent=active+' / 16';
}

function updateStatus(){
api('/api/status').then(function(s){
STATUS=s;
$('#dUptime').textContent=fmtUp(s.uptime);
$('#dHeap').textContent=fmtBytes(s.heap);
$('#dMode').textContent=s.modeText;
$('#dIp').textContent=s.ip||'-';
$('#dRssi').textContent=(s.rssi===0||s.rssi===255)?'-':(s.rssi+' dBm');
$('#dMqtt').textContent=s.mqtt?'Connected':'Disconnected';
$('#dHost').textContent=s.hostname;
$('#sysFw').textContent=s.fw;
$('#sysUp').textContent=fmtUp(s.uptime);
$('#sysHeap').textContent=fmtBytes(s.heap);
$('#sysSeq').textContent=String(s.seq);
var pw=$('#pillWifi');
if(s.wifi===3){pw.textContent='WiFi '+(s.ssid||'');pw.className='pill ok';}
else if(s.mode===2||s.mode===3){pw.textContent='AP Mode';pw.className='pill warn';}
else{pw.textContent='WiFi Down';pw.className='pill bad';}
var pm=$('#pillMqtt');
if(s.mqtt){pm.textContent='MQTT Online';pm.className='pill ok';}
else if(s.mqttEnabled){pm.textContent='MQTT Offline';pm.className='pill bad';}
else{pm.textContent='MQTT Off';pm.className='pill';}
updateRelays();
if(!CFG){loadConfig();}else if(CFG.seq!==s.seq&&!formDirty){loadConfig();}
}).catch(function(){});
}

function loadConfig(){
api('/api/config').then(function(c){
CFG=c;
ALLOWED=c.allowed||[];
fillForms();
buildPinTable();
}).catch(function(){});
}

function fillForms(){
if(!CFG)return;
formDirty=false;
$('#staEnabled').value=String(CFG.sta.enabled);
$('#staHost').value=CFG.hostname;
$('#staSsid').value=CFG.sta.ssid;
$('#staPass').value=CFG.sta.pass;
$('#staPass').placeholder=(CFG.sta.pass==='')?'Password':'Leave empty to keep current password';
$('#apEnabled').value=String(CFG.ap.enabled);
$('#apSsid').value=CFG.ap.ssid;
$('#apPass').value=CFG.ap.pass;
$('#apPass').placeholder=(CFG.ap.locked?'Leave empty to keep current password':'Leave empty for open network, otherwise 8+ chars');
$('#apEnabled').disabled=false;
$('#apClearPass').value='0';
$('#apChannel').value=String(CFG.ap.channel);
$('#apHidden').value=String(CFG.ap.hidden);
$('#mqEnabled').value=String(CFG.mqtt.enabled);
$('#mqHost').value=CFG.mqtt.host;
$('#mqPort').value=String(CFG.mqtt.port);
$('#mqUser').value=CFG.mqtt.user;
$('#mqPass').value=CFG.mqtt.pass;
$('#mqPass').placeholder=(CFG.mqtt.pass==='')?'Password':'Leave empty to keep current password';
$('#mqClient').value=CFG.mqtt.client;
$('#mqBase').value=CFG.mqtt.base;
$('#mqKeep').value=String(CFG.mqtt.keepalive);
$('#mqRetain').value=String(CFG.mqtt.retain);
$('#restoreState').value=String(CFG.restore);
$('#activeLevel').value=String(CFG.activeLow||0);
$('#sideNote').textContent='v'+CFG.fw;
if($('#tokenState'))refreshTokenState();
}

function buildPinTable(){
if(!CFG)return;
var tb=$('#pinTable tbody');tb.innerHTML='';
for(var i=0;i<16;i++){
var tr=document.createElement('tr');
var opts='';
for(var k=0;k<ALLOWED.length;k++){
opts+='<option value="'+ALLOWED[k]+'"'+(ALLOWED[k]===CFG.relays[i].p?' selected':'')+'>GPIO '+ALLOWED[k]+'</option>';
}
tr.innerHTML='<td>'+(i+1)+'</td>'
+'<td><input class="inp" data-name-in="'+i+'" maxlength="23" value="'+esc(CFG.relays[i].n)+'"></td>'
+'<td><select class="inp" data-pin-sel="'+i+'">'+opts+'</select></td>'
+'<td class="act"><button class="btn sm ok" data-high="'+i+'">ON</button><button class="btn sm" data-low="'+i+'">OFF</button></td>';
tb.appendChild(tr);
}
}

function renameRelay(ch){
renameCh=ch;
$('#modalTitle').textContent='Rename Relay '+(ch+1);
$('#modalInput').value=STATUS?STATUS.relays[ch].n:'';
$('#modal').classList.add('show');
setTimeout(function(){$('#modalInput').focus();$('#modalInput').select();},60);
}

function nameTap(ch){
var now=Date.now();
if(tapCh===ch&&(now-tapTime)<420){tapCh=-1;renameRelay(ch);}
else{tapCh=ch;tapTime=now;}
}

function switchToggle(ch){
var el=$('[data-sw="'+ch+'"]');
if(!el)return;
var on=!el.classList.contains('on');
setCardVisual(ch,on);
api('/api/relay/set',{ch:ch,on:on?1:0}).then(function(r){
if(!r||!r.ok){updateStatus();toast('Relay command failed','err');}
}).catch(function(){updateStatus();toast('Relay command failed','err');});
}

function levelTest(ch,on){
relayCommand(ch,on);
}

function setCardVisual(ch,on){
$$('[data-ch="'+ch+'"]').forEach(function(card){
var sw=card.querySelector('.switch');if(sw){sw.classList.toggle('on',!!on);sw.setAttribute('aria-checked',on?'true':'false');}
var st=card.querySelector('.rstate');if(st){st.textContent=on?'ON':'OFF';st.className='rstate '+(on?'on':'');}
card.classList.toggle('active',!!on);
});
}

function relayCommand(ch,on){
setCardVisual(ch,on);
api('/api/relay/set',{ch:ch,on:on?1:0}).then(function(r){
if(r&&r.ok){updateStatus();}else{updateStatus();toast('Relay command failed','err');}
}).catch(function(){updateStatus();toast('Relay command failed','err');});
}

function bindEvents(){
document.addEventListener('click',function(e){
var nav=e.target.closest('#sidebar nav button');
if(nav){go(nav.getAttribute('data-view'));return;}
var sw=e.target.closest('[data-sw]');
if(sw){switchToggle(parseInt(sw.getAttribute('data-sw'),10));return;}
var onBtn=e.target.closest('[data-on]');
if(onBtn){relayCommand(parseInt(onBtn.getAttribute('data-on'),10),true);return;}
var offBtn=e.target.closest('[data-off]');
if(offBtn){relayCommand(parseInt(offBtn.getAttribute('data-off'),10),false);return;}
var hi=e.target.closest('[data-high]');
if(hi){levelTest(parseInt(hi.getAttribute('data-high'),10),true);return;}
var lo=e.target.closest('[data-low]');
if(lo){levelTest(parseInt(lo.getAttribute('data-low'),10),false);return;}
var nm=e.target.closest('#relayGrid [data-name]');
if(nm){nameTap(parseInt(nm.getAttribute('data-name'),10));return;}
if(e.target.id==='overlay'||e.target.id==='menuBtn'){if(e.target.id==='menuBtn')openSidebar();else closeSidebar();}
});
document.addEventListener('keydown',function(e){
var sw=e.target&&e.target.closest?e.target.closest('[data-sw]'):null;
if(sw&&(e.key==='Enter'||e.key===' '||e.key==='Spacebar')){
e.preventDefault();
switchToggle(parseInt(sw.getAttribute('data-sw'),10));
return;
}
if(e.key==='Escape'){
if($('#modal').classList.contains('show')){$('#modal').classList.remove('show');return;}
if($('#sidebar').classList.contains('open'))closeSidebar();
}
});

$('#overlay').addEventListener('click',closeSidebar);
$('#menuBtn').addEventListener('click',openSidebar);

function bulkRelay(on){
var b=on?$('#allOn'):$('#allOff');
if(b.disabled)return;
b.disabled=true;
setTimeout(function(){b.disabled=false;},400);
for(var i=0;i<16;i++)setCardVisual(i,on);
api('/api/relay/all',{on:on?1:0}).then(function(r){
if(r&&r.ok){toast(on?'All relays ON':'All relays OFF','ok');}
else{updateStatus();toast(failMsg(r,'Bulk command failed'),'err');}
}).catch(function(){updateStatus();toast('Bulk command failed','err');});
}

$('#allOn').addEventListener('click',function(){bulkRelay(true);});
$('#allOff').addEventListener('click',function(){bulkRelay(false);});

$('#pinTable').addEventListener('change',function(e){
var sel=e.target.closest('[data-pin-sel]');
if(sel){
var ch=parseInt(sel.getAttribute('data-pin-sel'),10);
var pin=parseInt(sel.value,10);
api('/api/relay/pin',{ch:ch,pin:pin}).then(function(r){
if(r.ok){toast('GPIO '+pin+' assigned to relay '+(ch+1),'ok');loadConfig();}
else{toast(failMsg(r,'Assignment failed'),'err');loadConfig();}
});
return;
}
var nin=e.target.closest('[data-name-in]');
if(nin){
var c=parseInt(nin.getAttribute('data-name-in'),10);
var v=nin.value.trim()||('Relay '+(c+1));
api('/api/relay/name',{ch:c,name:v}).then(function(r){
if(r.ok){toast('Name saved','ok');loadConfig();}else{toast(r.error||'Save failed','err');}
});
}
});

$('#resetPins').addEventListener('click',function(){
if(!confirm('Restore the default GPIO map for all channels?'))return;
api('/api/relay/pin/default',{}).then(function(r){
if(r.ok){toast('Default GPIO map restored','ok');loadConfig();}else{toast(r.error||'Failed','err');}
});
});

$('#activeSave').addEventListener('click',function(){
if(!confirm('All relays will be turned OFF, then the new polarity applied. Continue?'))return;
api('/api/relay/level',{activelow:$('#activeLevel').value})
.then(function(r){if(r.ok){toast('Polarity applied','ok');loadConfig();updateStatus();}else{toast(failMsg(r,'Failed'),'err');loadConfig();}})
.catch(function(){toast('Failed','err');loadConfig();});
});

$('#scanBtn').addEventListener('click',function(){
$('#scanList').innerHTML='<div class="hint">Scanning networks...</div>';
api('/api/wifi/scan/start').then(function(){pollScan();}).catch(function(){$('#scanList').innerHTML='<div class="hint">Scan failed.</div>';});
});

function pollScan(){
clearTimeout(scanTimer);
api('/api/wifi/scan/result').then(function(r){
if(r.state===-1){scanTimer=setTimeout(pollScan,700);return;}
if(r.state<0){$('#scanList').innerHTML='<div class="hint">No networks found.</div>';return;}
var html='';
r.nets.forEach(function(n){
if(!n.s)return;
html+='<div class="scanitem" data-ssid="'+esc(n.s)+'"><span class="si-name">'+esc(n.s)+'</span><span class="si-meta">'+n.r+' dBm'+(n.e?' &middot; secured':'')+'</span></div>';
});
$('#scanList').innerHTML=html||'<div class="hint">No networks found.</div>';
}).catch(function(){$('#scanList').innerHTML='<div class="hint">Scan failed.</div>';});
}

$('#scanList').addEventListener('click',function(e){
var it=e.target.closest('.scanitem');
if(it){$('#staSsid').value=it.getAttribute('data-ssid');$('#staPass').value='';$('#staPass').focus();}
});

$('#staSave').addEventListener('click',function(){
api('/api/wifi/sta',{enabled:$('#staEnabled').value,ssid:$('#staSsid').value,pass:$('#staPass').value,hostname:$('#staHost').value})
.then(function(r){if(r.ok){toast('Station settings saved','ok');formDirty=false;loadConfig();updateStatus();}else{toast(r.error||'Save failed','err');}})
.catch(function(){toast('Save failed','err');});
});

$('#apSave').addEventListener('click',function(){
var newEn=parseInt($('#apEnabled').value,10);
var newCh=parseInt($('#apChannel').value,10);
if(CFG&&CFG.ap.enabled===1&&newEn===0){
if(!confirm('Disabling the access point will drop your current AP connection. Make sure the Station is connected and reachable before continuing. Continue?'))return;
}
if(CFG&&CFG.ap.channel!==newCh){
if(!confirm('Changing the AP channel restarts the access point. In AP+Station mode the shared radio also re-associates the Station link, so both connections may briefly drop. Continue?'))return;
}
api('/api/wifi/ap',{enabled:$('#apEnabled').value,ssid:$('#apSsid').value,pass:$('#apPass').value,channel:$('#apChannel').value,hidden:$('#apHidden').value,clearpass:$('#apClearPass').value})
.then(function(r){if(r.ok){toast('Access point settings saved','ok');formDirty=false;loadConfig();updateStatus();}else{toast(r.error||'Save failed','err');}})
.catch(function(){toast('Save failed','err');});
});

$('#mqSave').addEventListener('click',function(){
api('/api/mqtt',{enabled:$('#mqEnabled').value,host:$('#mqHost').value,port:$('#mqPort').value,user:$('#mqUser').value,pass:$('#mqPass').value,client:$('#mqClient').value,base:$('#mqBase').value,keepalive:$('#mqKeep').value,retain:$('#mqRetain').value})
.then(function(r){if(r.ok){toast('MQTT settings saved','ok');formDirty=false;loadConfig();updateStatus();}else{toast(r.error||'Save failed','err');}})
.catch(function(){toast('Save failed','err');});
});

$('#restoreSave').addEventListener('click',function(){
api('/api/system/persist',{restore:$('#restoreState').value})
.then(function(r){if(r.ok){toast('Persistence setting saved','ok');formDirty=false;loadConfig();updateStatus();}else{toast(r.error||'Save failed','err');}})
.catch(function(){toast('Save failed','err');});
});

$('#tokenSave').addEventListener('click',function(){
var v=$('#apiToken').value.trim();
if(v!==''&&(v.length<8||v.length>32)){toast('Token must be 8 to 32 characters','err');return;}
if(v===''){toast('Enter a new token, or use Remove Token','err');return;}
api('/api/system/token',{token:v}).then(function(r){
if(r&&r.ok){setCookieTok(v);$('#apiToken').value='';refreshTokenState();toast('Token saved and this browser signed in','ok');updateStatus();}
else{toast(failMsg(r,'Save failed'),'err');}
}).catch(function(){toast('Save failed','err');});
});
$('#tokenClear').addEventListener('click',function(){
if(!confirm('Remove the API token? The API will be open to any client on the network.'))return;
api('/api/system/token',{token:''}).then(function(r){
if(r&&r.ok){setCookieTok('');refreshTokenState();toast('Token removed','ok');}
else{toast(failMsg(r,'Failed'),'err');}
}).catch(function(){toast('Failed','err');});
});
$('#rebootBtn').addEventListener('click',function(){
if(!confirm('Reboot the device now?'))return;
api('/api/system/reboot',{}).then(function(){toast('Rebooting','ok');});
});

$('#factoryBtn').addEventListener('click',function(){
if(!confirm('Factory reset erases all settings. Continue?'))return;
if(!confirm('Confirm factory reset?'))return;
api('/api/system/factory',{}).then(function(){toast('Factory reset in progress','ok');});
});

$$('.view .inp').forEach(function(el){
el.addEventListener('input',function(){formDirty=true;});
el.addEventListener('change',function(){formDirty=true;});
});

$('#modalCancel').addEventListener('click',function(){$('#modal').classList.remove('show');});
$('#modalSave').addEventListener('click',function(){
if(renameCh<0){$('#modal').classList.remove('show');return;}
var v=$('#modalInput').value.trim()||('Relay '+(renameCh+1));
api('/api/relay/name',{ch:renameCh,name:v}).then(function(r){
$('#modal').classList.remove('show');
if(r.ok){toast('Name saved','ok');loadConfig();}else{toast(r.error||'Save failed','err');}
});
});
$('#modalInput').addEventListener('keydown',function(e){if(e.key==='Enter')$('#modalSave').click();});

document.addEventListener('visibilitychange',function(){
if(document.hidden){clearTimeout(scanTimer);}
else{updateStatus();}
});
}

buildGrids();
bindEvents();
updateStatus();
setInterval(function(){if(!document.hidden)updateStatus();},2500);
})();
</script>
</body>
</html>)RAWH3";

// ======================================================
// SECTION: Web Request Handler Forward Declarations
// ======================================================

static void handleRoot();
static void handleCaptiveProbe();
static void handleNotFound();
static void handleApiStatus();
static void handleApiConfig();
static void handleApiRelaySet();
static void handleApiRelayAll();
static void handleApiRelayName();
static void handleApiRelayPin();
static void handleApiRelayPinDefault();
static void handleApiRelayLevel();
static void handleApiWifiScanStart();
static void handleApiWifiScanResult();
static void handleApiWifiSta();
static void handleApiWifiAp();
static void handleApiMqtt();
static void handleApiPersist();
static void handleApiSystemToken();
static void handleApiReboot();
static void handleApiFactory();

// ======================================================
// SECTION: Web Server Route Registration
// ======================================================

static void registerRoutes() {
  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/index.html", HTTP_GET, handleRoot);

  g_server.on("/api/status", HTTP_GET, handleApiStatus);
  g_server.on("/api/config", HTTP_GET, handleApiConfig);

  g_server.on("/api/relay/set", HTTP_POST, handleApiRelaySet);
  g_server.on("/api/relay/all", HTTP_POST, handleApiRelayAll);
  g_server.on("/api/relay/name", HTTP_POST, handleApiRelayName);
  g_server.on("/api/relay/pin", HTTP_POST, handleApiRelayPin);
  g_server.on("/api/relay/pin/default", HTTP_POST, handleApiRelayPinDefault);
  g_server.on("/api/relay/level", HTTP_POST, handleApiRelayLevel);

  g_server.on("/api/wifi/scan/start", HTTP_GET, handleApiWifiScanStart);
  g_server.on("/api/wifi/scan/result", HTTP_GET, handleApiWifiScanResult);
  g_server.on("/api/wifi/sta", HTTP_POST, handleApiWifiSta);
  g_server.on("/api/wifi/ap", HTTP_POST, handleApiWifiAp);

  g_server.on("/api/mqtt", HTTP_POST, handleApiMqtt);
  g_server.on("/api/system/persist", HTTP_POST, handleApiPersist);
  g_server.on("/api/system/token", HTTP_POST, handleApiSystemToken);
  g_server.on("/api/system/reboot", HTTP_POST, handleApiReboot);
  g_server.on("/api/system/factory", HTTP_POST, handleApiFactory);

  g_server.on("/generate_204", HTTP_GET, handleCaptiveProbe);
  g_server.on("/gen_204", HTTP_GET, handleCaptiveProbe);
  g_server.on("/hotspot-detect.html", HTTP_GET, handleCaptiveProbe);
  g_server.on("/library/test/success.html", HTTP_GET, handleCaptiveProbe);
  g_server.on("/connecttest.txt", HTTP_GET, handleCaptiveProbe);
  g_server.on("/ncsi.txt", HTTP_GET, handleCaptiveProbe);
  g_server.on("/redirect", HTTP_GET, handleCaptiveProbe);
  g_server.on("/success.txt", HTTP_GET, handleCaptiveProbe);
  g_server.on("/canonical.html", HTTP_GET, handleCaptiveProbe);

  g_server.onNotFound(handleNotFound);
  static const char* headerKeys[] = {"X-Auth-Token", "Cookie", "X-Requested-With"};
  g_server.collectHeaders(headerKeys, sizeof(headerKeys) / sizeof(headerKeys[0]));
  g_server.begin();
}

// ======================================================
// SECTION: Boot Button Factory Reset Watchdog
// ======================================================

static void buttonLoop(uint64_t now) {
  bool pressed = (digitalRead(BOOT_BUTTON_PIN) == LOW);
  if (pressed) {
    if (!g_bootHeld) {
      g_bootHeld = true;
      g_bootPressAt = now;
      g_bootTriggered = false;
    } else if (!g_bootTriggered && (now - g_bootPressAt) >= BOOT_HOLD_MS) {
      g_bootTriggered = true;
      g_factoryPending = true;
    }
  } else {
    if (g_bootTriggered && !g_rebootPending) {
      g_rebootPending = true;
      g_rebootAt = now;
    }
    g_bootHeld = false;
    g_bootTriggered = false;
  }
}

// ======================================================
// SECTION: Deferred Configuration And State Persistence
// ======================================================

static void persistenceLoop(uint64_t now) {
  if (g_cfgDirty && (now - g_cfgDirtyAt) >= 3000ULL && (now - g_cfgLastSave) >= 5000ULL) {
    saveConfigNow();
    return;
  }
  if (g_stateDirty && !g_cfgDirty && g_cfg.restoreState != 0) {
    if ((now - g_stateDirtyAt) >= 3600000ULL && (now - g_cfgLastSave) >= 3600000ULL) {
      for (uint8_t i = 0; i < RELAY_COUNT; i++) {
        g_cfg.states[i] = g_relayOn[i] ? 1 : 0;
      }
      saveConfigNow();
    }
  }
}

// ======================================================
// SECTION: Factory Reset Execution
// ======================================================

static void executeFactoryReset() {
  mqttPublishAvailability("offline");
  mqttReset();
  if (g_prefs.begin(NVS_NAMESPACE, false)) {
    g_prefs.clear();
    g_prefs.end();
  }
  setDefaults();
  g_cfgSeq = 0;
  saveConfigNow();
  ESP.restart();
}

// ======================================================
// SECTION: Setup Entry Point
// ======================================================

void setup() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);

  loadConfig();
  g_cfgSeq = g_cfg.seq;
  loadApiToken();

  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);

  relayInitAll();

  applyNetworkConfig();

  registerRoutes();

  g_mqttState = MQTT_ST_DISABLED;
  g_cfgLastSave = millis64();
}

// ======================================================
// SECTION: Web Request Handlers
// ======================================================

static void handleRoot() {
  g_server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  g_server.send(200, "text/html", "");
  g_server.sendContent_P(HTML_HEAD);
  g_server.sendContent_P(HTML_BODY);
  g_server.sendContent_P(HTML_SCRIPT);
  g_server.sendContent("");
}

static void handleCaptiveProbe() {
  g_server.sendHeader("Location", "http://192.168.4.1/", true);
  g_server.sendHeader("Cache-Control", "no-store", true);
  g_server.send(302, "text/plain", "");
}

static bool clientOnApSubnet() {
  IPAddress ap = WiFi.softAPIP();
  IPAddress apNet(ap[0], ap[1], ap[2], 0);
  IPAddress mask(255, 255, 255, 0);
  IPAddress rip = g_server.client().remoteIP();
  return ((uint32_t)rip & (uint32_t)mask) == ((uint32_t)apNet & (uint32_t)mask) && (uint32_t)rip != 0;
}

static void handleNotFound() {
  uint8_t mode = (uint8_t)WiFi.getMode();
  if ((mode == WIFI_AP || mode == WIFI_AP_STA) && clientOnApSubnet()) {
    handleCaptiveProbe();
    return;
  }
  g_server.send(404, "text/plain", "Not Found");
}

static void handleApiStatus() {
  if (!getGuardOk()) return;
  jsonReset();
  char ssidEsc[80];
  char hostEsc[80];
  jsonEscape(WiFi.SSID().c_str(), ssidEsc, sizeof(ssidEsc));
  jsonEscape(g_cfg.hostname, hostEsc, sizeof(hostEsc));

  const char* modeText = "Off";
  switch (WiFi.getMode()) {
    case WIFI_STA: modeText = "Station"; break;
    case WIFI_AP: modeText = "Access Point"; break;
    case WIFI_AP_STA: modeText = "Access Point + Station"; break;
    default: modeText = "Off"; break;
  }

  char ipStr[20] = "-";
  if (WiFi.status() == WL_CONNECTED) {
    snprintf(ipStr, sizeof(ipStr), "%s", WiFi.localIP().toString().c_str());
  }

  jsonAdd("{\"fw\":\"%s\",\"uptime\":%llu,\"heap\":%u,\"minheap\":%u,\"seq\":%u,",
          FW_VERSION,
          (unsigned long long)(millis64() / 1000ULL),
          (unsigned)ESP.getFreeHeap(),
          (unsigned)ESP.getMinFreeHeap(),
          (unsigned)g_cfg.seq);
  jsonAdd("\"mode\":%u,\"modeText\":\"%s\",\"wifi\":%u,\"ip\":\"%s\",\"rssi\":%d,\"ssid\":\"%s\",",
          (unsigned)WiFi.getMode(), modeText, (unsigned)WiFi.status(), ipStr,
          (int)WiFi.RSSI(), ssidEsc);
  jsonAdd("\"hostname\":\"%s\",\"mqtt\":%u,\"mqttEnabled\":%u,\"events\":%llu,\"relays\":[",
          hostEsc,
          (unsigned)((g_mqttState == MQTT_ST_READY) ? 1 : 0),
          (unsigned)g_cfg.mqttEnabled,
          (unsigned long long)g_eventCounter);

  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    char nameEsc[80];
    jsonEscape(g_cfg.names[i], nameEsc, sizeof(nameEsc));
    jsonAdd("%s{\"n\":\"%s\",\"p\":%u,\"s\":%u,\"c\":%llu}",
            (i == 0) ? "" : ",",
            nameEsc,
            (unsigned)g_cfg.pins[i],
            (unsigned)(g_relayOn[i] ? 1 : 0),
            (unsigned long long)g_relayChanges[i]);
  }
  jsonAdd("]}");
  g_server.send(200, "application/json", g_json);
}

static void handleApiConfig() {
  if (!getGuardOk()) return;
  jsonReset();
  char hostEsc[80];
  char ssidEsc[80];
  char apSsidEsc[80];
  char mqHostEsc[160];
  char mqUserEsc[80];
  char mqClientEsc[96];
  char mqBaseEsc[96];

  jsonEscape(g_cfg.hostname, hostEsc, sizeof(hostEsc));
  jsonEscape(g_cfg.staSsid, ssidEsc, sizeof(ssidEsc));
  jsonEscape(g_cfg.apSsid, apSsidEsc, sizeof(apSsidEsc));
  jsonEscape(g_cfg.mqttHost, mqHostEsc, sizeof(mqHostEsc));
  jsonEscape(g_cfg.mqttUser, mqUserEsc, sizeof(mqUserEsc));
  jsonEscape(g_cfg.mqttClientId, mqClientEsc, sizeof(mqClientEsc));
  jsonEscape(g_cfg.mqttBase, mqBaseEsc, sizeof(mqBaseEsc));

  char apIpStr[20];
  snprintf(apIpStr, sizeof(apIpStr), "%s", WiFi.softAPIP().toString().c_str());

  jsonAdd("{\"ok\":1,\"fw\":\"%s\",\"seq\":%u,\"hostname\":\"%s\",\"restore\":%u,",
          FW_VERSION, (unsigned)g_cfg.seq, hostEsc, (unsigned)g_cfg.restoreState);
  jsonAdd("\"activeLow\":%u,", (unsigned)g_cfg.activeLow);
  jsonAdd("\"sta\":{\"enabled\":%u,\"ssid\":\"%s\",\"pass\":\"\"},",
          (unsigned)g_cfg.staEnabled, ssidEsc);
  jsonAdd("\"ap\":{\"enabled\":%u,\"ssid\":\"%s\",\"pass\":\"\",\"locked\":%u,\"channel\":%u,\"hidden\":%u,\"ip\":\"%s\"},",
          (unsigned)g_cfg.apEnabled, apSsidEsc,
          (unsigned)(g_cfg.apPass[0] != 0 ? 1 : 0),
          (unsigned)g_cfg.apChannel, (unsigned)g_cfg.apHidden, apIpStr);
  jsonAdd("\"mqtt\":{\"enabled\":%u,\"host\":\"%s\",\"port\":%u,\"user\":\"%s\",\"pass\":\"\",\"client\":\"%s\",\"base\":\"%s\",\"keepalive\":%u,\"retain\":%u},",
          (unsigned)g_cfg.mqttEnabled, mqHostEsc, (unsigned)g_cfg.mqttPort,
          mqUserEsc, mqClientEsc, mqBaseEsc,
          (unsigned)g_cfg.mqttKeepAlive, (unsigned)g_cfg.mqttRetain);

  jsonAdd("\"allowed\":[");
  for (uint8_t i = 0; i < kAllowedPinCount; i++) {
    jsonAdd("%s%u", (i == 0) ? "" : ",", (unsigned)kAllowedPins[i]);
  }
  jsonAdd("],\"relays\":[");
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    char nameEsc[80];
    jsonEscape(g_cfg.names[i], nameEsc, sizeof(nameEsc));
    jsonAdd("%s{\"n\":\"%s\",\"p\":%u}", (i == 0) ? "" : ",", nameEsc, (unsigned)g_cfg.pins[i]);
  }
  jsonAdd("]}");
  g_server.send(200, "application/json", g_json);
}

static void handleApiRelaySet() {
  if (!csrfOk()) return; 
  int ch = 0;
  if (!argUInt("ch", 0, RELAY_COUNT - 1, &ch)) {
    sendJsonError("invalid channel");
    return;
  }
  int on = g_server.arg("on").toInt();
  bool changed = relaySet((uint8_t)ch, on != 0);
  char buf[48];
  snprintf(buf, sizeof(buf), "{\"ok\":1,\"changed\":%u}", (unsigned)(changed ? 1 : 0));
  g_server.send(200, "application/json", buf);
}

static void handleApiRelayAll() {
  if (!csrfOk()) return;   
  int on = g_server.arg("on").toInt();
  uint8_t changed = relaySetAll(on != 0);
  char buf[48];
  snprintf(buf, sizeof(buf), "{\"ok\":1,\"changed\":%u}", (unsigned)changed);
  g_server.send(200, "application/json", buf);
}

static void handleApiRelayName() {
  if (!csrfOk()) return;   
  int ch = 0;
  if (!argUInt("ch", 0, RELAY_COUNT - 1, &ch)) {
    sendJsonError("invalid channel");
    return;
  }
  char tmp[RELAY_NAME_LEN];
  copyStr(tmp, g_server.arg("name").c_str(), sizeof(tmp));
  for (size_t i = 0; tmp[i] != 0; i++) {
    if ((uint8_t)tmp[i] < 0x20) tmp[i] = ' ';
  }
  if (tmp[0] == 0) {
    snprintf(tmp, sizeof(tmp), "Relay %d", ch + 1);
  }
  copyStr(g_cfg.names[ch], tmp, RELAY_NAME_LEN);
  markConfigDirty();
  mqttPublishName((uint8_t)ch);
  sendJsonOk();
}

static void handleApiRelayPin() {
  if (!csrfOk()) return;   
  int ch = 0;
  if (!argUInt("ch", 0, RELAY_COUNT - 1, &ch)) {
    sendJsonError("invalid channel");
    return;
  }
  int pin = 0;
  {
    String ps = g_server.arg("pin");
    const char* p = ps.c_str();
    bool digits = (p != NULL && *p != 0);
    for (const char* q = p; digits && *q; q++) if (*q < '0' || *q > '9') digits = false;
    pin = digits ? atoi(p) : -1;
  }
  if (pin < 0 || pin > 255) {
    sendJsonError("invalid gpio");
    return;
  }
  uint8_t np = (uint8_t)pin;
  if (!pinAllowed(np)) {
    sendJsonError("gpio not allowed");
    return;
  }
  if (np == BOOT_BUTTON_PIN) {
    sendJsonError("gpio reserved for boot button");
    return;
  }
  uint8_t oldPin = g_cfg.pins[ch];
  if (oldPin == np) {
    sendJsonOk();
    return;
  }
  int other = -1;
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    if (i != (uint8_t)ch && g_cfg.pins[i] == np) { other = (int)i; break; }
  }
  if (other >= 0) {
    digitalWrite(oldPin, relayLevelOff());
    digitalWrite(np, relayLevelOff());
    pinMode(oldPin, INPUT);
    pinMode(np, INPUT);
    g_cfg.pins[ch] = np;
    g_cfg.pins[other] = oldPin;
    relayApplyPin((uint8_t)ch);
    relayApplyPin((uint8_t)other);
    markConfigDirty();
    mqttPublishState((uint8_t)ch);
    mqttPublishState((uint8_t)other);
    sendJsonOk();
    return;
  }
  digitalWrite(oldPin, relayLevelOff());
  pinMode(oldPin, INPUT);
  g_cfg.pins[ch] = np;
  relayApplyPin((uint8_t)ch);
  markConfigDirty();
  mqttPublishState((uint8_t)ch);
  sendJsonOk();
}

static void handleApiRelayPinDefault() {
  if (!csrfOk()) return; 
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    bool isDefault = false;
    for (uint8_t k = 0; k < RELAY_COUNT; k++) {
      if (g_cfg.pins[i] == kDefaultPins[k]) { isDefault = true; break; }
    }
    if (!isDefault) {
      digitalWrite(g_cfg.pins[i], relayLevelOff());
      pinMode(g_cfg.pins[i], INPUT);
    }
  }
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    g_cfg.pins[i] = kDefaultPins[i];
    relayApplyPin(i);
  }
  markConfigDirty();
  for (uint8_t i = 0; i < RELAY_COUNT; i++) mqttPublishState(i);
  sendJsonOk();
}

static void handleApiRelayLevel() {
  if (!csrfOk()) return;   
  uint8_t newVal = (g_server.arg("activelow").toInt() != 0) ? 1 : 0;
  if (g_cfg.activeLow == newVal) { sendJsonOk(); return; }

  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    g_relayOn[i] = false;
    g_cfg.states[i] = 0;
    digitalWrite(g_cfg.pins[i], relayLevelOff());
    g_relayChanges[i]++;
    g_relayLastMs[i] = millis64();
  }
  g_eventCounter += RELAY_COUNT;

  g_cfg.activeLow = newVal;

  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    relayApplyPin(i);
    mqttPublishState(i);
  }

  markConfigDirty();
  if (!saveConfigNow()) { sendJsonError("storage write failed"); return; }
  sendJsonOk();
}

static void handleApiWifiScanStart() {
  if (!getGuardOk()) return;      
  int16_t r = WiFi.scanComplete();
  if (r == WIFI_SCAN_RUNNING) {
    sendJsonOk();
    return;
  }
  WiFi.scanDelete();
  WiFi.scanNetworks(true, false, false, 100, 0);
  sendJsonOk();
}

static void handleApiWifiScanResult() {
  if (!getGuardOk()) return;
  int16_t n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) {
    g_server.send(200, "application/json", "{\"state\":-1,\"nets\":[]}");
    return;
  }
  if (n == WIFI_SCAN_FAILED || n < 0) {
    g_server.send(200, "application/json", "{\"state\":-2,\"nets\":[]}");
    return;
  }

  jsonReset();
  jsonAdd("{\"state\":%d,\"nets\":[", (int)n);
  int emitted = 0;
  for (int16_t i = 0; i < n; i++) {
    char ssidEsc[100];
    jsonEscape(WiFi.SSID((uint8_t)i).c_str(), ssidEsc, sizeof(ssidEsc));
    char item[160];
    int need = snprintf(item, sizeof(item), "%s{\"s\":\"%s\",\"r\":%d,\"e\":%d}",
                        (emitted == 0) ? "" : ",",
                        ssidEsc,
                        (int)WiFi.RSSI((uint8_t)i),
                        (int)WiFi.encryptionType((uint8_t)i));
    if (need < 0) continue;
    if (g_jsonLen + need + 4 >= (int)sizeof(g_json)) break;
    jsonAdd("%s", item);
    emitted++;
  }
  jsonAdd("],\"shown\":%d}", emitted);
  WiFi.scanDelete();
  g_server.send(200, "application/json", g_json);
}

static void handleApiWifiSta() {
  if (!csrfOk()) return;   
  char ssid[33];
  char pass[65];
  char host[32];
  copyStr(ssid, g_server.arg("ssid").c_str(), sizeof(ssid));
  copyStr(pass, g_server.arg("pass").c_str(), sizeof(pass));
  copyStr(host, g_server.arg("hostname").c_str(), sizeof(host));
  int enabled = g_server.arg("enabled").toInt();

  if (host[0] == 0) {
    copyStr(host, g_cfg.hostname, sizeof(host));   
  }
  for (size_t i = 0; host[i] != 0; i++) {
    char c = host[i];
    bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '-';
    if (!ok) {
      sendJsonError("hostname allows letters digits and hyphen only");
      return;
    }
  }
  if (enabled != 0 && ssid[0] == 0) {
    sendJsonError("ssid required when station is enabled");
    return;
  }
  if (enabled == 0 && g_cfg.apEnabled == 0) {
    sendJsonError("cannot disable station while access point is disabled");
    return;
  }
  {
    size_t pl = strlen(pass);
    if (pl > 0 && !(pl == 64 || (pl >= 8 && pl <= 63))) {
      sendJsonError("station password must be empty or 8 to 63 characters");
      return;
    }
  }
  if (strlen(g_server.arg("ssid").c_str()) > 32) {
    sendJsonError("ssid too long");
    return;
  }
  if (strlen(g_server.arg("pass").c_str()) > 64) {
    sendJsonError("password too long");
    return;
  }

  g_cfg.staEnabled = (enabled != 0) ? 1 : 0;
  copyStr(g_cfg.staSsid, ssid, sizeof(g_cfg.staSsid));
  if (pass[0] != 0) {
    copyStr(g_cfg.staPass, pass, sizeof(g_cfg.staPass));
  }
  copyStr(g_cfg.hostname, host, sizeof(g_cfg.hostname));
  markConfigDirty();
  if (!saveConfigNow()) { sendJsonError("storage write failed"); return; }
  g_netReconfig = true;
  g_netReconfigAt = millis64() + 600;
  sendJsonOk();
}

static void handleApiWifiAp() {
  if (!csrfOk()) return;   
  char ssid[33];
  char pass[65];
  copyStr(ssid, g_server.arg("ssid").c_str(), sizeof(ssid));
  copyStr(pass, g_server.arg("pass").c_str(), sizeof(pass));
  int enabled = g_server.arg("enabled").toInt();
  int channel = g_server.arg("channel").toInt();
  int hidden = g_server.arg("hidden").toInt();
  bool clearPass = (g_server.arg("clearpass").toInt() != 0);

  if (ssid[0] == 0) {
    sendJsonError("ap ssid required");
    return;
  }
  if (pass[0] != 0 && strlen(pass) < 8) {
    sendJsonError("ap password must be empty or at least 8 characters");
    return;
  }
  if (clearPass && pass[0] != 0) {
    sendJsonError("choose either a new password or an open network, not both");
    return;
  }
  if (strlen(g_server.arg("ssid").c_str()) > 32) {
    sendJsonError("ap ssid too long");
    return;
  }
  if (strlen(g_server.arg("pass").c_str()) > 64) {
    sendJsonError("ap password too long");
    return;
  }
  if (channel < 1 || channel > 13) {
    sendJsonError("channel must be 1-13");
    return;
  }
  if (enabled == 0 && g_cfg.staEnabled == 0) {
    sendJsonError("cannot disable AP while station is disabled");
    return;
  }

  bool keepApPass = (pass[0] == 0 && !clearPass);

  g_cfg.apEnabled = (enabled != 0) ? 1 : 0;
  copyStr(g_cfg.apSsid, ssid, sizeof(g_cfg.apSsid));
  if (clearPass) {
    g_cfg.apPass[0] = 0;         
  } else if (!keepApPass) {
    copyStr(g_cfg.apPass, pass, sizeof(g_cfg.apPass));
  }
  g_cfg.apChannel = (uint8_t)channel;
  g_cfg.apHidden = (hidden != 0) ? 1 : 0;
  markConfigDirty();
  if (!saveConfigNow()) { sendJsonError("storage write failed"); return; }
  g_netReconfig = true;
  g_netReconfigAt = millis64() + 600;
  sendJsonOk();
}

static void handleApiMqtt() {
  if (!csrfOk()) return;   
  char host[64];
  char user[33];
  char pass[65];
  char client[40];
  char base[40];
  copyStr(host, g_server.arg("host").c_str(), sizeof(host));
  copyStr(user, g_server.arg("user").c_str(), sizeof(user));
  copyStr(pass, g_server.arg("pass").c_str(), sizeof(pass));
  copyStr(client, g_server.arg("client").c_str(), sizeof(client));
  copyStr(base, g_server.arg("base").c_str(), sizeof(base));

  int enabled = g_server.arg("enabled").toInt();
  int port = g_server.arg("port").toInt();
  int keepalive = g_server.arg("keepalive").toInt();
  int retain = g_server.arg("retain").toInt();

  if (enabled != 0 && host[0] == 0) {
    sendJsonError("broker host required when mqtt is enabled");
    return;
  }
  if (port < 1 || port > 65535) {
    sendJsonError("invalid broker port");
    return;
  }
  if (keepalive < 10 || keepalive > 3600) {
    sendJsonError("keep alive must be 10 to 3600 seconds");
    return;
  }
  if (base[0] == 0) {
    sendJsonError("base topic required");
    return;
  }
  if (client[0] == 0) {
    sendJsonError("client id required");
    return;
  }
  if (pass[0] != 0 && user[0] == 0) {
    sendJsonError("password requires username");
    return;
  }
  bool keepMqttPass = (pass[0] == 0 && g_cfg.mqttPass[0] != 0);

  g_cfg.mqttEnabled = (enabled != 0) ? 1 : 0;
  copyStr(g_cfg.mqttHost, host, sizeof(g_cfg.mqttHost));
  g_cfg.mqttPort = (uint16_t)port;
  copyStr(g_cfg.mqttUser, user, sizeof(g_cfg.mqttUser));
  if (!keepMqttPass) {
    copyStr(g_cfg.mqttPass, pass, sizeof(g_cfg.mqttPass));
  }
  copyStr(g_cfg.mqttClientId, client, sizeof(g_cfg.mqttClientId));
  copyStr(g_cfg.mqttBase, base, sizeof(g_cfg.mqttBase));
  size_t bl = strlen(g_cfg.mqttBase);
  while (bl > 0 && g_cfg.mqttBase[bl - 1] == '/') {
    g_cfg.mqttBase[bl - 1] = 0;
    bl--;
  }
  if (bl == 0) copyStr(g_cfg.mqttBase, "esp32relay", sizeof(g_cfg.mqttBase));
  g_cfg.mqttKeepAlive = (uint16_t)keepalive;
  g_cfg.mqttRetain = (retain != 0) ? 1 : 0;
  markConfigDirty();
  if (!saveConfigNow()) { sendJsonError("storage write failed"); return; }

  mqttReset();
  g_mqttState = MQTT_ST_DISABLED;
  g_mqttBackoff = 2000;
  sendJsonOk();
}

static void handleApiSystemToken() {
  if (!csrfOk()) return;   
  char tok[33];
  copyStr(tok, g_server.arg("token").c_str(), sizeof(tok));
  size_t tl = strlen(tok);
  if (tl != 0 && (tl < 8 || tl > 32)) {
    sendJsonError("token must be empty or 8 to 32 characters");
    return;
  }
  sanitizeToken(tok);
  copyStr(g_apiToken, tok, sizeof(g_apiToken));
  if (!saveApiToken()) { sendJsonError("storage write failed"); return; }
  sendJsonOk();
}

static void handleApiPersist() {
  if (!csrfOk()) return;   
  int restore = g_server.arg("restore").toInt();
  g_cfg.restoreState = (restore != 0) ? 1 : 0;
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    g_cfg.states[i] = g_relayOn[i] ? 1 : 0;   
  }
  markConfigDirty();
  if (!saveConfigNow()) { sendJsonError("storage write failed"); return; }
  sendJsonOk();
}

static void handleApiReboot() {
  if (!csrfOk()) return; 
  sendJsonOk();
  g_rebootPending = true;
  g_rebootAt = millis64() + 1200ULL;
}

static void handleApiFactory() {
  if (!csrfOk()) return; 
  sendJsonOk();
  g_rebootPending = true;
  g_factoryPending = true;
  g_rebootAt = millis64() + 1200ULL;
}

// ======================================================
// SECTION: Main Loop Entry Point
// ======================================================

void loop() {
  uint64_t now = millis64();

  if (g_rebootPending && now >= g_rebootAt) {
    if (g_factoryPending) {
      executeFactoryReset();
    } else {
      mqttPublishAvailability("offline");
      mqttReset();
      saveConfigNow();
      ESP.restart();
    }
    g_rebootPending = false;
  }

  if (g_netReconfig && now >= g_netReconfigAt) {
    g_netReconfig = false;
    applyNetworkConfig();
  }

  wifiLoop(now);
  g_dns.processNextRequest();
  g_server.handleClient();
  mqttLoop(now);
  buttonLoop(now);
  persistenceLoop(now);

  yield();
}
