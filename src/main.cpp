// ESP32-S3 Remote ID (ASTM F3411) proximity detector with Geiger-style buzzer.
// Wi-Fi sniffer on core 0, BLE scanner (NimBLE) + tracker + buzzer on core 1.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <NimBLEDevice.h>
#include <math.h>
#include <string.h>

#ifndef BUZZER_PIN
#define BUZZER_PIN 3
#endif
#ifndef GPS_RX_PIN
#define GPS_RX_PIN 17
#endif
#ifndef GPS_TX_PIN
#define GPS_TX_PIN 18
#endif

#define RSSI_FAR -95
#define RSSI_NEAR -45
#define TIMEOUT_MS 7000
#define MAX_DRONES 16
#define EMA_ALPHA 0.3f

struct Drone {
  bool used;
  uint8_t mac[6];
  char id[21];
  int rssi;
  float rssiEma;
  double lat, lon;
  bool hasLoc;
  float alt, speed, heading;
  float dist, closing;  // metres, m/s (negative = approaching); NAN if unknown
  uint32_t lastSeen, lastDistMs;
  char src;  // 'W' or 'B'
};

static Drone drones[MAX_DRONES];
static SemaphoreHandle_t mtx;
static volatile bool newData = false;

// Local GPS position (optional)
static volatile bool gpsFix = false;
static volatile double gpsLat, gpsLon;

static double haversine(double la1, double lo1, double la2, double lo2) {
  const double R = 6371000.0, d2r = M_PI / 180.0;
  double dl = (la2 - la1) * d2r, dn = (lo2 - lo1) * d2r;
  double a = sin(dl / 2) * sin(dl / 2) + cos(la1 * d2r) * cos(la2 * d2r) * sin(dn / 2) * sin(dn / 2);
  return 2 * R * asin(sqrt(a));
}

static Drone *findOrAlloc(const uint8_t *mac) {
  Drone *victim = &drones[0];
  for (auto &d : drones) {
    if (d.used && !memcmp(d.mac, mac, 6)) return &d;
    if (!d.used) { victim = &d; break; }
    if (d.lastSeen < victim->lastSeen) victim = &d;
  }
  memset(victim, 0, sizeof(Drone));
  victim->used = true;
  victim->dist = victim->closing = NAN;
  memcpy(victim->mac, mac, 6);
  return victim;
}

// Single 25-byte Open Drone ID message.
static void parseMessage(Drone *d, const uint8_t *m) {
  switch (m[0] >> 4) {
    case 0:  // Basic ID
      memcpy(d->id, m + 2, 20);
      d->id[20] = 0;
      break;
    case 1: {  // Location
      int32_t lat, lon;
      uint16_t galt;
      memcpy(&lat, m + 5, 4);
      memcpy(&lon, m + 9, 4);
      memcpy(&galt, m + 15, 2);
      d->lat = lat * 1e-7;
      d->lon = lon * 1e-7;
      d->hasLoc = (lat != 0 || lon != 0);
      d->alt = galt * 0.5f - 1000.0f;
      d->speed = (m[1] & 1) ? m[3] * 0.75f + 255 * 0.25f : m[3] * 0.25f;
      d->heading = m[2] + ((m[1] & 2) ? 180 : 0);
      break;
    }
    default: break;
  }
}

static void updateDistance(Drone *d, uint32_t now) {
  if (!gpsFix || !d->hasLoc) return;
  float nd = (float)haversine(gpsLat, gpsLon, d->lat, d->lon);
  if (!isnan(d->dist) && now > d->lastDistMs) {
    float inst = (nd - d->dist) / ((now - d->lastDistMs) / 1000.0f);
    d->closing = isnan(d->closing) ? inst : d->closing + EMA_ALPHA * (inst - d->closing);
  }
  d->dist = nd;
  d->lastDistMs = now;
}

// p points just after the message counter: message pack (0xF?) or single message.
static void parsePayload(const uint8_t *mac, int rssi, const uint8_t *p, int len, char src) {
  if (len < 25) return;
  if (xSemaphoreTake(mtx, pdMS_TO_TICKS(5)) != pdTRUE) return;
  uint32_t now = millis();
  Drone *d = findOrAlloc(mac);
  d->rssi = rssi;
  d->rssiEma = (d->lastSeen == 0) ? rssi : d->rssiEma + EMA_ALPHA * (rssi - d->rssiEma);
  d->lastSeen = now;
  d->src = src;
  if ((p[0] >> 4) == 0xF && len >= 3) {
    int size = p[1], count = p[2];
    if (size == 25)
      for (int i = 0; i < count && 3 + (i + 1) * size <= len; i++) parseMessage(d, p + 3 + i * size);
  } else {
    parseMessage(d, p);
  }
  updateDistance(d, now);
  newData = true;
  xSemaphoreGive(mtx);
}

// Beacon vendor IE / NAN action frames carrying OUI FA:0B:BC, type 0x0D.
static void wifiCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  auto *pkt = (wifi_promiscuous_pkt_t *)buf;
  const uint8_t *f = pkt->payload;
  int len = pkt->rx_ctrl.sig_len;
  if (len < 40) return;
  static const uint8_t sig[4] = {0xFA, 0x0B, 0xBC, 0x0D};
  for (int i = 24; i + 5 + 25 <= len; i++) {
    if (!memcmp(f + i, sig, 4)) {
      parsePayload(f + 10, pkt->rx_ctrl.rssi, f + i + 5, len - i - 5, 'W');  // addr2 = transmitter
      return;
    }
  }
}

static void wifiTask(void *) {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_promiscuous_rx_cb(wifiCb);
  wifi_promiscuous_filter_t flt = {.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT};
  esp_wifi_set_promiscuous_filter(&flt);
  esp_wifi_set_promiscuous(true);
  uint8_t ch = 1;
  for (;;) {
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
    vTaskDelay(pdMS_TO_TICKS(ch == 6 ? 250 : 120));  // longer dwell on ch 6 (NAN)
    ch = ch % 13 + 1;
  }
}

class BleCb : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice *dev) override {
    const uint8_t *pl = dev->getPayload();
    size_t n = dev->getPayloadLength();
    for (size_t i = 0; i + 1 < n;) {
      uint8_t l = pl[i];
      if (!l || i + 1 + l > n) break;
      // Service Data (0x16), UUID 0xFFFA, app code 0x0D, counter, message
      if (pl[i + 1] == 0x16 && l >= 5 && pl[i + 2] == 0xFA && pl[i + 3] == 0xFF && pl[i + 4] == 0x0D) {
        uint8_t mac[6];
        memcpy(mac, dev->getAddress().getNative(), 6);
        parsePayload(mac, dev->getRSSI(), pl + i + 6, l - 5, 'B');
      }
      i += l + 1;
    }
  }
};

// ---- Buzzer (non-blocking, own task on core 1) ----
static struct {
  volatile bool active;
  volatile int rssi;
  volatile bool approaching;  // GPS says closing in (or unknown)
} alertState;

static void buzzerTask(void *) {
  uint32_t lastBeep = 0;
  for (;;) {
    uint32_t now = millis();
    if (!alertState.active) {
      noTone(BUZZER_PIN);
    } else {
      int r = constrain(alertState.rssi, RSSI_FAR, RSSI_NEAR);
      uint32_t interval = map(r, RSSI_FAR, RSSI_NEAR, 2000, 80);
      if (now - lastBeep >= interval) {
        lastBeep = now;
        int freq = map(r, RSSI_FAR, RSSI_NEAR, 800, 2000);
        if (alertState.approaching) {
          tone(BUZZER_PIN, freq, 40);
        } else {  // receding: single low, longer chirp
          tone(BUZZER_PIN, 500, 120);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

#ifdef ENABLE_GPS
static String nmea;
static double nmeaToDeg(const String &v, const String &hemi) {
  int dot = v.indexOf('.');
  if (dot < 3) return NAN;
  double deg = v.substring(0, dot - 2).toDouble();
  double min = v.substring(dot - 2).toDouble();
  double r = deg + min / 60.0;
  return (hemi == "S" || hemi == "W") ? -r : r;
}
static void handleNmea(const String &s) {
  if (!(s.startsWith("$GPRMC") || s.startsWith("$GNRMC"))) return;
  String f[8];
  int idx = 0, start = 0;
  for (int i = 0; i <= (int)s.length() && idx < 8; i++)
    if (i == (int)s.length() || s[i] == ',') { f[idx++] = s.substring(start, i); start = i + 1; }
  if (idx < 7 || f[2] != "A") { gpsFix = false; return; }
  double la = nmeaToDeg(f[3], f[4]), lo = nmeaToDeg(f[5], f[6]);
  if (isnan(la) || isnan(lo)) return;
  gpsLat = la; gpsLon = lo; gpsFix = true;
}
static void pollGps() {
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\n') { handleNmea(nmea); nmea = ""; }
    else if (c != '\r' && nmea.length() < 120) nmea += c;
  }
}
#else
static void pollGps() {}
#endif

static void printJson(const Drone &d) {
  char mac[18];
  snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", d.mac[0], d.mac[1], d.mac[2], d.mac[3], d.mac[4], d.mac[5]);
  Serial.printf("{\"t\":%lu,\"src\":\"%c\",\"mac\":\"%s\",\"id\":\"%s\",\"rssi\":%d,\"ema\":%.1f,"
                "\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.1f,\"spd\":%.2f,\"hdg\":%.0f",
                (unsigned long)millis(), d.src, mac, d.id, d.rssi, d.rssiEma, d.lat, d.lon, d.alt, d.speed, d.heading);
  if (!isnan(d.dist)) Serial.printf(",\"dist\":%.1f", d.dist);
  if (!isnan(d.closing)) Serial.printf(",\"closing\":%.2f", d.closing);
  Serial.println("}");
}

void setup() {
  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);
  mtx = xSemaphoreCreateMutex();
#ifdef ENABLE_GPS
  Serial1.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
#endif

  NimBLEDevice::init("");
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new BleCb(), true);
  scan->setActiveScan(false);
  scan->setInterval(100);
  scan->setWindow(99);
  scan->start(0, nullptr, false);

  xTaskCreatePinnedToCore(wifiTask, "wifi", 4096, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(buzzerTask, "buzz", 2048, nullptr, 1, nullptr, 1);
}

void loop() {
  pollGps();
  bool active = false, approaching = true;
  float best = -127;
  uint32_t now = millis();

  if (xSemaphoreTake(mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
    for (auto &d : drones) {
      if (!d.used) continue;
      if (now - d.lastSeen > TIMEOUT_MS) { d.used = false; continue; }  // prune
      if (d.rssiEma > best) {
        best = d.rssiEma;
        active = true;
        approaching = isnan(d.closing) || d.closing < 1.0f;
      }
      if (newData) printJson(d);
    }
    newData = false;
    xSemaphoreGive(mtx);
  }
  alertState.rssi = (int)best;
  alertState.approaching = approaching;
  alertState.active = active;
  delay(10);
}
