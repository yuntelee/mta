#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <TFT_eSPI.h>
#include <ESP32Servo.h>
#include <vector>

// ===================== USER CONFIG =====================
const char* WIFI_SSID = "";
const char* WIFI_PASSWORD = "";

// Currently set to 34 St (A28S) + A train for late-night testing.
// Switch back to "A16S" and false for 116 St Downtown B/C service.
const char* TARGET_STOP_ID  = "A16S";
const bool  INCLUDE_LOCAL_A = true;

const int   LEAVE_NOW_MIN   = 7;   // Trigger "Leave Now" screen at 7 mins
const int   DIAL_START_MIN  = 10;  // Servo full CCW (left) at 10+ mins
const int   DIAL_END_MIN    = 3;   // Servo full CW (right) at 3 mins; skip if closer

const int   SERVO_PIN       = 27;
// Swap 170 and 10 if your servo rotates the opposite direction
const int   SERVO_CCW_ANGLE = 180; // Most counter-clockwise / left (safe stop)
const int   SERVO_MID_ANGLE = 90;  // Dead center
const int   SERVO_CW_ANGLE  = 0;  // Most clockwise / right (safe stop)

const unsigned long POLL_INTERVAL_MS = 25000;
// =======================================================

const char* URL_ACE  = "https://api-endpoint.mta.info/Dataservice/mtagtfsfeeds/nyct%2Fgtfs-ace";
const char* URL_BDFM = "https://api-endpoint.mta.info/Dataservice/mtagtfsfeeds/nyct%2Fgtfs-bdfm";

TFT_eSPI tft = TFT_eSPI();
Servo dialServo;

uint16_t MTA_ORANGE;
uint16_t MTA_BLUE;

struct Arrival {
  char    route;
  int64_t arrivalEpoch;
};

const int MAX_ARRIVALS = 48;
Arrival arrivals[MAX_ARRIVALS];
int arrivalCount = 0;

int64_t       lastFeedEpoch  = 0;
unsigned long lastFeedMillis = 0;
unsigned long lastPollMillis = 0;
unsigned long lastTickMillis = 0;
int           lastServoAngle = -1;

struct ScreenState {
  int  mode;  // 0 = status, 1 = leave now, 2 = countdown
  char r1;
  int  m1;
  char r2;
  int  m2;
  bool hasSecond;
  char statusMsg[32];
};
ScreenState currentScreen = { -1, 0, -1, 0, -1, false, "" };

// ===================== BUFFERED PROTOBUF PARSER =====================
class VecStream : public Stream {
public:
  std::vector<uint8_t> data;
  size_t write(uint8_t b) override { data.push_back(b); return 1; }
  size_t write(const uint8_t* buffer, size_t size) override {
    data.insert(data.end(), buffer, buffer + size);
    return size;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
};

class PbBuf {
public:
  PbBuf(const uint8_t* data, size_t len) : _data(data), _len(len), _pos(0) {}
  size_t pos() const { return _pos; }

  bool readByte(uint8_t& out, size_t endPos) {
    if (_pos >= endPos || _pos >= _len) return false;
    out = _data[_pos++];
    return true;
  }

  bool readVarint(uint64_t& out, size_t endPos) {
    out = 0;
    int shift = 0;
    for (int i = 0; i < 10; i++) {
      uint8_t b;
      if (!readByte(b, endPos)) return false;
      out |= (uint64_t)(b & 0x7F) << shift;
      if ((b & 0x80) == 0) return true;
      shift += 7;
    }
    return false;
  }

  bool skipBytes(size_t count, size_t endPos) {
    if (count > endPos - _pos) return false;
    _pos += count;
    return true;
  }

  bool readString(char* dest, size_t destSize, size_t len, size_t endPos) {
    if (len > endPos - _pos) return false;
    size_t copyLen = (destSize > 0 && len >= destSize) ? (destSize - 1) : len;
    if (copyLen > 0) memcpy(dest, _data + _pos, copyLen);
    if (destSize > 0) dest[copyLen] = '\0';
    _pos += len;
    return true;
  }

  bool skipField(uint8_t wireType, size_t endPos) {
    switch (wireType) {
      case 0: { uint64_t v; return readVarint(v, endPos); }
      case 1: return skipBytes(8, endPos);
      case 2: {
        uint64_t len;
        if (!readVarint(len, endPos)) return false;
        return skipBytes((size_t)len, endPos);
      }
      case 5: return skipBytes(4, endPos);
      default: return false;
    }
  }

private:
  const uint8_t* _data;
  size_t _len;
  size_t _pos;
};

bool isTrackedRoute(const char* routeId) {
  if (routeId[1] != '\0') return false;
  if (routeId[0] == 'B' || routeId[0] == 'C') return true;
  if (INCLUDE_LOCAL_A && routeId[0] == 'A') return true;
  return false;
}

void addArrival(char route, int64_t epoch) {
  if (arrivalCount >= MAX_ARRIVALS) return;
  arrivals[arrivalCount++] = { route, epoch };
}

bool parseStopTimeEvent(PbBuf& pb, size_t endPos, int64_t& outTime) {
  while (pb.pos() < endPos) {
    uint64_t tag;
    if (!pb.readVarint(tag, endPos)) return false;
    uint32_t field = tag >> 3;
    uint8_t wt = tag & 0x07;
    if (field == 2 && wt == 0) {
      uint64_t t;
      if (!pb.readVarint(t, endPos)) return false;
      outTime = (int64_t)t;
    } else {
      if (!pb.skipField(wt, endPos)) return false;
    }
  }
  return true;
}

bool parseStopTimeUpdate(PbBuf& pb, size_t endPos, int64_t& matchedTime) {
  char    stopId[16] = "";
  int64_t arrTime    = 0;
  int64_t depTime    = 0;
  bool    skipped    = false;

  while (pb.pos() < endPos) {
    uint64_t tag;
    if (!pb.readVarint(tag, endPos)) return false;
    uint32_t field = tag >> 3;
    uint8_t  wt    = tag & 0x07;

    if (field == 2 && wt == 2) {        // arrival
      uint64_t slen;
      if (!pb.readVarint(slen, endPos) || slen > endPos - pb.pos()) return false;
      if (!parseStopTimeEvent(pb, pb.pos() + (size_t)slen, arrTime)) return false;
    } else if (field == 3 && wt == 2) { // departure
      uint64_t slen;
      if (!pb.readVarint(slen, endPos) || slen > endPos - pb.pos()) return false;
      if (!parseStopTimeEvent(pb, pb.pos() + (size_t)slen, depTime)) return false;
    } else if (field == 4 && wt == 2) { // stop_id
      uint64_t slen;
      if (!pb.readVarint(slen, endPos)) return false;
      if (!pb.readString(stopId, sizeof(stopId), (size_t)slen, endPos)) return false;
    } else if (field == 5 && wt == 0) { // schedule_relationship
      uint64_t rel;
      if (!pb.readVarint(rel, endPos)) return false;
      if (rel == 1) skipped = true;
    } else {
      if (!pb.skipField(wt, endPos)) return false;
    }
  }

  int64_t t = (arrTime > 0) ? arrTime : depTime;
  if (!skipped && strcmp(stopId, TARGET_STOP_ID) == 0 && t > 0) {
    matchedTime = t;
  }
  return true;
}

bool parseTripDescriptor(PbBuf& pb, size_t endPos, char* routeOut, size_t routeSize, bool& canceled) {
  while (pb.pos() < endPos) {
    uint64_t tag;
    if (!pb.readVarint(tag, endPos)) return false;
    uint32_t field = tag >> 3;
    uint8_t wt = tag & 0x07;

    if (field == 5 && wt == 2) {        // route_id
      uint64_t slen;
      if (!pb.readVarint(slen, endPos)) return false;
      if (!pb.readString(routeOut, routeSize, (size_t)slen, endPos)) return false;
    } else if (field == 4 && wt == 0) { // schedule_relationship
      uint64_t rel;
      if (!pb.readVarint(rel, endPos)) return false;
      if (rel == 3) canceled = true;
    } else {
      if (!pb.skipField(wt, endPos)) return false;
    }
  }
  return true;
}

bool parseTripUpdate(PbBuf& pb, size_t endPos, int64_t feedTs) {
  char    routeId[8]  = "";
  bool    canceled    = false;
  int64_t matchedTime = 0;

  while (pb.pos() < endPos) {
    uint64_t tag;
    if (!pb.readVarint(tag, endPos)) return false;
    uint32_t field = tag >> 3;
    uint8_t  wt    = tag & 0x07;

    if (field == 1 && wt == 2) {        // TripDescriptor
      uint64_t slen;
      if (!pb.readVarint(slen, endPos) || slen > endPos - pb.pos()) return false;
      if (!parseTripDescriptor(pb, pb.pos() + (size_t)slen, routeId, sizeof(routeId), canceled)) return false;
    } else if (field == 2 && wt == 2) { // StopTimeUpdate
      uint64_t slen;
      if (!pb.readVarint(slen, endPos) || slen > endPos - pb.pos()) return false;
      if (!parseStopTimeUpdate(pb, pb.pos() + (size_t)slen, matchedTime)) return false;
    } else {
      if (!pb.skipField(wt, endPos)) return false;
    }
  }

  if (!canceled && matchedTime > 0 && isTrackedRoute(routeId)) {
    int minsAway = (feedTs > 0) ? (int)((matchedTime - feedTs + 30) / 60) : -99;
    Serial.printf("  HIT %s: route=%s in %d mins\n", TARGET_STOP_ID, routeId, minsAway);
    addArrival(routeId[0], matchedTime);
  }
  return true;
}

bool parseFeedEntity(PbBuf& pb, size_t endPos, int64_t feedTs) {
  while (pb.pos() < endPos) {
    uint64_t tag;
    if (!pb.readVarint(tag, endPos)) return false;
    uint32_t field = tag >> 3;
    uint8_t wt = tag & 0x07;

    if (field == 3 && wt == 2) {  // trip_update
      uint64_t slen;
      if (!pb.readVarint(slen, endPos) || slen > endPos - pb.pos()) return false;
      if (!parseTripUpdate(pb, pb.pos() + (size_t)slen, feedTs)) return false;
    } else {
      if (!pb.skipField(wt, endPos)) return false;
    }
  }
  return true;
}

bool parseFeedHeader(PbBuf& pb, size_t endPos, int64_t& feedTimestamp) {
  while (pb.pos() < endPos) {
    uint64_t tag;
    if (!pb.readVarint(tag, endPos)) return false;
    uint32_t field = tag >> 3;
    uint8_t wt = tag & 0x07;

    if (field == 3 && wt == 0) {  // timestamp
      uint64_t ts;
      if (!pb.readVarint(ts, endPos)) return false;
      feedTimestamp = (int64_t)ts;
    } else {
      if (!pb.skipField(wt, endPos)) return false;
    }
  }
  return true;
}

// ---------- Streaming helpers ----------
static bool streamReadByte(WiFiClient* s, uint8_t& out, unsigned long timeoutMs = 8000) {
  unsigned long start = millis();
  while (true) {
    if (s->available()) {
      int c = s->read();
      if (c >= 0) { out = (uint8_t)c; return true; }
    }
    if (!s->connected() && !s->available()) return false;
    if (millis() - start > timeoutMs) return false;
    delay(1);
  }
}

static bool streamReadExact(WiFiClient* s, uint8_t* buf, size_t n, unsigned long timeoutMs = 8000) {
  size_t got = 0;
  unsigned long last = millis();
  while (got < n) {
    int avail = s->available();
    if (avail > 0) {
      size_t want = n - got;
      if ((size_t)avail < want) want = (size_t)avail;
      int r = s->read(buf + got, want);
      if (r > 0) { got += r; last = millis(); continue; }
    }
    if (!s->connected() && s->available() == 0) return false;
    if (millis() - last > timeoutMs) return false;
    delay(1);
  }
  return true;
}

static bool streamDiscard(WiFiClient* s, size_t n) {
  uint8_t tmp[256];
  while (n > 0) {
    size_t c = (n < sizeof(tmp)) ? n : sizeof(tmp);
    if (!streamReadExact(s, tmp, c)) return false;
    n -= c;
  }
  return true;
}

static bool streamReadVarint(WiFiClient* s, uint64_t& out) {
  out = 0;
  int shift = 0;
  for (int i = 0; i < 10; i++) {
    uint8_t b;
    if (!streamReadByte(s, b)) return false;
    out |= (uint64_t)(b & 0x7F) << shift;
    if ((b & 0x80) == 0) return true;
    shift += 7;
  }
  return false;
}

// ---------- Streaming feed fetch ----------
bool fetchMtaFeed(const char* url, const char* feedName, int64_t& outTimestamp) {
  const size_t ENTITY_BUF_SIZE = 8192;
  uint8_t* entBuf = (uint8_t*)malloc(ENTITY_BUF_SIZE);
  if (!entBuf) {
    Serial.printf("%s: buffer alloc failed\n", feedName);
    return false;
  }

  bool ok = true;
  bool sawHeader = false;

  {
    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;
    http.setTimeout(12000);
    http.useHTTP10(true);  // avoids chunked encoding so the raw stream is pure protobuf
    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

    if (!http.begin(client, url)) { free(entBuf); return false; }
    http.addHeader("Accept-Encoding", "identity");

    int code = http.GET();
    if (code != HTTP_CODE_OK) {
      Serial.printf("%s: HTTP %d\n", feedName, code);
      http.end();
      free(entBuf);
      return false;
    }

    WiFiClient* s = http.getStreamPtr();

    while (true) {
      uint64_t tag;
      if (!streamReadVarint(s, tag)) break;  // end of stream
      uint32_t field = tag >> 3;
      uint8_t  wt    = tag & 0x07;

      if (wt == 2) {
        uint64_t len;
        if (!streamReadVarint(s, len)) { ok = false; break; }

        if (len > ENTITY_BUF_SIZE) {         // too big: skip it
          if (!streamDiscard(s, (size_t)len)) { ok = false; break; }
          continue;
        }
        if (!streamReadExact(s, entBuf, (size_t)len)) { ok = false; break; }

        PbBuf pb(entBuf, (size_t)len);
        if (field == 1) {
          if (!parseFeedHeader(pb, (size_t)len, outTimestamp)) { ok = false; break; }
          sawHeader = true;
        } else if (field == 2) {
          if (!parseFeedEntity(pb, (size_t)len, outTimestamp)) { ok = false; break; }
        }
      } else if (wt == 0) {
        uint64_t v;
        if (!streamReadVarint(s, v)) { ok = false; break; }
      } else {
        ok = false; break;                   // unexpected wire type at top level
      }
    }

    http.end();
  }

  free(entBuf);
  if (!ok) Serial.printf("%s: parse/stream error\n", feedName);
  return sawHeader && ok;
}

void sortArrivals() {
  for (int i = 1; i < arrivalCount; i++) {
    Arrival key = arrivals[i];
    int j = i - 1;
    while (j >= 0 && arrivals[j].arrivalEpoch > key.arrivalEpoch) {
      arrivals[j + 1] = arrivals[j];
      j--;
    }
    arrivals[j + 1] = key;
  }
}

bool refreshAllTrains() {
  Serial.printf("\n--- Poll (free heap: %u) ---\n", ESP.getFreeHeap());

  Arrival backup[MAX_ARRIVALS];
  int backupCount = arrivalCount;
  memcpy(backup, arrivals, sizeof(arrivals));

  arrivalCount = 0;
  int64_t tsACE = 0, tsBDFM = 0;

  bool okACE  = fetchMtaFeed(URL_ACE,  "ACE",  tsACE);
  bool okBDFM = fetchMtaFeed(URL_BDFM, "BDFM", tsBDFM);

  if (!okACE && !okBDFM) {
    memcpy(arrivals, backup, sizeof(arrivals));
    arrivalCount = backupCount;
    return false;
  }

  int64_t bestTs = (tsBDFM > tsACE) ? tsBDFM : tsACE;
  if (bestTs > 0) {
    lastFeedEpoch  = bestTs;
    lastFeedMillis = millis();
  }

  sortArrivals();
  Serial.printf("Tracked arrivals: %d (ACE:%s BDFM:%s)\n",
                arrivalCount, okACE ? "OK" : "ERR", okBDFM ? "OK" : "ERR");
  return true;
}

// ===================== SERVO HELPERS =====================
void setServoAngle(int angle, bool force = false) {
  angle = constrain(angle, 0, 180);

  // Skip tiny 1-degree jitter unless hitting either endpoint or forced
  if (!force && lastServoAngle != -1) {
    int delta = abs(angle - lastServoAngle);
    bool keyPos = (angle == SERVO_CCW_ANGLE || angle == SERVO_CW_ANGLE);
    if (delta == 0 || (delta < 2 && !keyPos)) return;
  }

  int prev = (lastServoAngle == -1) ? SERVO_MID_ANGLE : lastServoAngle;
  int moveMs = constrain(abs(angle - prev) * 4 + 140, 180, 550);

  dialServo.setPeriodHertz(50);
  dialServo.attach(SERVO_PIN, 500, 2400);
  dialServo.write(angle);
  delay(moveMs);
  dialServo.detach(); // Cuts stall current so Wi-Fi never browns out

  lastServoAngle = angle;
  Serial.printf("Servo -> %d deg\n", angle);
}

int mapFloatToAngle(float val, float inStart, float inEnd, int outStart, int outEnd) {
  float t = (val - inStart) / (inEnd - inStart);
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;
  return (int)roundf(outStart + t * (outEnd - outStart));
}

// ===================== DISPLAY HELPERS =====================
uint16_t getRouteColor(char route) {
  return (route == 'B') ? MTA_ORANGE : MTA_BLUE;
}

String formatMins(int mins) {
  if (mins <= 0) return "now";
  if (mins == 1) return "in 1 min";
  return "in " + String(mins) + " mins";
}

void drawBullet(int cx, int cy, int r, char route, const GFXfont* font) {
  uint16_t color = getRouteColor(route);
  tft.fillSmoothCircle(cx, cy, r, color, TFT_BLACK);
  tft.setTextColor(TFT_WHITE, color);
  tft.setFreeFont(font);
  tft.setTextDatum(MC_DATUM);
  char label[2] = { route, '\0' };
  tft.drawString(label, cx, cy - 1);
}

void drawStatusScreen(const char* line1, const char* line2 = "") {
  if (currentScreen.mode == 0 && strcmp(currentScreen.statusMsg, line1) == 0) return;

  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setFreeFont(&FreeSans12pt7b);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(line1, 120, line2[0] ? 54 : 68);
  if (line2[0]) tft.drawString(line2, 120, 86);

  currentScreen = { 0, 0, -1, 0, -1, false, "" };
  strncpy(currentScreen.statusMsg, line1, sizeof(currentScreen.statusMsg) - 1);
}

void drawLeaveNowScreen(char route, int mins) {
  if (currentScreen.mode == 1 && currentScreen.r1 == route && currentScreen.m1 == mins) return;

  tft.fillScreen(TFT_BLACK);
  drawBullet(38, 36, 24, route, &FreeSansBold18pt7b);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setFreeFont(&FreeSans18pt7b);
  tft.setTextDatum(ML_DATUM);
  tft.drawString(formatMins(mins), 72, 36);

  tft.setFreeFont(&FreeSans24pt7b);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("Leave Now", 120, 102);

  currentScreen = { 1, route, mins, 0, -1, false, "" };
}

void drawCountdownScreen(char r1, int m1, bool hasSecond, char r2, int m2) {
  if (currentScreen.mode == 2 && currentScreen.r1 == r1 && currentScreen.m1 == m1 &&
      currentScreen.hasSecond == hasSecond &&
      (!hasSecond || (currentScreen.r2 == r2 && currentScreen.m2 == m2))) {
    return;
  }

  tft.fillScreen(TFT_BLACK);
  drawBullet(38, 36, 24, r1, &FreeSansBold18pt7b);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setFreeFont(&FreeSans18pt7b);
  tft.setTextDatum(ML_DATUM);
  tft.drawString(formatMins(m1), 72, 36);

  if (hasSecond) {
    drawBullet(74, 98, 17, r2, &FreeSansBold12pt7b);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setFreeFont(&FreeSans12pt7b);
    tft.setTextDatum(ML_DATUM);
    tft.drawString(formatMins(m2), 102, 98);
  }

  currentScreen = { 2, r1, m1, r2, m2, hasSecond, "" };
}

void updateDisplayAndServo() {
  if (lastFeedEpoch == 0) return;

  int64_t nowEpoch = lastFeedEpoch + (int64_t)((millis() - lastFeedMillis) / 1000);
  const int   endSecs   = DIAL_END_MIN * 60;
  const float startSecs = DIAL_START_MIN * 60.0f;

  struct LiveTrain {
    char route;
    int  secs;
    int  mins;
  };
  LiveTrain live[MAX_ARRIVALS];
  int liveCount = 0;

  for (int i = 0; i < arrivalCount; i++) {
    int64_t diff = arrivals[i].arrivalEpoch - nowEpoch;
    if (diff < endSecs) continue; // Skip trains closer than 3 minutes for both UI and servo
    int mins = (int)((diff + 30) / 60);
    live[liveCount++] = { arrivals[i].route, (int)diff, mins };
  }

  if (liveCount == 0) {
    drawStatusScreen("No Trains", TARGET_STOP_ID);
    setServoAngle(SERVO_CCW_ANGLE);
    return;
  }

  // Option A: any remaining train at 7 mins triggers "Leave Now"
  int leaveIdx = -1;
  for (int i = 0; i < liveCount; i++) {
    if (live[i].mins == LEAVE_NOW_MIN) {
      leaveIdx = i;
      break;
    }
  }

  if (leaveIdx >= 0) {
    drawLeaveNowScreen(live[leaveIdx].route, live[leaveIdx].mins);
  } else {
    bool hasSecond = (liveCount >= 2);
    drawCountdownScreen(
      live[0].route, live[0].mins,
      hasSecond,
      hasSecond ? live[1].route : 0,
      hasSecond ? live[1].mins  : -1);
  }

  // Servo dial: 10+ mins (full CCW / left) -> 3 mins (full CW / right)
  // live[0] is already guaranteed to be 3 minutes or further away
  int angle = mapFloatToAngle((float)live[0].secs,
                              startSecs, (float)endSecs,
                              SERVO_CCW_ANGLE, SERVO_CW_ANGLE);
  setServoAngle(angle);
}
// ===================== WIFI & MAIN LOOP =====================
void ensureWifi() {
  if (WiFi.status() == WL_CONNECTED) return;

  drawStatusScreen("Connecting WiFi", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(500);
    tries++;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  tft.init();
  tft.setRotation(1);
  MTA_ORANGE = tft.color565(255, 99, 25);
  MTA_BLUE   = tft.color565(0, 57, 166);

  // Boot test sweep: left (CCW) -> right (CW) -> left (CCW)
  ESP32PWM::allocateTimer(0);
  drawStatusScreen("Testing Servo", "Pin 27");
  setServoAngle(SERVO_CCW_ANGLE, true);
  delay(300);
  setServoAngle(SERVO_CW_ANGLE, true);
  delay(300);
  setServoAngle(SERVO_CCW_ANGLE, true);

  ensureWifi();
  drawStatusScreen("Loading MTA...", TARGET_STOP_ID);

  if (WiFi.status() == WL_CONNECTED) {
    refreshAllTrains();
    updateDisplayAndServo();
  } else {
    drawStatusScreen("WiFi Failed", "Check credentials");
  }

  lastPollMillis = millis();
  lastTickMillis = millis();
}

void loop() {
  unsigned long now = millis();

  if (now - lastPollMillis >= POLL_INTERVAL_MS) {
    lastPollMillis = now;
    ensureWifi();
    if (WiFi.status() == WL_CONNECTED) {
      refreshAllTrains();
    }
  }

  if (now - lastTickMillis >= 1000) {
    lastTickMillis = now;
    updateDisplayAndServo();
  }
}
