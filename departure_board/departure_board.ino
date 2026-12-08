// Munich departure board for the TRMNL 7.5" DIY kit (XIAO ESP32-S3 Plus, 800x480 mono e-paper).
// Designed for permanent USB power: stays awake and redraws only what changed.
// Departures come from the MVV journey planner (EFA).

#include <WiFi.h>
#include <WiFiManager.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <esp_task_wdt.h>
#include <time.h>
#include <vector>
#include <algorithm>
#include "driver/rtc_io.h"
#include <SPI.h>
#include <TFT_eSPI.h>

#include "fonts.h"
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef HEALTHCHECK_URL
#define HEALTHCHECK_URL ""
#endif

// Partial refresh that sends the panel both the previous and the new image for the window.
// The library's updataPartial() resets the panel and sends only the new image, so the controller
// compares against stale memory and leaves ghosted pixels behind.
class Panel : public EPaper {
public:
  // x and w must be multiples of 8. oldFrame is what the panel currently shows.
  void partial(const uint8_t* oldFrame, int x, int y, int w, int h) {
#ifdef EPD_HORIZONTAL_MIRROR
#error "Panel::partial() doesn't handle mirrored panels"
#endif
    EPD_WAKEUP_PARTIAL();
    setWindow(x, y, x + w - 1, y + h - 1);
    pushWindow(0x10, oldFrame, x, y, w, h);          // DTM1: old image
    pushWindow(0x13, (const uint8_t*)getPointer(), x, y, w, h);   // DTM2: new image
    EPD_UPDATE_PARTIAL();
    EPD_SLEEP();
  }

private:
  // Same commands as the library's EPD_SET_WINDOW, which subtracts 1 from the low byte of each end
  // coordinate: that drops the window's bottom row (left uncleared) and wraps when the low byte is 0.
  void setWindow(int x1, int y1, int x2, int y2) {
    writecommand(0x50); writedata(0xA9); writedata(0x07);   // border and data interval, as the library
    writecommand(0x91);                                     // partial mode in
    writecommand(0x90);                                     // partial window, end coordinates inclusive
    writedata(x1 >> 8); writedata(x1 & 0xFF);
    writedata(x2 >> 8); writedata(x2 & 0xFF);
    writedata(y1 >> 8); writedata(y1 & 0xFF);
    writedata(y2 >> 8); writedata(y2 & 0xFF);
    writedata(0x01);                                        // scan inside and outside the window
  }

  void pushWindow(uint8_t cmd, const uint8_t* frame, int x, int y, int w, int h) {
    writecommand(cmd);
    for (int row = y; row < y + h; row++)
      for (int b = x / 8; b < (x + w) / 8; b++) writedata(frame[row * (800 / 8) + b]);
  }
};

Panel epaper;
Preferences prefs;

// ================= settings =================
const int   FW_VERSION = 3;                           // bump for every release; boards install any higher version
const char* OTA_BASE   = "https://ccctttddd.github.io/eink-departures/";   // stable; beta lives under beta/
const char* SETUP_AP   = "Munich-Board-Setup";
const char* TZ_MUNICH  = "CET-1CEST,M3.5.0,M10.5.0/3";
const char* EFA_URL    = "https://efa.mvv-muenchen.de/ng/XML_DM_REQUEST?outputFormat=rapidJSON"
                         "&type_dm=any&mode=direct&useRealtime=1&depType=stopEvents&limit=30";

const char* TRIP_URL   = "https://efa.mvv-muenchen.de/ng/XML_TRIP_REQUEST2?outputFormat=rapidJSON&useRealtime=1"
                         "&type_origin=coord&type_destination=coord&calcNumberOfTrips=5&coordListOutputFormat=NONE";

const uint32_t ROUTES_SHOW_SEC    = 300;             // then back to departures
const int      BUS_PENALTY_SEC    = 180;             // slight preference for rail: each bus ride counts as this much later
const uint32_t REFRESH_SEC        = 60;
const uint32_t REFRESH_NIGHT_SEC  = 600;
const uint32_t FULL_REFRESH_SEC   = 3 * 3600;        // partial updates in between; a full refresh clears ghosting
const uint32_t INFO_SHOW_SEC      = 120;
const uint32_t STALE_MAX_SEC      = 600;             // how long cached departures may stand in for a failed fetch
const uint32_t UPDATE_CHECK_SEC   = 24 * 3600;
const uint32_t HEARTBEAT_SEC      = 3600;
const int      HEARTBEAT_FAIL_AT  = 15;              // consecutive failed refreshes before the heartbeat reports failure
const uint32_t WIFI_LOST_RESTART_SEC = 600;
const uint32_t WATCHDOG_SEC       = 180;             // longer than the slowest blocking step (OTA download)
const int      RESTART_HOUR       = 4;               // daily restart: clears heap fragmentation, rechecks for updates
const float    LOW_BATTERY_V      = 3.45;            // only reachable when unplugged; see checkBattery()
const unsigned long HOLD_FORGET_MS = 5000;
const int NIGHT_FROM = 1, NIGHT_TO = 5;              // local hours using REFRESH_NIGHT_SEC
const int BTN_REFRESH = D1;
const int BTN_VIEW    = D2;
const int BTN_INFO    = D4;
const int BATTERY_PIN = 1;
const int ADC_EN_PIN  = 6;

// ================= layout (pixels) =================
const int MARGIN = 18;                               // clearance for a picture-frame mount
const int GAP    = 10;
const int FULL_W = 800 - 2 * MARGIN;
const int HALF_W = (FULL_W - GAP) / 2;
const int TOP_Y  = 12,  TOP_H = 214;                 // U-Bahn and bus
const int LOW_Y  = 236, LOW_H = 208;                 // Harras: S-Bahn and regional side by side
const int SBAHN_W = 326;
const int FOOTER_Y = 457;
const int ROWS = 4;                                  // departures per list: two each way

// Door-to-door routes. Where home and the two places are is stored only on the board (serial
// commands "home" and "place"), never in this code or the published firmware.
const int NPLACES = 2;
struct Place { String label; String pos; };          // pos is "lat,lon"
struct Leg { int cls; String line; String to; int mins; };
struct Route { bool ok = false; time_t leave = 0, arrive = 0; std::vector<Leg> legs; };

// ================= data =================
// Destinations and line numbers all come from MVV, so diversions and early terminations show as they are.
struct Dep { String route; String dest; String platform; time_t when; time_t planned; };

enum { S_PARTNACH, S_HARRAS, NSOURCES };
const char* SOURCE_NAME[NSOURCES] = { "Partnachplatz", "Harras" };
const char* SOURCE_QUERY[NSOURCES] = {
  "&name_dm=de:09162:1330",
  "&name_dm=de:09162:1130&includedMeans=1&inclMOT_0=1&inclMOT_1=1",   // trains only
};

enum { G_UBAHN, G_BUS, G_SBAHN, G_REGIO, NGROUPS };
const char* GROUP_NAME[NGROUPS] = { "U-Bahn", "bus", "S-Bahn", "regional" };
int sourceOf(int group) { return group <= G_BUS ? S_PARTNACH : S_HARRAS; }

// ================= state =================
String homePos;
Place places[NPLACES];
unsigned long routesUntilMs = 0;                     // non-zero while the route screen is showing
int failCount = 0;
time_t lastOk = 0;
String lastErr = "none";

std::vector<Dep> lists[NGROUPS];                     // last good data, soonest first
time_t fetchedAt[NSOURCES] = { 0 };

String channel = "stable";                           // per board, in NVS; "beta" for the test board
String heartbeatUrl = HEALTHCHECK_URL;               // per board override in NVS ("" disables)
time_t lastUpdateCheck = 0, lastHeartbeat = 0, lastFull = 0;
unsigned long nextRefreshMs = 0, infoUntilMs = 0, wifiLostSinceMs = 0;
int lowBatteryCount = 0;
bool forceFull = true;
uint8_t* shownFrame = nullptr;                       // copy of what the panel currently shows
const size_t FRAME_BYTES = 800 * 480 / 8;

volatile bool btnFlag[3] = { false, false, false };
const int BTN_PINS[3] = { BTN_REFRESH, BTN_VIEW, BTN_INFO };
void IRAM_ATTR onBtn0() { btnFlag[0] = true; }
void IRAM_ATTR onBtn1() { btnFlag[1] = true; }
void IRAM_ATTR onBtn2() { btnFlag[2] = true; }


// ================= helpers =================
// Trims to maxW pixels, never cutting a UTF-8 character (ü, ß) in half.
String fitText(String s, int maxW) {
  if (epaper.textWidth(s) <= maxW) return s;
  while (s.length() > 1 && epaper.textWidth(s + ".") > maxW) {
    int n = s.length() - 1;
    while (n > 0 && (s[n] & 0xC0) == 0x80) n--;
    s.remove(n);
  }
  s.trim();
  return s + ".";
}

String shortName(String s) {
  int comma = s.indexOf(',');
  if (comma > 0) s = s.substring(0, comma);
  s.replace("München Hbf", "Hauptbahnhof");
  s.replace("Klinikum ", "");
  return s;
}

String hhmm(time_t t) {
  struct tm lt;
  localtime_r(&t, &lt);
  char buf[6];
  strftime(buf, sizeof(buf), "%H:%M", &lt);
  return String(buf);
}

String dateText(time_t t) {
  struct tm lt;
  localtime_r(&t, &lt);
  char buf[20];
  strftime(buf, sizeof(buf), "%a %e %b", &lt);
  String s(buf);
  s.replace("  ", " ");
  return s;
}

int localHour(time_t t) { struct tm lt; localtime_r(&t, &lt); return lt.tm_hour; }

bool timeValid(time_t t) { return t > 1700000000; }

float readBattery() {
  pinMode(ADC_EN_PIN, OUTPUT);
  digitalWrite(ADC_EN_PIN, HIGH);
  delay(10);
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_PIN, ADC_11db);
  long sum = 0;
  for (int i = 0; i < 30; i++) { sum += analogRead(BATTERY_PIN); delayMicroseconds(100); }
  digitalWrite(ADC_EN_PIN, LOW);
  return (sum / 30.0) / 4095.0 * 3.6 * 2.0 * 0.968;   // 1:2 divider, calibrated against a multimeter
}

void setError(const String& e) { lastErr = e; }

// ================= network =================
// "2026-12-08T16:12:00Z" (UTC) to epoch seconds; 0 if unreadable.
time_t parseUtc(const char* s) {
  int y, mo, d, h, mi, sec;
  if (!s || sscanf(s, "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &h, &mi, &sec) != 6) return 0;
  y -= mo <= 2;                                      // days since 1970, counting years from March
  long era = y / 400, yoe = y - era * 400;
  long doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  long days = era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
  return (time_t)days * 86400 + h * 3600 + mi * 60 + sec;
}

// Hands the response body to the JSON parser, waiting for data that hasn't arrived yet.
// (Reading the TLS stream directly gives up at once: MVV is slower to send than the board is to ask.)
struct HttpBody {
  NetworkClient& client;
  int left;                                          // bytes still expected, -1 if unknown
  uint8_t buf[512];
  int pos = 0, len = 0;
  HttpBody(NetworkClient& c, int size) : client(c), left(size) {}

  int read() {
    if (pos == len) {
      if (left == 0) return -1;
      unsigned long start = millis();
      while (!client.available()) {
        if (!client.connected() || millis() - start > 10000) return -1;
        delay(2);
      }
      int n = client.read(buf, left > 0 ? min(left, (int)sizeof(buf)) : (int)sizeof(buf));
      if (n <= 0) return -1;
      if (left > 0) left -= n;
      pos = 0;
      len = n;
    }
    return buf[pos++];
  }

  size_t readBytes(char* out, size_t n) {
    size_t i = 0;
    for (int c; i < n && (c = read()) >= 0; i++) out[i] = c;
    return i;
  }
};

// MVV data is public and read-only, so its certificate isn't checked.
bool fetchJson(const String& url, JsonDocument& doc, JsonDocument& filter, String& err,
               const char* expect = "stopEvents", bool verify = false) {
  WiFiClientSecure client;
  if (verify) client.useBuiltinCACertBundle();       // route requests carry home's position
  else client.setInsecure();
  HTTPClient http;
  http.useHTTP10(true);                              // no chunked encoding, so the stream can be parsed directly
  http.setTimeout(15000);
  if (!http.begin(client, url)) { err = "can't open connection"; return false; }
  int code = http.GET();
  bool ok = false;
  if (code == 200) {
    HttpBody body(http.getStream(), http.getSize());
    DeserializationError e = deserializeJson(doc, body, DeserializationOption::Filter(filter),
                                             DeserializationOption::NestingLimit(24));
    if (e) err = String("bad data from MVV (") + e.c_str() + ")";
    else if (!doc[expect].is<JsonArray>()) err = String("MVV sent no ") + expect;
    else ok = true;
  } else if (code > 0) {
    err = "MVV error HTTP " + String(code);
  } else {
    err = "no connection to MVV (" + http.errorToString(code) + ")";
  }
  http.end();
  return ok;
}

// Fetches one stop and sorts its departures into the lists. Retries once.
bool fetchStop(int source, String& err) {
  JsonDocument filter;
  JsonObject f = filter["stopEvents"].add<JsonObject>();
  f["departureTimePlanned"] = true;
  f["departureTimeEstimated"] = true;
  f["isCancelled"] = true;
  f["location"]["properties"]["platform"] = true;
  f["transportation"]["number"] = true;
  f["transportation"]["destination"]["name"] = true;
  f["transportation"]["product"]["class"] = true;
  String url = String(EFA_URL) + SOURCE_QUERY[source];
  JsonDocument doc;
  if (!fetchJson(url, doc, filter, err)) {
    esp_task_wdt_reset();
    doc.clear();
    if (!fetchJson(url, doc, filter, err)) return false;
  }

  for (int g = 0; g < NGROUPS; g++) if (sourceOf(g) == source) lists[g].clear();

  for (JsonObject ev : doc["stopEvents"].as<JsonArray>()) {
    if (ev["isCancelled"] | false) continue;         // cancelled trips aren't listed
    int cls = ev["transportation"]["product"]["class"] | -1;   // 1 S-Bahn, 2 U-Bahn
    int group = source == S_PARTNACH ? (cls == 2 ? G_UBAHN : G_BUS) : (cls == 1 ? G_SBAHN : G_REGIO);
    Dep d;
    d.route = ev["transportation"]["number"] | "";
    d.dest = shortName(ev["transportation"]["destination"]["name"] | "");
    d.platform = ev["location"]["properties"]["platform"] | "";
    d.planned = parseUtc(ev["departureTimePlanned"] | "");
    d.when = parseUtc(ev["departureTimeEstimated"] | "");
    if (!d.when) d.when = d.planned;
    if (d.when) lists[group].push_back(d);
  }
  for (int g = 0; g < NGROUPS; g++)
    if (sourceOf(g) == source)
      std::stable_sort(lists[g].begin(), lists[g].end(), [](const Dep& x, const Dep& y) { return x.when < y.when; });
  return true;
}

// ================= drawing: components =================
void drawCard(int x, int y, int w, int h) {
  epaper.fillRoundRect(x, y, w, h, 12, TFT_BLACK);
  epaper.fillRoundRect(x + 2, y + 2, w - 4, h - 4, 10, TFT_WHITE);
}

// Text with capitals centred on cy; datum picks left, centre or right of x.
// No background box, and no library centring: both measure to the tallest accented letter,
// which pushes text low and out of badges.
void drawText(const String& s, int x, int cy, const GFXfont* font, int datum = L_BASELINE, int color = TFT_BLACK) {
  int capHeight = font == &Bold24 ? 33 : font == &Bold18 ? 25 : font == &Bold9 || font == &Sans9 ? 13 : 17;
  epaper.setTextColor(color);
  epaper.setTextDatum(datum);
  epaper.setFreeFont(font);
  epaper.drawString(s, x, cy + capHeight / 2);
}

String fit(const String& s, int maxW, const GFXfont* font) {
  epaper.setFreeFont(font);
  return fitText(s, maxW);
}

int textW(const String& s, const GFXfont* font) {
  epaper.setFreeFont(font);
  return epaper.textWidth(s);
}

// 36 px mode logo with its left edge at x, centred on cy. Returns its width.
int drawLogo(int group, int x, int cy) {
  const char* label = group == G_UBAHN ? "U" : group == G_BUS ? "BUS" : group == G_SBAHN ? "S" : "RB";
  int w = group == G_BUS ? 56 : group == G_REGIO ? 46 : 36;
  if (group == G_SBAHN) epaper.fillCircle(x + 18, cy, 18, TFT_BLACK);
  else epaper.fillRoundRect(x, cy - 18, w, 36, group == G_BUS ? 18 : 4, TFT_BLACK);
  bool big = group == G_UBAHN || group == G_SBAHN;
  drawText(label, x + w / 2, cy, big ? &Bold18 : &Bold12, C_BASELINE, TFT_WHITE);
  return w;
}

// The next departures from each side of the stop, in turn, so both directions are always listed.
std::vector<Dep> pickRows(const std::vector<Dep>& v) {
  std::vector<String> platforms;
  for (const Dep& d : v)
    if (std::find(platforms.begin(), platforms.end(), d.platform) == platforms.end()) platforms.push_back(d.platform);
  std::vector<Dep> out;
  for (int round = 0; round < ROWS && (int)out.size() < ROWS; round++)
    for (const String& p : platforms) {
      int seen = 0;
      for (const Dep& d : v)
        if (d.platform == p && seen++ == round) {
          if ((int)out.size() < ROWS) out.push_back(d);
          break;
        }
    }
  std::stable_sort(out.begin(), out.end(), [](const Dep& x, const Dep& y) {
    return x.platform == y.platform ? x.when < y.when : x.platform < y.platform;
  });
  return out;
}

// Trains that leave together and split later are listed once, e.g. "RB 55/56/57  Schliersee/Lenggries/Tegernsee".
std::vector<Dep> mergeCoupled(std::vector<Dep> v) {
  std::stable_sort(v.begin(), v.end(), [](const Dep& x, const Dep& y) { return x.route < y.route; });
  std::vector<Dep> out;
  for (const Dep& d : v) {
    Dep* same = nullptr;
    for (Dep& o : out)
      if (o.planned == d.planned && o.platform == d.platform) same = &o;
    if (!same) { out.push_back(d); continue; }
    int digits = 0;                                  // "RB 56" after "RB 55" is added as "/56"
    while (digits < (int)d.route.length() && !isDigit(d.route[digits])) digits++;
    same->route += "/" + (same->route.startsWith(d.route.substring(0, digits)) ? d.route.substring(digits) : d.route);
    if (("/" + same->dest + "/").indexOf("/" + d.dest + "/") < 0) same->dest += "/" + d.dest;
  }
  std::stable_sort(out.begin(), out.end(), [](const Dep& x, const Dep& y) { return x.when < y.when; });
  return out;
}

String countdown(const Dep& d, time_t now) {
  int mins = (int)(d.when - now) / 60;
  if (mins < 1) return "now";
  if (mins >= 60) return hhmm(d.when);
  return String(mins) + " min";
}

// The line number, if every departure in the list shares one; otherwise "" and each row names its own.
String commonRoute(const std::vector<Dep>& v) {
  if (v.empty()) return "";
  for (const Dep& d : v) if (d.route != v[0].route) return "";
  return v[0].route;
}

// Departure rows: destination on the left, time on the right, a rule between the two directions.
// Regional trains show clock times and their line numbers.
void drawRows(int x, int y, int w, int rowH, int group, const std::vector<Dep>& all, bool haveData, time_t now) {
  std::vector<Dep> v = pickRows(all);
  if (!haveData || v.empty()) {
    drawText(haveData ? "No departures listed" : "No data", x, y + rowH / 2, &Sans12);
    return;
  }
  bool regio = group == G_REGIO;
  bool nameRows = !regio && !commonRoute(v).length();
  for (int i = 0; i < (int)v.size(); i++) {
    const Dep& d = v[i];
    if (i && d.platform != v[i - 1].platform) {
      epaper.drawFastHLine(x, y + 1, w, TFT_BLACK);
      y += 4;
    }
    int cy = y + rowH / 2;
    String t = regio ? hhmm(d.when) : countdown(d, now);
    int tw = textW(t, &Bold18);
    drawText(t, x + w, cy, &Bold18, R_BASELINE);
    int room = w - max(tw, regio ? 90 : 0) - 10;
    if (regio) {
      int labelW = textW(d.route, &Bold9) + 10;
      if (labelW + textW(d.dest, &Sans12) <= room) {  // "RB 58  Holzkirchen" on one line
        drawText(d.route, x, cy + 2, &Bold9);
        drawText(d.dest, x + labelW, cy, &Sans12);
      } else {                                        // long split-train destinations go underneath
        drawText(fit(d.route, room, &Bold9), x, cy - 8, &Bold9);
        drawText(fit(d.dest, room, &Sans9), x, cy + 9, &Sans9);
      }
    } else {
      String name = nameRows ? d.route + "  " + d.dest : d.dest;
      drawText(fit(name, room, &Sans12), x, cy, &Sans12);
    }
    y += rowH;
  }
}

// Logo, stop name and, when there is only one, the line number. Underlined across the card.
void drawHeader(int x, int y, int w, int group, const char* title, const String& route) {
  int logoW = drawLogo(group, x + 12, y + 26);
  drawText(title, x + 12 + logoW + 12, y + 27, &Bold12);
  drawText(route, x + w - 14, y + 27, &Bold12, R_BASELINE);
  epaper.drawFastHLine(x + 12, y + 48, w - 24, TFT_BLACK);
}

// Date and time of the shown data on the left; last problem and version on the right.
void drawFooterLine(time_t dataTime) {
  epaper.setTextColor(TFT_BLACK);
  epaper.setFreeFont(&Sans9);
  epaper.setTextDatum(ML_DATUM);
  epaper.drawString(dateText(dataTime) + "   |   Updated " + hhmm(dataTime), MARGIN + 4, FOOTER_Y);
  epaper.setFreeFont(&Sans9);
  epaper.setTextDatum(MR_DATUM);
  String ver = "v" + String(FW_VERSION) + (channel == "beta" ? " beta" : "");
  int verW = epaper.textWidth(ver);
  epaper.drawString(ver, 800 - MARGIN - 4, FOOTER_Y);
  if (failCount > 0) {
    epaper.setFreeFont(&Sans9);
    epaper.drawString(fitText("! " + lastErr, 400), 800 - MARGIN - 4 - verW - 12, FOOTER_Y);
  }
}


// ================= drawing: screens =================
// Sends the frame buffer to the panel. Partial updates cover only the changed rectangle and
// don't flash; a full update is forced periodically and after a restart to clear ghosting.
void show() {
  uint8_t* frame = (uint8_t*)epaper.getPointer();
  time_t now = time(nullptr);
  bool full = forceFull || !shownFrame || (timeValid(now) && now - lastFull >= (time_t)FULL_REFRESH_SEC);
  if (full) {
    epaper.update();
    lastFull = now;
    forceFull = false;
    Serial.println("[screen] full refresh");
  } else {
    const int stride = 800 / 8;
    int top = -1, bottom = -1, left = stride, right = -1;
    for (int y = 0; y < 480; y++) {
      const uint8_t* a = frame + y * stride;
      const uint8_t* b = shownFrame + y * stride;
      if (!memcmp(a, b, stride)) continue;
      if (top < 0) top = y;
      bottom = y;
      for (int x = 0; x < stride; x++) if (a[x] != b[x]) { left = min(left, x); right = max(right, x); }
    }
    if (top < 0) return;
    epaper.partial(shownFrame, left * 8, top, (right - left + 1) * 8, bottom - top + 1);
    Serial.printf("[screen] partial refresh x=%d y=%d w=%d h=%d\n", left * 8, top, (right - left + 1) * 8, bottom - top + 1);
  }
  if (shownFrame) memcpy(shownFrame, frame, FRAME_BYTES);
}

void messageScreen(const String& line1, const String& line2) {
  epaper.fillScreen(TFT_WHITE);
  epaper.setTextColor(TFT_BLACK);
  epaper.setTextDatum(MC_DATUM);
  epaper.setFreeFont(&Bold18);
  epaper.drawString(line1, 400, 200);
  epaper.setFreeFont(&Sans12);
  epaper.drawString(fitText(line2, 760), 400, 260);
  forceFull = true;
  show();
}


void drawDepartures(time_t now) {
  time_t dataTime = failCount > 0 && lastOk ? lastOk : now;
  std::vector<Dep> cur[NGROUPS];                     // cached data minus what has already left
  bool have[NGROUPS];
  for (int g = 0; g < NGROUPS; g++) {
    int s = sourceOf(g);
    have[g] = fetchedAt[s] && now - fetchedAt[s] <= (time_t)STALE_MAX_SEC;
    for (const Dep& d : lists[g])
      if (have[g] && d.when >= now - 20) cur[g].push_back(d);
  }
  cur[G_REGIO] = mergeCoupled(cur[G_REGIO]);

  epaper.fillScreen(TFT_WHITE);
  for (int g = G_UBAHN; g <= G_BUS; g++) {
    int x = MARGIN + g * (HALF_W + GAP);
    drawCard(x, TOP_Y, HALF_W, TOP_H);
    drawHeader(x, TOP_Y, HALF_W, g, SOURCE_NAME[S_PARTNACH], commonRoute(pickRows(cur[g])));
    drawRows(x + 14, TOP_Y + 52, HALF_W - 28, 38, g, cur[g], have[g], now);
  }

  drawCard(MARGIN, LOW_Y, FULL_W, LOW_H);
  int split = MARGIN + SBAHN_W;
  drawHeader(MARGIN, LOW_Y, SBAHN_W, G_SBAHN, SOURCE_NAME[S_HARRAS], commonRoute(pickRows(cur[G_SBAHN])));
  drawHeader(split, LOW_Y, FULL_W - SBAHN_W, G_REGIO, "Regional", "");
  epaper.drawFastVLine(split, LOW_Y + 10, LOW_H - 20, TFT_BLACK);
  drawRows(MARGIN + 14, LOW_Y + 52, SBAHN_W - 28, 37, G_SBAHN, cur[G_SBAHN], have[G_SBAHN], now);
  drawRows(split + 14, LOW_Y + 52, FULL_W - SBAHN_W - 28, 37, G_REGIO, cur[G_REGIO], have[G_REGIO], now);

  drawFooterLine(dataTime);
  show();
}

void drawInfo(time_t now) {
  epaper.fillScreen(TFT_WHITE);
  drawCard(MARGIN, 16, 800 - 2 * MARGIN, 424);
  epaper.setTextColor(TFT_BLACK);
  epaper.setTextDatum(ML_DATUM);
  epaper.setFreeFont(&Bold18);
  epaper.drawString("Board info", MARGIN + 20, 48);
  epaper.drawFastHLine(MARGIN + 14, 76, 800 - 2 * MARGIN - 28, TFT_BLACK);
  int rssi = WiFi.RSSI();
  String quality = rssi > -60 ? "strong" : rssi > -72 ? "OK" : "weak";
  float bat = readBattery();
  unsigned long upMin = millis() / 60000;
  String lines[] = {
    "Wi-Fi network:   " + WiFi.SSID(),
    "Wi-Fi signal:    " + quality + " (" + String(rssi) + " dBm)",
    "Last good update: " + (lastOk ? hhmm(lastOk) : String("never")),
    "Failed updates in a row: " + String(failCount),
    "Last problem:    " + lastErr,
    "Battery:         " + (bat > 4.3 ? String("not connected / USB") : String(bat, 2) + " V"),
    "Software v" + String(FW_VERSION) + " (" + channel + ")   |   up " + String(upMin / 60) + " h " + String(upMin % 60) + " min",
  };
  epaper.setTextDatum(TL_DATUM);
  epaper.setFreeFont(&Sans12);
  int y = 92;
  for (String& l : lines) { epaper.drawString(fitText(l, 720), MARGIN + 20, y); y += 48; }
  epaper.setFreeFont(&Sans9);
  epaper.setTextDatum(ML_DATUM);
  epaper.drawString("D1 refresh   |   D2 routes / departures   |   hold D4 5 s: forget Wi-Fi", MARGIN + 4, FOOTER_Y);
  show();
}

// ================= routes =================
bool isWalk(int cls) { return cls >= 99; }
bool isBus(int cls)  { return cls >= 5 && cls <= 11; }

// "lat,lon" to MVV's "lon:lat:WGS84[DD.ddddd]", URL-encoded.
String coordParam(const String& pos) {
  int comma = pos.indexOf(',');
  return pos.substring(comma + 1) + "%3A" + pos.substring(0, comma) + "%3AWGS84%5BDD.ddddd%5D";
}

// The best way from home to a place if leaving now.
bool fetchRoute(const Place& place, Route& best, String& err) {
  JsonDocument filter;
  JsonObject leg = filter["journeys"].add<JsonObject>()["legs"].add<JsonObject>();
  leg["duration"] = true;
  leg["isCancelled"] = true;
  leg["transportation"]["number"] = true;
  leg["transportation"]["product"]["class"] = true;
  leg["origin"]["departureTimePlanned"] = true;
  leg["origin"]["departureTimeEstimated"] = true;
  leg["destination"]["name"] = true;
  leg["destination"]["arrivalTimePlanned"] = true;
  leg["destination"]["arrivalTimeEstimated"] = true;
  String url = String(TRIP_URL) + "&name_origin=" + coordParam(homePos) + "&name_destination=" + coordParam(place.pos);
  JsonDocument doc;
  if (!fetchJson(url, doc, filter, err, "journeys", true)) {
    esp_task_wdt_reset();
    doc.clear();
    if (!fetchJson(url, doc, filter, err, "journeys", true)) return false;
  }

  time_t now = time(nullptr), bestScore = 0;
  for (JsonObject journey : doc["journeys"].as<JsonArray>()) {
    Route r;
    bool cancelled = false;
    int buses = 0;
    for (JsonObject l : journey["legs"].as<JsonArray>()) {
      Leg g;
      g.cls = l["transportation"]["product"]["class"] | 100;
      g.line = l["transportation"]["number"] | "";
      g.to = shortName(l["destination"]["name"] | "");
      g.mins = ((l["duration"] | 0) + 59) / 60;
      time_t dep = parseUtc(l["origin"]["departureTimeEstimated"] | (l["origin"]["departureTimePlanned"] | ""));
      time_t arr = parseUtc(l["destination"]["arrivalTimeEstimated"] | (l["destination"]["arrivalTimePlanned"] | ""));
      if (r.legs.empty()) r.leave = dep;
      r.arrive = arr;
      cancelled |= l["isCancelled"] | false;
      buses += isBus(g.cls);
      r.legs.push_back(g);
    }
    if (cancelled || r.legs.empty() || !r.arrive || r.leave < now - 60) continue;
    time_t score = r.arrive + buses * BUS_PENALTY_SEC;
    if (!best.ok || score < bestScore || (score == bestScore && r.leave > best.leave)) {
      best = r;
      best.ok = true;
      bestScore = score;
    }
  }
  if (!best.ok) err = "no route found";
  return best.ok;
}

// A line with round ends.
void stroke(int x1, int y1, int x2, int y2) {
  int steps = max(abs(x2 - x1), abs(y2 - y1));
  for (int i = 0; i <= steps; i++)
    epaper.fillCircle(x1 + (x2 - x1) * i / max(steps, 1), y1 + (y2 - y1) * i / max(steps, 1), 2, TFT_BLACK);
}

void drawWalker(int x, int cy) {
  epaper.fillCircle(x + 15, cy - 15, 4, TFT_BLACK);
  stroke(x + 13, cy - 7, x + 11, cy + 3);                                   // body
  stroke(x + 11, cy + 3, x + 16, cy + 9);  stroke(x + 16, cy + 9, x + 17, cy + 16);   // front leg
  stroke(x + 11, cy + 3, x + 8, cy + 10);  stroke(x + 8, cy + 10, x + 3, cy + 16);    // back leg
  stroke(x + 13, cy - 7, x + 18, cy - 1);  stroke(x + 18, cy - 1, x + 22, cy);        // arms
  stroke(x + 13, cy - 7, x + 7, cy - 3);   stroke(x + 7, cy - 3, x + 6, cy + 2);
}

void drawHouse(int x, int cy) {
  epaper.fillTriangle(x, cy - 2, x + 18, cy - 18, x + 36, cy - 2, TFT_BLACK);
  epaper.fillRect(x + 6, cy - 4, 24, 20, TFT_BLACK);
  epaper.fillRoundRect(x + 14, cy + 3, 9, 13, 3, TFT_WHITE);
}

// Line badge, shaped by mode: square U-Bahn, round-ended S-Bahn and bus, outlined tram and rail.
int drawLineBadge(const Leg& leg, int x, int cy) {
  int w = max(48, textW(leg.line, &Bold12) + 22);
  bool outlined = leg.cls != 1 && leg.cls != 2 && !isBus(leg.cls);
  int radius = leg.cls == 2 || outlined ? 5 : 17;
  epaper.fillRoundRect(x, cy - 17, w, 34, radius, TFT_BLACK);
  if (outlined) epaper.fillRoundRect(x + 2, cy - 15, w - 4, 30, 3, TFT_WHITE);
  drawText(leg.line, x + w / 2, cy, &Bold12, C_BASELINE, outlined ? TFT_BLACK : TFT_WHITE);
  return w;
}

// walking man > U6 > U2 > walking man. Walks while changing aren't shown.
void drawChain(const Route& r, int x, int cy) {
  bool first = true;
  for (int i = 0; i < (int)r.legs.size(); i++) {
    const Leg& g = r.legs[i];
    if (isWalk(g.cls) && i != 0 && i != (int)r.legs.size() - 1) continue;
    if (!first) {                                    // chevron
      stroke(x + 8, cy - 7, x + 15, cy);
      stroke(x + 15, cy, x + 8, cy + 7);
      x += 28;
    }
    first = false;
    if (isWalk(g.cls)) {
      drawWalker(x, cy);
      String m = String(g.mins) + "'";
      drawText(m, x + 27, cy + 8, &Sans9);
      x += 30 + textW(m, &Sans9) + 4;
    } else {
      x += drawLineBadge(g, x, cy) + 4;
    }
  }
}

// "Walk to <stop>  ·  <line> to <stop>  ·  walk N min", wrapped onto two lines.
void drawSteps(const Route& r, int x, int cy, int maxW) {
  std::vector<String> steps;
  int n = r.legs.size();
  for (int i = 0; i < n; i++) {
    const Leg& g = r.legs[i];
    if (!isWalk(g.cls)) steps.push_back(g.line + " to " + g.to);
    else if (n == 1 || i == n - 1) steps.push_back("walk " + String(g.mins) + " min");
    else if (i == 0) steps.push_back("Walk to " + g.to);
  }
  String line;
  int row = 0;
  for (const String& step : steps) {
    String joined = line.length() ? line + "  ·  " + step : step;
    if (line.length() && row == 0 && textW(joined, &Sans12) > maxW) {
      drawText(line, x, cy, &Sans12);
      row = 1;
      line = step;
    } else {
      line = joined;
    }
  }
  drawText(fit(line, maxW, &Sans12), x, cy + row * 28, &Sans12);
}

void drawRouteTitle(time_t now) {
  epaper.fillScreen(TFT_WHITE);
  drawHouse(MARGIN + 6, 32);
  drawText("If you leave now ...", MARGIN + 56, 33, &Bold18);
  drawText(hhmm(now), 800 - MARGIN - 6, 33, &Bold18, R_BASELINE);
}

void showRoutes() {
  Route routes[NPLACES];
  String errors[NPLACES];
  for (int i = 0; i < NPLACES; i++) {
    if (!homePos.length() || !places[i].pos.length()) continue;
    esp_task_wdt_reset();
    if (!fetchRoute(places[i], routes[i], errors[i]))
      Serial.printf("[route] %d failed: %s\n", i + 1, errors[i].c_str());
    else
      Serial.printf("[route] %d ok, %d legs, heap %u\n", i + 1, routes[i].legs.size(), ESP.getFreeHeap());
  }

  time_t now = time(nullptr);
  drawRouteTitle(now);
  for (int i = 0; i < NPLACES; i++) {
    int y = 62 + i * 196, h = 186, x = MARGIN, right = 800 - MARGIN - 20;
    drawCard(x, y, FULL_W, h);
    const Route& r = routes[i];
    if (!homePos.length() || !places[i].pos.length()) {
      drawText("No place set up yet", x + 20, y + h / 2, &Sans12);
      continue;
    }
    drawText(fit(places[i].label, 500, &Bold18), x + 20, y + 33, &Bold18);
    if (!r.ok) {
      drawText(fit("Couldn't find a route: " + errors[i], FULL_W - 40, &Sans12), x + 20, y + 100, &Sans12);
      continue;
    }
    drawText(hhmm(r.arrive), right, y + 36, &Bold24, R_BASELINE);
    drawText("leave " + hhmm(r.leave), right, y + 74, &Sans12, R_BASELINE);
    drawText(String((int)(r.arrive - now + 59) / 60) + " min from now", right, y + 99, &Sans9, R_BASELINE);
    drawChain(r, x + 20, y + 83);
    drawSteps(r, x + 20, y + 137, FULL_W - 40);
  }
  drawFooterLine(now);
  show();
}

// ================= refresh =================
void refresh() {
  time_t now = time(nullptr);
  int failed = 0;
  String firstErr;
  for (int s = 0; s < NSOURCES; s++) {
    esp_task_wdt_reset();
    String err;
    if (!fetchStop(s, err)) {
      failed++;
      if (firstErr.length() == 0) firstErr = String(SOURCE_NAME[s]) + ": " + err;
      Serial.printf("[mvv] %s failed: %s\n", SOURCE_NAME[s], err.c_str());
      continue;
    }
    fetchedAt[s] = now;
  }
  if (failed) {
    failCount++;
    setError(firstErr);
  } else {
    failCount = 0;
    lastOk = now;
  }
  Serial.printf("[mvv] refresh %s, heap %u\n", failed ? "had failures" : "ok", ESP.getFreeHeap());
  for (int g = 0; g < NGROUPS; g++) {
    Serial.printf("[mvv] %s: %u departures\n", GROUP_NAME[g], lists[g].size());
  }
  drawDepartures(now);
}

// ================= over-the-air updates =================
// The channel's version.json ({"version":N,"bin":"firmware.bin","md5":"...","size":N}) and firmware
// are published by the GitHub workflows. Certificates are verified against the built-in CA bundle.

// Take over confirming a freshly installed image (see setup); the core would otherwise confirm it at boot.
extern "C" bool verifyRollbackLater() { return true; }

String otaBase() { return String(OTA_BASE) + (channel == "beta" ? "beta/" : ""); }

bool otaPendingVerify() {
  esp_ota_img_states_t state;
  return esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
         state == ESP_OTA_IMG_PENDING_VERIFY;
}

void installUpdate(int version, const String& bin, const String& md5, int size) {
  Serial.printf("[ota] installing v%d\n", version);
  messageScreen("Updating", "Installing new software, this takes about a minute.");
  esp_task_wdt_reset();
  WiFiClientSecure client;
  client.useBuiltinCACertBundle();
  HTTPClient http;
  http.setTimeout(30000);
  if (!http.begin(client, otaBase() + bin)) return;
  int code = http.GET();
  int len = http.getSize();
  if (code != 200 || len <= 0 || (size > 0 && len != size)) {
    Serial.printf("[ota] download failed: HTTP %d, %d bytes\n", code, len);
    setError("update download failed (HTTP " + String(code) + ")");
    http.end();
    forceFull = true;
    return;
  }
  bool ok = Update.begin(len);
  if (ok && md5.length() == 32) Update.setMD5(md5.c_str());
  ok = ok && Update.writeStream(http.getStream()) == (size_t)len && Update.end();
  http.end();
  if (!ok) {
    Serial.printf("[ota] install failed: %s\n", Update.errorString());
    setError(String("update failed: ") + Update.errorString());
    Update.abort();
    forceFull = true;
    return;
  }
  Serial.println("[ota] installed, restarting");
  delay(500);
  ESP.restart();
}

// Returns true if version.json was read. Installs and restarts if it lists a newer version.
bool checkForUpdate() {
  esp_task_wdt_reset();
  lastUpdateCheck = time(nullptr);                   // also on failure, so the loop doesn't retry immediately
  WiFiClientSecure client;
  client.useBuiltinCACertBundle();
  HTTPClient http;
  http.setTimeout(15000);
  if (!http.begin(client, otaBase() + "version.json")) return false;
  int code = http.GET();
  if (code != 200) {
    Serial.printf("[ota] version check failed: HTTP %d\n", code);
    http.end();
    return false;
  }
  JsonDocument doc;
  DeserializationError e = deserializeJson(doc, http.getString());
  http.end();
  if (e) return false;
  int latest = doc["version"] | 0;
  Serial.printf("[ota] %s channel: running v%d, published v%d\n", channel.c_str(), FW_VERSION, latest);
  if (latest > FW_VERSION)
    installUpdate(latest, doc["bin"] | "firmware.bin", doc["md5"] | "", doc["size"] | 0);
  return true;
}

// ================= heartbeat =================
// Pings healthchecks.io hourly. Missing pings (no power, lost Wi-Fi) trigger its alert;
// a long run of failed refreshes pings /fail instead. The body shows up in the healthchecks.io log.
void heartbeat(time_t now) {
  if (!heartbeatUrl.length() || WiFi.status() != WL_CONNECTED || !timeValid(now)) return;
  if (lastHeartbeat && now - lastHeartbeat < (time_t)HEARTBEAT_SEC) return;
  esp_task_wdt_reset();
  WiFiClientSecure client;
  client.useBuiltinCACertBundle();
  HTTPClient http;
  http.setTimeout(10000);
  String url = heartbeatUrl + (failCount >= HEARTBEAT_FAIL_AT ? "/fail" : "");
  if (!http.begin(client, url)) return;
  String body = "v" + String(FW_VERSION) + " " + channel + " failCount=" + failCount + " lastErr=" + lastErr +
                " lastOk=" + (lastOk ? hhmm(lastOk) : String("never")) + " rssi=" + WiFi.RSSI() +
                " battery=" + String(readBattery(), 2) + " heap=" + ESP.getFreeHeap() +
                " uptime=" + String(millis() / 3600000) + "h";
  int code = http.POST(body);
  http.end();
  Serial.printf("[heartbeat] HTTP %d\n", code);
  lastHeartbeat = now;                               // retry next hour even on failure
}

// ================= battery =================
// On USB the charger holds the battery above LOW_BATTERY_V. If the board is unplugged it keeps
// running on the battery; before that runs out, say so on screen and sleep until replugged.
void sleepUntilPluggedIn() {
  Serial.println("[battery] low, sleeping");
  Serial.flush();
  uint64_t mask = 0;
  for (int p : BTN_PINS) {
    rtc_gpio_init((gpio_num_t)p);
    rtc_gpio_set_direction((gpio_num_t)p, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en((gpio_num_t)p);
    rtc_gpio_pulldown_dis((gpio_num_t)p);
    mask |= 1ULL << p;
  }
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_LOW);
  esp_sleep_enable_timer_wakeup(30ULL * 60 * 1000000ULL);
  esp_deep_sleep_start();
}

bool batteryLow() {
  float v = readBattery();
  return v > 3.0 && v < LOW_BATTERY_V;               // below 3.0 means no battery fitted
}

void checkBattery() {
  lowBatteryCount = batteryLow() ? lowBatteryCount + 1 : 0;
  if (lowBatteryCount < 3) return;
  messageScreen("Please plug me in", "The board is running on its battery, which is nearly empty.");
  epaper.sleep();
  sleepUntilPluggedIn();
}

// ================= buttons and serial =================
void forgetWifi() {
  Serial.println("[button] D4 held: forgetting Wi-Fi");
  messageScreen("Forgetting Wi-Fi", "Wi-Fi setup will start in a moment");
  WiFiManager wm;
  wm.resetSettings();
  delay(1000);
  ESP.restart();
}

void toggleRoutes() {
  infoUntilMs = 0;
  nextRefreshMs = 0;
  if (routesUntilMs) {
    routesUntilMs = 0;
    Serial.println("[button] D2: departures");
    return;
  }
  routesUntilMs = millis() + ROUTES_SHOW_SEC * 1000UL;
  Serial.println("[button] D2: routes");
  drawRouteTitle(time(nullptr));
  drawText("Finding the best way ...", 400, 240, &Sans12, C_BASELINE);
  show();
}

void handleButtons() {
  for (int i = 0; i < 3; i++) {
    if (!btnFlag[i]) continue;
    btnFlag[i] = false;
    unsigned long t = millis();
    while (!digitalRead(BTN_PINS[i])) {              // wait for release; D4 held long enough forgets Wi-Fi
      esp_task_wdt_reset();
      if (i == 2 && millis() - t >= HOLD_FORGET_MS) forgetWifi();
      delay(20);
    }
    if (millis() - t < 30) continue;                 // bounce
    time_t now = time(nullptr);
    if (i == 0) {
      Serial.println("[button] D1: refresh and check for updates");
      infoUntilMs = 0;
      checkForUpdate();
      nextRefreshMs = 0;
    } else if (i == 1) {
    } else if (i == 1) {
      toggleRoutes();
    } else {
      Serial.println("[button] D4: info screen");
      infoUntilMs = millis() + INFO_SHOW_SEC * 1000UL;
      drawInfo(now);
    }
  }
}

// Serial commands, for setting up a board over USB:
//   channel beta|stable    which release channel this board follows
//   heartbeat <url>|off    override the compiled-in healthchecks.io URL for this board
//   home <lat,lon>         where routes start (tools/set_places.py sets this and the places)
//   place <1|2> <lat,lon> <label>
//   routes                 same as pressing D2
//   shot                   dump the screen (tools/screenshot.py)
//   update                 check for an update now
void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { line += c; continue; }
    line.trim();
    if (line.startsWith("channel ")) {
      String ch = line.substring(8);
      if (ch == "beta" || ch == "stable") { channel = ch; prefs.putString("channel", ch); }
      Serial.println("[serial] channel = " + channel);
      forceFull = true;
      nextRefreshMs = 0;
    } else if (line.startsWith("heartbeat ")) {
      String url = line.substring(10);
      heartbeatUrl = url == "off" ? "" : url;
      prefs.putString("heartbeat", heartbeatUrl);
      Serial.println("[serial] heartbeat = " + (heartbeatUrl.length() ? heartbeatUrl : String("off")));
    } else if (line.startsWith("home ")) {
      homePos = line.substring(5);
      prefs.putString("home", homePos);
      Serial.println("[serial] home saved");
    } else if (line.startsWith("place ")) {           // place <1|2> <lat,lon> <label>
      int i = line.substring(6).toInt() - 1;
      int sp = line.indexOf(' ', 8);
      if (i >= 0 && i < NPLACES && sp > 0) {
        places[i].pos = line.substring(8, sp);
        places[i].label = line.substring(sp + 1);
        prefs.putString(i ? "pos2" : "pos1", places[i].pos);
        prefs.putString(i ? "label2" : "label1", places[i].label);
        Serial.printf("[serial] place %d saved\n", i + 1);
      }
    } else if (line == "routes") {                     // same as pressing D2
      toggleRoutes();
    } else if (line == "shot") {
      // Dumps what the panel shows, for tools/screenshot.py.
      Serial.println("[shot] begin");
      for (int y = 0; shownFrame && y < 480; y++) {
        for (int x = 0; x < 100; x++) Serial.printf("%02x", shownFrame[y * 100 + x]);
        Serial.println();
        esp_task_wdt_reset();
      }
      Serial.println("[shot] end");
    } else if (line == "update") {
      checkForUpdate();
    } else if (line.length()) {
      Serial.println("[serial] commands: channel beta|stable, heartbeat <url>|off, home, place, routes, shot, update");
    }
    line = "";
  }
}

// ================= main =================
void setup() {
  Serial.begin(115200);
  for (int p : BTN_PINS) { rtc_gpio_deinit((gpio_num_t)p); pinMode(p, INPUT_PULLUP); }

  prefs.begin("board", false);
  channel = prefs.getString("channel", "stable");
  if (prefs.isKey("heartbeat")) heartbeatUrl = prefs.getString("heartbeat", "");
  homePos = prefs.getString("home", "");
  places[0] = { prefs.getString("label1", ""), prefs.getString("pos1", "") };
  places[1] = { prefs.getString("label2", ""), prefs.getString("pos2", "") };

  bool otaPending = otaPendingVerify();
  Serial.printf("\n===== departure board v%d (%s)%s =====\n", FW_VERSION, channel.c_str(), otaPending ? " new, unconfirmed" : "");

  // Woken from the low-battery sleep and still not plugged in: keep the message, sleep again.
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER && batteryLow()) sleepUntilPluggedIn();

  epaper.begin();
  shownFrame = (uint8_t*)malloc(FRAME_BYTES);
  if (shownFrame) memset(shownFrame, 0, FRAME_BYTES);

  WiFiManager wm;
  wm.setConfigPortalTimeout(300);
  wm.setAPCallback([](WiFiManager*) {
    messageScreen("Wi-Fi setup", String("On your phone, join the Wi-Fi network \"") + SETUP_AP + "\"");
  });
  if (!wm.autoConnect(SETUP_AP)) {
    Serial.println("[wifi] failed, restarting in 5 minutes");
    messageScreen("No Wi-Fi", "Retrying in 5 minutes. Hold D4 for 5 s to set up Wi-Fi again.");
    delay(300000);
    ESP.restart();
  }
  WiFi.setAutoReconnect(true);
  Serial.printf("[wifi] %s, %d dBm\n", WiFi.SSID().c_str(), WiFi.RSSI());

  esp_task_wdt_config_t wdt = { .timeout_ms = WATCHDOG_SEC * 1000, .idle_core_mask = 0, .trigger_panic = true };
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(NULL);

  configTzTime(TZ_MUNICH, "pool.ntp.org", "time.google.com");
  struct tm lt;
  if (!getLocalTime(&lt, 15000)) Serial.println("[time] not set yet");

  // A newly installed image must prove it can still reach the update server before it is kept.
  bool reached = false;
  for (int attempt = 0; attempt < (otaPending ? 3 : 1) && !reached; attempt++) {
    if (attempt) delay(10000);
    reached = checkForUpdate();
  }
  if (otaPending) {
    if (reached) {
      esp_ota_mark_app_valid_cancel_rollback();
      Serial.println("[ota] new version confirmed");
    } else {
      Serial.println("[ota] new version can't reach the update server, rolling back");
      esp_ota_mark_app_invalid_rollback_and_reboot();
    }
  }

  attachInterrupt(digitalPinToInterrupt(BTN_REFRESH), onBtn0, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_VIEW), onBtn1, FALLING);
  attachInterrupt(digitalPinToInterrupt(BTN_INFO), onBtn2, FALLING);
}

void loop() {
  esp_task_wdt_reset();
  handleSerial();
  handleButtons();

  time_t now = time(nullptr);
  if (WiFi.status() != WL_CONNECTED) {
    if (!wifiLostSinceMs) wifiLostSinceMs = millis();
    if (millis() - wifiLostSinceMs > WIFI_LOST_RESTART_SEC * 1000UL) ESP.restart();
  } else {
    wifiLostSinceMs = 0;
  }

  if (infoUntilMs && millis() > infoUntilMs) { infoUntilMs = 0; nextRefreshMs = 0; }
  if (routesUntilMs && millis() > routesUntilMs) { routesUntilMs = 0; nextRefreshMs = 0; }

  if (!infoUntilMs && millis() >= nextRefreshMs) {
    bool night = timeValid(now) && localHour(now) >= NIGHT_FROM && localHour(now) < NIGHT_TO;
    nextRefreshMs = millis() + (night ? REFRESH_NIGHT_SEC : REFRESH_SEC) * 1000UL;
    if (WiFi.status() == WL_CONNECTED && timeValid(now)) routesUntilMs ? showRoutes() : refresh();
    checkBattery();
  }

  if (timeValid(now)) {
    if (now - lastUpdateCheck >= (time_t)UPDATE_CHECK_SEC) checkForUpdate();
    heartbeat(now);
    if (localHour(now) == RESTART_HOUR && millis() > 2 * 3600 * 1000UL) {
      Serial.println("[main] daily restart");
      ESP.restart();
    }
  }
  delay(20);
}
