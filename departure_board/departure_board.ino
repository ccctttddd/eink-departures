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
const int   FW_VERSION = 7;                           // bump for every release; boards install any higher version
const char* OTA_BASE   = "https://ccctttddd.github.io/eink-departures/";   // stable; beta lives under beta/
const char* SETUP_AP   = "Munich-Board-Setup";
const char* TZ_MUNICH  = "CET-1CEST,M3.5.0,M10.5.0/3";
const char* EFA_URL    = "https://efa.mvv-muenchen.de/ng/XML_DM_REQUEST?outputFormat=rapidJSON"
                         "&type_dm=any&mode=direct&useRealtime=1&depType=stopEvents&limit=30";

const char* TRIP_URL   = "https://efa.mvv-muenchen.de/ng/XML_TRIP_REQUEST2?outputFormat=rapidJSON&useRealtime=1"
                         "&type_origin=coord&type_destination=coord&calcNumberOfTrips=5&coordListOutputFormat=NONE";

const uint32_t ROUTES_SHOW_SEC    = 300;             // then back to departures
const int      BUS_PENALTY_SEC    = 180;             // slight preference for rail: each bus ride counts as this much later
// Scheduled updates start LEAD_SEC before the minute turns, to fetch and draw in time; the finished
// screen is sent PANEL_SEC before, which is how long the panel takes to change.
const int      LEAD_SEC           = 12;
const int      PANEL_SEC          = 2;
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
const int NIGHT_FROM = 23, NIGHT_TO = 6;             // sleeping screen; any button shows departures for a while
const uint32_t WEATHER_SEC = 1800;
// Central Munich, deliberately not home: city weather is the same, and this is public.
const char* WEATHER_URL = "https://api.open-meteo.com/v1/forecast?latitude=48.14&longitude=11.58&current=temperature_2m,weather_code,is_day"
                          "&hourly=precipitation_probability,weather_code&forecast_hours=12&timezone=Europe%2FBerlin";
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
const int SBAHN_W = 346;
const int FOOTER_Y = 457;                            // info screen

// Door-to-door routes. Where home and the two places are is stored only on the board (serial
// commands "home" and "place"), never in this code or the published firmware.
const int NPLACES = 2;
// exitStop/exitMins: the stop to get off at and your own walking time from it, overriding MVV's.
struct Place { String label; String pos; String exitStop; int exitMins; };   // pos is "lat,lon"
struct Leg { int cls; String line; String to; int mins; time_t dep; time_t arr; };
struct Route { bool ok = false; time_t leave = 0, arrive = 0; std::vector<Leg> legs; };

// ================= data =================
// Destinations and line numbers all come from MVV, so diversions and early terminations show as they are.
struct Dep { String route; String dest; String platform; time_t when; time_t planned; };
struct Row { Dep first; std::vector<time_t> times; };          // one destination with its next departures
struct Weather { bool ok = false; int temp = 0, code = 0; bool day = true; String advice; time_t at = 0; };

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
// Private settings, stored on the board only (serial commands, see tools/set_places.py).
int walkUbahn = 0, walkBus = 0, walkHarras = 0;      // minutes from the door; departures sooner than this are hidden
int morningFrom = 0, morningTo = 0;                  // weekday hours when routes are the default screen
Weather weather;
std::vector<String> alerts[NSOURCES];                // disruption headlines from the last fetch
unsigned long awakeUntilMs = 0;                      // a button was pressed at night
time_t drawAt = 0;                                   // the time the screen being drawn is for
bool onSchedule = false;                             // drawing ahead for the next minute
String preview;                                      // "night" forces the sleeping screen, for checking it
String homePos;
Place places[NPLACES];
unsigned long toggledUntilMs = 0;                    // non-zero while D2 shows the other screen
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
// A press is a fall after 50 ms of quiet, so contact bounce on release doesn't count as another.
// It's remembered even if the button is let go while the board is busy.
volatile uint32_t btnEdgeMs[3] = { 0, 0, 0 };
void IRAM_ATTR buttonEdge(int i) {
  uint32_t ms = millis();
  if (!digitalRead(BTN_PINS[i]) && ms - btnEdgeMs[i] > 50) btnFlag[i] = true;
  btnEdgeMs[i] = ms;
}
void IRAM_ATTR onBtn0() { buttonEdge(0); }
void IRAM_ATTR onBtn1() { buttonEdge(1); }
void IRAM_ATTR onBtn2() { buttonEdge(2); }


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

// The fonts stop at Latin-1, so typographic dashes and quotes are swapped for plain ones.
String plain(String s) {
  const char* swaps[][2] = { { "–", "-" }, { "—", "-" }, { "„", "\"" }, { "“", "\"" }, { "”", "\"" }, { "’", "'" }, { "…", "..." } };
  for (auto& w : swaps) s.replace(w[0], w[1]);
  return s;
}

String shortName(String s) {
  s = plain(s);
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
    else if (doc[expect].isNull()) err = String("MVV sent no ") + expect;
    else ok = true;
  } else if (code > 0) {
    err = "MVV error HTTP " + String(code);
  } else {
    err = "no connection to MVV (" + http.errorToString(code) + ")";
  }
  http.end();
  return ok;
}

// Keeps each headline once. Some are only a line name and an end time, which says nothing.
void addAlert(int source, String text) {
  text = plain(text);
  text.trim();
  int colon = text.indexOf(':');
  String rest = text.substring(colon + 1);
  rest.trim();
  if (!rest.length() || rest.startsWith("(")) return;
  if (std::find(alerts[source].begin(), alerts[source].end(), text) == alerts[source].end()) alerts[source].push_back(text);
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
  JsonObject info = f["infos"].add<JsonObject>();
  info["type"] = true;
  info["priority"] = true;
  info["infoLinks"].add<JsonObject>()["subtitle"] = true;
  JsonObject hint = f["hints"].add<JsonObject>();
  hint["type"] = true;
  hint["content"] = true;
  String url = String(EFA_URL) + SOURCE_QUERY[source];
  JsonDocument doc;
  if (!fetchJson(url, doc, filter, err)) {
    esp_task_wdt_reset();
    doc.clear();
    if (!fetchJson(url, doc, filter, err)) return false;
  }

  for (int g = 0; g < NGROUPS; g++) if (sourceOf(g) == source) lists[g].clear();
  alerts[source].clear();
  for (JsonObject ev : doc["stopEvents"].as<JsonArray>()) {
    for (JsonObject i : ev["infos"].as<JsonArray>()) {
      String priority = i["priority"] | "";
      if (priority != "high" && priority != "veryHigh") continue;
      addAlert(source, i["infoLinks"][0]["subtitle"] | "");
    }
    for (JsonObject h : ev["hints"].as<JsonArray>())
      if (String(h["type"] | "") == "RTIncidentCall")
        addAlert(source, String(ev["transportation"]["number"] | "") + ": " + (h["content"] | ""));
  }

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
  int capHeight = font == &Bold36 ? 50 : font == &Bold24 ? 33 : font == &Bold18 ? 25 : font == &Bold9 || font == &Sans9 ? 13 : 17;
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

// The line number, if every departure in the list shares one; otherwise "".
String commonRoute(const std::vector<Dep>& v) {
  if (v.empty()) return "";
  for (const Dep& d : v) if (d.route != v[0].route) return "";
  return v[0].route;
}

// One row per destination and side of the stop, with its next departures. At most `maxRows`,
// taking both sides in turn so neither direction is crowded out.
std::vector<Row> makeRows(const std::vector<Dep>& v, int maxRows, int maxTimes) {
  std::vector<Row> all;
  for (const Dep& d : v) {                           // v is soonest first
    Row* row = nullptr;
    for (Row& r : all) if (r.first.platform == d.platform && r.first.dest == d.dest) row = &r;
    if (!row) { all.push_back({ d, {} }); row = &all.back(); }
    if ((int)row->times.size() < maxTimes) row->times.push_back(d.when);
  }
  std::vector<String> sides;
  for (const Row& r : all)
    if (std::find(sides.begin(), sides.end(), r.first.platform) == sides.end()) sides.push_back(r.first.platform);
  std::vector<Row> out;
  for (int round = 0; round < maxRows; round++)
    for (const String& side : sides) {
      int seen = 0;
      for (const Row& r : all)
        if (r.first.platform == side && seen++ == round) {
          if ((int)out.size() < maxRows) out.push_back(r);
          break;
        }
    }
  std::stable_sort(out.begin(), out.end(), [](const Row& x, const Row& y) {
    return x.first.platform == y.first.platform ? x.first.when < y.first.when : x.first.platform < y.first.platform;
  });
  return out;
}

// "9 · 12 min": big numbers, small unit. Draws from x, or ends at x when rightAligned.
// Regional trains (clock) and anything an hour or more away show the time of day. Returns the width.
int drawTimes(const std::vector<time_t>& times, int x, int cy, const GFXfont* big, bool clock, bool rightAligned, time_t now) {
  std::vector<String> parts;
  std::vector<const GFXfont*> fonts;
  bool unit = false;
  for (int i = 0; i < (int)times.size(); i++) {
    int mins = (int)(times[i] - now) / 60;
    String t = clock || mins >= 60 ? hhmm(times[i]) : mins < 1 ? String("now") : String(mins);
    unit = !clock && mins >= 1 && mins < 60;
    if (i) { parts.push_back("·"); fonts.push_back(&Sans12); }
    parts.push_back(t);
    fonts.push_back(t == "now" && big == &Bold24 ? &Bold18 : big);   // the largest font has digits only
  }
  if (unit) { parts.push_back("min"); fonts.push_back(&Sans12); }
  const int space = 7;
  int w = -space;
  for (int i = 0; i < (int)parts.size(); i++) w += textW(parts[i], fonts[i]) + space;
  int cx = rightAligned ? x - w : x;
  for (int i = 0; i < (int)parts.size(); i++) {
    // small text sits on the same baseline as the numbers
    int drop = fonts[i] == &Sans12 && big != &Sans12 ? (big == &Bold24 ? 8 : big == &Bold18 ? 4 : 0) : 0;
    drawText(parts[i], cx, cy + drop, fonts[i]);
    cx += textW(parts[i], fonts[i]) + space;
  }
  return w;
}

// Partnachplatz: one large block per direction. A big countdown to the next departure, the two
// after it alongside, naming their destination only when it differs.
void drawDirections(int x, int y, int w, int h, const std::vector<Dep>& v, bool haveData, time_t now) {
  if (!haveData || v.empty()) {
    drawText(haveData ? "Nothing coming up" : "No data", x, y + 20, &Sans12);
    return;
  }
  std::vector<String> sides;
  for (const Dep& d : v)
    if (std::find(sides.begin(), sides.end(), d.platform) == sides.end()) sides.push_back(d.platform);
  std::sort(sides.begin(), sides.end(), [](const String& a, const String& b) { return a < b; });
  bool nameRoutes = !commonRoute(v).length();
  int blockH = h / 2;
  for (int k = 0; k < (int)sides.size() && k < 2; k++, y += blockH) {
    std::vector<Dep> next;
    for (const Dep& d : v) if (d.platform == sides[k] && next.size() < 3) next.push_back(d);
    const Dep& first = next[0];
    if (k) epaper.drawFastHLine(x, y, w, TFT_BLACK);
    drawText(fit(nameRoutes ? first.route + "  " + first.dest : first.dest, w, &Bold18), x, y + 22, &Bold18);

    int cy = y + blockH - 36;
    // smaller later times when one of them has to name another destination
    bool named = false;
    for (const Dep& d : next) named |= d.dest != first.dest || (nameRoutes && d.route != first.route);
    int bigW = 90;
    int mins = (int)(first.when - now) / 60;
    if (mins < 1) {
      drawText("now", x, cy, &Bold18);
    } else {
      String big = mins >= 60 ? hhmm(first.when) : String(mins);
      drawText(big, x, cy, &Bold36);
      bigW = textW(big, &Bold36) + (mins < 60 ? 8 + textW("min", &Sans12) : 0);
      if (mins < 60) drawText("min", x + textW(big, &Bold36) + 8, cy + 16, &Sans12);
    }

    for (int i = 1; i < (int)next.size(); i++) {
      int ry = cy - 14 + (i - 1) * 31;
      int tw = drawTimes({ next[i].when }, x + w, ry, named ? &Bold12 : &Bold18, false, true, now);
      String note = next[i].dest != first.dest ? next[i].dest : String("");
      if (nameRoutes && next[i].route != first.route) note = next[i].route + " " + note;
      if (note.length()) drawText(fit(note, w - tw - bigW - 22, &Sans9), x + w - tw - 10, ry + 3, &Sans9, R_BASELINE);
    }
  }
}

// Harras S-Bahn, compact: one row each way with the next two trains.
void drawStrip(int x, int y, int w, const std::vector<Dep>& v, bool haveData, time_t now) {
  std::vector<Row> rows = makeRows(v, 2, 2);
  if (!haveData || rows.empty()) {
    drawText(haveData ? "Nothing coming up" : "No data", x, y + 18, &Sans12);
    return;
  }
  bool nameRoutes = !commonRoute(v).length();
  for (const Row& r : rows) {
    int tw = drawTimes(r.times, x + w, y + 17, &Bold12, false, true, now);
    String name = nameRoutes ? r.first.route + "  " + r.first.dest : r.first.dest;
    const GFXfont* font = textW(name, &Sans12) <= w - tw - 10 ? &Sans12 : &Sans9;
    drawText(fit(name, w - tw - 10, font), x, y + 17, font);
    y += 35;
  }
}

// Regional trains, compact: the next one each way with its line numbers and time of day.
void drawRegio(int x, int y, int w, const std::vector<Dep>& v, bool haveData, time_t now) {
  std::vector<Row> rows = makeRows(v, 2, 1);
  if (!haveData || rows.empty()) {
    drawText(haveData ? "Nothing coming up" : "No data", x, y + 18, &Sans12);
    return;
  }
  for (const Row& r : rows) {
    int cy = y + 17;
    int room = w - drawTimes(r.times, x + w, cy, &Bold12, true, true, now) - 12;
    int labelW = textW(r.first.route, &Bold9) + 10;
    if (labelW + textW(r.first.dest, &Sans12) <= room) {
      drawText(r.first.route, x, cy + 2, &Bold9);
      drawText(r.first.dest, x + labelW, cy, &Sans12);
    } else {                                          // long split-train destinations go underneath
      drawText(fit(r.first.route, room, &Bold9), x, cy - 8, &Bold9);
      drawText(fit(r.first.dest, room, &Sans9), x, cy + 9, &Sans9);
    }
    y += 35;
  }
}

// One badge naming the line (or the mode, when several lines share the list), then the stop.
void drawHeader(int x, int y, int w, int group, const char* title, const String& route) {
  int logoW;
  if (route.length() && group != G_REGIO) {
    Leg leg = { group == G_UBAHN ? 2 : group == G_SBAHN ? 1 : 5, route, "", 0, 0, 0 };
    logoW = drawLineBadge(leg, x + 12, y + 24);
  } else {
    logoW = drawLogo(group, x + 12, y + 24);
  }
  drawText(title, x + 12 + logoW + 12, y + 25, &Bold12);
  epaper.drawFastHLine(x + 12, y + 45, w - 24, TFT_BLACK);
}

// ---- weather
void drawCloud(int x, int y) {
  epaper.fillCircle(x + 9, y + 14, 7, TFT_BLACK);
  epaper.fillCircle(x + 18, y + 10, 10, TFT_BLACK);
  epaper.fillCircle(x + 27, y + 15, 6, TFT_BLACK);
  epaper.fillRect(x + 9, y + 14, 19, 8, TFT_BLACK);
}

// 34 x 30 px icon for a WMO weather code.
void drawWeatherIcon(int x, int y, int code, bool day) {
  bool snow = (code >= 71 && code <= 77) || code == 85 || code == 86;
  bool rain = (code >= 51 && code <= 67) || (code >= 80 && code <= 82) || code >= 95;
  if (code <= 1) {
    if (day) {
      epaper.fillCircle(x + 17, y + 15, 7, TFT_BLACK);
      const int rays[8][4] = { {17,1,17,4}, {17,26,17,29}, {3,15,6,15}, {28,15,31,15},
                               {7,5,9,7}, {25,23,27,25}, {7,25,9,23}, {25,7,27,5} };
      for (auto& r : rays) stroke(x + r[0], y + r[1], x + r[2], y + r[3]);
    } else {
      epaper.fillCircle(x + 17, y + 15, 12, TFT_BLACK);
      epaper.fillCircle(x + 23, y + 11, 10, TFT_WHITE);
    }
    return;
  }
  if (code == 45 || code == 48) {
    for (int i = 0; i < 4; i++) stroke(x + 4 + (i % 2) * 4, y + 6 + i * 6, x + 26 + (i % 2) * 4, y + 6 + i * 6);
    return;
  }
  drawCloud(x, y);
  for (int i = 0; i < 3 && (rain || snow); i++) {
    if (snow) epaper.fillCircle(x + 9 + i * 9, y + 27 + (i % 2) * 2, 2, TFT_BLACK);
    else stroke(x + 11 + i * 9, y + 25, x + 8 + i * 9, y + 29);
  }
}

// Clock and date on the left (or how old the data is, if updates are failing); weather on the right.
void drawFooterLine(time_t dataTime) {
  time_t now = drawAt;
  const int cy = 461;
  drawText(hhmm(now), MARGIN + 4, cy, &Bold18);
  int x = MARGIN + 4 + textW(hhmm(now), &Bold18) + 14;
  drawText(failCount > 0 ? "! Departures from " + hhmm(dataTime) : dateText(now), x, cy + 4, &Sans12);

  if (!weather.ok || now - weather.at > 3 * 3600) return;
  String temp = String(weather.temp) + "°";
  int right = 800 - MARGIN - 4;
  if (weather.advice.length()) {
    drawText(weather.advice, right, cy + 4, &Sans12, R_BASELINE);
    right -= textW(weather.advice, &Sans12) + 16;
  }
  drawText(temp, right, cy, &Bold18, R_BASELINE);
  drawWeatherIcon(right - textW(temp, &Bold18) - 44, cy - 16, weather.code, weather.day);
}

// The first disruption headline, and how many more there are.
void drawAlert(int y, const std::vector<String>& list) {
  epaper.fillCircle(MARGIN + 14, y, 12, TFT_BLACK);
  drawText("!", MARGIN + 14, y, &Bold12, C_BASELINE, TFT_WHITE);
  String more = list.size() > 1 ? "+" + String(list.size() - 1) + " more" : String("");
  int moreW = more.length() ? textW(more, &Bold9) + 12 : 0;
  String text = list[0];
  int room = FULL_W - 38 - moreW;
  int paren = text.lastIndexOf(" (");
  if (textW(text, &Sans12) > room && paren > 0) text = text.substring(0, paren);   // drop "(bis ca. ...)"
  const GFXfont* font = textW(text, &Sans12) <= room ? &Sans12 : &Sans9;
  drawText(fit(text, room, font), MARGIN + 34, y, font);
  if (more.length()) drawText(more, 800 - MARGIN - 4, y, &Bold9, R_BASELINE);
}

void drawSleeping() {
  epaper.fillScreen(TFT_WHITE);
  epaper.fillCircle(380, 180, 80, TFT_BLACK);       // moon
  epaper.fillCircle(420, 152, 70, TFT_WHITE);
  drawText("z", 452, 190, &Bold12);
  drawText("z", 478, 160, &Bold18);
  drawText("Z", 510, 120, &Bold18);
  char until[24];
  snprintf(until, sizeof(until), "Sleeping until %02d:00", NIGHT_TO);
  drawText(until, 400, 325, &Bold18, C_BASELINE);
  drawText("Press any button for departures", 400, 375, &Sans12, C_BASELINE);
  showOnTime();
}

// ================= drawing: screens =================
void show();

// Holds a screen drawn ahead of time until it can appear as the minute turns.
void showOnTime() {
  while (onSchedule && time(nullptr) < drawAt - PANEL_SEC && !btnFlag[0] && !btnFlag[1] && !btnFlag[2]) {
    esp_task_wdt_reset();
    delay(50);
  }
  show();
}

// When to start the next scheduled update.
unsigned long nextStartMs() {
  int wait = (60 - LEAD_SEC - (int)(time(nullptr) % 60) + 60) % 60;
  return millis() + (wait < 2 ? wait + 60 : wait) * 1000UL;
}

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
  const int walk[NGROUPS] = { walkUbahn, walkBus, walkHarras, walkHarras };
  std::vector<Dep> cur[NGROUPS];                     // cached data minus what can't be caught any more
  bool have[NGROUPS];
  for (int g = 0; g < NGROUPS; g++) {
    int s = sourceOf(g);
    have[g] = fetchedAt[s] && now - fetchedAt[s] <= (time_t)STALE_MAX_SEC;
    for (const Dep& d : lists[g])
      if (have[g] && d.when >= now + walk[g] * 60 - 20) cur[g].push_back(d);
  }
  cur[G_REGIO] = mergeCoupled(cur[G_REGIO]);

  std::vector<String> notes;
  for (int s = 0; s < NSOURCES; s++)
    if (fetchedAt[s] && now - fetchedAt[s] <= (time_t)STALE_MAX_SEC)
      notes.insert(notes.end(), alerts[s].begin(), alerts[s].end());
  // Partnachplatz gets the space; Harras is a strip. Cards give up some height for a disruption.
  int topY = 8, lowH = 124;
  int lowY = (notes.empty() ? 442 : 410) - lowH, topH = lowY - 8 - topY;

  epaper.fillScreen(TFT_WHITE);
  for (int g = G_UBAHN; g <= G_BUS; g++) {
    int x = MARGIN + g * (HALF_W + GAP);
    drawCard(x, topY, HALF_W, topH);
    drawHeader(x, topY, HALF_W, g, SOURCE_NAME[S_PARTNACH], commonRoute(cur[g]));
    drawDirections(x + 14, topY + 50, HALF_W - 28, topH - 54, cur[g], have[g], now);
  }

  drawCard(MARGIN, lowY, FULL_W, lowH);
  int split = MARGIN + SBAHN_W;
  drawHeader(MARGIN, lowY, SBAHN_W, G_SBAHN, SOURCE_NAME[S_HARRAS], commonRoute(cur[G_SBAHN]));
  drawHeader(split, lowY, FULL_W - SBAHN_W, G_REGIO, "Regional", "");
  epaper.drawFastVLine(split, lowY + 10, lowH - 20, TFT_BLACK);
  drawStrip(MARGIN + 14, lowY + 47, SBAHN_W - 28, cur[G_SBAHN], have[G_SBAHN], now);
  drawRegio(split + 14, lowY + 47, FULL_W - SBAHN_W - 28, cur[G_REGIO], have[G_REGIO], now);

  if (!notes.empty()) drawAlert(427, notes);
  drawFooterLine(dataTime);
  showOnTime();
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

  // Ask from a few minutes ago: MVV assumes a slower walk to the first stop than you take.
  time_t from = time(nullptr) - 180;
  struct tm lt;
  localtime_r(&from, &lt);
  char when[40];
  strftime(when, sizeof(when), "&itdDate=%Y%m%d&itdTime=%H%M", &lt);
  String url = String(TRIP_URL) + when + "&name_origin=" + coordParam(homePos) + "&name_destination=" + coordParam(place.pos);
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
    for (JsonObject l : journey["legs"].as<JsonArray>()) {
      Leg g;
      g.cls = l["transportation"]["product"]["class"] | 100;
      g.line = l["transportation"]["number"] | "";
      g.to = shortName(l["destination"]["name"] | "");
      g.mins = ((l["duration"] | 0) + 59) / 60;
      g.dep = parseUtc(l["origin"]["departureTimeEstimated"] | (l["origin"]["departureTimePlanned"] | ""));
      g.arr = parseUtc(l["destination"]["arrivalTimeEstimated"] | (l["destination"]["arrivalTimePlanned"] | ""));
      cancelled |= l["isCancelled"] | false;
      r.legs.push_back(g);
    }
    if (cancelled || r.legs.empty()) continue;
    r.leave = r.legs.front().dep;
    r.arrive = r.legs.back().arr;

    // Your own walk from your stop: replaces whatever MVV does after getting off there.
    for (int i = 0; place.exitStop.length() && i < (int)r.legs.size(); i++) {
      if (isWalk(r.legs[i].cls) || r.legs[i].to != place.exitStop) continue;
      bool ridesAfter = false;
      for (int j = i + 1; j < (int)r.legs.size(); j++) ridesAfter |= !isWalk(r.legs[j].cls);
      time_t there = r.legs[i].arr + place.exitMins * 60;
      if (ridesAfter && there >= r.arrive) continue;
      r.legs.resize(i + 1);
      r.legs.push_back({ 100, "", "", place.exitMins, r.legs[i].arr, there });
      r.arrive = there;
    }

    // Your own walk to the first stop.
    if (r.legs.size() > 1 && isWalk(r.legs[0].cls)) {
      const Leg& ride = r.legs[1];
      int mine = r.legs[0].to == SOURCE_NAME[S_HARRAS] ? walkHarras
               : r.legs[0].to != SOURCE_NAME[S_PARTNACH] ? 0
               : isBus(ride.cls) ? walkBus : walkUbahn;
      if (mine) {
        r.legs[0].mins = mine;
        r.leave = ride.dep - mine * 60;
      }
    }

    if (!r.arrive || r.leave < now - 30) continue;
    int buses = 0;
    for (const Leg& g : r.legs) buses += isBus(g.cls);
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

// Centred caption under a timeline step, on two lines if needed (split at a space or hyphen).
void drawCaption(const String& text, int cx, int y, int w) {
  String first = text, second;
  if (textW(text, &Sans9) > w) {
    for (int i = text.length() - 1; i > 0; i--) {
      if (text[i] != ' ' && text[i] != '-') continue;
      String head = text.substring(0, text[i] == '-' ? i + 1 : i);
      if (textW(head, &Sans9) > w) continue;
      first = head;
      second = text.substring(i + 1);
      break;
    }
  }
  drawText(fit(first, w, &Sans9), cx, y, &Sans9, C_BASELINE);
  if (second.length()) drawText(fit(second, w, &Sans9), cx, y + 19, &Sans9, C_BASELINE);
}

// Timeline: walking man > U6 > U2 > walking man, each with where it takes you underneath.
// Walks while changing aren't shown.
void drawTimeline(const Route& r, int x, int cy, int w) {
  std::vector<int> shown;
  int n = r.legs.size();
  for (int i = 0; i < n; i++)
    if (!isWalk(r.legs[i].cls) || i == 0 || i == n - 1) shown.push_back(i);
  int step = w / shown.size();
  for (int k = 0; k < (int)shown.size(); k++) {
    int i = shown[k], cx = x + step * k + step / 2;
    const Leg& g = r.legs[i];
    String caption;
    if (k) {                                         // chevron between steps
      int mx = x + step * k - 4;
      stroke(mx, cy - 7, mx + 7, cy);
      stroke(mx + 7, cy, mx, cy + 7);
    }
    if (isWalk(g.cls)) {
      drawWalker(cx - 12, cy);
      caption = String(g.mins) + " min walk";
      if (i == 0 && n > 1) caption = String(g.mins) + " min to " + g.to;
    } else {
      int badgeW = max(48, textW(g.line, &Bold12) + 22);
      drawLineBadge(g, cx - badgeW / 2, cy);
      caption = "to " + g.to;
    }
    drawCaption(caption, cx, cy + 34, step - 16);
  }
}

// The answer to "if I leave now": a big arrival time, ending at right.
void drawArrival(const Route& r, int right, int cy) {
  String t = hhmm(r.arrive);
  drawText(t, right, cy, &Bold36, R_BASELINE);
  drawText("arrive", right - textW(t, &Bold36) - 14, cy + 16, &Sans12, R_BASELINE);
}

// When to actually walk out of the door, for when nothing is leaving right away.
String leaveText(const Route& r, time_t now) {
  int mins = (int)(r.leave - now) / 60;
  if (mins < 1) return "leave now";
  if (mins >= 60) return "leave at " + hhmm(r.leave);
  return "leave in " + String(mins) + " min";
}

void drawRouteTitle() {
  epaper.fillScreen(TFT_WHITE);
  drawHouse(MARGIN + 6, 28);
  drawText("If you leave now ...", MARGIN + 56, 29, &Bold18);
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

  time_t now = drawAt;
  drawRouteTitle();
  for (int i = 0; i < NPLACES; i++) {
    int y = 54 + i * 197, h = 190, x = MARGIN, right = 800 - MARGIN - 20;
    drawCard(x, y, FULL_W, h);
    const Route& r = routes[i];
    if (!homePos.length() || !places[i].pos.length()) {
      drawText("No place set up yet", x + 20, y + h / 2, &Sans12);
      continue;
    }
    drawText(fit(places[i].label, 470, &Bold18), x + 20, y + 31, &Bold18);
    if (!r.ok) {
      drawText(fit("Couldn't find a route: " + errors[i], FULL_W - 40, &Sans12), x + 20, y + 100, &Sans12);
      continue;
    }
    drawText(leaveText(r, now), x + 20, y + 66, &Sans12);
    drawArrival(r, right, y + 40);
    drawTimeline(r, x + 12, y + 108, FULL_W - 24);
  }
  drawFooterLine(now);
  showOnTime();
}

// ================= weather =================
void fetchWeather() {
  JsonDocument filter;
  filter["current"] = true;
  filter["hourly"] = true;
  JsonDocument doc;
  String err;
  if (!fetchJson(WEATHER_URL, doc, filter, err, "current", true)) {
    Serial.println("[weather] failed: " + err);
    return;
  }
  weather.ok = true;
  weather.at = time(nullptr);
  weather.temp = lround(doc["current"]["temperature_2m"] | 0.0f);
  weather.code = doc["current"]["weather_code"] | 0;
  weather.day = (doc["current"]["is_day"] | 1) == 1;
  weather.advice = "";
  // the first of the next 12 hours when rain or snow is more likely than not
  JsonArray chance = doc["hourly"]["precipitation_probability"];
  for (int i = 0; i < (int)chance.size(); i++) {
    if ((chance[i] | 0) < 50) continue;
    int code = doc["hourly"]["weather_code"][i] | 0;
    bool snow = (code >= 71 && code <= 77) || code == 85 || code == 86;
    String at = String(doc["hourly"]["time"][i] | "").substring(11);
    weather.advice = String(snow ? "Snow " : "Rain ") + (i == 0 ? String("now") : "from " + at) +
                     (snow ? "" : " - take an umbrella");
    break;
  }
  Serial.printf("[weather] %d deg, code %d %s\n", weather.temp, weather.code, weather.advice.c_str());
}

// ================= which screen =================
bool isNight(time_t now) {
  int h = localHour(now);
  return h >= NIGHT_FROM || h < NIGHT_TO;
}

bool isMorning(time_t now) {
  struct tm lt;
  localtime_r(&now, &lt);
  return lt.tm_wday >= 1 && lt.tm_wday <= 5 && lt.tm_hour >= morningFrom && lt.tm_hour < morningTo;
}

bool sleeping(time_t now) { return preview == "night" || (isNight(now) && millis() >= awakeUntilMs); }

// Routes by default on weekday mornings, departures otherwise; D2 shows the other one.
bool routesShowing(time_t now) { return isMorning(now) != (toggledUntilMs != 0); }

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
  drawDepartures(drawAt);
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
  prefs.putInt("tried", version);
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
  // Still running something older than what was last installed means that version was rolled back.
  // Don't install it again, or the board would loop; wait for a newer one.
  if (latest > FW_VERSION && latest == prefs.getInt("tried", 0))
    Serial.printf("[ota] v%d failed here before, skipping it\n", latest);
  else if (latest > FW_VERSION)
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
  time_t now = time(nullptr);
  infoUntilMs = 0;
  nextRefreshMs = 0;
  toggledUntilMs = toggledUntilMs ? 0 : millis() + ROUTES_SHOW_SEC * 1000UL;
  bool routes = routesShowing(now);
  Serial.println(routes ? "[button] D2: routes" : "[button] D2: departures");
  if (!routes) return;
  drawRouteTitle();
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
    delay(60);
    btnFlag[i] = false;                              // the contacts bouncing on release aren't a second press
    time_t now = time(nullptr);
    if (sleeping(now)) {                             // at night every button just wakes the departures
      Serial.println("[button] woken");
      preview = "";
      awakeUntilMs = millis() + ROUTES_SHOW_SEC * 1000UL;
      toggledUntilMs = 0;
      nextRefreshMs = 0;
      continue;
    }
    if (i == 0) {
      Serial.println("[button] D1: refresh and check for updates");
      infoUntilMs = 0;
      checkForUpdate();
      nextRefreshMs = 0;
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
//   exit <1|2> <min> <stop>  your walk from the stop where you get off
//   walk <u> <bus> <harras>  minutes from the door; sooner departures are hidden
//   morning <from> <to>    weekday hours when routes are the default screen
//   preview night|off      check the sleeping screen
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
    } else if (line.startsWith("walk ")) {             // walk <U-Bahn> <bus> <Harras> minutes
      if (sscanf(line.c_str() + 5, "%d %d %d", &walkUbahn, &walkBus, &walkHarras) == 3) {
        prefs.putInt("walkU", walkUbahn);
        prefs.putInt("walkB", walkBus);
        prefs.putInt("walkH", walkHarras);
        Serial.println("[serial] walk saved");
        nextRefreshMs = 0;
      }
    } else if (line.startsWith("morning ")) {          // morning <from hour> <to hour>
      if (sscanf(line.c_str() + 8, "%d %d", &morningFrom, &morningTo) == 2) {
        prefs.putInt("mFrom", morningFrom);
        prefs.putInt("mTo", morningTo);
        Serial.println("[serial] morning saved");
        nextRefreshMs = 0;
      }
    } else if (line.startsWith("exit ")) {             // exit <1|2> <minutes> <stop name>
      int i = line.substring(5).toInt() - 1;
      int sp = line.indexOf(' ', 7);
      if (i >= 0 && i < NPLACES && sp > 0) {
        places[i].exitMins = line.substring(7, sp).toInt();
        places[i].exitStop = line.substring(sp + 1);
        prefs.putInt(i ? "exitMin2" : "exitMin1", places[i].exitMins);
        prefs.putString(i ? "exit2" : "exit1", places[i].exitStop);
        Serial.printf("[serial] exit %d saved\n", i + 1);
      }
    } else if (line.startsWith("preview ")) {          // preview night|off
      preview = line.substring(8);
      nextRefreshMs = 0;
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
      Serial.println("[serial] commands: channel beta|stable, heartbeat <url>|off, home, place, exit, walk, morning, preview, routes, shot, update");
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
  places[0] = { prefs.getString("label1", ""), prefs.getString("pos1", ""),
                prefs.getString("exit1", ""), prefs.getInt("exitMin1", 0) };
  places[1] = { prefs.getString("label2", ""), prefs.getString("pos2", ""),
                prefs.getString("exit2", ""), prefs.getInt("exitMin2", 0) };
  walkUbahn = prefs.getInt("walkU", 0);
  walkBus = prefs.getInt("walkB", 0);
  walkHarras = prefs.getInt("walkH", 0);
  morningFrom = prefs.getInt("mFrom", 0);
  morningTo = prefs.getInt("mTo", 0);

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

  attachInterrupt(digitalPinToInterrupt(BTN_REFRESH), onBtn0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(BTN_VIEW), onBtn1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(BTN_INFO), onBtn2, CHANGE);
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
  if (toggledUntilMs && millis() > toggledUntilMs) { toggledUntilMs = 0; nextRefreshMs = 0; }
  if (awakeUntilMs && millis() > awakeUntilMs) { awakeUntilMs = 0; nextRefreshMs = 0; }

  if (!infoUntilMs && millis() >= nextRefreshMs) {
    onSchedule = nextRefreshMs != 0;                 // 0 means a button or startup: draw at once
    now = time(nullptr);
    drawAt = onSchedule && now % 60 >= 60 - LEAD_SEC - 2 ? now - now % 60 + 60 : now;
    if (timeValid(now) && sleeping(drawAt)) {
      drawSleeping();
    } else if (WiFi.status() == WL_CONNECTED && timeValid(now)) {
      if (!weather.ok || now - weather.at >= (time_t)WEATHER_SEC) fetchWeather();
      routesShowing(drawAt) ? showRoutes() : refresh();
    }
    nextRefreshMs = nextStartMs();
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
