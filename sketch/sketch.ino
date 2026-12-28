#include <algorithm>
#include <ArduinoJson.h>  // by Benoit Blanchon 6.21.3
#include <cmath>
#include <DNSServer.h>    // bundled with esp32:esp32 core
#include <ESPmDNS.h>      // bundled with esp32:esp32 core
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <FS.h>
#include <HTTPClient.h>
#include <limits>
#include <map>
#include <Preferences.h>  // bundled with esp32:esp32 core
#include <SPI.h>
#include <SPIFFS.h>
#include <TFT_eSPI.h>  // by Bodmer 2.5.0 (Setup206_LilyGo_T_Display_S3.h)
#include <time.h>
#include <unordered_map>
#include <Update.h>  // bundled with esp32:esp32 core
#include <vector>
#include <WebServer.h>  // bundled with esp32:esp32 core
#include <WiFi.h>       // bundled with esp32:esp32 core
#include <Wire.h>
#include "stops_data.h"
#include "vienna_map.h"
#include "wl_fonts.h"

//#define DEBUG_SERIAL_WIEN_MONITOR 0

// Hardware pins for LILYGO T-Display-S3
#define PIN_BOOT_BTN 0
#define PIN_KEY_BTN 14
#define PIN_POWER_ON 15
#define PIN_TFT_BL 38
#define PIN_TOUCH_INT 16
#define PIN_TOUCH_SCL 17
#define PIN_TOUCH_SDA 18
#define PIN_TOUCH_RST 21
#define CST816S_ADDR 0x15

#define BL_LEDC_CHANNEL 0
#define BL_LEDC_FREQ 5000
#define BL_LEDC_RES 10
#define BL_LEDC_MAX 1023

// Vienna coordinates for accurate local sunrise/sunset calculation
#define VIENNA_LAT 48.2082
#define VIENNA_LON 16.3738

// Vienna timezone (CET/CEST with automatic DST)
#define VIENNA_TZ "CET-1CEST,M3.5.0,M10.5.0/3"

// Warm dark olive-charcoal LED matrix background (#0B0D06 in BGR order for Setup206)
#define TFT_BG tft.color565(6, 13, 11)
#define TFT_TEXT g_text_color
#define URL_BASE \
  "https://www.wienerlinien.at/ogd_realtime/monitor?" \
  "activateTrafficInfo=stoerunglang"
#define JSON_CONFIG_FILE "/sample_config.json"

// Free ESP32-S3 capacitive touch header pins on T-Display-S3
static constexpr int kTouchPinCount = 7;
static constexpr int kTouchPins[kTouchPinCount] = { 1, 2, 3, 10, 11, 12, 13 };

// Forward declarations
class Screen;
class TraficManager;
struct Config;
struct ConfigFileHandler;
struct GlobalSettings;
struct DepartureItem;
struct ScreenEntity;

std::vector<DepartureItem> GetDeparturesFromJson(const String&);
std::vector<DepartureItem> GetFilteredDepartures(const std::vector<DepartureItem>&, const String&);
std::vector<String> GetSplittedStrings(String, char);
String FixJsonMistake(String);
String BuildApiUrl(const String& rbl_csv);
String GetJson(const String& rbl_csv, int& out_http_code);
void PrintSystemInfo();
void ResetActionsTask(void*);
void ScreenUpdateTask(void*);
void UpdateDataTask(void*);
void TouchTask(void*);
void WebServerTask(void*);
void WiFiManagerTask(bool force_portal);
String BuildSettingsPage();
String BuildTouchLabPage();
String BuildOtaPage();
String GetHostname();
void StartSettingsServer();
void ShowStartupInfoScreen(bool force_wait);
uint16_t HexToColor565(const String&);
void SetBacklightPercent(uint8_t pct);
bool IsInNightWindow();
uint8_t ComputeTargetBrightness();
void ToggleDisplayFromInput();
void WakeDisplayIfNight();
String GetFormattedTime();

// Global synchronization & shared state
SemaphoreHandle_t dataMutex = nullptr;
SemaphoreHandle_t touchMutex = nullptr;
TFT_eSPI tft = TFT_eSPI();
WebServer settingsServer(80);
Screen* p_screen = nullptr;
TraficManager* pTraficManager = nullptr;
uint16_t g_text_color = 0xFF8B;

// Live display / night-mode / status state
volatile bool g_manual_off = false;
volatile unsigned long g_night_wake_until_ms = 0;
volatile unsigned long g_last_touch_lab_ms = 0;
volatile uint8_t g_live_brightness = 80;
volatile bool g_manual_bright_override = false;
volatile bool g_display_is_asleep = false;
volatile bool g_need_full_redraw = false;
volatile bool g_apply_display_config = false;
volatile bool g_ota_in_progress = false;
volatile int g_ota_progress_pct = 0;
volatile bool g_boot_counter_cleared = false;
volatile bool g_force_immediate_fetch = false;
volatile bool g_need_mdns_restart = false;
volatile bool g_force_weather_fetch = false;
String g_status_message = "Lade Abfahrten...";

struct WeatherState {
  bool valid = false;
  int temp_c = 0;
  int min_c = 0;
  int max_c = 0;
  int rain_6h = 0;
  int rain_day = 0;
  int sy_code = 5;
};
WeatherState g_weather;

// 320x170 RGB565 PSRAM shadow framebuffer (108 KB in PSRAM, zero DRAM / SPI overhead)
static constexpr int kFbW = 320;
static constexpr int kFbH = 170;
uint16_t* g_shadow_fb = nullptr;

static inline void MirrorFillScreen(uint16_t color) {
  tft.fillScreen(color);
  if (!g_shadow_fb) return;
  uint16_t sw = (uint16_t)((color >> 8) | (color << 8));
  for (int i = 0; i < kFbW * kFbH; ++i) g_shadow_fb[i] = sw;
}

static inline void MirrorFillRect(int x, int y, int w, int h, uint16_t color) {
  tft.fillRect(x, y, w, h, color);
  if (!g_shadow_fb) return;
  int x0 = max(0, x), y0 = max(0, y);
  int x1 = min(kFbW, x + w), y1 = min(kFbH, y + h);
  if (x0 >= x1 || y0 >= y1) return;
  uint16_t sw = (uint16_t)((color >> 8) | (color << 8));
  for (int yy = y0; yy < y1; ++yy) {
    uint16_t* row = g_shadow_fb + yy * kFbW;
    for (int xx = x0; xx < x1; ++xx) row[xx] = sw;
  }
}

static inline void MirrorPushSprite(TFT_eSprite& sp, int x, int y) {
  sp.pushSprite(x, y);
  if (!g_shadow_fb) return;
  const uint16_t* src = (const uint16_t*)sp.getPointer();
  if (!src) return;
  int sw = sp.width(), sh = sp.height();
  int x0 = max(0, x), y0 = max(0, y);
  int x1 = min(kFbW, x + sw), y1 = min(kFbH, y + sh);
  if (x0 >= x1 || y0 >= y1) return;
  int copy_w = x1 - x0;
  int sx0 = x0 - x;
  for (int yy = y0; yy < y1; ++yy) {
    memcpy(g_shadow_fb + yy * kFbW + x0, src + (yy - y) * sw + sx0, (size_t)copy_w * sizeof(uint16_t));
  }
}

// Touch diagnostics & runtime state
struct TouchRuntimeState {
  bool has_cst816s = false;
  uint32_t raw[kTouchPinCount] = { 0 };
  float baseline[kTouchPinCount] = { 0 };
  int32_t delta[kTouchPinCount] = { 0 };
  int32_t peak[kTouchPinCount] = { 0 };
  int32_t combined_delta = 0;
  int32_t combined_peak = 0;
  uint32_t trigger_count = 0;
  uint32_t cst_trigger_count = 0;
  bool recalibrate_requested = false;
  String active_mode = "off";
  int active_threshold = 1200;
  int active_cycles = 0x2000;
  bool cycles_dirty = false;
} g_touch;


/**
 * @struct StringDatabase
 */
struct StringDatabase {
public:
  static String GetWiFissid() {
    return "wl-monitor-ap";
  }

  static String GetWiFiPassword() {
    return "wienerlinien";
  }
};


static int ParseHHMMToMinutes(const String& hhmm, int fallback_minutes) {
  int colon = hhmm.indexOf(':');
  if (colon <= 0) return fallback_minutes;
  int h = hhmm.substring(0, colon).toInt();
  int m = hhmm.substring(colon + 1).toInt();
  if (h < 0 || h > 23 || m < 0 || m > 59) return fallback_minutes;
  return h * 60 + m;
}

static String NormalizeHHMM(const String& hhmm, const char* fallback) {
  int mins = ParseHHMMToMinutes(hhmm, -1);
  if (mins < 0) return String(fallback);
  char buf[6];
  snprintf(buf, sizeof(buf), "%02d:%02d", mins / 60, mins % 60);
  return String(buf);
}


struct Config {
  static const int cnt_min_lines = 1;
  static const int cnt_max_lines = 4;
  static const int cnt_default_lines = 3;
  static constexpr const char* default_text_color = "#FFB414";

  explicit Config()
    : cnt_lines(cnt_default_lines),
      text_color(default_text_color),
      rotation(1),
      brightness(80),
      night_enabled(false),
      night_start("23:00"),
      night_end("06:30"),
      night_brightness(0),
      night_wake_min(5),
      sunset_dim_enabled(true),
      sunset_brightness(25),
      font_style("led"),
      weather_enabled(true),
      weather_lat(48.1912f),
      weather_lon(16.4015f),
      weather_label("3. Landstraße"),
      weather_divider(true),
      ubahn_badge(true),
      touch_mode("off"),
      touch_threshold(1200),
      touch_cycles(0x2000) {}

  bool operator==(const Config& o) const {
    return lines_filter == o.lines_filter
           && lines_rbl == o.lines_rbl
           && cnt_lines == o.cnt_lines
           && text_color == o.text_color
           && hostname == o.hostname
           && rotation == o.rotation
           && brightness == o.brightness
           && night_enabled == o.night_enabled
           && night_start == o.night_start
           && night_end == o.night_end
           && night_brightness == o.night_brightness
           && night_wake_min == o.night_wake_min
           && sunset_dim_enabled == o.sunset_dim_enabled
           && sunset_brightness == o.sunset_brightness
           && font_style == o.font_style
           && weather_enabled == o.weather_enabled
           && fabsf(weather_lat - o.weather_lat) < 0.0001f
           && fabsf(weather_lon - o.weather_lon) < 0.0001f
           && weather_label == o.weather_label
           && weather_divider == o.weather_divider
           && ubahn_badge == o.ubahn_badge
           && touch_mode == o.touch_mode
           && touch_threshold == o.touch_threshold
           && touch_cycles == o.touch_cycles;
  }
  bool operator!=(const Config& o) const { return !(*this == o); }

  void SetLinesCount(int c) { cnt_lines = verifyLinesCountInput(c); }
  void SetLinesCount(const String& c) { cnt_lines = verifyLinesCountInput(c.toInt()); }
  int GetLinesCountAsInt() const { return cnt_lines; }
  String GetLinesCountAsString() const { return String(cnt_lines); }

  void SetLinesFilter(const String& str) {
    lines_filter = str;
    lines_filter.trim();
  }
  const String& GetLinesFilterAsString() const { return lines_filter; }

  void SetLinesRBL(const String& str) {
    lines_rbl = str;
    lines_rbl.trim();
  }
  void SetLinesRBL(int v) { lines_rbl = String(v, DEC); }
  const String& GetLinesRblAsString() const { return lines_rbl; }

  void SetTextColor(const String& str) {
    if (str.length() == 7 && str.charAt(0) == '#') {
      text_color = str;
    }
  }
  const String& GetTextColorAsString() const { return text_color; }

  void SetHostname(const String& str) {
    String h;
    for (size_t i = 0; i < str.length() && h.length() < 32; i++) {
      char c = tolower(str[i]);
      if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-') h += c;
    }
    hostname = h;
  }
  const String& GetHostnameRaw() const { return hostname; }

  void SetRotation(int r) { rotation = (r == 3) ? 3 : 1; }
  int GetRotation() const { return rotation; }

  void SetBrightness(int b) { brightness = constrain(b, 5, 100); }
  int GetBrightness() const { return brightness; }

  void SetNightEnabled(bool e) { night_enabled = e; }
  bool GetNightEnabled() const { return night_enabled; }

  void SetNightStart(const String& s) { night_start = NormalizeHHMM(s, "23:00"); }
  const String& GetNightStart() const { return night_start; }

  void SetNightEnd(const String& s) { night_end = NormalizeHHMM(s, "06:30"); }
  const String& GetNightEnd() const { return night_end; }

  void SetNightBrightness(int b) { night_brightness = constrain(b, 0, 50); }
  int GetNightBrightness() const { return night_brightness; }

  void SetNightWakeMin(int m) { night_wake_min = constrain(m, 1, 60); }
  int GetNightWakeMin() const { return night_wake_min; }

  void SetSunsetDimEnabled(bool e) { sunset_dim_enabled = e; }
  bool GetSunsetDimEnabled() const { return sunset_dim_enabled; }

  void SetSunsetBrightness(int b) { sunset_brightness = constrain(b, 5, 100); }
  int GetSunsetBrightness() const { return sunset_brightness; }

  void SetFontStyle(const String& s) { font_style = (s == "smooth") ? "smooth" : "led"; }
  const String& GetFontStyle() const { return font_style; }
  bool UseSmoothFont() const { return font_style == "smooth"; }

  void SetWeatherEnabled(bool e) { weather_enabled = e; }
  bool GetWeatherEnabled() const { return weather_enabled; }

  void SetWeatherCoords(float lat, float lon, const String& lbl) {
    if (lat >= 48.05f && lat <= 48.40f && lon >= 16.10f && lon <= 16.65f) {
      weather_lat = lat;
      weather_lon = lon;
    }
    if (lbl.length() > 0 && lbl.length() <= 48) {
      weather_label = lbl;
    }
  }
  float GetWeatherLat() const { return weather_lat; }
  float GetWeatherLon() const { return weather_lon; }
  const String& GetWeatherLabel() const { return weather_label; }

  void SetWeatherDivider(bool e) { weather_divider = e; }
  bool GetWeatherDivider() const { return weather_divider; }

  void SetUbahnBadge(bool e) { ubahn_badge = e; }
  bool GetUbahnBadge() const { return ubahn_badge; }

  void SetTouchMode(const String& m) {
    if (m == "off" || m == "combined") {
      touch_mode = m;
      return;
    }
    int pin = m.toInt();
    for (int i = 0; i < kTouchPinCount; ++i) {
      if (kTouchPins[i] == pin) {
        touch_mode = String(pin);
        return;
      }
    }
    touch_mode = "off";
  }
  const String& GetTouchMode() const { return touch_mode; }

  void SetTouchThreshold(int t) { touch_threshold = constrain(t, 100, 50000); }
  int GetTouchThreshold() const { return touch_threshold; }

  void SetTouchCycles(int c) { touch_cycles = constrain(c, 0x0400, 0x8000); }
  int GetTouchCycles() const { return touch_cycles; }

private:
  static int verifyLinesCountInput(int count) {
    if (count >= cnt_min_lines && count <= cnt_max_lines) return count;
    return cnt_default_lines;
  }

  int cnt_lines;
  String lines_filter;
  String lines_rbl;
  String text_color;
  String hostname;
  int rotation;
  int brightness;
  bool night_enabled;
  String night_start;
  String night_end;
  int night_brightness;
  int night_wake_min;
  bool sunset_dim_enabled;
  int sunset_brightness;
  String font_style;
  bool weather_enabled;
  float weather_lat;
  float weather_lon;
  String weather_label;
  bool weather_divider;
  bool ubahn_badge;
  String touch_mode;
  int touch_threshold;
  int touch_cycles;
};


struct ConfigFileHandler {
  static void SaveConfigFile(const Config& cfg) {
    StaticJsonDocument<1536> json;
    json["lines_filter"] = cfg.GetLinesFilterAsString();
    json["rbl_id"] = cfg.GetLinesRblAsString();
    json["lines_count"] = cfg.GetLinesCountAsString();
    json["text_color"] = cfg.GetTextColorAsString();
    json["hostname"] = cfg.GetHostnameRaw();
    json["rotation"] = cfg.GetRotation();
    json["brightness"] = cfg.GetBrightness();
    json["night_enabled"] = cfg.GetNightEnabled();
    json["night_start"] = cfg.GetNightStart();
    json["night_end"] = cfg.GetNightEnd();
    json["night_brightness"] = cfg.GetNightBrightness();
    json["night_wake_min"] = cfg.GetNightWakeMin();
    json["sunset_dim_enabled"] = cfg.GetSunsetDimEnabled();
    json["sunset_brightness"] = cfg.GetSunsetBrightness();
    json["font_style"] = cfg.GetFontStyle();
    json["weather_enabled"] = cfg.GetWeatherEnabled();
    json["weather_lat"] = cfg.GetWeatherLat();
    json["weather_lon"] = cfg.GetWeatherLon();
    json["weather_label"] = cfg.GetWeatherLabel();
    json["weather_divider"] = cfg.GetWeatherDivider();
    json["ubahn_badge"] = cfg.GetUbahnBadge();
    json["touch_mode"] = cfg.GetTouchMode();
    json["touch_threshold"] = cfg.GetTouchThreshold();
    json["touch_cycles"] = cfg.GetTouchCycles();

    File file_config = SPIFFS.open(JSON_CONFIG_FILE, "w");
    if (!file_config) {
      Serial.println("Failed to open config file for writing");
      return;
    }
    serializeJson(json, file_config);
    file_config.close();
  }

  static bool LoadConfigFile(Config& cfg) {
    if (SPIFFS.begin(false) || SPIFFS.begin(true)) {
      if (SPIFFS.exists(JSON_CONFIG_FILE)) {
        File configFile = SPIFFS.open(JSON_CONFIG_FILE, "r");
        if (configFile) {
          StaticJsonDocument<1536> json;
          DeserializationError error = deserializeJson(json, configFile);
          configFile.close();
          if (!error) {
            cfg.SetLinesFilter(json["lines_filter"] | "");
            cfg.SetLinesRBL(json["rbl_id"] | "");
            cfg.SetLinesCount(json["lines_count"] | "2");
            cfg.SetTextColor(json["text_color"] | Config::default_text_color);
            cfg.SetHostname(json["hostname"] | "");
            cfg.SetRotation(json["rotation"] | 1);
            cfg.SetBrightness(json["brightness"] | 80);
            cfg.SetNightEnabled(json["night_enabled"] | false);
            cfg.SetNightStart(json["night_start"] | "23:00");
            cfg.SetNightEnd(json["night_end"] | "06:30");
            cfg.SetNightBrightness(json["night_brightness"] | 0);
            cfg.SetNightWakeMin(json["night_wake_min"] | 5);
            cfg.SetSunsetDimEnabled(json["sunset_dim_enabled"] | true);
            cfg.SetSunsetBrightness(json["sunset_brightness"] | 25);
            cfg.SetFontStyle(json["font_style"] | "led");
            cfg.SetWeatherEnabled(json["weather_enabled"] | true);
            cfg.SetWeatherCoords(json["weather_lat"] | 48.1912f,
                                 json["weather_lon"] | 16.4015f,
                                 String(json["weather_label"] | "3. Landstraße"));
            cfg.SetWeatherDivider(json["weather_divider"] | true);
            cfg.SetUbahnBadge(json["ubahn_badge"] | true);
            cfg.SetTouchMode(json["touch_mode"] | "off");
            cfg.SetTouchThreshold(json["touch_threshold"] | 1200);
            cfg.SetTouchCycles(json["touch_cycles"] | 0x2000);
            return true;
          }
        }
      }
    }
    return false;
  }

  static void DeleteConfigFile() {
    if (SPIFFS.begin()) {
      if (SPIFFS.exists(JSON_CONFIG_FILE)) {
        SPIFFS.remove(JSON_CONFIG_FILE);
      }
      SPIFFS.end();
    }
  }
};


struct GlobalSettings {
  static constexpr int cnt_screen_lines_per_rows = 2;
  static constexpr int sec_press_soft_resset_button = 5;
  static constexpr int sec_press_hard_resset_button = 30;
  static constexpr int pin_reset_button = PIN_BOOT_BTN;
  static constexpr int ms_error_resset_delay = 10 * 1000;
  static constexpr int ms_task_delay_resset_button = 1000;
  static constexpr int ms_task_delay_data_update = 15 * 1000;
  static constexpr int ms_task_delay_screen_update = 22;
  static constexpr int ms_page_cycle_interval = 10 * 1000;
  static constexpr int size_start_instruction_font = 4;
  static constexpr int px_scrool_per_frame = 1;

private:
  Config config;
  bool is_config_loaded = false;

public:
  const Config& GetConfig() {
    if (!is_config_loaded) {
      is_config_loaded = ConfigFileHandler::LoadConfigFile(config);
    }
    return config;
  }

  void SetConfig(const Config& new_config) {
    config = new_config;
    ConfigFileHandler::SaveConfigFile(config);
    is_config_loaded = true;
  }

  void DeleteFile() {
    ConfigFileHandler::DeleteConfigFile();
  }
} global_settings;


struct DepartureItem {
  int rbl;             // Source RBL / Stop ID
  String name;         // Line name: 2, 18, 71, U3, 74A...
  String towards;      // Direction
  String description;   // Disruption message (optional)
  String time_planned;  // Fixed scheduled ISO timestamp (stable per-trip ID)
  int countdown;        // Minutes until departure
  bool has_realtime;    // True when API includes departureTime.timeReal
};

struct RouteSlot {
  String name;
  String towards;
  String description;
  std::vector<int> countdowns;
};

struct ScreenEntity {
  String right_txt;      // Line name (drawn on left, with U-Bahn badge if U1-U6)
  std::vector<String> lines;
  String ticker_txt;     // Optional scrolling disruption/info line below destination
  String left_txt;       // Primary countdown (drawn big on right)
  String secondary_txt;  // Following countdown (drawn smaller beside primary)
};

struct SelectedEntry {
  int rbl;
  String line;      // Empty = all lines at this RBL
  int min_minutes;  // Hide departures sooner than this (0 = show all)
};

static std::vector<SelectedEntry> ParseSelectedEntries(const String& raw) {
  std::vector<SelectedEntry> out;
  String clean = raw;
  clean.replace(';', ',');
  int start = 0;
  while (true) {
    int idx = clean.indexOf(',', start);
    String tok = (idx == -1) ? clean.substring(start) : clean.substring(start, idx);
    tok.trim();
    if (tok.length() > 0) {
      int c1 = tok.indexOf(':');
      SelectedEntry e;
      e.min_minutes = 0;
      if (c1 > 0) {
        e.rbl = tok.substring(0, c1).toInt();
        int c2 = tok.indexOf(':', c1 + 1);
        if (c2 >= 0) {
          e.line = tok.substring(c1 + 1, c2);
          e.min_minutes = constrain(tok.substring(c2 + 1).toInt(), 0, 60);
        } else {
          e.line = tok.substring(c1 + 1);
        }
        e.line.trim();
      } else {
        e.rbl = tok.toInt();
        e.line = "";
      }
      if (e.rbl > 0) out.push_back(e);
    }
    if (idx == -1) break;
    start = idx + 1;
  }
  return out;
}

static uint16_t DimColor565(uint16_t c, uint8_t pct) {
  uint16_t c1 = ((c >> 11) & 0x1F) * pct / 100;
  uint16_t c2 = ((c >> 5) & 0x3F) * pct / 100;
  uint16_t c3 = (c & 0x1F) * pct / 100;
  return (c1 << 11) | (c2 << 5) | c3;
}

static String UBahnPillGlyph(const String& line) {
  if (line.length() == 2 && (line[0] == 'U' || line[0] == 'u') && line[1] >= '1' && line[1] <= '6') {
    char buf[4] = { (char)0xEE, (char)0x80, (char)(0x90 + (line[1] - '0')), 0 };
    return String(buf);
  }
  return "";
}

// Split bus lines like "13A", "74A", "25BR" into tall digits ("13") + shorter suffix ("A")
// matching real Vienna tram/bus stop displays.
static bool SplitLinePrefixSuffix(const String& line, String& out_main, String& out_suffix) {
  if (line.length() < 2 || !isDigit(line[0])) return false;
  int split_at = 0;
  while (split_at < (int)line.length() && isDigit(line[split_at])) split_at++;
  if (split_at == 0 || split_at >= (int)line.length()) return false;
  out_main = line.substring(0, split_at);
  out_suffix = line.substring(split_at);
  return true;
}


// Precomputed UTF-8 character x-offsets so long scrolling strings only render the
// ~15-20 characters currently visible on screen (eliminates TFT_eSPI off-screen lag!).
struct ScrollIndex {
  String text;
  std::vector<uint16_t> byte_off;
  std::vector<int16_t> x_off;
  int total_w = 0;

  void clear() {
    text = "";
    byte_off.clear();
    x_off.clear();
    total_w = 0;
  }

  void ensure(TFT_eSprite& sp, const String& s) {
    if (text == s && !byte_off.empty()) return;
    text = s;
    byte_off.clear();
    x_off.clear();
    const char* p = s.c_str();
    size_t len = s.length();
    size_t pos = 0;
    int cx = 0;
    int space_w = max(1, (int)sp.textWidth(" "));
    while (pos < len) {
      byte_off.push_back((uint16_t)pos);
      x_off.push_back((int16_t)cx);
      size_t clen = 1;
      unsigned char c = (unsigned char)p[pos];
      if ((c & 0xE0) == 0xC0) clen = 2;
      else if ((c & 0xF0) == 0xE0) clen = 3;
      else if ((c & 0xF8) == 0xF0) clen = 4;
      if (pos + clen > len) clen = len - pos;
      String ch = s.substring(pos, pos + clen);
      // Surround with spaces so TFT_eSPI returns exact gxAdvance (bypassing str_width==0 gdX tweak)
      int adv = (ch == " ") ? space_w : max(1, (int)sp.textWidth(" " + ch + " ") - 2 * space_w);
      cx += adv;
      pos += clen;
    }
    byte_off.push_back((uint16_t)len);
    x_off.push_back((int16_t)cx);
    total_w = cx;
  }

  void drawClipped(TFT_eSprite& sp, int scroll_x, int y, int clip_left, int clip_right) const {
    int n = (int)byte_off.size() - 1;
    if (n <= 0) return;
    int i0 = 0;
    while (i0 < n && (scroll_x + x_off[i0 + 1]) <= clip_left) i0++;
    if (i0 >= n) return;
    int i1 = i0;
    while (i1 < n && (scroll_x + x_off[i1]) < clip_right) i1++;
    if (i1 <= i0) return;
    String vis = text.substring(byte_off[i0], byte_off[i1]);
    sp.drawString(vis, scroll_x + x_off[i0], y);
  }
};


/**
 * @brief Authentic monochrome Vienna tram/bus LED display renderer (320x170).
 *        Uses anti-aliased tall condensed smooth fonts (ÄÖÜäöüß + Vienna [U] cube),
 *        supports 1-4 rows, baseline-aligned bus suffixes (13A), and dual countdowns.
 */
class Screen {
public:
  Screen(int cnt_rows, int nLinesInRowCount, bool use_smooth = false, bool show_weather = false, bool use_ubahn_badge = true, bool show_weather_divider = true)
    : sp_mid(&tft),
      sp_mid_w(0),
      sp_mid_h(0),
      sp_tick(&tft),
      sp_tick_w(0),
      sp_tick_h(0),
      use_smooth(use_smooth),
      show_weather(show_weather),
      show_weather_divider(show_weather_divider),
      use_ubahn_badge(use_ubahn_badge),
      px_max_width_name_text(0),
      px_max_width_pri_cd(0),
      px_max_width_sec_cd(0),
      px_separate_line_height(2),
      px_margin_lines(2),
      cnt_rows(constrain(cnt_rows, 1, 4)),
      cnt_lines_in_row(cnt_rows >= 3 ? 1 : nLinesInRowCount),
      px_margin(6),
      px_min_text_sprite(std::numeric_limits<int>::max()),
      lines_dirty(true) {
    vec_scrolls_coords.resize(this->cnt_rows, std::vector<int>(this->cnt_lines_in_row, 0));
    vec_init_scrolls_coords.resize(this->cnt_rows, std::vector<bool>(this->cnt_lines_in_row, false));
    vec_ticker_x.resize(this->cnt_rows, 18);
    last_left_drawn.resize(this->cnt_rows, "");
    last_right_drawn.resize(this->cnt_rows, "");
    last_mid_drawn.resize(this->cnt_rows, "");
    last_dest_drawn.resize(this->cnt_rows, "");
    dest_scroll_idx.resize(this->cnt_rows);
    tick_scroll_idx.resize(this->cnt_rows);
    sp_tick.setTextWrap(false, false);
    sp_tick.loadFont(GetTickerFont());
    ticker_font_h = sp_tick.fontHeight();
    sp_mid.setTextWrap(false, false);
    sp_mid.loadFont(GetMiddleFont());
    mid_font_h = sp_mid.fontHeight();
  }

  ~Screen() {
    sp_mid.unloadFont();
    sp_mid.deleteSprite();
    sp_tick.unloadFont();
    sp_tick.deleteSprite();
  }

  void ResetLayout() {
    px_max_width_name_text = 0;
    px_max_width_pri_cd = 0;
    px_max_width_sec_cd = 0;
    px_min_text_sprite = std::numeric_limits<int>::max();
    last_layout_sig = "";
    last_weather_drawn = "";
    lines_dirty = true;
    for (int i = 0; i < cnt_rows; ++i) {
      last_left_drawn[i] = "";
      last_right_drawn[i] = "";
      last_mid_drawn[i] = "";
      last_dest_drawn[i] = "";
      dest_scroll_idx[i].clear();
      tick_scroll_idx[i].clear();
    }
    FullResetScroll();
  }

  const uint8_t* GetPrimaryFont() const {
    if (use_smooth) {
      if (cnt_rows <= 2) return wl_smooth_42;
      if (cnt_rows == 3) return wl_smooth_32;
      return wl_smooth_22;
    }
    if (cnt_rows <= 2) return wl_font_42;
    if (cnt_rows == 3) return wl_font_32;
    return wl_font_22;
  }

  const uint8_t* GetSuffixFont() const {
    if (use_smooth) {
      if (cnt_rows <= 2) return wl_smooth_32;
      if (cnt_rows == 3) return wl_smooth_22;
      return wl_smooth_16;
    }
    if (cnt_rows <= 2) return wl_font_32;
    if (cnt_rows == 3) return wl_font_22;
    return wl_font_16;
  }

  const uint8_t* GetMiddleFont() const {
    if (use_smooth) {
      return (cnt_rows <= 3) ? wl_smooth_22 : wl_smooth_16;
    }
    if (cnt_rows <= 3) return wl_font_22;
    return wl_font_16;
  }

  const uint8_t* GetTickerFont() const {
    return use_smooth ? wl_smooth_16 : wl_font_16;
  }

  const uint8_t* GetSecondaryFont() const {
    if (use_smooth) {
      return (cnt_rows <= 3) ? wl_smooth_22 : wl_smooth_16;
    }
    if (cnt_rows <= 3) return wl_font_22;
    return wl_font_16;
  }

  int GetSubLinesPerRow() const { return cnt_lines_in_row; }
  int GetRowCount() const { return cnt_rows; }
  bool GetShowWeather() const { return show_weather; }
  bool GetShowWeatherDivider() const { return show_weather_divider; }
  bool GetUbahnBadge() const { return use_ubahn_badge; }

  void DrawWeatherBar(const WeatherState& w) {
    if (!show_weather || !w.valid) return;
    String key = String(w.temp_c) + "|" + String(w.min_c) + "|" + String(w.max_c)
                 + "|" + String(w.rain_6h) + "|" + String(w.rain_day) + "|" + String(w.sy_code);
    if (last_weather_drawn == key) return;
    last_weather_drawn = key;

    const int bar_y = ContentHeight() + 1;
    const int bar_h = max(1, tft.height() - bar_y);
    TFT_eSprite sp(&tft);
    sp.createSprite(tft.width(), bar_h);
    sp.setTextWrap(false, false);
    sp.fillSprite(TFT_BG);

    // Native 1x1-pixel hand-crafted weather icons (18x15px: '#' = full amber, '+' = softer amber)
    static const char* kSun[15] = {
      "........##........", "..#.....##.....#..", "...##........##...", "......######......", ".....########.....",
      "....##########....", "##..##########..##", "##..##########..##", "....##########....", ".....########.....",
      "......######......", "...##........##...", "..#.....##.....#..", "........##........", ".................."
    };
    static const char* kPart[15] = {
      ".....#............", ".#...#...#........", "..#.###.#.........", "...#####..........", "##.#####..........",
      "...###....####....", "..#.#....######...", ".#.....#########..", "......###########.", ".....#############",
      "....##############", "....##############", ".....############.", "..................", ".................."
    };
    static const char* kCloud[15] = {
      "..................", "..................", "........#####.....", ".......#######....", "...############...",
      "..##############..", ".################.", "##################", "##################", "##################",
      ".################.", "..##############..", "..................", "..................", ".................."
    };
    static const char* kFog[15] = {
      "..................", "........#####.....", "...###########....", "..#############...", ".###############..",
      "..#############...", "..................", ".+++++++..++++++..", "..................", "...++++++..++++++.",
      "..................", ".++++++..+++++++..", "..................", "..................", ".................."
    };
    static const char* kRain[15] = {
      "........#####.....", "...###########....", "..#############...", ".###############..", ".###############..",
      "..#############...", "..................", "....#....#....#...", "...#....#....#....", "..#....#....#.....",
      "..................", ".....#....#....#..", "....#....#....#...", "...#....#....#....", ".................."
    };
    static const char* kSnow[15] = {
      "........#####.....", "...###########....", "..#############...", ".###############..", ".###############..",
      "..#############...", "..................", "...#....#....#....", "..###..###..###...", "...#....#....#....",
      "..................", "......#....#......", ".....###..###.....", "......#....#......", ".................."
    };
    static const char* kStorm[15] = {
      "........#####.....", "...###########....", "..#############...", ".###############..", ".###############..",
      "..#############...", "........###.......", ".......###........", "......######......", ".........###......",
      "........###.......", ".......###........", "......##..........", ".....#............", ".................."
    };

    // GeoSphere Austria (ZAMG) weather symbol codes (sy: 1..32)
    const char** icon = kCloud;
    if (w.sy_code <= 1) icon = kSun;
    else if (w.sy_code <= 3) icon = kPart;
    else if (w.sy_code <= 5) icon = kCloud;
    else if (w.sy_code <= 7) icon = kFog;
    else if ((w.sy_code >= 14 && w.sy_code <= 16) || (w.sy_code >= 23 && w.sy_code <= 25)) icon = kSnow;
    else if (w.sy_code >= 26) icon = kStorm;
    else icon = kRain;

    const int ix0 = px_margin;
    const int iy0 = max(0, (bar_h - 15) / 2);
    for (int r = 0; r < 15; ++r) {
      for (int c = 0; c < 18; ++c) {
        char ch = icon[r][c];
        if (ch == '#' || ch == '+') sp.drawPixel(ix0 + c, iy0 + r, TFT_TEXT);
      }
    }

    sp.loadFont(GetTickerFont());
    int fh = sp.fontHeight();
    int asc = sp.gFont.ascent;
    int ty = max(0, (bar_h - fh) / 2 + 1);

    String cur_s = String(w.temp_c) + "°";
    String rng_s = String(w.min_c) + "/" + String(w.max_c) + "°";

    int cur_x = ix0 + 23;
    sp.setTextColor(TFT_TEXT, TFT_BG);
    sp.drawString(cur_s, cur_x, ty);
    int cur_w = sp.textWidth(cur_s);

    sp.drawString(rng_s, cur_x + cur_w + 6, ty);
    int left_end = cur_x + cur_w + 6 + sp.textWidth(rng_s);

    // Right side: native 15x15 classic 3-arch umbrella icon + uniform-brightness 5x7 6h / 12h rain percentages
    static const char* kUmb[15] = {
      ".......#.......", ".....#####.....", "...#########...", "..###########..", ".#############.",
      "###############", "####.#####.####", "##.....#.....##", ".......#.......", ".......#.......",
      ".......#.......", ".......#.......", "....#..#.......", "....#..#.......", ".....##........"
    };
    auto drawMed = [&](const char* txt, int mx, int my, uint16_t col) {
      static const char* kM1[7] = { ".#.", "##.", ".#.", ".#.", ".#.", ".#.", "###" };
      static const char* kM2[7] = { ".###.", "#...#", "....#", "..##.", ".#...", "#....", "#####" };
      static const char* kM6[7] = { ".###.", "#....", "####.", "#...#", "#...#", "#...#", ".###." };
      static const char* kMh[7] = { "#...", "#...", "###.", "#..#", "#..#", "#..#", "#..#" };
      int cx = mx;
      for (const char* p = txt; *p; ++p) {
        const char** g = nullptr;
        int gw = 5;
        if (*p == '1') { g = kM1; gw = 3; }
        else if (*p == '2') g = kM2;
        else if (*p == '6') g = kM6;
        else if (*p == 'h') { g = kMh; gw = 4; }
        if (g) {
          for (int r = 0; r < 7; ++r)
            for (int c = 0; c < gw; ++c)
              if (g[r][c] == '#') sp.drawPixel(cx + c, my + r, col);
        }
        cx += gw + 1;
      }
    };

    String s6 = String(w.rain_6h) + "%";
    String s12 = String(w.rain_day) + "%";
    int w6 = sp.textWidth(s6);
    int w12 = sp.textWidth(s12);
    const int mw6 = 10;   // "6h" (5 + 1 + 4)
    const int mw12 = 14;  // "12h" (3 + 1 + 5 + 1 + 4)
    int total_r = 15 + 4 + mw6 + 2 + w6 + 7 + mw12 + 2 + w12;
    if (tft.width() - px_margin - total_r < left_end + 6) {
      // Extreme wide temps (e.g. -12° -15/-8° + 100%): omit first % to guarantee clean gap
      s6 = String(w.rain_6h);
      w6 = sp.textWidth(s6);
    }

    int x12 = tft.width() - px_margin - w12;
    int m12_x = x12 - 2 - mw12;
    int x6 = m12_x - 7 - w6;
    int m6_x = x6 - 2 - mw6;
    int umb_x = m6_x - 19;
    int umb_y = max(0, (bar_h - 15) / 2);
    int med_y = max(0, ty + asc - 7);

    for (int r = 0; r < 15; ++r) {
      for (int c = 0; c < 15; ++c) {
        if (kUmb[r][c] == '#') {
          sp.drawPixel(umb_x + c, umb_y + r, TFT_TEXT);
        }
      }
    }
    drawMed("6h", m6_x, med_y, TFT_TEXT);
    sp.setTextColor(TFT_TEXT, TFT_BG);
    sp.drawString(s6, x6, ty);

    drawMed("12h", m12_x, med_y, TFT_TEXT);
    sp.drawString(s12, x12, ty);
    sp.unloadFont();

    MirrorPushSprite(sp, 0, bar_y);
    sp.deleteSprite();
  }

  void PrepareLayout(const std::vector<ScreenEntity>& entities) {
    int n = min((int)entities.size(), cnt_rows);
    String sig;
    sig.reserve(64);
    for (int i = 0; i < n; ++i) {
      sig += entities[i].right_txt;
      sig += '|';
      sig += entities[i].left_txt;
      sig += '|';
      sig += entities[i].secondary_txt;
      sig += ';';
    }
    if (sig == last_layout_sig) return;
    last_layout_sig = sig;

    // Reserve fixed 2-digit width ("88") for both countdown columns so transitions
    // between 1-digit and 2-digit times never shift the layout or trigger redraws.
    int max_l = 0;
    int max_p = MeasurePrimaryCountdownWidth("88");
    int max_s = MeasureSecondaryCountdownWidth("88");
    for (int i = 0; i < n; ++i) {
      max_l = max(max_l, MeasureLeftSlotWidth(entities[i].right_txt));
      max_p = max(max_p, MeasurePrimaryCountdownWidth(entities[i].left_txt));
      max_s = max(max_s, MeasureSecondaryCountdownWidth(entities[i].secondary_txt));
    }
    SetMaxNameTextWidth_px(max_l);
    SetMaxCountdownWidths_px(max_p, max_s);
  }

  void SetRow(const ScreenEntity& monitor, int idx_row) {
    if (idx_row >= cnt_rows) return;
    DrawLeftSlot(monitor.right_txt, idx_row);
    DrawRightSlot(monitor.left_txt, monitor.secondary_txt, idx_row);
    DrawMiddleText(monitor.lines, monitor.ticker_txt, idx_row);
    if (lines_dirty && idx_row == cnt_rows - 1) {
      drawLines();
      lines_dirty = false;
    }
  }

  bool IsEnoughSpaceForMiddleText(const String& str) {
    return GetMinTextSprite_px() >= sp_mid.textWidth(str);
  }

  // Preserves real German ÄÖÜäöüß, normalizes line breaks / quotes, and replaces standalone
  // "U" transfer markers with the monochrome Vienna U-Bahn cube glyph (WL_UBAHN_UTF8).
  static String FormatViennaText(String input) {
    input.replace("\r\n", " ");
    input.replace("\r", " ");
    input.replace("\n", " ");
    input.replace("\t", " ");
    input.replace("„", "\"");
    input.replace("“", "\"");
    input.replace("”", "\"");
    input.replace("’", "'");
    input.replace("‘", "'");
    while (input.indexOf("  ") >= 0) input.replace("  ", " ");
    input.trim();
    input.replace(" U,", " " WL_UBAHN_UTF8 ",");
    input.replace(" U ", " " WL_UBAHN_UTF8 " ");
    input.replace(", U ", ", " WL_UBAHN_UTF8 " ");
    if (input.endsWith(" U")) {
      input = input.substring(0, input.length() - 2) + " " WL_UBAHN_UTF8;
    }
    if (input.startsWith("U ")) {
      input = String(WL_UBAHN_UTF8) + " " + input.substring(2);
    }
    return input;
  }

  int GetMinTextSprite_px() const { return px_min_text_sprite; }

  void FullResetScroll() {
    for (size_t i = 0; i < vec_scrolls_coords.size(); ++i) {
      for (size_t j = 0; j < vec_scrolls_coords[i].size(); ++j) {
        vec_scrolls_coords[i][j] = 0;
        vec_init_scrolls_coords[i][j] = false;
      }
      if (i < vec_ticker_x.size()) vec_ticker_x[i] = 18;
      last_mid_drawn[i] = "";
      last_dest_drawn[i] = "";
    }
  }

  void SelectiveResetScroll(const std::vector<bool>& isNeedReset) {
    for (size_t i = 0; i < vec_scrolls_coords.size() && i < isNeedReset.size(); ++i) {
      if (isNeedReset[i]) {
        for (size_t j = 0; j < vec_scrolls_coords[i].size(); ++j) {
          vec_scrolls_coords[i][j] = 0;
          vec_init_scrolls_coords[i][j] = false;
        }
        if (i < vec_ticker_x.size()) vec_ticker_x[i] = 18;
        last_mid_drawn[i] = "";
        last_dest_drawn[i] = "";
      }
    }
  }

private:
  int FooterHeight() const { return show_weather ? 22 : 0; }
  int ContentHeight() const { return tft.height() - FooterHeight(); }
  int RowHeight() const { return ContentHeight() / cnt_rows; }
  int RowTopY(int idx_row) const { return idx_row * RowHeight(); }
  int SecGapPx() const { return (cnt_rows <= 2) ? 8 : 6; }

  int MeasureSmoothWidth(const uint8_t* font, const String& str) const {
    if (str.isEmpty()) return 0;
    if (str == String("◱") || str == String("◳")) {
      return (cnt_rows <= 2) ? 30 : ((cnt_rows == 3) ? 24 : 18);
    }
    TFT_eSprite calc(&tft);
    calc.loadFont(font);
    int w = calc.textWidth(str);
    calc.unloadFont();
    return w;
  }

  int MeasureLeftSlotWidth(const String& name) const {
    if (name.isEmpty()) return 0;
    String pill = use_ubahn_badge ? UBahnPillGlyph(name) : String("");
    if (!pill.isEmpty()) {
      return MeasureSmoothWidth(GetPrimaryFont(), pill);
    }
    String main_part, suf_part;
    if (SplitLinePrefixSuffix(name, main_part, suf_part)) {
      return MeasureSmoothWidth(GetPrimaryFont(), main_part)
             + MeasureSmoothWidth(GetSuffixFont(), suf_part) + 1;
    }
    return MeasureSmoothWidth(GetPrimaryFont(), name);
  }

  int MeasurePrimaryCountdownWidth(const String& pri) const {
    return pri.isEmpty() ? 0 : MeasureSmoothWidth(GetPrimaryFont(), pri);
  }

  int MeasureSecondaryCountdownWidth(const String& sec) const {
    return sec.isEmpty() ? 0 : MeasureSmoothWidth(GetSecondaryFont(), sec);
  }

  void DrawLeftSlot(const String& name, int idx_row) {
    String cache_key = name + "|" + String(px_max_width_name_text);
    if (last_left_drawn[idx_row] == cache_key) return;
    last_left_drawn[idx_row] = cache_key;

    int slot_w = max(1, px_max_width_name_text);
    int slot_h = max(1, RowHeight() - px_separate_line_height);
    int row_y = RowTopY(idx_row);

    TFT_eSprite sprite(&tft);
    sprite.createSprite(slot_w, slot_h);
    sprite.setTextWrap(false, false);
    sprite.fillSprite(TFT_BG);

    if (!name.isEmpty()) {
      String main_part, suf_part;
      String pill = use_ubahn_badge ? UBahnPillGlyph(name) : String("");
      if (!pill.isEmpty()) {
        // Baked monochrome Vienna U-Bahn pill (U1-U6): LED dot-matrix in LED mode, smooth in Glatt mode
        sprite.loadFont(GetPrimaryFont());
        int fh = sprite.fontHeight();
        int ty = (slot_h - fh) / 2;
        sprite.setTextColor(TFT_TEXT, TFT_BG);
        sprite.drawString(pill, 0, ty);
        sprite.unloadFont();
      } else if (SplitLinePrefixSuffix(name, main_part, suf_part)) {
        // Authentic Vienna bus style (e.g. "13A"): tall digits + shorter suffix on baseline
        sprite.loadFont(GetPrimaryFont());
        int pri_asc = sprite.gFont.ascent;
        int pri_h = sprite.fontHeight();
        int pri_y = (slot_h - pri_h) / 2;
        int base_y = pri_y + pri_asc;
        sprite.setTextColor(TFT_TEXT, TFT_BG);
        sprite.drawString(main_part, 0, pri_y);
        int main_w = sprite.textWidth(main_part);
        sprite.unloadFont();

        sprite.loadFont(GetSuffixFont());
        int suf_asc = sprite.gFont.ascent;
        int suf_y = base_y - suf_asc;
        sprite.setTextColor(TFT_TEXT, TFT_BG);
        sprite.drawString(suf_part, main_w + 1, suf_y);
        sprite.unloadFont();
      } else {
        sprite.loadFont(GetPrimaryFont());
        int fh = sprite.fontHeight();
        int ty = (slot_h - fh) / 2;
        sprite.setTextColor(TFT_TEXT, TFT_BG);
        sprite.drawString(name, 0, ty);
        sprite.unloadFont();
      }
    }

    MirrorPushSprite(sprite, px_margin, row_y);
    sprite.deleteSprite();
  }

  void DrawRightSlot(const String& pri, const String& sec, int idx_row) {
    String cache_key = pri + "|" + sec + "|" + String(px_max_width_pri_cd) + "|" + String(px_max_width_sec_cd);
    if (last_right_drawn[idx_row] == cache_key) return;
    last_right_drawn[idx_row] = cache_key;

    int slot_w = max(1, GetMaxCountdownTextWidth_px());
    int slot_h = max(1, RowHeight() - px_separate_line_height);
    int row_y = RowTopY(idx_row);

    TFT_eSprite sprite(&tft);
    sprite.createSprite(slot_w, slot_h);
    sprite.setTextWrap(false, false);
    sprite.fillSprite(TFT_BG);

    // Measure primary baseline first so secondary aligns cleanly to the same baseline
    sprite.loadFont(GetPrimaryFont());
    int pri_asc = sprite.gFont.ascent;
    int pri_h = sprite.fontHeight();
    int pri_y = (slot_h - pri_h) / 2;
    int base_y = pri_y + pri_asc;
    sprite.unloadFont();

    // Shared center spine between Column 1 (right-aligned) and Column 2 (left-aligned)
    int pri_right_edge = (px_max_width_sec_cd > 0)
                           ? max(0, slot_w - px_max_width_sec_cd - SecGapPx())
                           : slot_w;

    // Column 2 (right of spine): secondary countdown, left-aligned to shared spine
    if (!sec.isEmpty()) {
      sprite.loadFont(GetSecondaryFont());
      int sec_asc = sprite.gFont.ascent;
      int sec_x = pri_right_edge + SecGapPx();
      int sec_y = base_y - sec_asc;
      sprite.setTextColor(DimColor565(TFT_TEXT, 78), TFT_BG);
      sprite.drawString(sec, sec_x, sec_y);
      sprite.unloadFont();
    }

    // Column 1 (left of spine): primary countdown (or arrival square), right-aligned to shared spine
    if (!pri.isEmpty()) {
      bool sq1 = (pri == String("◱"));
      bool sq2 = (pri == String("◳"));
      if (sq1 || sq2) {
        int box = (cnt_rows <= 2) ? 30 : ((cnt_rows == 3) ? 24 : 18);
        int bx = max(0, pri_right_edge - box);
        int by = (slot_h - box) / 2;
        int sq = max(4, (box / 2) - 2);
        if (sq1) {
          sprite.fillRect(bx + box / 2 + 1, by, sq, sq, TFT_TEXT);
          sprite.fillRect(bx, by + box / 2 + 1, sq, sq, TFT_TEXT);
        } else {
          sprite.fillRect(bx, by, sq, sq, TFT_TEXT);
          sprite.fillRect(bx + box / 2 + 1, by + box / 2 + 1, sq, sq, TFT_TEXT);
        }
      } else {
        sprite.loadFont(GetPrimaryFont());
        int pri_w = sprite.textWidth(pri);
        int pri_x = max(0, pri_right_edge - pri_w);
        sprite.setTextColor(TFT_TEXT, TFT_BG);
        sprite.drawString(pri, pri_x, pri_y);
        sprite.unloadFont();
      }
    }

    MirrorPushSprite(sprite, tft.width() - px_margin - slot_w, row_y);
    sprite.deleteSprite();
  }

  void DrawMiddleText(const std::vector<String>& vec_text_lines, const String& ticker_txt, int idx_row) {
    auto& vec_scroll_cord = vec_scrolls_coords[idx_row];
    auto& is_init_cords = vec_init_scrolls_coords[idx_row];
    int px_width_countdown = GetMaxCountdownTextWidth_px();
    int px_width_stopcode = GetMaxNameTextWidth_px();
    int gap = 10;
    int px_width = tft.width() - px_width_countdown - px_width_stopcode - px_margin * 2 - gap * 2;
    if (px_width < 20) px_width = 20;

    SetMinTextSprite_px(px_width);

    std::vector<String> visible_lines;
    int max_dest_lines = ticker_txt.isEmpty() ? cnt_lines_in_row : 1;
    for (int i = 0; i < min(max_dest_lines, (int)vec_text_lines.size()); ++i) {
      if (!vec_text_lines[i].isEmpty()) visible_lines.push_back(vec_text_lines[i]);
    }

    int slot_h = max(1, RowHeight() - px_separate_line_height);
    int x_cord = px_margin + px_width_stopcode + gap;
    int row_y = RowTopY(idx_row);

    // Check if any visible line or disruption ticker needs scrolling; if static and already drawn, skip!
    bool any_scroll = false;
    String static_key = String(px_width) + "|";
    for (size_t i = 0; i < visible_lines.size(); ++i) {
      static_key += visible_lines[i] + "\n";
      if (i == 0) {
        dest_scroll_idx[idx_row].ensure(sp_mid, visible_lines[0]);
        if (dest_scroll_idx[idx_row].total_w > px_width) any_scroll = true;
      } else if (sp_mid.textWidth(visible_lines[i]) > px_width) {
        any_scroll = true;
      }
    }
    if (!ticker_txt.isEmpty()) {
      static_key += "T:" + ticker_txt;
      // Disruption ticker is drawn in smaller ticker font; measure only when needed
      any_scroll = true;
    }
    if (!any_scroll && last_mid_drawn[idx_row] == static_key) return;
    last_mid_drawn[idx_row] = any_scroll ? "" : static_key;

    if (!ticker_txt.isEmpty()) {
      // Keep destination stationary (or scrolling independently if too long) on top,
      // and scroll the smaller disruption ticker in its own persistent sprite (zero font reloads!)
      int y_dest = 0;
      int y_tick = slot_h - ticker_font_h;
      int tick_draw_y = 0;
      if (cnt_rows <= 2) {
        y_dest = max(0, (slot_h - (mid_font_h + 4 + ticker_font_h)) / 2);
        y_tick = y_dest + mid_font_h + 4;
      } else if (cnt_rows == 3) {
        if (!use_smooth) {
          y_dest = (slot_h >= 52) ? 1 : -3;
          y_tick = max(y_dest + 30, slot_h - 22);
          tick_draw_y = (slot_h - y_tick >= 22) ? 0 : -2;
        } else {
          y_dest = (slot_h >= 52) ? 2 : 0;
          y_tick = max(y_dest + 27, slot_h - 20);
          tick_draw_y = 0;
        }
      } else {
        if (!use_smooth) {
          y_dest = -3;
          y_tick = max(19, slot_h - 17);
          tick_draw_y = -3;
        } else {
          y_dest = -2;
          y_tick = max(17, slot_h - 18);
          tick_draw_y = -1;
        }
      }

      // Top strip: destination (only redraw when scrolling or text/width changed)
      int top_h = max(1, y_tick);
      String dest_str = visible_lines.empty() ? "" : visible_lines[0];
      dest_scroll_idx[idx_row].ensure(sp_mid, dest_str);
      int dest_w = dest_scroll_idx[idx_row].total_w;
      bool dest_scrolls = (dest_w > px_width);
      String dest_key = String(px_width) + "|" + String(top_h) + "|" + dest_str;
      if (dest_scrolls || last_dest_drawn[idx_row] != dest_key) {
        last_dest_drawn[idx_row] = dest_scrolls ? "" : dest_key;
        if (sp_mid_w != px_width || sp_mid_h != top_h) {
          sp_mid.deleteSprite();
          sp_mid.createSprite(px_width, top_h);
          sp_mid.setTextWrap(false, false);
          sp_mid_w = px_width;
          sp_mid_h = top_h;
        }
        sp_mid.fillSprite(TFT_BG);
        sp_mid.setTextColor(TFT_TEXT, TFT_BG);
        if (!dest_str.isEmpty()) {
          if (dest_scrolls) {
            if (vec_scroll_cord[0] < (dest_w * -1)) vec_scroll_cord[0] = px_width;
            vec_scroll_cord[0] -= global_settings.px_scrool_per_frame;
            dest_scroll_idx[idx_row].drawClipped(sp_mid, vec_scroll_cord[0], y_dest, 0, px_width);
          } else {
            vec_scroll_cord[0] = 0;
            sp_mid.drawString(dest_str, 0, y_dest);
          }
        }
        MirrorPushSprite(sp_mid, x_cord, row_y);
      }

      // Bottom strip: disruption ticker with pinned (i) icon + single-burst contiguous pushSprite
      int tick_h = max(1, slot_h - y_tick);
      if (sp_tick_w != px_width || sp_tick_h != tick_h) {
        sp_tick.deleteSprite();
        sp_tick.createSprite(px_width, tick_h);
        sp_tick.setTextWrap(false, false);
        sp_tick_w = px_width;
        sp_tick_h = tick_h;
      }
      tick_scroll_idx[idx_row].ensure(sp_tick, ticker_txt);
      const int icon_area = 20;
      int avail_w = max(10, px_width - icon_area);
      int tick_w = tick_scroll_idx[idx_row].total_w;
      if (tick_w > avail_w) {
        if (vec_ticker_x[idx_row] < icon_area - tick_w) vec_ticker_x[idx_row] = px_width;
        vec_ticker_x[idx_row] -= global_settings.px_scrool_per_frame;
      } else {
        vec_ticker_x[idx_row] = icon_area;
      }
      sp_tick.fillSprite(TFT_BG);
      sp_tick.setTextColor(TFT_TEXT, TFT_BG);
      tick_scroll_idx[idx_row].drawClipped(sp_tick, vec_ticker_x[idx_row], tick_draw_y, icon_area, px_width);
      // Mask left edge and draw crisp stationary (i) info icon (LED-pixelated or smooth)
      sp_tick.fillRect(0, 0, icon_area, tick_h, TFT_BG);
      sp_tick.drawString(WL_INFO_UTF8, 0, tick_draw_y);
      MirrorPushSprite(sp_tick, x_cord, row_y + y_tick);
      return;
    }

    last_dest_drawn[idx_row] = "";
    // Resize reusable middle sprite only when dimensions change (zero per-frame malloc!)
    if (sp_mid_w != px_width || sp_mid_h != slot_h) {
      sp_mid.deleteSprite();
      sp_mid.createSprite(px_width, slot_h);
      sp_mid.setTextWrap(false, false);
      sp_mid_w = px_width;
      sp_mid_h = slot_h;
    }

    sp_mid.setTextWrap(false, false);
    sp_mid.fillSprite(TFT_BG);
    sp_mid.setTextColor(TFT_TEXT, TFT_BG);

    int active_cnt = (int)visible_lines.size();
    for (int i = 0; i < active_cnt; ++i) {
      int dy = CalculateLineDistance_px(slot_h, px_margin_lines, mid_font_h, active_cnt, i);
      int px_full_string = (i == 0)
                             ? (dest_scroll_idx[idx_row].ensure(sp_mid, visible_lines[0]), dest_scroll_idx[idx_row].total_w)
                             : (int)sp_mid.textWidth(visible_lines[i]);

      if (vec_scroll_cord[i] < (px_full_string * -1)) {
        vec_scroll_cord[i] = px_width;
      }

      if (px_full_string > px_width) {
        vec_scroll_cord[i] -= global_settings.px_scrool_per_frame;
        if (!is_init_cords[i] && i > 0 && visible_lines[i].length()) {
          vec_scroll_cord[i] = px_width;
          is_init_cords[i] = true;
        }
      } else {
        vec_scroll_cord[i] = 0;
        is_init_cords[i] = false;
      }

      if (i == 0 && px_full_string > px_width) {
        dest_scroll_idx[idx_row].drawClipped(sp_mid, vec_scroll_cord[0], dy, 0, px_width);
      } else {
        sp_mid.drawString(visible_lines[i], vec_scroll_cord[i], dy);
      }
    }

    MirrorPushSprite(sp_mid, x_cord, row_y);
  }

  void drawLines() const {
    int row_h = RowHeight();
    for (int i = 1; i < cnt_rows; ++i) {
      int y_cord = i * row_h - px_separate_line_height;
      MirrorFillRect(0, y_cord, tft.width(), px_separate_line_height, TFT_BLACK);
    }
    if (show_weather) {
      MirrorFillRect(0, ContentHeight() - 1, tft.width(), 2, TFT_BLACK);
      if (show_weather_divider) {
        MirrorFillRect(px_margin, ContentHeight(), tft.width() - px_margin * 2, 1, DimColor565(TFT_TEXT, 42));
      }
    }
  }

  void SetMaxNameTextWidth_px(int px_w) {
    if (px_w > px_max_width_name_text) {
      px_max_width_name_text = px_w;
      MirrorFillRect(0, 0, tft.width(), ContentHeight(), TFT_BG);
      lines_dirty = true;
      last_weather_drawn = "";
      for (int i = 0; i < cnt_rows; ++i) {
        last_left_drawn[i] = "";
        last_right_drawn[i] = "";
        last_mid_drawn[i] = "";
        last_dest_drawn[i] = "";
      }
    }
  }

  void SetMaxCountdownWidths_px(int pri_w, int sec_w) {
    bool changed = false;
    if (pri_w > px_max_width_pri_cd) {
      px_max_width_pri_cd = pri_w;
      changed = true;
    }
    if (sec_w > px_max_width_sec_cd) {
      px_max_width_sec_cd = sec_w;
      changed = true;
    }
    if (changed) {
      MirrorFillRect(0, 0, tft.width(), ContentHeight(), TFT_BG);
      lines_dirty = true;
      last_weather_drawn = "";
      for (int i = 0; i < cnt_rows; ++i) {
        last_left_drawn[i] = "";
        last_right_drawn[i] = "";
        last_mid_drawn[i] = "";
        last_dest_drawn[i] = "";
      }
    }
  }

  int GetMaxCountdownTextWidth_px() const {
    if (px_max_width_pri_cd <= 0 && px_max_width_sec_cd <= 0) return 0;
    int w = px_max_width_pri_cd;
    if (px_max_width_sec_cd > 0) {
      if (w > 0) w += SecGapPx();
      w += px_max_width_sec_cd;
    }
    return w;
  }
  int GetMaxNameTextWidth_px() const { return px_max_width_name_text; }

  int CalculateLineDistance_px(double bodyLength, double segmentMargin,
                               double segmentLength, int segmentCount, int n) const {
    double total = segmentCount * segmentLength + (segmentCount - 1) * segmentMargin;
    double first = (bodyLength - total) / 2.0;
    return static_cast<int>(first + n * (segmentLength + segmentMargin));
  }

  void SetMinTextSprite_px(int px_min) { px_min_text_sprite = min(px_min_text_sprite, px_min); }

  TFT_eSprite sp_mid;
  int sp_mid_w;
  int sp_mid_h;
  TFT_eSprite sp_tick;
  int sp_tick_w;
  int sp_tick_h;
  bool use_smooth;
  bool show_weather;
  bool show_weather_divider;
  bool use_ubahn_badge;
  int mid_font_h;
  int ticker_font_h;
  int px_max_width_name_text;
  int px_max_width_pri_cd;
  int px_max_width_sec_cd;
  int px_separate_line_height;
  int px_margin_lines;
  int cnt_rows;
  int cnt_lines_in_row;
  const int px_margin;
  std::vector<std::vector<int>> vec_scrolls_coords;
  std::vector<std::vector<bool>> vec_init_scrolls_coords;
  std::vector<int> vec_ticker_x;
  std::vector<String> last_left_drawn;
  std::vector<String> last_right_drawn;
  std::vector<String> last_mid_drawn;
  std::vector<String> last_dest_drawn;
  std::vector<ScrollIndex> dest_scroll_idx;
  std::vector<ScrollIndex> tick_scroll_idx;
  String last_layout_sig;
  String last_weather_drawn;
  bool lines_dirty;
  int px_min_text_sprite;
};


/**
 * @brief Fixed-slot departure manager: 1 row per selected (stop, line) in user order,
 *        showing next + following countdowns on each row (or expanding when only 1 line).
 */
class TraficManager {
public:
  TraficManager()
    : page_index(0), last_page_switch_ms(0), showing_status(false) {}

  void update(const std::vector<DepartureItem>& raw_departures) {
    const Config& cfg = global_settings.GetConfig();
    std::vector<SelectedEntry> entries = ParseSelectedEntries(cfg.GetLinesRblAsString());
    if (entries.size() > 4) entries.resize(4);

    std::vector<RouteSlot> slots;
    bool any_real_departure = false;
    const unsigned long now_ms = millis();

    // Prune dismissed-trip latches for trains that left the API feed (>3 min unseen)
    for (auto it = dismissed_trips.begin(); it != dismissed_trips.end(); ) {
      if (now_ms - it->second > 180000UL) {
        it = dismissed_trips.erase(it);
      } else {
        ++it;
      }
    }

    for (const auto& entry : entries) {
      // Collect matching departures for this selected entry
      std::map<String, std::vector<DepartureItem>> by_line;
      String want_line = entry.line;
      want_line.toUpperCase();
      String fallback_towards = "";

      for (const auto& dep : raw_departures) {
        if (dep.rbl > 0 && dep.rbl != entry.rbl) continue;
        String dep_line = dep.name;
        dep_line.toUpperCase();
        if (!want_line.isEmpty() && dep_line != want_line) continue;
        if (fallback_towards.isEmpty() && !dep.towards.isEmpty()) fallback_towards = dep.towards;
        if (entry.min_minutes > 0) {
          String trip_key = !dep.time_planned.isEmpty()
                              ? (String(entry.rbl) + "|" + dep_line + "|" + String(entry.min_minutes) + "|" + dep.time_planned)
                              : String("");
          if (dep.countdown < entry.min_minutes) {
            if (!trip_key.isEmpty()) dismissed_trips[trip_key] = now_ms;
            continue;
          }
          if (!trip_key.isEmpty()) {
            auto dit = dismissed_trips.find(trip_key);
            if (dit != dismissed_trips.end()) {
              // 1-minute hysteresis: ignore 4 -> 5 wobble back onto cutoff; re-show only if >= min + 1
              if (dep.countdown <= entry.min_minutes) {
                dit->second = now_ms;
                continue;
              }
              dismissed_trips.erase(dit);
            }
          }
        }
        by_line[dep.name].push_back(dep);
      }

      if (by_line.empty()) {
        // Keep placeholder row if specific line is temporarily out of service or all filtered
        if (!entry.line.isEmpty()) {
          RouteSlot s;
          s.name = entry.line;
          s.towards = fallback_towards.isEmpty() ? "--" : fallback_towards;
          slots.push_back(s);
        }
        continue;
      }

      // Sort lines within an unfiltered RBL by soonest departure
      std::vector<RouteSlot> entry_slots;
      for (auto& kv : by_line) {
        auto& vec = kv.second;
        std::sort(vec.begin(), vec.end(), [](const DepartureItem& a, const DepartureItem& b) {
          if (a.countdown != b.countdown) return a.countdown < b.countdown;
          return a.has_realtime && !b.has_realtime;
        });

        // Prefer live-tracked departures over untracked timetable-only slots so delayed trains
        // aren't leapfrogged by missing-timeReal ghosts; fall back when < 2 live trips exist.
        int live_count = 0;
        int max_rt_countdown = -1;
        for (const auto& d : vec) {
          if (d.has_realtime) {
            live_count++;
            if (d.countdown > max_rt_countdown) max_rt_countdown = d.countdown;
          }
        }
        std::vector<DepartureItem> filtered;
        filtered.reserve(vec.size());
        for (const auto& d : vec) {
          if (live_count >= 2) {
            if (!d.has_realtime) continue;
          } else if (live_count == 1) {
            if (!d.has_realtime && d.countdown <= max_rt_countdown) continue;
          }
          filtered.push_back(d);
        }
        if (filtered.empty()) filtered = vec;

        RouteSlot s;
        s.name = filtered[0].name;
        s.towards = filtered[0].towards;
        s.description = filtered[0].description;
        for (const auto& d : filtered) {
          if (s.countdowns.empty() || s.countdowns.back() != d.countdown) {
            s.countdowns.push_back(d.countdown);
          }
        }
        if (!s.countdowns.empty()) any_real_departure = true;
        entry_slots.push_back(s);
      }
      std::sort(entry_slots.begin(), entry_slots.end(), [](const RouteSlot& a, const RouteSlot& b) {
        int ca = a.countdowns.empty() ? 9999 : a.countdowns[0];
        int cb = b.countdowns.empty() ? 9999 : b.countdowns[0];
        return ca < cb;
      });
      for (const auto& s : entry_slots) slots.push_back(s);
    }

    if (!any_real_departure) {
      slots.clear();
    }
    if (slots.size() > 4) {
      slots.resize(4);
    }

    const int eff_cnt = constrain((int)slots.size(), 1, 4);
    std::vector<RouteSlot> old_page = getCurrentPageSlots(eff_cnt);
    all_slots = slots;
    page_index = 0;

    std::vector<RouteSlot> new_page = getCurrentPageSlots(eff_cnt);
    if (p_screen) {
      std::vector<bool> need_reset(eff_cnt, true);
      for (int i = 0; i < eff_cnt; ++i) {
        if (i < (int)old_page.size() && i < (int)new_page.size()
            && old_page[i].name == new_page[i].name
            && old_page[i].towards == new_page[i].towards
            && old_page[i].description == new_page[i].description) {
          need_reset[i] = false;
        }
      }
      p_screen->SelectiveResetScroll(need_reset);
    }
  }

  void clearDepartures() {
    all_slots.clear();
    page_index = 0;
  }

  String toDeparturesJson() const {
    DynamicJsonDocument doc(2048);
    doc["status"] = g_status_message;
    doc["display_on"] = (ComputeTargetBrightness() > 0);
    doc["in_night"] = IsInNightWindow();
    doc["color"] = global_settings.GetConfig().GetTextColorAsString();
    JsonArray arr = doc.createNestedArray("rows");
    for (const auto& s : all_slots) {
      JsonObject o = arr.createNestedObject();
      o["line"] = s.name;
      String tw = s.towards;
      tw.replace(WL_UBAHN_UTF8, "[U]");
      o["towards"] = tw;
      String desc = s.description;
      desc.replace(WL_UBAHN_UTF8, "[U]");
      o["info"] = desc;
      JsonArray cds = o.createNestedArray("cd");
      for (size_t i = 0; i < s.countdowns.size() && i < 2; ++i) {
        cds.add(s.countdowns[i]);
      }
    }
    String out;
    serializeJson(doc, out);
    return out;
  }

  void updateScreen() {
    if (g_status_message.length() > 0 && all_slots.empty()) {
      drawStatusScreen(g_status_message);
      return;
    }
    if (all_slots.empty()) {
      drawStatusScreen("Keine Abfahrten");
      return;
    }

    const Config& cfg = global_settings.GetConfig();
    const int eff_rows = constrain((int)all_slots.size(), 1, 4);
    const bool want_weather = cfg.GetWeatherEnabled() && g_weather.valid;

    if (!p_screen || p_screen->GetRowCount() != eff_rows || p_screen->GetShowWeather() != want_weather
        || p_screen->GetShowWeatherDivider() != cfg.GetWeatherDivider()
        || p_screen->GetUbahnBadge() != cfg.GetUbahnBadge()) {
      delete p_screen;
      p_screen = new Screen(eff_rows, global_settings.cnt_screen_lines_per_rows,
                            cfg.UseSmoothFont(), want_weather, cfg.GetUbahnBadge(), cfg.GetWeatherDivider());
      MirrorFillScreen(TFT_BG);
      showing_status = false;
      g_need_full_redraw = false;
      last_status_drawn = "";
    } else if (showing_status || g_need_full_redraw) {
      MirrorFillScreen(TFT_BG);
      p_screen->ResetLayout();
      showing_status = false;
      g_need_full_redraw = false;
      last_status_drawn = "";
    }

    int total_pages = max(1, (int)((all_slots.size() + eff_rows - 1) / eff_rows));

    if (total_pages > 1) {
      unsigned long now = millis();
      if (last_page_switch_ms == 0) {
        last_page_switch_ms = now;
      } else if (now - last_page_switch_ms >= (unsigned long)global_settings.ms_page_cycle_interval) {
        last_page_switch_ms = now;
        page_index = (page_index + 1) % total_pages;
        MirrorFillScreen(TFT_BG);
        if (p_screen) p_screen->ResetLayout();
      }
    } else {
      page_index = 0;
    }

    std::vector<RouteSlot> page_items = getCurrentPageSlots(eff_rows);
    DrawSlotsOnScreen(page_items, eff_rows);
    if (want_weather && p_screen) p_screen->DrawWeatherBar(g_weather);
  }

  void drawStatusScreen(const String& msg) {
    const bool smooth = global_settings.GetConfig().UseSmoothFont();
    String time_str = GetFormattedTime();
    String footer = GetHostname() + ".local" + (time_str.length() ? (" · " + time_str) : "");
    bool full_redraw = (!showing_status || last_status_drawn != msg || g_need_full_redraw);
    if (full_redraw) {
      MirrorFillScreen(TFT_BG);
      TFT_eSprite sp(&tft);
      sp.createSprite(tft.width(), 40);
      sp.fillSprite(TFT_BG);
      sp.loadFont(smooth ? wl_smooth_22 : wl_font_22);
      sp.setTextColor(TFT_TEXT, TFT_BG);
      sp.setTextDatum(MC_DATUM);
      sp.drawString(msg, tft.width() / 2, 20);
      sp.unloadFont();
      MirrorPushSprite(sp, 0, tft.height() / 2 - 28);
      sp.deleteSprite();
      showing_status = true;
      g_need_full_redraw = false;
      last_status_drawn = msg;
      last_footer_drawn = "";
    }
    if (last_footer_drawn != footer) {
      TFT_eSprite sp(&tft);
      sp.createSprite(tft.width(), 24);
      sp.fillSprite(TFT_BG);
      sp.loadFont(smooth ? wl_smooth_16 : wl_font_16);
      sp.setTextColor(DimColor565(TFT_TEXT, 65), TFT_BG);
      sp.setTextDatum(MC_DATUM);
      sp.drawString(footer, tft.width() / 2, 12);
      sp.unloadFont();
      MirrorPushSprite(sp, 0, tft.height() - 28);
      sp.deleteSprite();
      last_footer_drawn = footer;
    }
  }

private:
  std::vector<RouteSlot> getCurrentPageSlots(int cnt_lines) const {
    std::vector<RouteSlot> page;
    if (all_slots.empty()) return page;
    size_t start = (size_t)page_index * (size_t)cnt_lines;
    if (start >= all_slots.size()) start = 0;
    for (size_t i = start; i < all_slots.size() && page.size() < (size_t)cnt_lines; ++i) {
      page.push_back(all_slots[i]);
    }
    return page;
  }

  void DrawSlotsOnScreen(const std::vector<RouteSlot>& items, int cnt_lines) {
    const int sub_rows = p_screen ? p_screen->GetSubLinesPerRow() : 2;
    std::vector<ScreenEntity> entities;

    for (int i = 0; i < cnt_lines; ++i) {
      ScreenEntity row;
      std::vector<String> clean_str(sub_rows, "");

      if (i < (int)items.size()) {
        const RouteSlot& slot = items[i];
        row.right_txt = slot.name;

        if (slot.countdowns.empty()) {
          row.left_txt = "--";
        } else {
          if (slot.countdowns[0] <= 0) {
            row.left_txt = ((millis() / 1000) % 2) ? String("◱") : String("◳");
          } else {
            row.left_txt = String(slot.countdowns[0], DEC);
          }
          if (slot.countdowns.size() >= 2) {
            row.secondary_txt = String(slot.countdowns[1], DEC);
          }
        }

        row.ticker_txt = slot.description;

        if (sub_rows == 1 || !slot.description.isEmpty()) {
          clean_str[0] = slot.towards;
        } else {
          auto splitted = getSplittedStringFromCache(slot.towards);
          size_t cnt_sub = min((size_t)sub_rows, splitted.size());
          size_t chars_used = 0;
          for (size_t j = 0; j < cnt_sub; ++j) {
            clean_str[j] = splitted[j];
            chars_used += splitted[j].length();
          }
          if (!slot.towards.isEmpty() && (float)chars_used / (float)slot.towards.length() < 0.5f) {
            // Fall back to full scrolling text on row 0 instead of truncating half the name
            clean_str[0] = slot.towards;
            if (clean_str.size() > 1) clean_str[1] = "";
          }
        }
      }
      row.lines = clean_str;
      entities.push_back(row);
    }

    if (p_screen) p_screen->PrepareLayout(entities);
    for (size_t i = 0; i < entities.size(); ++i) {
      p_screen->SetRow(entities[i], (int)i);
    }
  }

  int last_min_size = -1;
  std::map<String, std::vector<String>> SplittedStringCache;

  std::vector<String> getSplittedStringFromCache(const String& key_string) {
    int min_size = p_screen->GetMinTextSprite_px();
    if (last_min_size != min_size) {
      SplittedStringCache.clear();
      last_min_size = min_size;
    }
    auto it = SplittedStringCache.find(key_string);
    if (it != SplittedStringCache.end()) return it->second;
    std::vector<String> res = splitToString(key_string);
    SplittedStringCache[key_string] = res;
    return res;
  }

  void splitStringToWords(const String& str, std::vector<String>& words) {
    String currentWord = "";
    words.reserve(32);
    for (size_t i = 0; i < str.length(); i++) {
      currentWord += str[i];
      if (str[i] == ' ' || str[i] == '-') {
        if (p_screen->IsEnoughSpaceForMiddleText(currentWord)) {
          words.push_back(currentWord);
        }
        currentWord = "";
      }
    }
    if (!currentWord.isEmpty() && p_screen->IsEnoughSpaceForMiddleText(currentWord)) {
      words.push_back(currentWord);
    }
  }

  std::vector<String> splitToString(const String& input) {
    std::vector<String> words;
    splitStringToWords(input, words);
    std::vector<String> subtexts;
    String currentSubtext = "";

    for (size_t i = 0; i < words.size(); i++) {
      if (p_screen->IsEnoughSpaceForMiddleText(currentSubtext + " " + words[i])) {
        currentSubtext += words[i];
      } else {
        if (!currentSubtext.isEmpty()) subtexts.push_back(currentSubtext);
        currentSubtext = words[i];
      }
    }
    if (!currentSubtext.isEmpty()) subtexts.push_back(currentSubtext);

    for (size_t i = 0; i < subtexts.size(); i++) {
      if (!subtexts[i].isEmpty() && (subtexts.size() - 1 != i) && subtexts[i].endsWith(" ")) {
        subtexts[i].remove(subtexts[i].length() - 1);
      }
    }
    return subtexts;
  }

  std::vector<RouteSlot> all_slots;
  std::map<String, unsigned long> dismissed_trips;
  int page_index;
  unsigned long last_page_switch_ms;
  bool showing_status;
  String last_status_drawn;
  String last_footer_drawn;
};


//////////////////////////// Utility & Parsing Functions ////////////////////////////

String FixJsonMistake(String word) {
  word.trim();
  // Wiener Linien API sometimes returns ALL-CAPS single words like "OTTAKRING" or "SIMMERING"
  if (word.indexOf('-') == -1 && word.indexOf(' ') == -1 && word.length() > 1) {
    bool all_upper_ascii = true;
    for (size_t i = 0; i < word.length(); i++) {
      unsigned char c = (unsigned char)word[i];
      if (c >= 'a' && c <= 'z') {
        all_upper_ascii = false;
        break;
      }
    }
    if (all_upper_ascii) {
      size_t first_len = ((unsigned char)word[0] >= 0xC0) ? 2 : 1;
      String head = word.substring(0, first_len);
      String tail = word.substring(first_len);
      for (size_t i = 0; i < tail.length(); i++) {
        unsigned char c = (unsigned char)tail[i];
        if (c >= 'A' && c <= 'Z') tail[i] = tolower(c);
      }
      tail.replace("Ä", "ä");
      tail.replace("Ö", "ö");
      tail.replace("Ü", "ü");
      word = head + tail;
    }
  }
  return Screen::FormatViennaText(word);
}

std::vector<String> GetSplittedStrings(String data, char separator) {
  std::vector<String> result;
  int start = 0;
  while (true) {
    int idx = data.indexOf(separator, start);
    if (idx == -1) {
      String chunk = data.substring(start);
      chunk.trim();
      if (chunk.length() > 0) result.push_back(chunk);
      break;
    }
    String chunk = data.substring(start, idx);
    chunk.trim();
    if (chunk.length() > 0) result.push_back(chunk);
    start = idx + 1;
  }
  return result;
}

String BuildApiUrl(const String& rbl_csv) {
  std::vector<SelectedEntry> entries = ParseSelectedEntries(rbl_csv);
  if (entries.empty()) return "";
  String url = URL_BASE;
  std::vector<int> seen_rbls;
  for (const auto& e : entries) {
    if (std::find(seen_rbls.begin(), seen_rbls.end(), e.rbl) == seen_rbls.end()) {
      seen_rbls.push_back(e.rbl);
      url += "&stopId=" + String(e.rbl);
    }
  }
  return url;
}

struct PsramAllocator {
  void* allocate(size_t size) {
    void* p = ps_malloc(size);
    return p ? p : malloc(size);
  }
  void deallocate(void* pointer) {
    free(pointer);
  }
  void* reallocate(void* ptr, size_t new_size) {
    void* p = ps_realloc(ptr, new_size);
    return p ? p : realloc(ptr, new_size);
  }
};
using PsramJsonDocument = BasicJsonDocument<PsramAllocator>;

std::vector<DepartureItem> FetchDepartures(const String& rbl_csv, int& out_http_code, bool& out_ok) {
  std::vector<DepartureItem> items;
  out_http_code = 0;
  out_ok = false;
  if (WiFi.status() != WL_CONNECTED) return items;

  String url = BuildApiUrl(rbl_csv);
  if (url.isEmpty()) return items;

  HTTPClient http;
  http.useHTTP10(true);  // Plain unchunked stream so ArduinoJson can parse directly without String copy
  http.setConnectTimeout(8000);
  http.setTimeout(10000);
  http.setReuse(false);
  http.setUserAgent("WienerLinienMonitor-ESP32/1.0");
  Serial.println(url);
  http.begin(url);
  int httpCode = http.GET();
  out_http_code = httpCode;
  Serial.print("HTTP status: ");
  Serial.println(httpCode);

  if (httpCode != HTTP_CODE_OK) {
    http.end();
    return items;
  }

  // Use an ArduinoJson filter + PSRAM allocator so zero internal DRAM is churned per poll
  StaticJsonDocument<896> filter;
  filter["data"]["trafficInfos"][0]["description"] = true;
  filter["data"]["trafficInfos"][0]["relatedLines"] = true;
  filter["data"]["monitors"][0]["locationStop"]["properties"]["attributes"]["rbl"] = true;
  filter["data"]["monitors"][0]["lines"][0]["name"] = true;
  filter["data"]["monitors"][0]["lines"][0]["towards"] = true;
  filter["data"]["monitors"][0]["lines"][0]["departures"]["departure"][0]["departureTime"]["countdown"] = true;
  filter["data"]["monitors"][0]["lines"][0]["departures"]["departure"][0]["departureTime"]["timePlanned"] = true;
  filter["data"]["monitors"][0]["lines"][0]["departures"]["departure"][0]["departureTime"]["timeReal"] = true;
  filter["data"]["monitors"][0]["lines"][0]["departures"]["departure"][0]["vehicle"]["name"] = true;
  filter["data"]["monitors"][0]["lines"][0]["departures"]["departure"][0]["vehicle"]["towards"] = true;

  PsramJsonDocument root(32768);
  DeserializationError error = deserializeJson(
    root, http.getStream(), DeserializationOption::Filter(filter), DeserializationOption::NestingLimit(64));
  http.end();

  if (error) {
    Serial.print("JSON parse error: ");
    Serial.println(error.c_str());
    return items;
  }

  out_ok = true;
  const JsonObject data = root["data"];
  const JsonArray traffic_infos = data["trafficInfos"];
  std::map<String, String> lines_to_description;
  for (const auto& info : traffic_infos) {
    if (info.containsKey("description")) {
      String desc = Screen::FormatViennaText(info["description"].as<String>());
      const JsonArray related = info["relatedLines"];
      for (const auto& rel : related) {
        lines_to_description[rel.as<String>()] = desc;
      }
    }
  }

  const JsonArray monitors = data["monitors"];
  for (const auto& monitor : monitors) {
    int mon_rbl = monitor["locationStop"]["properties"]["attributes"]["rbl"] | 0;
    const JsonArray lines = monitor["lines"];
    for (const auto& line : lines) {
      const JsonVariant departure = line["departures"]["departure"];
      if (!departure.is<JsonArray>()) continue;

      for (const auto& dep : departure.as<JsonArray>()) {
        if (!dep.containsKey("departureTime")) continue;

        DepartureItem item;
        item.rbl = mon_rbl;
        if (dep.containsKey("vehicle")) {
          item.name = dep["vehicle"]["name"].as<String>();
          item.towards = FixJsonMistake(dep["vehicle"]["towards"].as<String>());
        } else {
          item.name = line["name"].as<String>();
          item.towards = FixJsonMistake(line["towards"].as<String>());
        }
        item.name.trim();
        const JsonObject dep_time = dep["departureTime"];
        item.countdown = dep_time["countdown"] | -1;
        item.time_planned = dep_time["timePlanned"] | "";
        const char* tr = dep_time["timeReal"] | "";
        item.has_realtime = (tr[0] != '\0');
        if (item.countdown < 0 || item.name.isEmpty()) continue;

        auto desc_it = lines_to_description.find(item.name);
        if (desc_it != lines_to_description.end()) {
          item.description = desc_it->second;
        }

        // Deduplicate identical (rbl, name, towards, time_planned, countdown); prefer live entry
        bool exists = false;
        for (auto& existing : items) {
          if (existing.rbl == item.rbl
              && existing.name == item.name
              && existing.towards == item.towards
              && existing.time_planned == item.time_planned
              && existing.countdown == item.countdown) {
            if (item.has_realtime && !existing.has_realtime) existing.has_realtime = true;
            exists = true;
            break;
          }
        }
        if (!exists) {
          items.push_back(item);
        }
      }
    }
  }

  return items;
}

std::vector<DepartureItem> GetFilteredDepartures(const std::vector<DepartureItem>& data,
                                                 const String& filter) {
  if (filter.isEmpty()) return data;
  std::vector<String> allowed = GetSplittedStrings(filter, ',');
  if (allowed.empty()) return data;

  for (auto& a : allowed) a.toUpperCase();

  std::vector<DepartureItem> result;
  for (const auto& item : data) {
    String up = item.name;
    up.toUpperCase();
    for (const auto& a : allowed) {
      if (up == a) {
        result.push_back(item);
        break;
      }
    }
  }
  return result;
}

// Convert GeoSphere 1 km ensemble rain quantiles (p10, p50, p90 in mm/h)
// to % probability of noticeable drizzle/rain (>= 0.20 mm/h), rounded to 5%.
static int GeoSphereRainProbPct(float p10, float p50, float p90) {
  constexpr float kThreshMm = 0.20f;
  if (p50 < p10) p50 = p10;
  if (p90 < p50) p90 = p50;

  float pct = 0.0f;
  if (p10 >= kThreshMm) {
    pct = 90.0f + 10.0f * min(1.0f, (p10 - kThreshMm) / kThreshMm);
  } else if (p50 >= kThreshMm) {
    pct = 50.0f + 40.0f * (p50 - kThreshMm) / max(0.001f, p50 - p10);
  } else if (p90 >= kThreshMm) {
    pct = 10.0f + 40.0f * (p90 - kThreshMm) / max(0.001f, p90 - p50);
  } else if (p90 >= 0.10f) {
    pct = 5.0f;
  }
  int rounded = ((int)lroundf(pct / 5.0f)) * 5;
  return constrain(rounded, 0, 100);
}

bool FetchViennaWeather(WeatherState& out, float lat, float lon) {
  if (WiFi.status() != WL_CONNECTED) return false;

  // 1) GeoSphere Austria (ZAMG) 1 km deterministic forecast: temp, symbol, fallback rain
  char url_buf[260];
  snprintf(url_buf, sizeof(url_buf),
           "https://dataset.api.hub.geosphere.at/v1/timeseries/forecast/nwp-v2-1h-1km"
           "?lat_lon=%.4f,%.4f&parameters=2t,sy,tp",
           lat, lon);

  HTTPClient http;
  http.useHTTP10(false);  // GeoSphere Kong proxy requires HTTP/1.1 and sends Content-Length
  http.setConnectTimeout(6000);
  http.setTimeout(10000);
  http.setReuse(false);
  http.setUserAgent("WienerLinienMonitor-ESP32/1.0");
  http.begin(url_buf);
  int code = http.GET();
  if (code != HTTP_CODE_OK) {
    Serial.printf("GeoSphere NWP HTTP error: %d\n", code);
    http.end();
    return false;
  }

  StaticJsonDocument<512> nwp_filter;
  nwp_filter["features"][0]["properties"]["parameters"]["2t"]["data"] = true;
  nwp_filter["features"][0]["properties"]["parameters"]["sy"]["data"] = true;
  nwp_filter["features"][0]["properties"]["parameters"]["tp"]["data"] = true;

  PsramJsonDocument doc(8192);
  DeserializationError err = deserializeJson(doc, http.getStream(), DeserializationOption::Filter(nwp_filter));
  http.end();
  if (err) {
    Serial.printf("GeoSphere NWP JSON error: %s\n", err.c_str());
    return false;
  }

  JsonObject params = doc["features"][0]["properties"]["parameters"];
  JsonArray t_arr = params["2t"]["data"];
  JsonArray sy_arr = params["sy"]["data"];
  JsonArray tp_arr = params["tp"]["data"];
  int n = (int)t_arr.size();
  if (n < 1) return false;

  float t_cur = t_arr[0] | 0.0f;
  time_t now_epoch = time(nullptr);
  if (n > 1 && now_epoch > 1700000000) {
    struct tm tm_utc;
    gmtime_r(&now_epoch, &tm_utc);
    float frac = constrain(tm_utc.tm_min / 60.0f, 0.0f, 1.0f);
    t_cur = t_cur * (1.0f - frac) + (float)(t_arr[1] | t_cur) * frac;
  }
  out.temp_c = (int)lroundf(t_cur);
  out.sy_code = (sy_arr.size() > 0) ? (int)lroundf(sy_arr[0] | 5.0f) : 5;

  float t_min = t_arr[0] | 0.0f;
  float t_max = t_min;
  int n24 = min(n, 24);
  for (int i = 1; i < n24; ++i) {
    float v = t_arr[i] | t_min;
    if (v < t_min) t_min = v;
    if (v > t_max) t_max = v;
  }
  out.min_c = (int)lroundf(t_min);
  out.max_c = (int)lroundf(t_max);

  // Fallback rain % from deterministic tp (indices 1..6 and 1..12 = next 6h / 12h accumulations)
  int rain_6h = 0;
  int rain_day = 0;
  int tpn = (int)tp_arr.size();
  int tp_start = (tpn > 1) ? 1 : 0;
  for (int i = tp_start; i < min(tpn, tp_start + 12); ++i) {
    float mm = tp_arr[i] | 0.0f;
    int p = (mm >= 0.20f) ? 80 : ((mm >= 0.10f) ? 25 : 0);
    if (i < tp_start + 6 && p > rain_6h) rain_6h = p;
    if (p > rain_day) rain_day = p;
  }

  // 2) GeoSphere Austria 1 km ensemble: true % probability of >= 0.20 mm/h
  esp_task_wdt_reset();
  snprintf(url_buf, sizeof(url_buf),
           "https://dataset.api.hub.geosphere.at/v1/timeseries/forecast/ensemble-v2-1h-1km"
           "?lat_lon=%.4f,%.4f&parameters=tp_p10,tp_p50,tp_p90",
           lat, lon);

  HTTPClient ehttp;
  ehttp.useHTTP10(false);
  ehttp.setConnectTimeout(6000);
  ehttp.setTimeout(10000);
  ehttp.setReuse(false);
  ehttp.setUserAgent("WienerLinienMonitor-ESP32/1.0");
  ehttp.begin(url_buf);
  int ecode = ehttp.GET();
  if (ecode == HTTP_CODE_OK) {
    StaticJsonDocument<512> ens_filter;
    ens_filter["features"][0]["properties"]["parameters"]["tp_p10"]["data"] = true;
    ens_filter["features"][0]["properties"]["parameters"]["tp_p50"]["data"] = true;
    ens_filter["features"][0]["properties"]["parameters"]["tp_p90"]["data"] = true;

    PsramJsonDocument edoc(8192);
    DeserializationError eerr = deserializeJson(edoc, ehttp.getStream(), DeserializationOption::Filter(ens_filter));
    ehttp.end();
    if (!eerr) {
      JsonObject ep = edoc["features"][0]["properties"]["parameters"];
      JsonArray p10 = ep["tp_p10"]["data"];
      JsonArray p50 = ep["tp_p50"]["data"];
      JsonArray p90 = ep["tp_p90"]["data"];
      int en = min((int)p10.size(), min((int)p50.size(), (int)p90.size()));
      if (en > 0) {
        rain_6h = 0;
        rain_day = 0;
        int start = (en > 1) ? 1 : 0;  // index 1 = accumulation over current+next hour
        int end_6h = min(en, start + 6);
        int end_12h = min(en, start + 12);
        for (int i = start; i < end_12h; ++i) {
          int p = GeoSphereRainProbPct(p10[i] | 0.0f, p50[i] | 0.0f, p90[i] | 0.0f);
          if (i < end_6h && p > rain_6h) rain_6h = p;
          if (p > rain_day) rain_day = p;
        }
      }
    } else {
      Serial.printf("GeoSphere Ensemble JSON error: %s\n", eerr.c_str());
    }
  } else {
    Serial.printf("GeoSphere Ensemble HTTP error: %d\n", ecode);
    ehttp.end();
  }

  out.rain_6h = rain_6h;
  out.rain_day = rain_day;
  out.valid = true;
  return true;
}


//////////////////////////// Backlight, Solar Math & Night Mode ////////////////////////////

static bool GetViennaTime(struct tm& tm_out) {
  time_t now = time(nullptr);
  if (now < 1600000000L) return false;  // NTP not synced yet
  localtime_r(&now, &tm_out);
  return true;
}

static bool GetUtcTime(struct tm& tm_out) {
  time_t now = time(nullptr);
  if (now < 1600000000L) return false;
  gmtime_r(&now, &tm_out);
  return true;
}

// NOAA solar elevation formula at Vienna (48.2082 N, 16.3738 E), accurate to ~1-2 min
static double CalcViennaSolarElevationDeg(int doy_1based, double utc_hours) {
  const double deg2rad = M_PI / 180.0;
  double gamma = (2.0 * M_PI / 365.0) * (doy_1based - 1.0 + (utc_hours - 12.0) / 24.0);
  double eqtime = 229.18 * (0.000075
                            + 0.001868 * cos(gamma) - 0.032077 * sin(gamma)
                            - 0.014615 * cos(2.0 * gamma) - 0.040849 * sin(2.0 * gamma));
  double decl = 0.006918
                - 0.399912 * cos(gamma) + 0.070257 * sin(gamma)
                - 0.006758 * cos(2.0 * gamma) + 0.000907 * sin(2.0 * gamma)
                - 0.002697 * cos(3.0 * gamma) + 0.001480 * sin(3.0 * gamma);
  double tst = utc_hours * 60.0 + eqtime + 4.0 * VIENNA_LON;
  double ha = (tst / 4.0 - 180.0) * deg2rad;
  double lat_r = VIENNA_LAT * deg2rad;
  double sin_alt = sin(lat_r) * sin(decl) + cos(lat_r) * cos(decl) * cos(ha);
  sin_alt = max(-1.0, min(1.0, sin_alt));
  return asin(sin_alt) / deg2rad;
}

static bool GetCurrentViennaSolarElevation(double& out_deg) {
  struct tm utc_tm;
  if (!GetUtcTime(utc_tm)) return false;
  double utc_h = utc_tm.tm_hour + utc_tm.tm_min / 60.0 + utc_tm.tm_sec / 3600.0;
  out_deg = CalcViennaSolarElevationDeg(utc_tm.tm_yday + 1, utc_h);
  return true;
}

static String GetViennaSunTimesText() {
  struct tm loc_tm, utc_tm;
  if (!GetViennaTime(loc_tm) || !GetUtcTime(utc_tm)) return "";
  int doy = utc_tm.tm_yday + 1;
  // Determine current local UTC offset in minutes (handles CET +60 / CEST +120 automatically)
  int tz_min = (loc_tm.tm_hour - utc_tm.tm_hour) * 60 + (loc_tm.tm_min - utc_tm.tm_min);
  if (tz_min < -720) tz_min += 1440;
  if (tz_min > 720) tz_min -= 1440;

  int sr = -1, ss = -1;
  double prev_e = CalcViennaSolarElevationDeg(doy, 0.0);
  for (int m = 2; m < 1440; m += 2) {
    double e = CalcViennaSolarElevationDeg(doy, m / 60.0);
    if (prev_e < -0.833 && e >= -0.833) sr = (m + tz_min + 1440) % 1440;
    if (prev_e >= -0.833 && e < -0.833) ss = (m + tz_min + 1440) % 1440;
    prev_e = e;
  }
  if (sr < 0 || ss < 0) return "";
  char buf[24];
  snprintf(buf, sizeof(buf), "%02d:%02d - %02d:%02d", sr / 60, sr % 60, ss / 60, ss % 60);
  return String(buf);
}

void SetBacklightFloat(float pct) {
  if (pct <= 0.05f) {
    ledcWrite(BL_LEDC_CHANNEL, 0);
    return;
  }
  float f = constrain(pct, 0.5f, 100.0f) / 100.0f;
  // Perceptual curve on 10-bit PWM (0..1023) for completely smooth low-end dimming
  int duty = static_cast<int>(BL_LEDC_MAX * (0.72f * f * f + 0.28f * f) + 0.5f);
  duty = constrain(duty, 6, BL_LEDC_MAX);
  ledcWrite(BL_LEDC_CHANNEL, duty);
}

void SetBacklightPercent(uint8_t pct) {
  SetBacklightFloat(static_cast<float>(pct));
}

String GetFormattedTime() {
  struct tm tm_now;
  if (!GetViennaTime(tm_now)) return "";
  char buf[10];
  snprintf(buf, sizeof(buf), "%02d:%02d", tm_now.tm_hour, tm_now.tm_min);
  return String(buf);
}

bool IsInNightWindow() {
  const Config& cfg = global_settings.GetConfig();
  if (!cfg.GetNightEnabled()) return false;

  struct tm tm_now;
  if (!GetViennaTime(tm_now)) return false;

  int now_min = tm_now.tm_hour * 60 + tm_now.tm_min;
  int start_min = ParseHHMMToMinutes(cfg.GetNightStart(), 23 * 60);
  int end_min = ParseHHMMToMinutes(cfg.GetNightEnd(), 6 * 60 + 30);

  if (start_min == end_min) return false;
  if (start_min < end_min) {
    return now_min >= start_min && now_min < end_min;
  }
  return (now_min >= start_min) || (now_min < end_min);
}

float ComputeTargetBrightnessFloat() {
  if (g_ota_in_progress) return max(40.0f, (float)g_live_brightness);
  if (g_manual_off) return 0.0f;

  const Config& cfg = global_settings.GetConfig();

  // Compute day/sunset smooth target
  float active_bright = (float)g_live_brightness;
  if (!g_manual_bright_override && cfg.GetSunsetDimEnabled()) {
    double elev = 0.0;
    if (GetCurrentViennaSolarElevation(elev)) {
      float day_b = (float)cfg.GetBrightness();
      float eve_b = (float)cfg.GetSunsetBrightness();
      if (elev >= 6.0) {
        active_bright = day_b;
      } else if (elev <= -6.0) {
        active_bright = eve_b;
      } else {
        // Smoothstep blend across golden hour / civil twilight (+6 deg -> -6 deg)
        float t = (float)((elev + 6.0) / 12.0);
        float s = t * t * (3.0f - 2.0f * t);
        active_bright = eve_b + (day_b - eve_b) * s;
      }
    }
  }

  if (IsInNightWindow()) {
    unsigned long wake_until = g_night_wake_until_ms;
    if (wake_until != 0 && (long)(wake_until - millis()) > 0) {
      return active_bright;
    }
    return (float)cfg.GetNightBrightness();
  }
  return active_bright;
}

uint8_t ComputeTargetBrightness() {
  return static_cast<uint8_t>(ComputeTargetBrightnessFloat() + 0.5f);
}

void ToggleDisplayFromInput() {
  const Config& cfg = global_settings.GetConfig();
  bool currently_off = (ComputeTargetBrightness() == 0);
  if (currently_off) {
    g_manual_off = false;
    if (IsInNightWindow()) {
      g_night_wake_until_ms = millis() + (unsigned long)cfg.GetNightWakeMin() * 60000UL;
    }
    g_force_immediate_fetch = true;
    Serial.println("Display -> ON");
  } else {
    if (IsInNightWindow() && g_night_wake_until_ms != 0 && cfg.GetNightBrightness() == 0) {
      g_night_wake_until_ms = 0;
    } else {
      g_manual_off = true;
    }
    Serial.println("Display -> OFF");
  }
}

void WakeDisplayIfNight() {
  g_manual_off = false;
  if (IsInNightWindow()) {
    g_night_wake_until_ms = millis() + (unsigned long)global_settings.GetConfig().GetNightWakeMin() * 60000UL;
  }
  g_force_immediate_fetch = true;
}


//////////////////////////// Color, Hostname & HTML Helpers ////////////////////////////

/**
 * @brief Converts "#RRGGBB" to TFT_eSPI 565 color.
 *        R and B are swapped because Setup206 (TFT_BGR) renders sprite text
 *        with reversed red/blue channels on standard T-Display-S3 panels.
 */
uint16_t HexToColor565(const String& hex) {
  String h = hex;
  if (h.startsWith("#")) h.remove(0, 1);
  if (h.length() != 6) h = "FFB414";
  long value = strtol(h.c_str(), nullptr, 16);
  uint8_t r = (value >> 16) & 0xFF;
  uint8_t g = (value >> 8) & 0xFF;
  uint8_t b = value & 0xFF;
  return tft.color565(b, g, r);
}

String GetHostname() {
  const String& h = global_settings.GetConfig().GetHostnameRaw();
  if (h.length() > 0) return h;
  return "wienerlinien";
}

String HtmlEscape(const String& in) {
  String out;
  out.reserve(in.length() + 16);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '&') out += "&amp;";
    else if (c == '<') out += "&lt;";
    else if (c == '>') out += "&gt;";
    else if (c == '\'') out += "&#39;";
    else if (c == '"') out += "&quot;";
    else out += c;
  }
  return out;
}


//////////////////////////// Web UI Pages & Endpoints ////////////////////////////

static const char* kCommonCss =
  "<style>"
  ":root{color-scheme:dark;--bg:#111317;--surface:#191c22;--line:#282c35;--ink:#f2efe8;--muted:#8e94a0;--red:#d92638;--amber:#ffb414;--soft:#22262e;}"
  "*{box-sizing:border-box;}"
  "body{font-family:-apple-system,BlinkMacSystemFont,'Inter','Segoe UI',system-ui,sans-serif;"
  "background:var(--bg);color:var(--ink);max-width:460px;margin:0 auto;padding:20px 16px 48px;line-height:1.45;-webkit-font-smoothing:antialiased;}"
  "header{display:flex;align-items:center;justify-content:space-between;margin-bottom:10px;}"
  "h1{font-size:1.15rem;font-weight:600;letter-spacing:-.01em;margin:0;}"
  ".sub{font-size:.8rem;color:var(--muted);margin-top:2px;}"
  ".tram-scene{position:relative;margin:0 0 12px;border-radius:11px;background:linear-gradient(180deg,#161a24 0%,#12151b 100%);border:1px solid var(--line);padding:6px 0 4px;overflow:hidden;}"
  ".tram-scene.sky-sunset{background:linear-gradient(180deg,#1c1824 0%,#281e1c 58%,#14161c 100%);}"
  ".tram-scene.sky-night{background:linear-gradient(180deg,#0d1018 0%,#131826 65%,#101319 100%);}"
  ".tram-scene svg{display:block;width:100%;height:auto;}"
  "@keyframes bimGlide{0%{transform:translateX(-245px);}26%{transform:translateX(85px);}66%{transform:translateX(85px);}100%{transform:translateX(440px);}}"
  "@keyframes starTwinkle{0%,100%{opacity:.25;}50%{opacity:.85;}}"
  ".bim-mover{animation:bimGlide 15s cubic-bezier(.35,.04,.28,1) infinite;}"
  ".star{animation:starTwinkle 3.4s ease-in-out infinite;}"
  ".bim-tag{position:absolute;top:7px;right:10px;font-size:.66rem;font-weight:600;letter-spacing:.05em;color:var(--muted);opacity:.72;pointer-events:none;}"
  ".wl-sign{margin:0 0 14px;}"
  ".wl-housing{background:linear-gradient(180deg,#df2230 0%,#cc1a27 54%,#b51320 100%);border:1px solid #8a0f18;border-radius:9px;padding:7px 11px 7px;box-shadow:0 10px 24px rgba(0,0,0,.52),inset 0 1px 0 rgba(255,255,255,.24),inset 0 -2px 0 rgba(0,0,0,.22);}"
  ".wl-hdr{display:flex;justify-content:space-between;align-items:baseline;padding:0 2px 5px;font-size:.73rem;font-weight:700;color:#fff;letter-spacing:.01em;text-shadow:0 1px 1px rgba(0,0,0,.25);}"
  ".tft-glass{position:relative;background:#080c00;border-radius:3px;overflow:hidden;border:2px solid #141518;box-shadow:inset 0 2px 10px rgba(0,0,0,.92),0 1px 0 rgba(255,255,255,.16);aspect-ratio:320/170;}"
  ".tft-glass:after{content:'';position:absolute;inset:0;background:linear-gradient(135deg,rgba(255,255,255,.045) 0%,transparent 38%);pointer-events:none;}"
  ".tft-glass canvas{display:block;width:100%;height:100%;image-rendering:pixelated;image-rendering:crisp-edges;}"
  ".tft-ov{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;font-size:.82rem;color:var(--amber);opacity:.78;background:rgba(8,12,0,.86);pointer-events:none;}"
  ".wl-bolts{display:flex;justify-content:space-between;align-items:center;margin-top:6px;padding:0 3px;}"
  ".wl-screw{width:9px;height:9px;border-radius:50%;background:radial-gradient(circle at 35% 35%,#eef0f4 0%,#9ca3af 55%,#525864 100%);box-shadow:inset 0 0 0 1.5px rgba(0,0,0,.38),0 1px 1px rgba(255,255,255,.22);}"
  ".wl-live{font-size:.64rem;font-weight:600;color:rgba(255,255,255,.82);letter-spacing:.03em;}"
  ".live-dot{display:inline-block;width:6px;height:6px;border-radius:50%;background:#ffe07d;margin-right:5px;box-shadow:0 0 6px #ffb414;vertical-align:1px;}"
  ".live-dot.off{background:rgba(255,255,255,.35);box-shadow:none;}"
  ".sec{background:var(--surface);border:1px solid var(--line);border-radius:11px;margin-bottom:12px;overflow:hidden;}"
  ".pad{padding:14px 16px;}"
  ".sec-h{font-size:.74rem;font-weight:600;text-transform:uppercase;letter-spacing:.06em;color:var(--muted);margin:0 0 10px;}"
  ".row{display:flex;gap:10px;align-items:center;}.row>*{flex:1;}"
  ".split{display:flex;align-items:center;justify-content:space-between;gap:12px;}"
  ".div-line{border-top:1px solid var(--line);margin:13px 0 12px;}"
  "label{display:block;font-size:.82rem;color:var(--muted);margin:10px 0 4px;}"
  "label:first-child{margin-top:0;}"
  "input,select{width:100%;padding:8px 10px;border:1px solid var(--line);border-radius:7px;background:var(--soft);color:var(--ink);font-size:.92rem;font-family:inherit;}"
  "input:focus,select:focus{outline:none;border-color:var(--amber);}"
  "input:disabled{opacity:.55;}"
  "input[type=color]{height:38px;padding:3px;cursor:pointer;}"
  "input[type=range]{padding:0;border:none;background:transparent;accent-color:var(--amber);cursor:pointer;}"
  "button,.btn{display:inline-flex;align-items:center;justify-content:center;gap:6px;font-family:inherit;font-size:.9rem;font-weight:500;"
  "padding:10px 14px;border-radius:8px;border:1px solid transparent;cursor:pointer;text-decoration:none;width:100%;}"
  ".btn-pri{background:var(--amber);color:#14120c;font-weight:600;}.btn-pri:hover{background:#ffc33c;}"
  ".btn-sec{background:var(--soft);color:var(--ink);border-color:var(--line);}.btn-sec:hover{background:#2b303a;}"
  ".btn-ghost{background:transparent;color:var(--muted);border-color:var(--line);font-size:.84rem;padding:8px 12px;}.btn-ghost:hover{color:var(--ink);border-color:#3a404d;}"
  ".btn-danger{background:transparent;color:#f87171;border-color:#4c2128;}.btn-danger:hover{background:#2b1519;}"
  ".sw{position:relative;display:inline-block;width:44px;height:26px;flex:none;cursor:pointer;}"
  ".sw input{opacity:0;width:0;height:0;}"
  ".sw span{position:absolute;inset:0;background:#313641;border-radius:99px;transition:.18s;}"
  ".sw span:before{content:'';position:absolute;height:20px;width:20px;left:3px;bottom:3px;background:#e8e5de;border-radius:50%;transition:.18s;box-shadow:0 1px 3px rgba(0,0,0,.35);}"
  ".sw input:checked+span{background:var(--amber);}.sw input:checked+span:before{transform:translateX(18px);background:#14120c;}"
  ".stop-item{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:9px 0;border-bottom:1px solid var(--line);}"
  ".stop-item:last-child{border-bottom:none;padding-bottom:0;}"
  ".stop-name{font-size:.92rem;font-weight:500;}"
  ".stop-meta{font-size:.8rem;color:var(--muted);margin-top:2px;display:flex;flex-wrap:wrap;align-items:center;gap:6px;}"
  ".badge{display:inline-block;font-size:.72rem;font-weight:700;padding:1px 6px;border-radius:4px;background:var(--red);color:#fff;}"
  ".pw-wrap{position:relative;display:flex;align-items:center;}"
  ".pw-wrap input{padding-right:42px;}"
  ".pw-eye{position:absolute;right:4px;width:34px;height:32px;padding:0;border:none;background:transparent;color:var(--muted);border-radius:6px;display:inline-flex;align-items:center;justify-content:center;}"
  ".pw-eye:hover{color:var(--ink);background:var(--soft);}"
  ".rm{background:none;border:none;color:var(--muted);font-size:1rem;width:26px;height:26px;padding:0;border-radius:6px;flex:none;}"
  ".rm:hover{background:var(--soft);color:var(--ink);}"
  ".stop-acts{display:flex;align-items:center;gap:2px;flex:none;}"
  ".stop-num{font-size:.75rem;color:var(--muted);width:16px;text-align:center;flex:none;font-variant-numeric:tabular-nums;}"
  ".min-pill{display:inline-flex;align-items:center;gap:3px;font-size:.75rem;color:var(--muted);margin-left:auto;padding-left:6px;}"
  ".min-pill input{width:38px;padding:2px 4px;font-size:.78rem;text-align:center;border-radius:5px;border:1px solid var(--line);background:var(--bg);color:var(--ink);}"
  ".min-pill input:focus{border-color:var(--amber);}"
  ".res-box{margin-top:6px;border:1px solid var(--line);border-radius:8px;max-height:240px;overflow-y:auto;background:var(--bg);display:none;}"
  ".res-item{padding:9px 11px;border-bottom:1px solid var(--line);cursor:pointer;}"
  ".res-item:last-child{border-bottom:none;}.res-item:hover{background:var(--soft);}"
  "details.sec summary{list-style:none;padding:13px 16px;font-size:.92rem;font-weight:500;cursor:pointer;display:flex;align-items:center;justify-content:space-between;user-select:none;}"
  "details.sec summary::-webkit-details-marker{display:none;}"
  "details.sec summary:after{content:'+';color:var(--muted);font-size:1.1rem;font-weight:400;}"
  "details.sec[open] summary:after{content:'\\2212';}"
  "details.sec[open] summary{border-bottom:1px solid var(--line);}"
  ".net-item{display:flex;justify-content:space-between;align-items:center;padding:8px 10px;margin-top:6px;border:1px solid var(--line);border-radius:7px;cursor:pointer;font-size:.88rem;background:var(--bg);}"
  ".net-item:hover{background:var(--soft);border-color:#3a404d;}"
  ".links{display:flex;gap:8px;margin-top:10px;}"
  ".bar-bg{height:6px;background:var(--bg);border-radius:3px;overflow:hidden;margin-top:5px;}"
  ".bar-fg{height:100%;background:var(--amber);transition:width .12s;}"
  ".val-tag{font-size:.8rem;color:var(--amber);font-weight:500;font-variant-numeric:tabular-nums;}"
  ".muted{font-size:.8rem;color:var(--muted);}"
  ".vmap-wrap{position:relative;margin-top:10px;border-radius:9px;background:#13161d;border:1px solid var(--line);padding:6px;user-select:none;-webkit-user-select:none;}"
  ".vmap-wrap svg{display:block;width:100%;height:auto;cursor:crosshair;touch-action:none;}"
  ".vmap-ctrls{position:absolute;top:10px;right:10px;display:flex;flex-direction:column;gap:4px;z-index:2;}"
  ".vmap-ctrls button{width:28px;height:28px;padding:0;border-radius:7px;background:rgba(25,28,34,.88);border:1px solid var(--line);color:var(--ink);font-size:.95rem;font-weight:600;line-height:1;backdrop-filter:blur(4px);}"
  ".vmap-ctrls button:hover{background:#2b303a;border-color:#3d4454;}"
  ".vm-dist path{fill:#1a1e27;stroke:#2f3545;stroke-width:.9;transition:fill .12s;}"
  ".vm-dist path.vm-c{fill:#202532;}"
  ".vm-dist path:hover{fill:#252c3b;}"
  ".vm-dist path.sel{fill:#2a2622;stroke:#ffb414;stroke-width:1.1;}"
  ".vmap-info{display:flex;justify-content:space-between;align-items:baseline;margin-top:7px;font-size:.8rem;}"
  "a.back{font-size:.85rem;color:var(--muted);text-decoration:none;}a.back:hover{color:var(--ink);}"
  "</style>";

static const char* kTramBanner =
  "<div class='tram-scene' id='tram-scene'>"
  "<span class='bim-tag' id='bim-tag'>E2</span>"
  "<svg viewBox='0 0 420 68' fill='none' xmlns='http://www.w3.org/2000/svg'>"
  "<defs><linearGradient id='beam' x1='0' y1='0' x2='1' y2='0'>"
  "<stop offset='0%' stop-color='#ffb414' stop-opacity='.28'/>"
  "<stop offset='100%' stop-color='#ffb414' stop-opacity='0'/>"
  "</linearGradient></defs>"
  "<g id='sky-stars' opacity='0'>"
  "<circle class='star' cx='32' cy='10' r='1' fill='#f2efe8'/>"
  "<circle class='star' cx='92' cy='8' r='.9' fill='#f2efe8' style='animation-delay:1.1s'/>"
  "<circle class='star' cx='168' cy='11' r='1.1' fill='#ffb414' style='animation-delay:.6s'/>"
  "<circle class='star' cx='248' cy='9' r='.9' fill='#f2efe8' style='animation-delay:2s'/>"
  "<circle class='star' cx='316' cy='11' r='1' fill='#f2efe8' style='animation-delay:1.5s'/>"
  "<path d='M390 8 A5.5 5.5 0 1 0 397 15 A4.4 4.4 0 1 1 390 8 Z' fill='#ffb414' opacity='.75'/>"
  "</g>"
  "<g fill='#1d222d' stroke='#262c39' stroke-width='.7'>"
  "<rect x='14' y='34' width='22' height='24'/><rect x='40' y='28' width='18' height='30'/>"
  "<path d='M78 58 V30 L85 11 L92 30 V58 Z'/>"
  "<rect x='100' y='36' width='26' height='22'/><rect x='254' y='34' width='20' height='24'/>"
  "<circle cx='298' cy='32' r='14' fill='none' stroke='#252b38' stroke-width='1.5'/>"
  "<line x1='298' y1='18' x2='298' y2='46' stroke='#232836' stroke-width='.8'/>"
  "<line x1='284' y1='32' x2='312' y2='32' stroke='#232836' stroke-width='.8'/>"
  "<path d='M288 58 L298 32 L308 58' fill='none' stroke='#252b38' stroke-width='1.4'/>"
  "</g>"
  "<line x1='352' y1='25' x2='352' y2='58' stroke='#484e5c' stroke-width='2.2'/>"
  "<rect x='338' y='24' width='28' height='13' rx='2.5' fill='#161920' stroke='#3a404d' stroke-width='1'/>"
  "<rect x='342' y='28' width='12' height='2.2' rx='1' fill='#ffb414'/>"
  "<rect x='342' y='32' width='19' height='2' rx='1' fill='#ffb414' opacity='.55'/>"
  "<circle cx='376' cy='31' r='6.5' fill='#191c22' stroke='#ffb414' stroke-width='1.8'/>"
  "<text x='376' y='34.2' text-anchor='middle' font-family='sans-serif' font-size='9' font-weight='700' fill='#ffb414'>H</text>"
  "<line x1='0' y1='14' x2='420' y2='14' stroke='#2b303b' stroke-width='1.1'/>"
  "<g class='bim-mover' id='bim-mover'>"
  "<g id='tram-e2'>"
  "<path d='M168 24.5 L157 19.2 L169 14' stroke='#858c9c' stroke-width='1.3' stroke-linecap='round' stroke-linejoin='round' fill='none'/>"
  "<line x1='163' y1='14' x2='175' y2='14' stroke='#a6adbd' stroke-width='1.5'/>"
  "<path d='M16 27 C16 25 18 24.2 21 24.2 H205 C210 24.2 214 25.8 215 28.2 H16 Z' fill='#c7c4bc'/>"
  "<path d='M15 28.2 H215 L216 40 H15 Z' fill='#eeebe4'/>"
  "<path d='M15 40 H216 V49.8 H15 Z' fill='#cf2030'/>"
  "<rect x='15' y='49.4' width='201' height='2.4' rx='.6' fill='#232730'/>"
  "<rect x='213' y='48.6' width='4' height='3.2' rx='.8' fill='#181b22'/>"
  "<rect x='109' y='24.6' width='9' height='26.8' fill='#2b2f3a'/>"
  "<line x1='112' y1='25' x2='112' y2='51' stroke='#181b22' stroke-width='.9'/>"
  "<line x1='115' y1='25' x2='115' y2='51' stroke='#181b22' stroke-width='.9'/>"
  "<rect x='204' y='25.8' width='9.5' height='2.6' rx='.7' fill='#171a20'/>"
  "<rect x='205.5' y='26.5' width='6.5' height='1.2' rx='.3' fill='#ffb414'/>"
  "<g fill='#151820' stroke='#7a7e86' stroke-width='.5'>"
  "<rect x='20' y='29.5' width='17' height='9' rx='1.4'/><rect x='41' y='29.5' width='17' height='9' rx='1.4'/>"
  "<rect x='62' y='29.5' width='17' height='9' rx='1.4'/><rect x='83' y='29.5' width='21' height='9' rx='1.4'/>"
  "<rect x='123' y='29.5' width='17' height='9' rx='1.4'/><rect x='144' y='29.5' width='17' height='9' rx='1.4'/>"
  "<rect x='165' y='29.5' width='17' height='9' rx='1.4'/><rect x='186' y='29.5' width='15' height='9' rx='1.4'/>"
  "<path d='M204 29.5 H213.5 L214.2 38.5 H204 Z'/></g>"
  "<line x1='93.5' y1='29' x2='93.5' y2='49.5' stroke='#30343e' stroke-width='.8'/>"
  "<line x1='193.5' y1='29' x2='193.5' y2='49.5' stroke='#30343e' stroke-width='.8'/>"
  "<circle cx='215.5' cy='45' r='1.9' fill='#ffb414'/>"
  "<path d='M217.5 43.5 L252 38.5 V52 L217.5 46.5 Z' fill='url(#beam)'/>"
  "<rect x='28' y='51.5' width='38' height='3.2' rx='1' fill='#232730'/>"
  "<rect x='150' y='51.5' width='38' height='3.2' rx='1' fill='#232730'/>"
  "<circle cx='37' cy='55.2' r='3.4' fill='#111317' stroke='#666d7d' stroke-width='1.5'/>"
  "<circle cx='56' cy='55.2' r='3.4' fill='#111317' stroke='#666d7d' stroke-width='1.5'/>"
  "<circle cx='113.5' cy='55.2' r='3.4' fill='#111317' stroke='#666d7d' stroke-width='1.5'/>"
  "<circle cx='159' cy='55.2' r='3.4' fill='#111317' stroke='#666d7d' stroke-width='1.5'/>"
  "<circle cx='178' cy='55.2' r='3.4' fill='#111317' stroke='#666d7d' stroke-width='1.5'/>"
  "</g>"
  "<g id='tram-ulf' style='display:none'>"
  "<path d='M88 25.5 L75 19.8 L94 14' stroke='#858c9c' stroke-width='1.3' stroke-linecap='round' stroke-linejoin='round' fill='none'/>"
  "<line x1='88' y1='14' x2='100' y2='14' stroke='#a6adbd' stroke-width='1.5'/>"
  "<path d='M14 28.5 C14 26.2 16 25.2 19 25.2 H193 C197 25.2 201 27 204 30.5 L201 31.2 H14 Z' fill='#b4b8c0'/>"
  "<path d='M14 31 H204 L214 44 H14 Z' fill='#181c23'/>"
  "<path d='M14 44 H215 L216.5 51 H14 Z' fill='#d92638'/>"
  "<path d='M14 51 H218 C219.5 51 220 52.5 219.8 55.2 C219.5 57 218 57.8 216 57.8 H16 C14.5 57.8 14 56.8 14 55.2 Z' fill='#4c5059'/>"
  "<path d='M193 25.2 H198 C202 25.2 205.5 28 208.5 33 L216.5 46.8 H212 L203.5 32.5 C201 28.8 197.5 27 193 27 Z' fill='#eceae4'/>"
  "<rect x='194' y='29.6' width='10' height='2.4' rx='.6' fill='#ffb414'/>"
  "<g stroke='#2a2f3a' stroke-width='1'><line x1='40' y1='31' x2='40' y2='44'/><line x1='114' y1='31' x2='114' y2='44'/><line x1='182' y1='31' x2='182' y2='44'/></g>"
  "<rect x='72' y='25.2' width='11' height='32.6' rx='1' fill='#a8adb7'/>"
  "<line x1='77.5' y1='25.4' x2='77.5' y2='57.5' stroke='#6f7480' stroke-width='1'/>"
  "<rect x='146' y='25.2' width='11' height='32.6' rx='1' fill='#a8adb7'/>"
  "<line x1='151.5' y1='25.4' x2='151.5' y2='57.5' stroke='#6f7480' stroke-width='1'/>"
  "<rect x='213' y='46.5' width='4' height='2.8' rx='.6' fill='#ffb414'/>"
  "<path d='M217.5 46.8 L252 42 V54.5 L217.5 49.4 Z' fill='url(#beam)'/>"
  "</g>"
  "<g id='tram-flexity' style='display:none'>"
  "<path d='M174 24.5 L160 19 L182 14' stroke='#858c9c' stroke-width='1.3' stroke-linecap='round' stroke-linejoin='round' fill='none'/>"
  "<line x1='176' y1='14' x2='188' y2='14' stroke='#a6adbd' stroke-width='1.5'/>"
  "<path d='M14 44 H217 L218.5 54 C218.7 56.2 217.2 57.6 214.8 57.6 H16 C14.5 57.6 14 56.4 14 54.8 Z' fill='#d62231'/>"
  "<rect x='14' y='42' width='202.5' height='2.5' fill='#f2f0ec'/>"
  "<path d='M14 28.5 H208 L216.5 42 H14 Z' fill='#13161d'/>"
  "<path d='M14 28.8 C14 26.2 16 25 19.5 25 H182 C188 25 193 23.8 201 23.8 C207 23.8 211.5 27.5 214.5 34 L217.2 44.3 H212.5 L209.5 34 C208 30.2 205.5 28.6 201 28.6 Z' fill='#f2f0ec'/>"
  "<rect x='197' y='30' width='11' height='2.5' rx='.6' fill='#ffb414'/>"
  "<rect x='74' y='25.2' width='6.5' height='32.4' fill='#232732'/>"
  "<rect x='138' y='25.2' width='6.5' height='32.4' fill='#232732'/>"
  "<rect x='33' y='30.5' width='18' height='26' rx='.8' fill='none' stroke='#eceae4' stroke-width='.85' opacity='.88'/>"
  "<line x1='42' y1='30.5' x2='42' y2='56.5' stroke='#252934' stroke-width='.9'/>"
  "<rect x='97' y='30.5' width='18' height='26' rx='.8' fill='none' stroke='#eceae4' stroke-width='.85' opacity='.88'/>"
  "<line x1='106' y1='30.5' x2='106' y2='56.5' stroke='#252934' stroke-width='.9'/>"
  "<rect x='160' y='30.5' width='18' height='26' rx='.8' fill='none' stroke='#eceae4' stroke-width='.85' opacity='.88'/>"
  "<line x1='169' y1='30.5' x2='169' y2='56.5' stroke='#252934' stroke-width='.9'/>"
  "<path d='M210 44.5 L217 45.5 L217.5 51 L211.5 50 Z' fill='#171a22'/>"
  "<circle cx='214.2' cy='47.7' r='1.6' fill='#ffb414'/>"
  "<path d='M217.5 46.5 L252 41.8 V54 L217.5 49.5 Z' fill='url(#beam)'/>"
  "<rect x='16' y='57.1' width='198' height='1.4' fill='#181b22'/>"
  "</g>"
  "</g>"
  "<line x1='0' y1='59' x2='420' y2='59' stroke='#303542' stroke-width='1.6'/>"
  "<line x1='16' y1='62' x2='404' y2='62' stroke='#242832' stroke-width='1.2' stroke-dasharray='6 10'/>"
  "</svg></div>";

String BuildSettingsPage() {
  const Config& cfg = global_settings.GetConfig();
  bool disp_on = (ComputeTargetBrightness() > 0);
  String time_str = GetFormattedTime();

  String h;
  h.reserve(24500);
  h += "<!DOCTYPE html><html><head><meta charset='utf-8'>"
       "<meta name='viewport' content='width=device-width,initial-scale=1'>"
       "<title>Wiener Linien</title>";
  h += kCommonCss;
  h += "</head><body>";

  // Clean header with inline display toggle + animated Vienna tram skyline scene
  h += "<header><div>"
       "<h1>Wiener Linien</h1>"
       "<div class='sub'><span id='st-host'>" + HtmlEscape(GetHostname()) + ".local</span>"
       "<span id='st-time'>" + (time_str.length() ? (" &middot; " + time_str) : "") + "</span>"
       "<span id='st-mode'></span></div>"
       "</div>"
       "<label class='sw' title='Display ein/aus'>"
       "<input type='checkbox' id='sw-disp'" + String(disp_on ? " checked" : "") + " onchange='toggleDisp(this.checked)'>"
       "<span></span></label></header>";
  h += kTramBanner;

  // Authentic red Wiener Linien Haltestellenanzeiger housing wrapping the pixel-exact 320x170 live mirror
  h += "<div class='wl-sign'>"
       "<div class='wl-housing'>"
       "<div class='wl-hdr'><span>Linie</span><span>Abfahrt in Minuten</span></div>"
       "<div class='tft-glass'>"
       "<canvas id='tft-live' width='320' height='170'></canvas>"
       "<div class='tft-ov' id='tft-ov'>Lade Live-Anzeige...</div>"
       "</div>"
       "<div class='wl-bolts'>"
       "<span class='wl-screw'></span>"
       "<span class='wl-live'><span class='live-dot' id='live-dot'></span><span id='live-lbl'>Live</span></span>"
       "<span class='wl-screw'></span>"
       "</div></div></div>";

  h += "<form method='POST' action='/save' id='cfg-form'>";

  // Stops section (auto-sized 1-4 rows based on chosen lines, capped at 4)
  h += "<div class='sec pad'>"
       "<div class='split' style='margin-bottom:10px;'>"
       "<div class='sec-h' style='margin:0;'>Haltestellen &amp; Linien</div>"
       "<span class='muted' id='row-cnt'>0 / 4</span></div>"
       "<input type='hidden' name='count' value='4'>"
       "<div id='selected-stops' style='margin-bottom:10px;'></div>"
       "<input type='search' id='stop-q' placeholder='Haltestelle, Linie oder Stop-ID suchen...' autocomplete='off'>"
       "<div id='stop-res' class='res-box'></div>"
       "<input type='hidden' name='rbl' id='rbl-hidden' value='" + HtmlEscape(cfg.GetLinesRblAsString()) + "'>"
       "</div>";

  // Unified Brightness, Sunset & Night Mode card (day -> sunset -> night)
  String sun_times = GetViennaSunTimesText();
  int night_br = cfg.GetNightBrightness();
  h += "<div class='sec pad'>"
       "<div class='sec-h'>Helligkeit &amp; Nacht</div>"
       "<div class='split' style='margin-bottom:4px;'>"
       "<span style='font-size:.9rem;font-weight:500;'>Tags&uuml;ber</span>"
       "<span class='val-tag' id='br-val'>" + String(cfg.GetBrightness()) + "%</span></div>"
       "<input type='range' name='brightness' id='br-day' min='5' max='100' value='" + String(cfg.GetBrightness())
       + "' oninput='setBright(this.value)'>"
       "<div class='div-line'></div>"
       "<div class='split'>"
       "<div><div style='font-size:.9rem;font-weight:500;'>Ab Sonnenuntergang</div>"
       "<div class='muted'>Wien" + (sun_times.length() ? (" &middot; heute " + sun_times) : "") + "</div></div>"
       "<label class='sw'>"
       "<input type='checkbox' name='sunset_dim_enabled' id='sw-sun' value='1'"
       + String(cfg.GetSunsetDimEnabled() ? " checked" : "") + " onchange='toggleSunUI()'>"
       "<span></span></label></div>"
       "<div id='sun-fields' style='margin-top:10px;" + String(cfg.GetSunsetDimEnabled() ? "" : "display:none;") + "'>"
       "<div class='split' style='margin-bottom:4px;'>"
       "<span class='muted'>Abend-Helligkeit</span>"
       "<span class='val-tag' id='sun-val'>" + String(cfg.GetSunsetBrightness()) + "%</span></div>"
       "<input type='range' name='sunset_brightness' min='5' max='100' value='" + String(cfg.GetSunsetBrightness())
       + "' oninput=\"document.getElementById('sun-val').textContent=this.value+'%'\">"
       "</div>"
       "<div class='div-line'></div>"
       "<div class='split'>"
       "<div><div style='font-size:.9rem;font-weight:500;'>Nachtmodus</div>"
       "<div class='muted'>Zeitplan f&uuml;r die Nacht</div></div>"
       "<label class='sw'>"
       "<input type='checkbox' name='night_enabled' id='sw-night' value='1'"
       + String(cfg.GetNightEnabled() ? " checked" : "") + " onchange='toggleNightUI()'>"
       "<span></span></label></div>"
       "<div id='night-fields' style='margin-top:12px;" + String(cfg.GetNightEnabled() ? "" : "display:none;") + "'>"
       "<div class='row'><div>"
       "<label>Von</label>"
       "<input type='time' name='night_start' value='" + cfg.GetNightStart() + "'>"
       "</div><div>"
       "<label>Bis</label>"
       "<input type='time' name='night_end' value='" + cfg.GetNightEnd() + "'>"
       "</div></div>"
       "<div class='split' style='margin:12px 0 4px;'>"
       "<span class='muted'>Nacht-Helligkeit</span>"
       "<span class='val-tag' id='night-val'>" + String(night_br == 0 ? "Aus" : (String(night_br) + "%")) + "</span></div>"
       "<input type='range' name='night_brightness' min='0' max='50' value='" + String(night_br)
       + "' oninput=\"document.getElementById('night-val').textContent=(this.value==='0'?'Aus':this.value+'%')\">"
       "<div class='split' style='margin-top:10px;'>"
       "<span class='muted'>Kurz aufwecken (Min.)</span>"
       "<input type='number' name='night_wake_min' min='1' max='60' value='" + String(cfg.GetNightWakeMin())
       + "' style='width:68px;padding:5px 8px;text-align:center;'>"
       "</div></div></div>";

  // Collapsible: Wetter & Standort (interactive schematic map of Vienna)
  char lat_s[16], lon_s[16];
  snprintf(lat_s, sizeof(lat_s), "%.4f", cfg.GetWeatherLat());
  snprintf(lon_s, sizeof(lon_s), "%.4f", cfg.GetWeatherLon());
  h += "<details class='sec'><summary>Wetter &amp; Standort</summary><div class='pad'>"
       "<div class='split'>"
       "<div><div style='font-size:.9rem;font-weight:500;'>Wetterleiste anzeigen</div>"
       "<div class='muted'>GeoSphere Austria 1 km &middot; Temp, Min/Max &amp; Regen 6h/12h</div></div>"
       "<label class='sw'>"
       "<input type='checkbox' name='weather_enabled' value='1'" + String(cfg.GetWeatherEnabled() ? " checked" : "") + ">"
       "<span></span></label></div>"
       "<div class='split' style='margin-top:10px;'>"
       "<div><div style='font-size:.9rem;font-weight:500;'>Trennlinie anzeigen</div>"
       "<div class='muted'>Feine 1-Pixel-Linie &uuml;ber der Wetterleiste</div></div>"
       "<label class='sw'>"
       "<input type='checkbox' name='weather_divider' value='1'" + String(cfg.GetWeatherDivider() ? " checked" : "") + ">"
       "<span></span></label></div>"
       "<div class='div-line'></div>"
       "<div class='muted'>Standort in Wien antippen (Zoom via +/-, Mausrad oder Pinch):</div>"
       "<div class='vmap-wrap'>"
       "<div class='vmap-ctrls'>"
       "<button type='button' id='vm-zi' title='Hineinzoomen'>+</button>"
       "<button type='button' id='vm-zo' title='Herauszoomen'>&minus;</button>"
       "<button type='button' id='vm-zr' title='Zur&uuml;cksetzen' style='font-size:.78rem;'>&#8634;</button>"
       "</div>";
  h += FPSTR(kViennaMapSvg);
  h += "</div>"
       "<div class='vmap-info'>"
       "<span id='vmap-lbl' style='font-weight:500;color:var(--ink);'>" + HtmlEscape(cfg.GetWeatherLabel()) + "</span>"
       "<span id='vmap-xy' class='muted' style='font-variant-numeric:tabular-nums;'>" + String(lat_s) + ", " + String(lon_s) + "</span>"
       "</div>"
       "<input type='hidden' name='weather_lat' id='w-lat' value='" + String(lat_s) + "'>"
       "<input type='hidden' name='weather_lon' id='w-lon' value='" + String(lon_s) + "'>"
       "<input type='hidden' name='weather_label' id='w-lbl' value='" + HtmlEscape(cfg.GetWeatherLabel()) + "'>"
       "</div></details>";

  // Collapsible: Anzeige
  h += "<details class='sec'><summary>Anzeige</summary><div class='pad'>"
       "<div class='row'><div>"
       "<label>Schriftart</label><select name='font_style'>"
       "<option value='led'" + String(!cfg.UseSmoothFont() ? " selected" : "") + ">LED-Pixel</option>"
       "<option value='smooth'" + String(cfg.UseSmoothFont() ? " selected" : "") + ">Glatt</option>"
       "</select></div><div>"
       "<label>Drehung</label><select name='rotation'>"
       "<option value='1'" + String(cfg.GetRotation() == 1 ? " selected" : "") + ">0&deg;</option>"
       "<option value='3'" + String(cfg.GetRotation() == 3 ? " selected" : "") + ">180&deg;</option>"
       "</select></div></div>"
       "<label>Textfarbe</label>"
       "<div style='display:flex;gap:6px;align-items:center;'>"
       "<input type='color' name='text_color' id='col-in' value='" + cfg.GetTextColorAsString() + "' style='flex:1;'>"
       "<button type='button' class='btn-sec' style='width:auto;padding:6px 8px;font-size:.75rem;' onclick=\"document.getElementById('col-in').value='#FFB414'\">Bernstein</button>"
       "<button type='button' class='btn-sec' style='width:auto;padding:6px 8px;font-size:.75rem;' onclick=\"document.getElementById('col-in').value='#FF9500'\">Warm</button>"
       "</div>"
       "<div class='split' style='margin-top:12px;'>"
       "<div><div style='font-size:.9rem;font-weight:500;'>U-Bahn-Symbol</div>"
       "<div class='muted'>Quadrat-Badge statt normalem Text</div></div>"
       "<label class='sw'>"
       "<input type='checkbox' name='ubahn_badge' value='1'" + String(cfg.GetUbahnBadge() ? " checked" : "") + ">"
       "<span></span></label></div>"
       "<label>RBL:Linie[:Min] direkt bearbeiten (optional)</label>"
       "<input id='rbl-manual' placeholder='z.B. 2043:71, 2619:18, 4901:U3:5' value='" + HtmlEscape(cfg.GetLinesRblAsString()) + "'>"
       "<input type='hidden' name='filter' value=''>"
       "</div></details>";

  // Collapsible: WLAN
  h += "<details class='sec'><summary>WLAN</summary><div class='pad'>"
       "<div class='muted' style='margin-bottom:8px;'>Verbunden mit <b>" + HtmlEscape(WiFi.SSID())
       + "</b> (" + String(WiFi.RSSI()) + " dBm &middot; " + WiFi.localIP().toString() + ") &middot; nur 2,4 GHz</div>"
       "<button type='button' class='btn-sec' id='btn-scan' onclick='scanWifi()'>Netzwerke suchen</button>"
       "<div id='net-list'></div>"
       "<label>WLAN-Name (SSID)</label>"
       "<input id='ssid' name='ssid' value='" + HtmlEscape(WiFi.SSID()) + "'>"
       "<label>Passwort (leer = unver&auml;ndert)</label>"
       "<div class='pw-wrap'><input id='pass' type='password' name='pass' autocomplete='new-password'>"
       "<button type='button' class='pw-eye' onclick='togglePw(this)' aria-label='Passwort anzeigen' title='Passwort anzeigen'></button></div>"
       "</div></details>";

  // Collapsible: Erweitert
  h += "<details class='sec'><summary>Erweitert</summary><div class='pad'>"
       "<label>Ger&auml;tename (.local)</label>"
       "<input name='hostname' value='" + HtmlEscape(GetHostname()) + "'>"
       "<div class='row'><div>"
       "<label>Kapazitiver Touch</label><select name='touch_mode'>"
       "<option value='off'" + String(cfg.GetTouchMode() == "off" ? " selected" : "") + ">Aus</option>"
       "<option value='combined'" + String(cfg.GetTouchMode() == "combined" ? " selected" : "") + ">Alle 7 Rand-Pins</option>";
  for (int i = 0; i < kTouchPinCount; ++i) {
    String ps = String(kTouchPins[i]);
    h += "<option value='" + ps + "'" + String(cfg.GetTouchMode() == ps ? " selected" : "") + ">GPIO " + ps + "</option>";
  }
  h += "</select></div><div>"
       "<label>Touch-Schwelle</label>"
       "<input type='number' name='touch_threshold' min='100' max='50000' value='" + String(cfg.GetTouchThreshold()) + "'>"
       "</div></div>"
       "<input type='hidden' name='touch_cycles' value='" + String(cfg.GetTouchCycles()) + "'>"
       "<div class='links'>"
       "<a class='btn btn-ghost' href='/touch'>Touch Lab</a>"
       "<a class='btn btn-ghost' href='/update'>Firmware Update</a>"
       "</div>"
       "<div style='margin-top:12px;padding-top:12px;border-top:1px solid var(--line);'>"
       "<button type='button' class='btn-danger' onclick='resetWifi()'>WLAN zur&uuml;cksetzen</button>"
       "<div class='muted' style='margin-top:6px;'>Tipp: 5x kurz aus- und einstecken (je ~2s) startet ebenfalls den WLAN-Setup-Modus.</div>"
       "</div></div></details>";

  h += "<button type='submit' class='btn-pri' id='btn-save' style='margin-top:6px;'>Speichern</button>"
       "<div class='muted' id='save-msg' style='text-align:center;margin-top:8px;min-height:1.2em;'></div>"
       "</form>";

  h += "<form method='POST' action='/wifi_reset' id='wifi-reset-form' style='display:none;'></form>";

  // Clean JS: station search, selected chips, instant display/brightness, Wi-Fi scan
  h += "<script>"
       "let stopsDb=null,stopsMap=new Map(),selectedRbls=[],brTimer=null,probeTimer=null;"
       "const EYE_SHOW='<svg width=\"18\" height=\"18\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"><path d=\"M1 12s4-7 11-7 11 7 11 7-4 7-11 7S1 12 1 12z\"/><circle cx=\"12\" cy=\"12\" r=\"3\"/></svg>';"
       "const EYE_HIDE='<svg width=\"18\" height=\"18\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"><path d=\"M17.94 17.94A10.94 10.94 0 0 1 12 19c-7 0-11-7-11-7a21.8 21.8 0 0 1 5.06-5.94\"/><path d=\"M9.9 4.24A10.94 10.94 0 0 1 12 5c7 0 11 7 11 7a21.8 21.8 0 0 1-3.17 4.49\"/><line x1=\"1\" y1=\"1\" x2=\"23\" y2=\"23\"/></svg>';"
       "document.querySelectorAll('.pw-eye').forEach(b=>b.innerHTML=EYE_SHOW);"
       "function togglePw(btn){const inp=btn.previousElementSibling;const show=inp.type==='password';inp.type=show?'text':'password';btn.innerHTML=show?EYE_HIDE:EYE_SHOW;}"
       "function makeBadge(l){"
       " const b=document.createElement('span');b.className='badge';b.textContent=l;"
       " const u=l.trim().toUpperCase();"
       " const m={U1:'#e3000f',U2:'#a862a4',U3:'#ef7c00',U4:'#00963f',U5:'#008f95',U6:'#9d6830',LB:'#005ca9',WLB:'#005ca9'};"
       " if(m[u]){b.style.background=m[u];}"
       " else if(/^N\\d/.test(u)){b.style.background='#0f265c';b.style.color='#ffd43b';}"
       " else if(/[AB]R?$/.test(u)){b.style.background='#1b5e9e';}"
       " else{b.style.background='#c8102e';}"
       " return b;"
       "}"
       "function norm(s){return(s||'').toLowerCase().replace(/\\u00e4/g,'a').replace(/\\u00f6/g,'o').replace(/\\u00fc/g,'u').replace(/\\u00df/g,'ss');}"
       "function parseRbls(str){return(str||'').split(/[,;]+/).map(s=>s.trim()).filter(Boolean).slice(0,4);}"
       "function syncRblInputs(){"
       " const v=selectedRbls.join(', ');"
       " document.getElementById('rbl-hidden').value=v;"
       " document.getElementById('rbl-manual').value=v;"
       "}"
       "function splitTok(tok){const p=(tok||'').split(':');return{rbl:(p[0]||'').trim(),line:(p[1]||'').trim(),min:Math.max(0,Math.min(60,parseInt(p[2]||'0',10)||0))};}"
       "function fmtTok(o){return o.min>0?(o.rbl+':'+o.line+':'+o.min):(o.line?(o.rbl+':'+o.line):o.rbl);}"
       "function renderSelected(){"
       " const box=document.getElementById('selected-stops');"
       " const cnt=document.getElementById('row-cnt');if(cnt)cnt.textContent=selectedRbls.length+' / 4';"
       " const sq=document.getElementById('stop-q');"
       " if(sq){const full=selectedRbls.length>=4;sq.disabled=full;sq.placeholder=full?'Maximal 4 Linien gew\\u00e4hlt':'Haltestelle, Linie oder Stop-ID suchen...';if(full){sq.value='';document.getElementById('stop-res').style.display='none';}}"
       " if(!selectedRbls.length){box.innerHTML='<div class=\"muted\">Noch keine Linie gew\\u00e4hlt.</div>';return;}"
       " box.innerHTML='';"
       " selectedRbls.forEach((tok,idx)=>{"
       "  const p=splitTok(tok);"
       "  const rec=stopsMap.get(p.rbl+':'+p.line)||stopsMap.get(p.rbl);"
       "  const row=document.createElement('div');row.className='stop-item';"
       "  const left=document.createElement('div');left.style.display='flex';left.style.alignItems='center';left.style.gap='10px';left.style.minWidth='0';left.style.flex='1';"
       "  const num=document.createElement('span');num.className='stop-num';num.textContent=String(idx+1);"
       "  left.appendChild(num);"
       "  const info=document.createElement('div');info.style.minWidth='0';info.style.flex='1';"
       "  if(rec){"
       "   const top=document.createElement('div');top.className='stop-meta';top.style.marginTop='0';"
       "   top.appendChild(makeBadge(rec[2]));"
       "   const nm=document.createElement('span');nm.className='stop-name';nm.style.color='var(--ink)';nm.textContent=rec[1];top.appendChild(nm);"
       "   info.appendChild(top);"
       "   const sub=document.createElement('div');sub.className='stop-meta';"
       "   if(rec[3]){const dir=document.createElement('span');dir.textContent='\\u2192 '+rec[3];sub.appendChild(dir);}"
       "   const mp=document.createElement('span');mp.className='min-pill';mp.title='Abfahrten unter X Min. ausblenden';"
       "   mp.appendChild(document.createTextNode('ab'));"
       "   const mi=document.createElement('input');mi.type='number';mi.min='0';mi.max='60';mi.placeholder='0';mi.value=p.min>0?String(p.min):'';"
       "   mi.onchange=mi.oninput=()=>{const v=Math.max(0,Math.min(60,parseInt(mi.value||'0',10)||0));selectedRbls[idx]=fmtTok({rbl:p.rbl,line:p.line,min:v});syncRblInputs();};"
       "   mp.appendChild(mi);mp.appendChild(document.createTextNode('min'));"
       "   sub.appendChild(mp);info.appendChild(sub);"
       "  }else{"
       "   const nm=document.createElement('div');nm.className='stop-name';nm.textContent=tok;"
       "   info.appendChild(nm);"
       "  }"
       "  left.appendChild(info);"
       "  const acts=document.createElement('div');acts.className='stop-acts';"
       "  if(selectedRbls.length>1){"
       "   const up=document.createElement('button');up.type='button';up.className='rm';up.innerHTML='&uarr;';up.disabled=(idx===0);"
       "   up.onclick=()=>{const t=selectedRbls[idx-1];selectedRbls[idx-1]=selectedRbls[idx];selectedRbls[idx]=t;syncRblInputs();renderSelected();};"
       "   const dn=document.createElement('button');dn.type='button';dn.className='rm';dn.innerHTML='&darr;';dn.disabled=(idx===selectedRbls.length-1);"
       "   dn.onclick=()=>{const t=selectedRbls[idx+1];selectedRbls[idx+1]=selectedRbls[idx];selectedRbls[idx]=t;syncRblInputs();renderSelected();};"
       "   acts.appendChild(up);acts.appendChild(dn);"
       "  }"
       "  const rm=document.createElement('button');rm.type='button';rm.className='rm';rm.innerHTML='&times;';rm.title='Entfernen';"
       "  rm.onclick=()=>{selectedRbls.splice(idx,1);syncRblInputs();renderSelected();};"
       "  acts.appendChild(rm);"
       "  row.appendChild(left);row.appendChild(acts);box.appendChild(row);"
       " });"
       "}"
       "async function loadStops(){"
       " selectedRbls=parseRbls(document.getElementById('rbl-hidden').value);"
       " renderSelected();"
       " try{"
       "  const r=await fetch('/api/stops.json?v=2');stopsDb=await r.json();"
       "  stopsDb.forEach(rec=>{"
       "   rec._s=norm(rec[1]+' '+rec[2]+' '+rec[3]+' '+rec[0]);"
       "   stopsMap.set(rec[0]+':'+rec[2],rec);"
       "   if(!stopsMap.has(String(rec[0])))stopsMap.set(String(rec[0]),rec);"
       "  });"
       "  renderSelected();"
       "  const missing=[...new Set(selectedRbls.map(t=>splitTok(t)).filter(p=>p.rbl&&!stopsMap.has(p.rbl+':'+p.line)&&!stopsMap.has(p.rbl)).map(p=>p.rbl))];"
       "  for(const rid of missing){"
       "   try{"
       "    const pr=await fetch('/api/probe?stopId='+encodeURIComponent(rid));"
       "    const recs=await pr.json();"
       "    if(Array.isArray(recs)&&recs.length){"
       "     recs.forEach(rec=>{stopsMap.set(rec[0]+':'+rec[2],rec);if(!stopsMap.has(String(rec[0])))stopsMap.set(String(rec[0]),rec);});"
       "     renderSelected();"
       "    }"
       "   }catch(e){}"
       "  }"
       " }catch(e){}"
       "}"
       "function makeResItem(rec,isLive){"
       " const el=document.createElement('div');el.className='res-item';"
       " const topRow=document.createElement('div');topRow.className='stop-meta';topRow.style.marginTop='0';"
       " topRow.appendChild(makeBadge(rec[2]));"
       " const nm=document.createElement('span');nm.className='stop-name';nm.style.color='var(--ink)';nm.textContent=rec[1];topRow.appendChild(nm);"
       " if(isLive){const lv=document.createElement('span');lv.className='val-tag';lv.style.marginLeft='auto';lv.style.fontSize='.7rem';lv.textContent='live';topRow.appendChild(lv);}"
       " el.appendChild(topRow);"
       " if(rec[3]){const dir=document.createElement('div');dir.className='stop-meta';dir.textContent='\\u2192 '+rec[3];el.appendChild(dir);}"
       " el.onclick=()=>{"
       "  if(selectedRbls.length>=4)return;"
       "  const id=rec[0]+':'+rec[2];"
       "  if(!selectedRbls.some(t=>{const x=splitTok(t);return x.rbl===String(rec[0])&&x.line===String(rec[2]);}))selectedRbls.push(id);"
       "  syncRblInputs();renderSelected();"
       "  document.getElementById('stop-q').value='';document.getElementById('stop-res').style.display='none';"
       " };"
       " return el;"
       "}"
       "async function probeStop(id,res){"
       " res.innerHTML='<div class=\"res-item muted\">Suche Stop-ID '+escH(id)+' live bei Wiener Linien...</div>';"
       " res.style.display='block';"
       " try{"
       "  const r=await fetch('/api/probe?stopId='+encodeURIComponent(id));"
       "  const recs=await r.json();"
       "  if(document.getElementById('stop-q').value.trim()!==id)return;"
       "  res.innerHTML='';"
       "  if(!Array.isArray(recs)||!recs.length){"
       "   res.innerHTML='<div class=\"res-item muted\">Stop-ID '+escH(id)+' nicht gefunden (oder derzeit kein Betrieb)</div>';"
       "   return;"
       "  }"
       "  recs.forEach(rec=>{"
       "   stopsMap.set(rec[0]+':'+rec[2],rec);"
       "   if(!stopsMap.has(String(rec[0])))stopsMap.set(String(rec[0]),rec);"
       "   res.appendChild(makeResItem(rec,true));"
       "  });"
       " }catch(e){"
       "  res.innerHTML='<div class=\"res-item muted\">Live-Abfrage fehlgeschlagen</div>';"
       " }"
       "}"
       "document.getElementById('stop-q').addEventListener('input',function(){"
       " clearTimeout(probeTimer);"
       " const raw=this.value.trim(),q=norm(raw),res=document.getElementById('stop-res');"
       " if(!q||!stopsDb){res.style.display='none';res.innerHTML='';return;}"
       " const isStopId=/^\\d{3,5}$/.test(raw);"
       " const toks=q.split(/\\s+/);"
       " const hits=[];"
       " for(let i=0;i<stopsDb.length;i++){"
       "  const rec=stopsDb[i];let ok=true;"
       "  for(let t of toks){if(rec._s.indexOf(t)===-1){ok=false;break;}}"
       "  if(ok){"
       "   let score=0;const nl=norm(rec[1]),ll=norm(rec[2]);"
       "   if(nl.startsWith(toks[0]))score+=10;"
       "   if(toks.includes(ll))score+=12;"
       "   hits.push([score,rec]);"
       "  }"
       " }"
       " hits.sort((a,b)=>b[0]-a[0]);"
       " const top=hits.slice(0,18);"
       " res.innerHTML='';"
       " if(!top.length){"
       "  if(isStopId){"
       "   res.innerHTML='<div class=\"res-item muted\">Suche Stop-ID '+escH(raw)+' live bei Wiener Linien...</div>';"
       "   res.style.display='block';"
       "   probeTimer=setTimeout(()=>probeStop(raw,res),350);"
       "   return;"
       "  }"
       "  res.innerHTML='<div class=\"res-item muted\">Keine Linie gefunden (Tipp: 3-5-stellige Stop-ID eingeben)</div>';"
       "  res.style.display='block';return;"
       " }"
       " top.forEach(([,rec])=>res.appendChild(makeResItem(rec,false)));"
       " if(isStopId){"
       "  const lv=document.createElement('div');lv.className='res-item muted';"
       "  lv.textContent='Live bei Wiener Linien pr\\u00fcfen (Stop-ID '+raw+')';"
       "  lv.onclick=()=>probeStop(raw,res);"
       "  res.appendChild(lv);"
       " }"
       " res.style.display='block';"
       "});"
       "document.getElementById('rbl-manual').addEventListener('input',function(){"
       " selectedRbls=parseRbls(this.value);"
       " document.getElementById('rbl-hidden').value=selectedRbls.join(', ');"
       " renderSelected();"
       "});"
       "function toggleSunUI(){document.getElementById('sun-fields').style.display=document.getElementById('sw-sun').checked?'block':'none';}"
       "function toggleNightUI(){document.getElementById('night-fields').style.display=document.getElementById('sw-night').checked?'block':'none';}"
       "document.getElementById('cfg-form').addEventListener('submit',async function(e){"
       " e.preventDefault();"
       " const btn=document.getElementById('btn-save'),msg=document.getElementById('save-msg');"
       " btn.disabled=true;btn.textContent='Speichere...';msg.textContent='';"
       " try{"
       "  const body=new URLSearchParams(new FormData(this));"
       "  const r=await fetch('/save',{method:'POST',headers:{'Accept':'application/json'},body});"
       "  const d=await r.json();"
       "  if(d.reboot){"
       "   msg.textContent='WLAN wird gewechselt. Ger\\u00e4t startet neu...';"
       "   setTimeout(()=>location.reload(),6000);"
       "  }else{"
       "   btn.disabled=false;btn.textContent='Speichern';"
       "   msg.textContent='Gespeichert.';"
       "   if(d.hostname)document.getElementById('st-host').textContent=d.hostname+'.local';"
       "   document.getElementById('pass').value='';"
       "   refreshStatus();setTimeout(refreshBoard,600);setTimeout(refreshBoard,2200);"
       "   setTimeout(()=>{if(msg.textContent==='Gespeichert.')msg.textContent='';},3000);"
       "  }"
       " }catch(err){btn.disabled=false;btn.textContent='Speichern';msg.textContent='Fehler beim Speichern.';}"
       "});"
       "function resetWifi(){if(confirm('WLAN-Daten l\\u00f6schen und Setup-Modus starten?'))document.getElementById('wifi-reset-form').submit();}"
       "async function toggleDisp(on){await fetch('/api/display?state='+(on?'on':'off'),{method:'POST'});refreshStatus();refreshBoard();}"
       "function setBright(v){"
       " document.getElementById('br-val').textContent=v+'%';"
       " clearTimeout(brTimer);"
       " brTimer=setTimeout(()=>fetch('/api/brightness?v='+encodeURIComponent(v),{method:'POST'}),80);"
       "}"
       "const TRAMS=[{id:'tram-e2',name:'E2'},{id:'tram-ulf',name:'ULF'},{id:'tram-flexity',name:'Flexity'}];"
       "let tramIdx=0;"
       "function setTram(idx){"
       " tramIdx=idx%TRAMS.length;"
       " TRAMS.forEach((tr,i)=>{const el=document.getElementById(tr.id);if(el)el.style.display=i===tramIdx?'inline':'none';});"
       " const tag=document.getElementById('bim-tag');if(tag)tag.textContent=TRAMS[tramIdx].name;"
       "}"
       "const bm=document.getElementById('bim-mover');"
       "if(bm)bm.addEventListener('animationiteration',()=>setTram(tramIdx+1));"
       "setTram(Math.floor(Math.random()*TRAMS.length));"
       "function updateSky(timeStr){"
       " const sc=document.getElementById('tram-scene'),st=document.getElementById('sky-stars');"
       " if(!sc)return;"
       " const hr=timeStr?parseInt(timeStr.split(':')[0],10):new Date().getHours();"
       " sc.classList.remove('sky-sunset','sky-night');"
       " if(hr>=20||hr<6){sc.classList.add('sky-night');if(st)st.setAttribute('opacity','1');}"
       " else if(hr>=16||hr===6){sc.classList.add('sky-sunset');if(st)st.setAttribute('opacity','0.35');}"
       " else{if(st)st.setAttribute('opacity','0');}"
       "}"
       "function escH(s){return(s||'').replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');}"
       "let screenBusy=false;"
       "async function refreshBoard(){"
       " if(document.hidden||screenBusy)return;"
       " const cv=document.getElementById('tft-live'),ov=document.getElementById('tft-ov'),dot=document.getElementById('live-dot'),lbl=document.getElementById('live-lbl');"
       " if(!cv)return;"
       " screenBusy=true;"
       " try{"
       "  const r=await fetch('/api/screen',{cache:'no-store'});"
       "  if(r.status===204){"
       "   if(ov){ov.textContent='Display schl\\u00e4ft';ov.style.display='flex';}"
       "   if(dot)dot.classList.add('off');if(lbl)lbl.textContent='Standby';"
       "   return;"
       "  }"
       "  if(!r.ok)return;"
       "  const buf=new Uint8Array(await r.arrayBuffer());"
       "  const ctx=cv.getContext('2d');"
       "  const img=ctx.createImageData(320,170),px=img.data;"
       "  let o=0,lim=320*170*4;"
       "  for(let i=0;i+2<buf.length&&o<lim;i+=3){"
       "   let cnt=buf[i];"
       "   const c=(buf[i+1]<<8)|buf[i+2];"
       "   const b5=(c>>11)&31,g6=(c>>5)&63,r5=c&31;"
       "   const rr=(r5<<3)|(r5>>2),gg=(g6<<2)|(g6>>4),bb=(b5<<3)|(b5>>2);"
       "   while(cnt-->0&&o<lim){px[o++]=rr;px[o++]=gg;px[o++]=bb;px[o++]=255;}"
       "  }"
       "  ctx.putImageData(img,0,0);"
       "  if(ov)ov.style.display='none';"
       "  if(dot)dot.classList.remove('off');if(lbl)lbl.textContent='Live';"
       " }catch(e){}finally{screenBusy=false;}"
       "}"
       "async function refreshStatus(){"
       " try{const r=await fetch('/api/status');const d=await r.json();"
       "  document.getElementById('sw-disp').checked=!!d.display_on;"
       "  if(d.time){document.getElementById('st-time').innerHTML=' &middot; '+d.time;updateSky(d.time);}"
       "  document.getElementById('st-mode').innerHTML=(d.in_night&&!d.display_on)?' &middot; Nachtmodus':'';"
       " }catch(e){}"
       "}"
       "async function scanWifi(){"
       " const btn=document.getElementById('btn-scan'),box=document.getElementById('net-list');"
       " btn.disabled=true;btn.textContent='Suche...';box.innerHTML='';"
       " try{"
       "  const r=await fetch('/api/scan');const nets=await r.json();"
       "  if(!nets.length){box.innerHTML='<div class=\"muted\" style=\"margin-top:8px;\">Keine 2,4 GHz Netze gefunden.</div>';}"
       "  nets.forEach(n=>{"
       "   const el=document.createElement('div');el.className='net-item';"
       "   const l=document.createElement('span');l.textContent=n.ssid+(n.enc?'':' (offen)');"
       "   const q=n.rssi>-55?'Stark':(n.rssi>-68?'Gut':(n.rssi>-78?'Mittel':'Schwach'));"
       "   const rt=document.createElement('span');rt.className='muted';rt.textContent=q+' ('+n.rssi+' dBm)';"
       "   el.appendChild(l);el.appendChild(rt);"
       "   el.onclick=()=>{document.getElementById('ssid').value=n.ssid;const p=document.getElementById('pass');p.value='';p.focus();};"
       "   box.appendChild(el);"
       "  });"
       " }catch(e){box.innerHTML='<div class=\"muted\" style=\"margin-top:8px;\">Scan fehlgeschlagen.</div>';}"
       " btn.disabled=false;btn.textContent='Erneut suchen';"
       "}"
       "(function initVMap(){"
       " const svg=document.getElementById('vmap'),pin=document.getElementById('vm-pin');"
       " if(!svg||!pin)return;"
       " const W=360,H=283,MIN_LO=16.181830,MAX_LA=48.322667,PAD=8,COS=0.666426,SC=1304.5431;"
       " const latIn=document.getElementById('w-lat'),lonIn=document.getElementById('w-lon'),lblIn=document.getElementById('w-lbl');"
       " const lblEl=document.getElementById('vmap-lbl'),xyEl=document.getElementById('vmap-xy');"
       " let vb={x:0,y:0,w:W,h:H},pinX=0,pinY=0;"
       " function applyVB(){"
       "  vb.w=Math.max(85,Math.min(W,vb.w));vb.h=vb.w*H/W;"
       "  vb.x=Math.max(0,Math.min(W-vb.w,vb.x));vb.y=Math.max(0,Math.min(H-vb.h,vb.y));"
       "  svg.setAttribute('viewBox',vb.x.toFixed(1)+' '+vb.y.toFixed(1)+' '+vb.w.toFixed(1)+' '+vb.h.toFixed(1));"
       "  const ps=Math.sqrt(vb.w/W);"
       "  pin.setAttribute('transform','translate('+pinX.toFixed(1)+','+pinY.toFixed(1)+') scale('+ps.toFixed(3)+')');"
       "  svg.style.cursor=(vb.w<W-1)?'grab':'crosshair';"
       " }"
       " function zoomAt(factor,cx,cy){"
       "  const rx=(cx-vb.x)/vb.w,ry=(cy-vb.y)/vb.h;"
       "  const nw=Math.max(85,Math.min(W,vb.w/factor)),nh=nw*H/W;"
       "  vb.x=cx-rx*nw;vb.y=cy-ry*nh;vb.w=nw;vb.h=nh;applyVB();"
       " }"
       " function placePin(la,lo,distEl){"
       "  pinX=PAD+(lo-MIN_LO)*COS*SC;pinY=PAD+(MAX_LA-la)*SC;"
       "  applyVB();"
       "  svg.querySelectorAll('.vm-dist path.sel').forEach(p=>p.classList.remove('sel'));"
       "  if(distEl){"
       "   distEl.classList.add('sel');"
       "   const txt=distEl.dataset.b+'. '+distEl.dataset.n;"
       "   lblIn.value=txt;lblEl.textContent=txt;"
       "  }"
       "  latIn.value=la.toFixed(4);lonIn.value=lo.toFixed(4);"
       "  xyEl.textContent=la.toFixed(4)+', '+lo.toFixed(4);"
       " }"
       " function c2s(cx,cy){const r=svg.getBoundingClientRect();return{x:vb.x+(cx-r.left)*vb.w/r.width,y:vb.y+(cy-r.top)*vb.h/r.height,r};}"
       " function pickClient(cx,cy){"
       "  const el=document.elementFromPoint(cx,cy);"
       "  const dist=(el&&el.dataset&&el.dataset.b)?el:null;"
       "  if(!dist)return;"
       "  const p=c2s(cx,cy);"
       "  const lo=MIN_LO+(p.x-PAD)/(COS*SC),la=MAX_LA-(p.y-PAD)/SC;"
       "  placePin(la,lo,dist);"
       " }"
       " const ptrs=new Map();let pStart=null,pMoved=false,pinchD=0,pinchM=null;"
       " svg.addEventListener('pointerdown',e=>{"
       "  svg.setPointerCapture(e.pointerId);"
       "  ptrs.set(e.pointerId,{x:e.clientX,y:e.clientY});"
       "  if(ptrs.size===1){pStart={x:e.clientX,y:e.clientY,vx:vb.x,vy:vb.y};pMoved=false;if(vb.w>=W-1)pickClient(e.clientX,e.clientY);}"
       "  else if(ptrs.size===2){pMoved=true;const a=[...ptrs.values()];pinchD=Math.hypot(a[0].x-a[1].x,a[0].y-a[1].y);pinchM={x:(a[0].x+a[1].x)/2,y:(a[0].y+a[1].y)/2};}"
       " });"
       " svg.addEventListener('pointermove',e=>{"
       "  if(!ptrs.has(e.pointerId))return;"
       "  ptrs.set(e.pointerId,{x:e.clientX,y:e.clientY});"
       "  if(ptrs.size===2){"
       "   const a=[...ptrs.values()],nd=Math.hypot(a[0].x-a[1].x,a[0].y-a[1].y),nm={x:(a[0].x+a[1].x)/2,y:(a[0].y+a[1].y)/2};"
       "   const r=svg.getBoundingClientRect();"
       "   if(pinchM){vb.x-=(nm.x-pinchM.x)*vb.w/r.width;vb.y-=(nm.y-pinchM.y)*vb.h/r.height;}"
       "   if(pinchD>10&&nd>10){const s=c2s(nm.x,nm.y);zoomAt(nd/pinchD,s.x,s.y);}else{applyVB();}"
       "   pinchD=nd;pinchM=nm;"
       "  }else if(ptrs.size===1&&pStart){"
       "   const dx=e.clientX-pStart.x,dy=e.clientY-pStart.y;"
       "   if(vb.w<W-1){"
       "    if(Math.hypot(dx,dy)>5)pMoved=true;"
       "    if(pMoved){const r=svg.getBoundingClientRect();vb.x=pStart.vx-dx*vb.w/r.width;vb.y=pStart.vy-dy*vb.h/r.height;applyVB();}"
       "   }else{pickClient(e.clientX,e.clientY);}"
       "  }"
       " });"
       " function endPtr(e){"
       "  const wasOne=(ptrs.size===1);"
       "  ptrs.delete(e.pointerId);"
       "  if(wasOne&&!pMoved&&vb.w<W-1)pickClient(e.clientX,e.clientY);"
       "  if(ptrs.size<2){pinchD=0;pinchM=null;}"
       "  if(ptrs.size===0)pStart=null;"
       " }"
       " svg.addEventListener('pointerup',endPtr);svg.addEventListener('pointercancel',endPtr);"
       " svg.addEventListener('wheel',e=>{e.preventDefault();const s=c2s(e.clientX,e.clientY);zoomAt(e.deltaY<0?1.28:0.78,s.x,s.y);},{passive:false});"
       " document.getElementById('vm-zi').onclick=()=>{const cx=(vb.w>=W-1)?pinX:(vb.x+vb.w/2),cy=(vb.w>=W-1)?pinY:(vb.y+vb.h/2);zoomAt(1.65,cx,cy);};"
       " document.getElementById('vm-zo').onclick=()=>zoomAt(1/1.65,vb.x+vb.w/2,vb.y+vb.h/2);"
       " document.getElementById('vm-zr').onclick=()=>{vb={x:0,y:0,w:W,h:H};applyVB();};"
       " const initLa=parseFloat(latIn.value)||48.1912,initLo=parseFloat(lonIn.value)||16.4015;"
       " const curB=(lblIn.value||'').split('.')[0].trim();"
       " const curEl=curB?svg.querySelector('.vm-dist path[data-b=\"'+curB+'\"]'):null;"
       " placePin(initLa,initLo,curEl);"
       "})();"
       "updateSky();loadStops();refreshStatus();refreshBoard();setInterval(refreshStatus,5000);setInterval(refreshBoard,1500);document.addEventListener('visibilitychange',()=>{if(!document.hidden)refreshBoard();});"
       "</script></body></html>";
  return h;
}

String BuildTouchLabPage() {
  String h;
  h.reserve(4600);
  h += "<!DOCTYPE html><html><head><meta charset='utf-8'>"
       "<meta name='viewport' content='width=device-width,initial-scale=1'>"
       "<title>Touch Lab</title>";
  h += kCommonCss;
  h += "</head><body>"
       "<header><div><h1>Touch Lab</h1>"
       "<div class='sub' id='cst-status'>Pr&uuml;fe Touch-Hardware...</div></div>"
       "<a class='back' href='/'>&larr; Zur&uuml;ck</a></header>"
       "<div class='sec pad'>"
       "<div class='split' style='margin-bottom:8px;'>"
       "<span class='muted' id='trig-cnt'>Triggers: 0</span>"
       "<span class='muted' id='disp-st'>Display: ?</span></div>"
       "<p class='muted' style='margin:0 0 10px;'>Tippe von au&szlig;en ans Geh&auml;use (besonders entlang der Platinenkante) und beobachte Delta &amp; Peak.</p>"
       "<button type='button' class='btn-sec' onclick='resetPeaks()'>Baseline &amp; Peaks zur&uuml;cksetzen</button>"
       "</div>"
       "<div class='sec pad'><div class='sec-h'>Kombinierte Kante (alle 7 Pins)</div>"
       "<div class='split'><span>Delta: <b id='c-delta'>0</b></span><span class='muted'>Peak: <b id='c-peak'>0</b></span></div>"
       "<div class='bar-bg'><div class='bar-fg' id='c-bar' style='width:0%'></div></div>"
       "</div>"
       "<div class='sec pad'><div class='sec-h'>Einzelne Pins</div><div id='pins'></div></div>"
       "<div class='sec pad'><div class='sec-h'>Einstellung testen</div>"
       "<label>Modus</label><select id='t-mode'>"
       "<option value='off'>Aus</option>"
       "<option value='combined'>Alle 7 Rand-Pins (Summe)</option>";
  for (int i = 0; i < kTouchPinCount; ++i) {
    String ps = String(kTouchPins[i]);
    h += "<option value='" + ps + "'>GPIO " + ps + "</option>";
  }
  h += "</select>"
       "<div class='row'><div>"
       "<label>Schwelle (Delta)</label><input type='number' id='t-thr' min='100' max='50000' value='1200'>"
       "</div><div>"
       "<label>Mess-Zyklen</label><select id='t-cyc'>"
       "<option value='4096'>Standard (0x1000)</option>"
       "<option value='8192'>Hoch (0x2000)</option>"
       "<option value='16384'>Sehr hoch (0x4000)</option>"
       "<option value='24576'>Maximal (0x6000)</option>"
       "</select></div></div>"
       "<div class='row' style='margin-top:12px;'>"
       "<button type='button' class='btn-sec' onclick='applyTouch(false)'>Live testen</button>"
       "<button type='button' class='btn-pri' onclick='applyTouch(true)'>Speichern</button>"
       "</div><div class='muted' id='t-msg' style='margin-top:8px;'></div></div>"
       "<script>"
       "let initDone=false;"
       "async function poll(){"
       " try{"
       "  const r=await fetch('/api/touch');const d=await r.json();"
       "  document.getElementById('cst-status').textContent='Touchscreen (CST816S): '+(d.has_cst816s?'erkannt':'nicht vorhanden');"
       "  document.getElementById('trig-cnt').textContent='Triggers: '+d.triggers+(d.has_cst816s?(' (Screen: '+d.cst_triggers+')'):'');"
       "  document.getElementById('disp-st').textContent='Display: '+(d.display_on?'An':'Aus');"
       "  document.getElementById('c-delta').textContent=d.combined_delta;"
       "  document.getElementById('c-peak').textContent=d.combined_peak;"
       "  const thr=Math.max(100,d.threshold||1200);"
       "  document.getElementById('c-bar').style.width=Math.min(100,Math.max(0,d.combined_delta/thr*100))+'%';"
       "  let html='';"
       "  d.pins.forEach(p=>{"
       "   const pct=Math.min(100,Math.max(0,p.delta/thr*100));"
       "   html+=\"<div style='padding:7px 0;border-bottom:1px solid var(--line);'><div class='split' style='font-size:.84rem;'>\""
       "     +\"<span><b>GPIO \"+p.pin+\"</b> <span class='muted'>(\"+p.raw+\")</span></span>\""
       "     +\"<span>&Delta; <b>\"+p.delta+\"</b> <span class='muted'>/ peak \"+p.peak+\"</span></span></div>\""
       "     +\"<div class='bar-bg'><div class='bar-fg' style='width:\"+pct+\"%'></div></div></div>\";"
       "  });"
       "  document.getElementById('pins').innerHTML=html;"
       "  if(!initDone){"
       "   document.getElementById('t-mode').value=d.mode;"
       "   document.getElementById('t-thr').value=d.threshold;"
       "   document.getElementById('t-cyc').value=String(d.cycles);"
       "   initDone=true;"
       "  }"
       " }catch(e){}"
       "}"
       "async function resetPeaks(){await fetch('/api/touch_reset',{method:'POST'});poll();}"
       "async function applyTouch(save){"
       " const m=document.getElementById('t-mode').value;"
       " const t=document.getElementById('t-thr').value;"
       " const c=document.getElementById('t-cyc').value;"
       " const r=await fetch('/api/touch_config?mode='+encodeURIComponent(m)+'&thr='+encodeURIComponent(t)+'&cyc='+encodeURIComponent(c)+'&save='+(save?'1':'0'),{method:'POST'});"
       " document.getElementById('t-msg').textContent=r.ok?(save?'Gespeichert.':'Live aktiv (noch nicht gespeichert).'):'Fehler.';"
       "}"
       "poll();setInterval(poll,300);"
       "</script></body></html>";
  return h;
}

String BuildOtaPage() {
  String h;
  h.reserve(2400);
  h += "<!DOCTYPE html><html><head><meta charset='utf-8'>"
       "<meta name='viewport' content='width=device-width,initial-scale=1'>"
       "<title>Firmware Update</title>";
  h += kCommonCss;
  h += "</head><body>"
       "<header><div><h1>Firmware Update</h1><div class='sub'>Over-the-Air (.bin)</div></div>"
       "<a class='back' href='/'>&larr; Zur&uuml;ck</a></header>"
       "<div class='sec pad'>"
       "<input type='file' id='fw' accept='.bin' style='margin-bottom:10px;'>"
       "<button type='button' class='btn-pri' id='btn-up' onclick='uploadFw()'>Hochladen</button>"
       "<div class='bar-bg' style='margin-top:12px;'><div class='bar-fg' id='pbar' style='width:0%'></div></div>"
       "<div class='muted' id='msg' style='margin-top:8px;'></div>"
       "</div>"
       "<script>"
       "function uploadFw(){"
       " const f=document.getElementById('fw').files[0];"
       " if(!f){alert('Bitte .bin Datei auswaehlen.');return;}"
       " const btn=document.getElementById('btn-up'),msg=document.getElementById('msg'),bar=document.getElementById('pbar');"
       " btn.disabled=true;msg.textContent='Lade hoch...';"
       " const fd=new FormData();fd.append('firmware',f);"
       " const xhr=new XMLHttpRequest();"
       " xhr.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded/e.total*100);bar.style.width=p+'%';msg.textContent='Upload: '+p+'%';}};"
       " xhr.onload=()=>{if(xhr.status===200){bar.style.width='100%';msg.textContent='Fertig. Neustart...';setTimeout(()=>location.href='/',6000);}else{msg.textContent='Fehler: '+xhr.responseText;btn.disabled=false;}};"
       " xhr.onerror=()=>{msg.textContent='Verbindungsfehler.';btn.disabled=false;};"
       " xhr.open('POST','/update');xhr.send(fd);"
       "}"
       "</script></body></html>";
  return h;
}


static String BuildWifiScanJson() {
  int n = WiFi.scanNetworks(false, false, false, 150);
  struct NetInfo {
    String ssid;
    int32_t rssi;
    bool enc;
  };
  std::map<String, NetInfo> dedup;
  for (int i = 0; i < n; ++i) {
    String ssid = WiFi.SSID(i);
    if (ssid.isEmpty()) continue;
    int32_t rssi = WiFi.RSSI(i);
    bool enc = (WiFi.encryptionType(i) != WIFI_AUTH_OPEN);
    auto it = dedup.find(ssid);
    if (it == dedup.end() || rssi > it->second.rssi) {
      dedup[ssid] = { ssid, rssi, enc };
    }
  }
  WiFi.scanDelete();

  std::vector<NetInfo> nets;
  for (const auto& kv : dedup) nets.push_back(kv.second);
  std::sort(nets.begin(), nets.end(), [](const NetInfo& a, const NetInfo& b) {
    return a.rssi > b.rssi;
  });

  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();
  for (size_t i = 0; i < nets.size() && i < 20; ++i) {
    JsonObject o = arr.createNestedObject();
    o["ssid"] = nets[i].ssid;
    o["rssi"] = nets[i].rssi;
    o["enc"] = nets[i].enc;
  }
  String out;
  serializeJson(doc, out);
  return out;
}

static void SaveWifiCredentials(const String& ssid, const String& pass) {
  Preferences prefs;
  if (prefs.begin("wl_wifi", false)) {
    prefs.putString("ssid", ssid);
    prefs.putString("pass", pass);
    prefs.end();
  }
}

static bool LoadSavedWifi(String& ssid, String& pass) {
  Preferences prefs;
  if (prefs.begin("wl_wifi", true)) {
    ssid = prefs.getString("ssid", "");
    pass = prefs.getString("pass", "");
    prefs.end();
  }
  if (ssid.length() > 0) return true;

  // Fallback migration if WiFi credentials were saved previously by WiFiManager
  WiFi.mode(WIFI_STA);
  String legacy_ssid = WiFi.SSID();
  String legacy_pass = WiFi.psk();
  if (legacy_ssid.length() > 0) {
    ssid = legacy_ssid;
    pass = legacy_pass;
    SaveWifiCredentials(ssid, pass);
    return true;
  }
  return false;
}

static void ClearWifiCredentials() {
  Preferences prefs;
  if (prefs.begin("wl_wifi", false)) {
    prefs.clear();
    prefs.end();
  }
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, true);
}

static String BuildApSetupPage() {
  const Config& cfg = global_settings.GetConfig();
  String h;
  h.reserve(6500);
  h += "<!DOCTYPE html><html><head><meta charset='utf-8'>"
       "<meta name='viewport' content='width=device-width,initial-scale=1'>"
       "<title>Wiener Linien Setup</title>";
  h += kCommonCss;
  h += "</head><body>"
       "<header><div><h1>Wiener Linien</h1>"
       "<div class='sub'>Ersteinrichtung &middot; nur 2,4 GHz WLAN</div></div></header>";
  h += kTramBanner;
  h += "<form method='POST' action='/ap_save'>"
       "<div class='sec pad'><div class='sec-h'>1. WLAN w&auml;hlen</div>"
       "<button type='button' class='btn-sec' id='btn-scan' onclick='scanWifi()'>Netzwerke suchen</button>"
       "<div id='net-list'></div>"
       "<label>WLAN-Name (SSID)</label>"
       "<input id='ssid' name='ssid' required placeholder='2,4 GHz WLAN-Name'>"
       "<label>Passwort</label>"
       "<div class='pw-wrap'><input id='pass' type='password' name='pass' autocomplete='current-password' placeholder='WLAN-Passwort'>"
       "<button type='button' class='pw-eye' onclick='togglePw(this)' aria-label='Passwort anzeigen' title='Passwort anzeigen'></button></div>"
       "</div>"
       "<div class='sec pad'><div class='sec-h'>2. Haltestelle (optional)</div>"
       "<div id='selected-stops' style='margin-bottom:10px;'></div>"
       "<input type='search' id='stop-q' placeholder='Haltestelle oder Linie suchen (z.B. Karlsplatz, 49)...' autocomplete='off'>"
       "<div id='stop-res' class='res-box'></div>"
       "<input type='hidden' name='rbl' id='rbl-hidden' value='" + HtmlEscape(cfg.GetLinesRblAsString()) + "'>"
       "</div>"
       "<button type='submit' class='btn-pri'>Verbinden</button>"
       "</form>"
       "<script>"
       "let stopsDb=null,stopsMap=new Map(),selectedRbls=[];"
       "const EYE_SHOW='<svg width=\"18\" height=\"18\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"><path d=\"M1 12s4-7 11-7 11 7 11 7-4 7-11 7S1 12 1 12z\"/><circle cx=\"12\" cy=\"12\" r=\"3\"/></svg>';"
       "const EYE_HIDE='<svg width=\"18\" height=\"18\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"><path d=\"M17.94 17.94A10.94 10.94 0 0 1 12 19c-7 0-11-7-11-7a21.8 21.8 0 0 1 5.06-5.94\"/><path d=\"M9.9 4.24A10.94 10.94 0 0 1 12 5c7 0 11 7 11 7a21.8 21.8 0 0 1-3.17 4.49\"/><line x1=\"1\" y1=\"1\" x2=\"23\" y2=\"23\"/></svg>';"
       "document.querySelectorAll('.pw-eye').forEach(b=>b.innerHTML=EYE_SHOW);"
       "function togglePw(btn){const inp=btn.previousElementSibling;const show=inp.type==='password';inp.type=show?'text':'password';btn.innerHTML=show?EYE_HIDE:EYE_SHOW;}"
       "function makeBadge(l){"
       " const b=document.createElement('span');b.className='badge';b.textContent=l;"
       " const u=l.trim().toUpperCase();"
       " const m={U1:'#e3000f',U2:'#a862a4',U3:'#ef7c00',U4:'#00963f',U5:'#008f95',U6:'#9d6830',LB:'#005ca9',WLB:'#005ca9'};"
       " if(m[u]){b.style.background=m[u];}"
       " else if(/^N\\d/.test(u)){b.style.background='#0f265c';b.style.color='#ffd43b';}"
       " else if(/[AB]R?$/.test(u)){b.style.background='#1b5e9e';}"
       " else{b.style.background='#c8102e';}"
       " return b;"
       "}"
       "function norm(s){return(s||'').toLowerCase().replace(/\\u00e4/g,'a').replace(/\\u00f6/g,'o').replace(/\\u00fc/g,'u').replace(/\\u00df/g,'ss');}"
       "function parseRbls(str){return(str||'').split(/[,;]+/).map(s=>s.trim()).filter(Boolean);}"
       "function syncRbl(){document.getElementById('rbl-hidden').value=selectedRbls.join(', ');}"
       "function renderSelected(){"
       " const box=document.getElementById('selected-stops');"
       " if(!selectedRbls.length){box.innerHTML='<div class=\"muted\">Kannst du auch sp\\u00e4ter einstellen.</div>';return;}"
       " box.innerHTML='';"
       " selectedRbls.forEach((tok,idx)=>{"
       "  const p=(tok||'').split(':');"
       "  const rec=stopsMap.get((p[0]||'')+':'+(p[1]||''))||stopsMap.get(p[0]||'');"
       "  const row=document.createElement('div');row.className='stop-item';"
       "  const info=document.createElement('div');"
       "  if(rec){"
       "   const top=document.createElement('div');top.className='stop-meta';top.style.marginTop='0';"
       "   top.appendChild(makeBadge(rec[2]));"
       "   const nm=document.createElement('span');nm.className='stop-name';nm.style.color='var(--ink)';nm.textContent=rec[1];top.appendChild(nm);"
       "   info.appendChild(top);"
       "   if(rec[3]){const dir=document.createElement('div');dir.className='stop-meta';dir.textContent='\\u2192 '+rec[3];info.appendChild(dir);}"
       "  }else{const nm=document.createElement('div');nm.className='stop-name';nm.textContent=tok;info.appendChild(nm);}"
       "  const rm=document.createElement('button');rm.type='button';rm.className='rm';rm.innerHTML='&times;';"
       "  rm.onclick=()=>{selectedRbls.splice(idx,1);syncRbl();renderSelected();};"
       "  row.appendChild(info);row.appendChild(rm);box.appendChild(row);"
       " });"
       "}"
       "async function loadStops(){"
       " selectedRbls=parseRbls(document.getElementById('rbl-hidden').value);renderSelected();"
       " try{const r=await fetch('/api/stops.json?v=2');stopsDb=await r.json();"
       "  stopsDb.forEach(rec=>{rec._s=norm(rec[1]+' '+rec[2]+' '+rec[3]+' '+rec[0]);stopsMap.set(rec[0]+':'+rec[2],rec);if(!stopsMap.has(String(rec[0])))stopsMap.set(String(rec[0]),rec);});"
       "  renderSelected();"
       " }catch(e){}"
       "}"
       "document.getElementById('stop-q').addEventListener('input',function(){"
       " const q=norm(this.value).trim(),res=document.getElementById('stop-res');"
       " if(!q||!stopsDb){res.style.display='none';res.innerHTML='';return;}"
       " const toks=q.split(/\\s+/),hits=[];"
       " for(let i=0;i<stopsDb.length;i++){"
       "  const rec=stopsDb[i];let ok=true;"
       "  for(let t of toks){if(rec._s.indexOf(t)===-1){ok=false;break;}}"
       "  if(ok){let sc=0;if(norm(rec[1]).startsWith(toks[0]))sc+=10;if(toks.includes(norm(rec[2])))sc+=12;hits.push([sc,rec]);}"
       " }"
       " hits.sort((a,b)=>b[0]-a[0]);const top=hits.slice(0,15);res.innerHTML='';"
       " if(!top.length){res.innerHTML='<div class=\"res-item muted\">Keine Linie gefunden</div>';res.style.display='block';return;}"
       " top.forEach(([,rec])=>{"
       "  const el=document.createElement('div');el.className='res-item';"
       "  const topRow=document.createElement('div');topRow.className='stop-meta';topRow.style.marginTop='0';"
       "  topRow.appendChild(makeBadge(rec[2]));"
       "  const nm=document.createElement('span');nm.className='stop-name';nm.style.color='var(--ink)';nm.textContent=rec[1];topRow.appendChild(nm);"
       "  el.appendChild(topRow);"
       "  if(rec[3]){const dir=document.createElement('div');dir.className='stop-meta';dir.textContent='\\u2192 '+rec[3];el.appendChild(dir);}"
       "  el.onclick=()=>{if(selectedRbls.length>=4)return;const id=rec[0]+':'+rec[2];if(!selectedRbls.includes(id))selectedRbls.push(id);syncRbl();renderSelected();document.getElementById('stop-q').value='';res.style.display='none';};"
       "  res.appendChild(el);"
       " });"
       " res.style.display='block';"
       "});"
       "async function scanWifi(){"
       " const btn=document.getElementById('btn-scan'),box=document.getElementById('net-list');"
       " btn.disabled=true;btn.textContent='Suche...';box.innerHTML='';"
       " try{"
       "  const r=await fetch('/api/scan');const nets=await r.json();"
       "  if(!nets.length){box.innerHTML='<div class=\"muted\" style=\"margin-top:8px;\">Keine 2,4 GHz Netze gefunden.</div>';}"
       "  nets.forEach(n=>{"
       "   const el=document.createElement('div');el.className='net-item';"
       "   const l=document.createElement('span');l.textContent=n.ssid+(n.enc?'':' (offen)');"
       "   const q=n.rssi>-55?'Stark':(n.rssi>-68?'Gut':(n.rssi>-78?'Mittel':'Schwach'));"
       "   const rt=document.createElement('span');rt.className='muted';rt.textContent=q;"
       "   el.appendChild(l);el.appendChild(rt);"
       "   el.onclick=()=>{document.getElementById('ssid').value=n.ssid;const p=document.getElementById('pass');p.value='';p.focus();};"
       "   box.appendChild(el);"
       "  });"
       " }catch(e){box.innerHTML='<div class=\"muted\" style=\"margin-top:8px;\">Scan fehlgeschlagen.</div>';}"
       " btn.disabled=false;btn.textContent='Erneut suchen';"
       "}"
       "loadStops();scanWifi();"
       "</script></body></html>";
  return h;
}

void RestartMdns() {
  String host = GetHostname();
  MDNS.end();
  if (MDNS.begin(host.c_str())) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("mDNS ready: http://" + host + ".local/");
  }
}

bool ReconnectSavedWifi(int timeout_ms = 12000) {
  String saved_ssid, saved_pass;
  if (!LoadSavedWifi(saved_ssid, saved_pass)) return false;

  Serial.println("Reconnecting Wi-Fi cleanly: " + saved_ssid);
  WiFi.disconnect(false);
  vTaskDelay(pdMS_TO_TICKS(400));
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(GetHostname().c_str());
  WiFi.begin(saved_ssid.c_str(), saved_pass.c_str());

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && (int)(millis() - start) < timeout_ms) {
    if (g_ota_in_progress) return false;
    vTaskDelay(pdMS_TO_TICKS(250));
  }
  if (WiFi.status() == WL_CONNECTED) {
    g_need_mdns_restart = true;
    Serial.print("Wi-Fi reconnected, IP: ");
    Serial.println(WiFi.localIP());
    return true;
  }
  return false;
}

void StartSettingsServer() {
  RestartMdns();
  Serial.print("Settings: http://");
  Serial.println(WiFi.localIP());

  settingsServer.on("/", HTTP_GET, []() {
    settingsServer.send(200, "text/html", BuildSettingsPage());
  });

  settingsServer.on("/touch", HTTP_GET, []() {
    settingsServer.send(200, "text/html", BuildTouchLabPage());
  });

  settingsServer.on("/update", HTTP_GET, []() {
    settingsServer.send(200, "text/html", BuildOtaPage());
  });

  // Embedded gzipped Vienna stop database (4,374 realtime stops, streamed from flash)
  settingsServer.on("/api/stops.json", HTTP_GET, []() {
    settingsServer.sendHeader("Content-Encoding", "gzip");
    settingsServer.sendHeader("Cache-Control", "public, max-age=3600");
    settingsServer.send_P(200, "application/json", (const char*)kStopsJsonGz, kStopsJsonGzLen);
  });

  // Live departures JSON (mirrors what's currently on the TFT, zero extra API calls)
  settingsServer.on("/api/departures", HTTP_GET, []() {
    String out = "{\"rows\":[]}";
    if (dataMutex && xSemaphoreTake(dataMutex, pdMS_TO_TICKS(150)) == pdTRUE) {
      if (pTraficManager) out = pTraficManager->toDeparturesJson();
      xSemaphoreGive(dataMutex);
    }
    settingsServer.send(200, "application/json", out);
  });

  // Pixel-exact RLE-compressed 320x170 BGR565 framebuffer mirror from PSRAM
  settingsServer.on("/api/screen", HTTP_GET, []() {
    if (!g_shadow_fb || g_display_is_asleep || ComputeTargetBrightness() == 0) {
      settingsServer.send(204, "text/plain", "");
      return;
    }
    const size_t fb_bytes = (size_t)kFbW * (size_t)kFbH * sizeof(uint16_t);
    uint16_t* snap = (uint16_t*)ps_malloc(fb_bytes);
    uint8_t* rle = (uint8_t*)ps_malloc((size_t)kFbW * (size_t)kFbH * 3);
    if (!snap || !rle) {
      if (snap) free(snap);
      if (rle) free(rle);
      settingsServer.send(503, "text/plain", "");
      return;
    }
    bool copied = false;
    if (dataMutex && xSemaphoreTake(dataMutex, pdMS_TO_TICKS(150)) == pdTRUE) {
      memcpy(snap, g_shadow_fb, fb_bytes);
      copied = true;
      xSemaphoreGive(dataMutex);
    }
    if (!copied) {
      free(rle);
      free(snap);
      settingsServer.send(503, "text/plain", "");
      return;
    }
    size_t rle_len = 0;
    const int total = kFbW * kFbH;
    int i = 0;
    while (i < total) {
      uint16_t v = snap[i];
      uint8_t run = 1;
      while (run < 255 && (i + run) < total && snap[i + run] == v) run++;
      rle[rle_len++] = run;
      rle[rle_len++] = (uint8_t)(v & 0xFF);
      rle[rle_len++] = (uint8_t)(v >> 8);
      i += run;
    }
    settingsServer.sendHeader("Cache-Control", "no-store");
    settingsServer.send_P(200, "application/octet-stream", (const char*)rle, rle_len);
    free(rle);
    free(snap);
  });

  // Live status JSON
  settingsServer.on("/api/status", HTTP_GET, []() {
    StaticJsonDocument<512> doc;
    bool disp_on = (ComputeTargetBrightness() > 0);
    bool in_night = IsInNightWindow();
    doc["display_on"] = disp_on;
    doc["brightness"] = (int)g_live_brightness;
    doc["target_brightness"] = (int)ComputeTargetBrightness();
    doc["in_night"] = in_night;
    doc["manual_off"] = (bool)g_manual_off;
    doc["time"] = GetFormattedTime();
    doc["rssi"] = WiFi.RSSI();
    doc["ip"] = WiFi.localIP().toString();
    doc["hostname"] = GetHostname();
    doc["heap"] = ESP.getFreeHeap();
    doc["max_alloc"] = ESP.getMaxAllocHeap();
    doc["psram_free"] = ESP.getFreePsram();
    doc["uptime_s"] = millis() / 1000;

    String state_txt = disp_on ? "An" : "Aus";
    if (g_manual_off) state_txt = "Manuell ausgeschaltet";
    else if (in_night && disp_on) state_txt = "Nachtmodus (voruebergehend aktiv / gedimmt)";
    else if (in_night && !disp_on) state_txt = "Nachtmodus (schlaeft)";
    doc["state_text"] = state_txt;

    String out;
    serializeJson(doc, out);
    settingsServer.send(200, "application/json", out);
  });

  // Instant display toggle (no reboot)
  settingsServer.on("/api/display", HTTP_POST, []() {
    if (settingsServer.hasArg("state")) {
      String st = settingsServer.arg("state");
      if (st == "off" || st == "0") g_manual_off = true;
      else WakeDisplayIfNight();
    } else {
      ToggleDisplayFromInput();
    }
    settingsServer.send(200, "application/json",
                        String("{\"display_on\":") + (ComputeTargetBrightness() > 0 ? "true}" : "false}"));
  });

  // Live brightness slider (no reboot)
  settingsServer.on("/api/brightness", HTTP_POST, []() {
    if (settingsServer.hasArg("v")) {
      int v = constrain(settingsServer.arg("v").toInt(), 5, 100);
      g_live_brightness = static_cast<uint8_t>(v);
      g_manual_bright_override = true;
      g_manual_off = false;
    }
    settingsServer.send(200, "application/json",
                        "{\"brightness\":" + String(g_live_brightness) + "}");
  });

  // Clickable Wi-Fi 2.4 GHz network scanner
  settingsServer.on("/api/scan", HTTP_GET, []() {
    settingsServer.send(200, "application/json", BuildWifiScanJson());
  });

  // Live Wiener Linien stopId probe (eternal fallback for brand-new stops/lines not in stops_data.h)
  settingsServer.on("/api/probe", HTTP_GET, []() {
    int sid = settingsServer.arg("stopId").toInt();
    if (sid <= 0 || sid >= 999999 || WiFi.status() != WL_CONNECTED) {
      settingsServer.send(400, "application/json", "[]");
      return;
    }

    HTTPClient http;
    http.useHTTP10(true);
    http.setConnectTimeout(5000);
    http.setTimeout(7000);
    http.setReuse(false);
    http.setUserAgent("WienerLinienMonitor-ESP32/1.0");
    String url = "https://www.wienerlinien.at/ogd_realtime/monitor?stopId=" + String(sid);
    http.begin(url);
    int code = http.GET();
    if (code != HTTP_CODE_OK) {
      http.end();
      settingsServer.send(200, "application/json", "[]");
      return;
    }

    StaticJsonDocument<512> filter;
    filter["data"]["monitors"][0]["locationStop"]["properties"]["title"] = true;
    filter["data"]["monitors"][0]["locationStop"]["properties"]["attributes"]["rbl"] = true;
    filter["data"]["monitors"][0]["lines"][0]["name"] = true;
    filter["data"]["monitors"][0]["lines"][0]["towards"] = true;

    PsramJsonDocument root(16384);
    DeserializationError err = deserializeJson(
      root, http.getStream(), DeserializationOption::Filter(filter), DeserializationOption::NestingLimit(32));
    http.end();

    if (err) {
      settingsServer.send(200, "application/json", "[]");
      return;
    }

    StaticJsonDocument<2048> out_doc;
    JsonArray arr = out_doc.to<JsonArray>();
    std::vector<String> seen;

    for (const auto& m : root["data"]["monitors"].as<JsonArray>()) {
      int rbl = m["locationStop"]["properties"]["attributes"]["rbl"] | sid;
      String title = m["locationStop"]["properties"]["title"] | "";
      title.trim();
      for (const auto& l : m["lines"].as<JsonArray>()) {
        String lname = l["name"] | "";
        lname.trim();
        if (lname.isEmpty()) continue;
        String key = String(rbl) + ":" + lname;
        if (std::find(seen.begin(), seen.end(), key) != seen.end()) continue;
        seen.push_back(key);

        String tw = FixJsonMistake(l["towards"] | "");
        tw.replace(WL_UBAHN_UTF8, "U");
        JsonArray tup = arr.createNestedArray();
        tup.add(rbl);
        tup.add(title.isEmpty() ? ("Stop " + String(rbl)) : title);
        tup.add(lname);
        tup.add(tw);
      }
    }

    String out;
    serializeJson(out_doc, out);
    settingsServer.send(200, "application/json", out);
  });

  // Live Touch Lab diagnostics JSON
  settingsServer.on("/api/touch", HTTP_GET, []() {
    g_last_touch_lab_ms = millis();
    StaticJsonDocument<1536> doc;
    if (xSemaphoreTake(touchMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      doc["has_cst816s"] = g_touch.has_cst816s;
      doc["combined_delta"] = g_touch.combined_delta;
      doc["combined_peak"] = g_touch.combined_peak;
      doc["triggers"] = g_touch.trigger_count;
      doc["cst_triggers"] = g_touch.cst_trigger_count;
      doc["mode"] = g_touch.active_mode;
      doc["threshold"] = g_touch.active_threshold;
      doc["cycles"] = g_touch.active_cycles;
      doc["display_on"] = (ComputeTargetBrightness() > 0);
      JsonArray pins = doc.createNestedArray("pins");
      for (int i = 0; i < kTouchPinCount; ++i) {
        JsonObject p = pins.createNestedObject();
        p["pin"] = kTouchPins[i];
        p["raw"] = g_touch.raw[i];
        p["base"] = (uint32_t)g_touch.baseline[i];
        p["delta"] = g_touch.delta[i];
        p["peak"] = g_touch.peak[i];
      }
      xSemaphoreGive(touchMutex);
    }
    String out;
    serializeJson(doc, out);
    settingsServer.send(200, "application/json", out);
  });

  settingsServer.on("/api/touch_reset", HTTP_POST, []() {
    if (xSemaphoreTake(touchMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      g_touch.recalibrate_requested = true;
      xSemaphoreGive(touchMutex);
    }
    settingsServer.send(200, "application/json", "{\"ok\":true}");
  });

  settingsServer.on("/api/touch_config", HTTP_POST, []() {
    Config cfg = global_settings.GetConfig();
    if (settingsServer.hasArg("mode")) cfg.SetTouchMode(settingsServer.arg("mode"));
    if (settingsServer.hasArg("thr")) cfg.SetTouchThreshold(settingsServer.arg("thr").toInt());
    if (settingsServer.hasArg("cyc")) cfg.SetTouchCycles(settingsServer.arg("cyc").toInt());

    if (xSemaphoreTake(touchMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      g_touch.active_mode = cfg.GetTouchMode();
      g_touch.active_threshold = cfg.GetTouchThreshold();
      if (g_touch.active_cycles != cfg.GetTouchCycles()) {
        g_touch.active_cycles = cfg.GetTouchCycles();
        g_touch.cycles_dirty = true;
        g_touch.recalibrate_requested = true;
      }
      xSemaphoreGive(touchMutex);
    }
    if (settingsServer.arg("save") == "1") {
      if (dataMutex && xSemaphoreTake(dataMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        global_settings.SetConfig(cfg);
        xSemaphoreGive(dataMutex);
      } else {
        global_settings.SetConfig(cfg);
      }
    }
    settingsServer.send(200, "application/json", "{\"ok\":true}");
  });

  // Save settings live (reboots ONLY when Wi-Fi credentials actually changed)
  settingsServer.on("/save", HTTP_POST, []() {
    Config old_config;
    if (dataMutex && xSemaphoreTake(dataMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
      old_config = global_settings.GetConfig();
      xSemaphoreGive(dataMutex);
    } else {
      old_config = global_settings.GetConfig();
    }
    Config new_config = old_config;
    new_config.SetLinesRBL(settingsServer.arg("rbl"));
    new_config.SetLinesCount(settingsServer.arg("count"));
    new_config.SetLinesFilter(settingsServer.arg("filter"));
    new_config.SetTextColor(settingsServer.arg("text_color"));
    new_config.SetHostname(settingsServer.arg("hostname"));
    new_config.SetRotation(settingsServer.arg("rotation").toInt());
    new_config.SetBrightness(settingsServer.arg("brightness").toInt());
    new_config.SetNightEnabled(settingsServer.hasArg("night_enabled"));
    new_config.SetNightStart(settingsServer.arg("night_start"));
    new_config.SetNightEnd(settingsServer.arg("night_end"));
    new_config.SetNightBrightness(settingsServer.arg("night_brightness").toInt());
    new_config.SetNightWakeMin(settingsServer.arg("night_wake_min").toInt());
    new_config.SetSunsetDimEnabled(settingsServer.hasArg("sunset_dim_enabled"));
    if (settingsServer.hasArg("sunset_brightness")) new_config.SetSunsetBrightness(settingsServer.arg("sunset_brightness").toInt());
    if (settingsServer.hasArg("font_style")) new_config.SetFontStyle(settingsServer.arg("font_style"));
    new_config.SetWeatherEnabled(settingsServer.hasArg("weather_enabled"));
    new_config.SetWeatherDivider(settingsServer.hasArg("weather_divider"));
    if (settingsServer.hasArg("weather_lat") && settingsServer.hasArg("weather_lon")) {
      new_config.SetWeatherCoords(settingsServer.arg("weather_lat").toFloat(),
                                  settingsServer.arg("weather_lon").toFloat(),
                                  settingsServer.arg("weather_label"));
    }
    new_config.SetUbahnBadge(settingsServer.hasArg("ubahn_badge"));
    if (settingsServer.hasArg("touch_mode")) new_config.SetTouchMode(settingsServer.arg("touch_mode"));
    if (settingsServer.hasArg("touch_threshold")) new_config.SetTouchThreshold(settingsServer.arg("touch_threshold").toInt());
    if (settingsServer.hasArg("touch_cycles")) new_config.SetTouchCycles(settingsServer.arg("touch_cycles").toInt());

    // Apply live display, brightness, touch & mDNS changes under dataMutex to prevent cross-core races
    if (dataMutex && xSemaphoreTake(dataMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
      global_settings.SetConfig(new_config);
      xSemaphoreGive(dataMutex);
    } else {
      global_settings.SetConfig(new_config);
    }

    g_text_color = HexToColor565(new_config.GetTextColorAsString());
    g_live_brightness = static_cast<uint8_t>(new_config.GetBrightness());
    g_manual_bright_override = false;

    if (touchMutex && xSemaphoreTake(touchMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      g_touch.active_mode = new_config.GetTouchMode();
      g_touch.active_threshold = new_config.GetTouchThreshold();
      if (g_touch.active_cycles != new_config.GetTouchCycles()) {
        g_touch.active_cycles = new_config.GetTouchCycles();
        g_touch.cycles_dirty = true;
        g_touch.recalibrate_requested = true;
      }
      xSemaphoreGive(touchMutex);
    }

    if (old_config.GetHostnameRaw() != new_config.GetHostnameRaw()) {
      MDNS.end();
      String new_host = GetHostname();
      if (MDNS.begin(new_host.c_str())) {
        MDNS.addService("http", "tcp", 80);
      }
    }

    bool rbl_or_filter_changed =
      (old_config.GetLinesRblAsString() != new_config.GetLinesRblAsString())
      || (old_config.GetLinesFilterAsString() != new_config.GetLinesFilterAsString())
      || (old_config.GetLinesCountAsInt() != new_config.GetLinesCountAsInt());

    bool visual_changed =
      (old_config.GetLinesCountAsInt() != new_config.GetLinesCountAsInt())
      || (old_config.GetRotation() != new_config.GetRotation())
      || (old_config.GetTextColorAsString() != new_config.GetTextColorAsString())
      || (old_config.GetFontStyle() != new_config.GetFontStyle())
      || (old_config.GetWeatherEnabled() != new_config.GetWeatherEnabled())
      || (old_config.GetWeatherDivider() != new_config.GetWeatherDivider())
      || (old_config.GetUbahnBadge() != new_config.GetUbahnBadge());

    if (dataMutex && xSemaphoreTake(dataMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      if (visual_changed) {
        g_apply_display_config = true;
      }
      bool weather_loc_changed =
        (fabsf(old_config.GetWeatherLat() - new_config.GetWeatherLat()) > 0.0005f)
        || (fabsf(old_config.GetWeatherLon() - new_config.GetWeatherLon()) > 0.0005f);
      if (new_config.GetWeatherEnabled() && (!g_weather.valid || weather_loc_changed)) {
        g_force_weather_fetch = true;
        g_force_immediate_fetch = true;
      }
      if (rbl_or_filter_changed) {
        if (pTraficManager) pTraficManager->clearDepartures();
        g_status_message = new_config.GetLinesRblAsString().isEmpty()
          ? "Keine Haltestelle"
          : "Lade Abfahrten...";
        g_force_immediate_fetch = true;
      }
      xSemaphoreGive(dataMutex);
    }

    String ssid = settingsServer.arg("ssid");
    ssid.trim();
    String pass = settingsServer.arg("pass");
    bool wifi_changed = ssid.length() > 0 && (ssid != WiFi.SSID() || pass.length() > 0);
    if (wifi_changed) {
      String cur_ssid, cur_pass;
      LoadSavedWifi(cur_ssid, cur_pass);
      SaveWifiCredentials(ssid, pass.length() > 0 ? pass : cur_pass);
      settingsServer.send(200, "application/json",
                          "{\"ok\":true,\"reboot\":true,\"hostname\":\"" + GetHostname() + "\"}");
      delay(800);
      ESP.restart();
      return;
    }

    settingsServer.send(200, "application/json",
                        "{\"ok\":true,\"reboot\":false,\"hostname\":\"" + GetHostname() + "\"}");
  });

  // Reset Wi-Fi -> AP setup portal
  settingsServer.on("/wifi_reset", HTTP_POST, []() {
    settingsServer.send(200, "text/html",
      "<!DOCTYPE html><html><head><meta charset='utf-8'>"
      "<style>body{font-family:-apple-system,sans-serif;background:#f6f6f4;color:#18181b;text-align:center;margin-top:4em;}</style></head>"
      "<body><p>WLAN gel&ouml;scht. Setup-Modus startet&hellip;</p></body></html>");
    delay(800);
    ClearWifiCredentials();
    ESP.restart();
  });

  // Web OTA upload handler (works from browser AND `make ota`)
  settingsServer.on(
    "/update", HTTP_POST,
    []() {
      bool ok = !Update.hasError();
      g_ota_in_progress = false;
      settingsServer.sendHeader("Connection", "close");
      settingsServer.send(ok ? 200 : 500, "text/plain", ok ? "OK - Rebooting" : "OTA Failed");
      if (ok) {
        delay(600);
        ESP.restart();
      }
    },
    []() {
      HTTPUpload& upload = settingsServer.upload();
      if (upload.status == UPLOAD_FILE_START) {
        Serial.printf("OTA Start: %s\n", upload.filename.c_str());
        g_ota_in_progress = true;
        g_ota_progress_pct = 0;
        g_manual_off = false;
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
          Update.printError(Serial);
        }
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
          Update.printError(Serial);
        }
        if (upload.totalSize > 0) {
          g_ota_progress_pct = min(99, (int)((upload.totalSize / 1024) % 100));
        }
      } else if (upload.status == UPLOAD_FILE_END) {
        if (Update.end(true)) {
          g_ota_progress_pct = 100;
          Serial.printf("OTA Success: %u bytes\n", upload.totalSize);
        } else {
          Update.printError(Serial);
          g_ota_in_progress = false;
        }
      } else if (upload.status == UPLOAD_FILE_ABORTED) {
        Update.end();
        g_ota_in_progress = false;
        Serial.println("OTA Aborted");
      }
    });

  settingsServer.begin();
}


//////////////////////////// Startup & Captive Portal ////////////////////////////

void WiFiManagerTask(bool force_portal) {
  String saved_ssid, saved_pass;
  bool has_saved = !force_portal && LoadSavedWifi(saved_ssid, saved_pass);

  if (has_saved) {
    tft.fillScreen(TFT_BG);
    tft.setTextColor(TFT_TEXT, TFT_BG);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("Verbinde WLAN...", tft.width() / 2, tft.height() / 2 - 12, 4);
    tft.drawString(saved_ssid, tft.width() / 2, tft.height() / 2 + 18, 2);
    tft.setTextDatum(TL_DATUM);

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.setHostname(GetHostname().c_str());
    WiFi.begin(saved_ssid.c_str(), saved_pass.c_str());

    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
      delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
      tft.fillScreen(TFT_BG);
      return;
    }
    Serial.println("Saved Wi-Fi unreachable, opening AP setup portal...");
  }

  // Start clean unified AP setup portal (WIFI_AP_STA so /api/scan works live)
  SetBacklightPercent(max((int)g_live_brightness, 40));
  String apSsid = StringDatabase::GetWiFissid();
  String apPass = StringDatabase::GetWiFiPassword();

  WiFi.disconnect(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(apSsid.c_str(), apPass.c_str());
  delay(200);
  IPAddress apIP = WiFi.softAPIP();

  tft.fillScreen(TFT_BG);
  tft.setTextSize(1);
  tft.setTextColor(TFT_TEXT, TFT_BG);
  tft.drawString("WLAN Setup", 10, 10, 4);
  tft.drawString("WLAN: " + apSsid, 10, 46, 4);
  tft.drawString("Pass: " + apPass, 10, 78, 4);
  tft.drawString("http://" + apIP.toString(), 10, 120, 4);

  DNSServer dnsServer;
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", apIP);

  WebServer apServer(80);
  unsigned long last_activity_ms = millis();

  auto sendCaptiveRedirect = [&]() {
    last_activity_ms = millis();
    apServer.sendHeader("Location", "http://" + apIP.toString() + "/", true);
    apServer.send(302, "text/plain", "");
  };

  apServer.on("/", HTTP_GET, [&]() {
    last_activity_ms = millis();
    apServer.send(200, "text/html", BuildApSetupPage());
  });

  apServer.on("/api/scan", HTTP_GET, [&]() {
    last_activity_ms = millis();
    apServer.send(200, "application/json", BuildWifiScanJson());
  });

  apServer.on("/api/stops.json", HTTP_GET, [&]() {
    last_activity_ms = millis();
    apServer.sendHeader("Content-Encoding", "gzip");
    apServer.sendHeader("Cache-Control", "public, max-age=86400");
    apServer.send_P(200, "application/json", (const char*)kStopsJsonGz, kStopsJsonGzLen);
  });

  apServer.on("/ap_save", HTTP_POST, [&]() {
    last_activity_ms = millis();
    String ssid = apServer.arg("ssid");
    ssid.trim();
    String pass = apServer.arg("pass");
    String rbl = apServer.arg("rbl");
    rbl.trim();

    if (ssid.isEmpty()) {
      apServer.send(400, "text/plain", "SSID fehlt");
      return;
    }

    SaveWifiCredentials(ssid, pass);

    if (rbl.length() > 0) {
      Config cfg = global_settings.GetConfig();
      cfg.SetLinesRBL(rbl);
      global_settings.SetConfig(cfg);
    }

    apServer.send(200, "text/html",
      "<!DOCTYPE html><html><head><meta charset='utf-8'>"
      "<style>body{font-family:-apple-system,sans-serif;background:#f6f6f4;color:#18181b;text-align:center;margin-top:4em;padding:0 16px;}</style></head>"
      "<body><p><b>Gespeichert.</b></p><p>Monitor verbindet sich jetzt mit <b>"
      + HtmlEscape(ssid) + "</b>. Die Adresse erscheint gleich am Display.</p></body></html>");
    delay(1200);
    ESP.restart();
  });

  // Captive portal probe endpoints for Android, iOS, macOS, Windows & GNOME Linux
  apServer.on("/generate_204", HTTP_GET, sendCaptiveRedirect);
  apServer.on("/gen_204", HTTP_GET, sendCaptiveRedirect);
  apServer.on("/hotspot-detect.html", HTTP_GET, sendCaptiveRedirect);
  apServer.on("/library/test/success.html", HTTP_GET, sendCaptiveRedirect);
  apServer.on("/connecttest.txt", HTTP_GET, sendCaptiveRedirect);
  apServer.on("/ncsi.txt", HTTP_GET, sendCaptiveRedirect);
  apServer.on("/check_network_status.txt", HTTP_GET, sendCaptiveRedirect);
  apServer.on("/canonical.html", HTTP_GET, sendCaptiveRedirect);
  apServer.onNotFound(sendCaptiveRedirect);

  apServer.begin();
  Serial.println("AP setup portal ready at http://" + apIP.toString());

  unsigned long last_retry_ms = millis();
  while (true) {
    dnsServer.processNextRequest();
    apServer.handleClient();

    // If a saved Wi-Fi exists and nobody is connected to the AP, silently retry
    // every 20s and seamlessly exit AP mode the moment the saved Wi-Fi returns!
    if (has_saved) {
      if (WiFi.status() == WL_CONNECTED) {
        Serial.println("Saved Wi-Fi reconnected from AP mode!");
        apServer.stop();
        dnsServer.stop();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        WiFi.setAutoReconnect(true);
        tft.fillScreen(TFT_BG);
        return;
      }
      if (WiFi.softAPgetStationNum() == 0 && (millis() - last_retry_ms >= 20000UL)) {
        last_retry_ms = millis();
        Serial.println("Retrying saved Wi-Fi in background...");
        WiFi.setHostname(GetHostname().c_str());
        WiFi.begin(saved_ssid.c_str(), saved_pass.c_str());
      }
    }
    delay(5);
  }
}

void ShowStartupInfoScreen(bool show_countdown) {
  String ip = WiFi.localIP().toString();
  bool has_config = global_settings.GetConfig().GetLinesRblAsString().length() > 0;
  if (!has_config) show_countdown = true;
  if (!show_countdown) return;

  tft.fillScreen(TFT_BG);
  tft.setTextSize(1);
  tft.setTextColor(TFT_TEXT, TFT_BG);
  tft.setTextPadding(tft.width());
  tft.drawString(has_config ? "Einstellungen:" : "Noch keine Config!", 6, 6, 4);
  tft.drawString(GetHostname() + ".local", 6, 40, 4);
  tft.drawString("IP: " + ip, 6, 76, 2);

  if (!has_config) {
    tft.drawString("Im Browser oeffnen und", 6, 108, 2);
    tft.drawString("Haltestelle auswaehlen.", 6, 128, 2);
    while (global_settings.GetConfig().GetLinesRblAsString().isEmpty()) {
      vTaskDelay(pdMS_TO_TICKS(250));
    }
    tft.setTextPadding(0);
    tft.fillScreen(TFT_BG);
    return;
  }

  for (int i = 8; i > 0; i--) {
    tft.drawString("Start in " + String(i) + " s", 6, 120, 4);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  tft.setTextPadding(0);
  tft.fillScreen(TFT_BG);
}


//////////////////////////// FreeRTOS Tasks ////////////////////////////

void WebServerTask(void* pvParameters) {
  while (true) {
    if (g_need_mdns_restart && WiFi.status() == WL_CONNECTED && !g_ota_in_progress) {
      g_need_mdns_restart = false;
      RestartMdns();
    }
    settingsServer.handleClient();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void UpdateDataTask(void* pvParameters) {
  esp_task_wdt_add(NULL);
  const int delay_planned_ms = global_settings.ms_task_delay_data_update;
  int consecutive_errors = 0;
  int consecutive_net_errors = 0;
  unsigned long last_sleep_wifi_check_ms = 0;
  unsigned long last_weather_fetch_ms = 0;
  bool weather_ever_tried = false;

  while (true) {
    esp_task_wdt_reset();

    if (g_ota_in_progress) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    // Pause API polling while display is sleeping at night / manually off,
    // keep Wi-Fi alive, and perform a silent daily refresh reboot after 20h+ uptime while asleep.
    if (g_display_is_asleep && !g_force_immediate_fetch) {
      if (millis() > 20UL * 3600UL * 1000UL && IsInNightWindow()) {
        Serial.println("Scheduled silent nightly refresh reboot...");
        vTaskDelay(pdMS_TO_TICKS(200));
        ESP.restart();
      }
      if (WiFi.status() != WL_CONNECTED && (millis() - last_sleep_wifi_check_ms >= 60000UL)) {
        last_sleep_wifi_check_ms = millis();
        ReconnectSavedWifi(8000);
        esp_task_wdt_reset();
      }
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    g_force_immediate_fetch = false;

    // Self-heal if internal DRAM ever becomes severely fragmented
    if (ESP.getMaxAllocHeap() < 52000 && !g_ota_in_progress) {
      Serial.printf("Low contiguous heap (%u B) -> silent soft reboot...\n", ESP.getMaxAllocHeap());
      vTaskDelay(pdMS_TO_TICKS(200));
      ESP.restart();
    }

    unsigned long t_start = millis();

    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi disconnected, reconnecting...");
      consecutive_errors = 0;
      consecutive_net_errors = 0;
      if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
        g_status_message = "WLAN getrennt...";
        pTraficManager->clearDepartures();
        xSemaphoreGive(dataMutex);
      }
      bool ok = ReconnectSavedWifi(12000);
      esp_task_wdt_reset();
      if (!ok) {
        vTaskDelay(pdMS_TO_TICKS(5000));
      }
      continue;
    }

    String rbl_csv, filter_csv;
    bool weather_on = false;
    bool weather_valid = false;
    float weather_lat = 48.1912f, weather_lon = 16.4015f;
    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      const Config& cfg = global_settings.GetConfig();
      rbl_csv = cfg.GetLinesRblAsString();
      filter_csv = cfg.GetLinesFilterAsString();
      weather_on = cfg.GetWeatherEnabled();
      weather_lat = cfg.GetWeatherLat();
      weather_lon = cfg.GetWeatherLon();
      weather_valid = g_weather.valid;
      xSemaphoreGive(dataMutex);
    }

    // Gently refresh Vienna weather every 15 minutes when weather footer is enabled
    unsigned long weather_interval = weather_valid ? 900000UL : 60000UL;
    if (weather_on && (g_force_weather_fetch || !weather_ever_tried || (millis() - last_weather_fetch_ms >= weather_interval))) {
      g_force_weather_fetch = false;
      weather_ever_tried = true;
      last_weather_fetch_ms = millis();
      WeatherState ws;
      if (FetchViennaWeather(ws, weather_lat, weather_lon)) {
        if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
          g_weather = ws;
          xSemaphoreGive(dataMutex);
        }
        Serial.printf("Vienna weather (GeoSphere 1km): %dC (%d/%dC), rain 6h %d%% / 12h %d%%, sy %d\n",
                      ws.temp_c, ws.min_c, ws.max_c, ws.rain_6h, ws.rain_day, ws.sy_code);
      }
      esp_task_wdt_reset();
    }

    int httpCode = 0;
    bool parse_ok = false;
    std::vector<DepartureItem> deps = FetchDepartures(rbl_csv, httpCode, parse_ok);
    esp_task_wdt_reset();

    if (httpCode == HTTP_CODE_OK && parse_ok) {
      consecutive_errors = 0;
      consecutive_net_errors = 0;
      deps = GetFilteredDepartures(deps, filter_csv);

      if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
        if (deps.empty()) {
          g_status_message = "Keine Abfahrten";
          pTraficManager->clearDepartures();
        } else {
          g_status_message = "";
          pTraficManager->update(deps);
        }
        xSemaphoreGive(dataMutex);
      }
    } else if (WiFi.status() == WL_CONNECTED) {
      consecutive_errors++;
      if (httpCode <= 0) {
        // Transport/DNS/TLS error while WiFi claims WL_CONNECTED (classic ESP32 zombie link)
        consecutive_net_errors++;
      } else {
        // Real HTTP status from Wiener Linien server (network link itself is fine)
        consecutive_net_errors = 0;
      }

      if (consecutive_errors >= 2) {
        if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
          g_status_message = "API Fehler (" + String(httpCode) + ")";
          pTraficManager->clearDepartures();
          xSemaphoreGive(dataMutex);
        }
      }

      // Self-heal zombie Wi-Fi links automatically
      if (consecutive_net_errors == 2 || consecutive_net_errors == 4) {
        bool ok = ReconnectSavedWifi(12000);
        esp_task_wdt_reset();
        if (ok) {
          continue;  // Retry API immediately on fresh Wi-Fi connection
        }
      } else if (consecutive_net_errors >= 6 && !g_ota_in_progress) {
        Serial.println("Persistent network stack error -> soft rebooting to recover...");
        vTaskDelay(pdMS_TO_TICKS(300));
        ESP.restart();
      }
    }

    unsigned long elapsed = millis() - t_start;
    // Polite backoff on consecutive errors: 30s -> 60s -> 120s max
    int backoff_mult = (consecutive_errors >= 3) ? 4 : ((consecutive_errors >= 1) ? 2 : 1);
    int target_wait = delay_planned_ms * backoff_mult;
    int wait_ms = max(2000, target_wait - (int)elapsed);

    // Wait in small slices so waking from sleep or saving settings triggers instantly
    for (int waited = 0; waited < wait_ms; waited += 250) {
      esp_task_wdt_reset();
      if (g_force_immediate_fetch || g_ota_in_progress) break;
      vTaskDelay(pdMS_TO_TICKS(250));
    }
  }
}

void ScreenUpdateTask(void* pvParameters) {
  esp_task_wdt_add(NULL);
  const int delay_ms = global_settings.ms_task_delay_screen_update;
  float applied_bright = 0.0f;
  bool prev_in_night = false;
  TickType_t last_wake = xTaskGetTickCount();

  while (true) {
    esp_task_wdt_reset();

    bool cur_in_night = false;
    float target_bright = 0.0f;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      cur_in_night = IsInNightWindow();
      if (prev_in_night && !cur_in_night) {
        g_manual_off = false;
        g_manual_bright_override = false;
        g_night_wake_until_ms = 0;
        g_force_immediate_fetch = true;
      }
      prev_in_night = cur_in_night;
      target_bright = ComputeTargetBrightnessFloat();
      xSemaphoreGive(dataMutex);
    } else {
      vTaskDelay(pdMS_TO_TICKS(delay_ms));
      continue;
    }

    if (g_ota_in_progress) {
      if (g_display_is_asleep) {
        tft.writecommand(0x11);
        vTaskDelay(pdMS_TO_TICKS(120));
        tft.writecommand(0x29);
        g_display_is_asleep = false;
      }
      if (fabsf(applied_bright - 80.0f) > 0.5f) {
        SetBacklightFloat(80.0f);
        applied_bright = 80.0f;
      }
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        pTraficManager->drawStatusScreen("Firmware Update...");
        xSemaphoreGive(dataMutex);
      }
      vTaskDelay(pdMS_TO_TICKS(200));
      last_wake = xTaskGetTickCount();
      continue;
    }

    if (target_bright <= 0.05f) {
      if (!g_display_is_asleep) {
        SetBacklightFloat(0.0f);
        applied_bright = 0.0f;
        tft.writecommand(0x28);  // ST7789 DISPOFF
        tft.writecommand(0x10);  // ST7789 SLPIN
        g_display_is_asleep = true;
      }
      vTaskDelay(pdMS_TO_TICKS(100));
      last_wake = xTaskGetTickCount();
      continue;
    }

    if (g_display_is_asleep) {
      tft.writecommand(0x11);  // ST7789 SLPOUT
      vTaskDelay(pdMS_TO_TICKS(120));
      tft.writecommand(0x29);  // ST7789 DISPON
      g_display_is_asleep = false;
      g_need_full_redraw = true;
      applied_bright = 1.0f;
      last_wake = xTaskGetTickCount();
    }

    // Smoothly glide backlight toward target (imperceptible during sunset/wake)
    if (applied_bright < 0.0f) {
      applied_bright = target_bright;
      SetBacklightFloat(applied_bright);
    } else if (fabsf(target_bright - applied_bright) > 0.05f) {
      applied_bright += (target_bright - applied_bright) * 0.12f;
      if (fabsf(target_bright - applied_bright) < 0.15f) applied_bright = target_bright;
      SetBacklightFloat(applied_bright);
    }

    if (xSemaphoreTake(dataMutex, portMAX_DELAY) == pdTRUE) {
      if (g_apply_display_config) {
        g_apply_display_config = false;
        const Config& cfg = global_settings.GetConfig();
        tft.setRotation(cfg.GetRotation());
        delete p_screen;
        p_screen = new Screen(cfg.GetLinesCountAsInt(), global_settings.cnt_screen_lines_per_rows,
                              cfg.UseSmoothFont(), cfg.GetWeatherEnabled() && g_weather.valid,
                              cfg.GetUbahnBadge(), cfg.GetWeatherDivider());
        MirrorFillScreen(TFT_BG);
        g_need_full_redraw = true;
      }
      pTraficManager->updateScreen();
      xSemaphoreGive(dataMutex);
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(delay_ms));
  }
}

static bool ProbeCST816S() {
  pinMode(PIN_TOUCH_RST, OUTPUT);
  digitalWrite(PIN_TOUCH_RST, LOW);
  delay(10);
  digitalWrite(PIN_TOUCH_RST, HIGH);
  delay(50);

  Wire.begin(PIN_TOUCH_SDA, PIN_TOUCH_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(CST816S_ADDR);
  uint8_t err = Wire.endTransmission();
  if (err == 0) {
    Serial.println("CST816S touchscreen detected!");
    return true;
  }
  Wire.end();
  Serial.println("CST816S touchscreen not present (non-touch board).");
  return false;
}

static bool ReadCST816STouched() {
  Wire.beginTransmission(CST816S_ADDR);
  Wire.write(0x02);  // FingerNum register
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)CST816S_ADDR, (uint8_t)1) != 1) return false;
  uint8_t fingers = Wire.read();
  return fingers > 0 && fingers <= 2;
}

void TouchTask(void* pvParameters) {
  pinMode(PIN_KEY_BTN, INPUT_PULLUP);
  bool prev_key_pressed = false;
  unsigned long last_key_ms = 0;

  bool has_cst = ProbeCST816S();
  bool prev_cst_touched = false;
  unsigned long last_cst_ms = 0;

  const Config& init_cfg = global_settings.GetConfig();
  int active_cycles = init_cfg.GetTouchCycles();
  touchSetCycles(active_cycles, 0x1000);

  if (xSemaphoreTake(touchMutex, portMAX_DELAY) == pdTRUE) {
    g_touch.has_cst816s = has_cst;
    g_touch.active_mode = init_cfg.GetTouchMode();
    g_touch.active_threshold = init_cfg.GetTouchThreshold();
    g_touch.active_cycles = active_cycles;
    xSemaphoreGive(touchMutex);
  }

  // Rolling 3-sample smoother and baseline per pin
  uint32_t hist[kTouchPinCount][3] = { { 0 } };
  int hist_idx = 0;
  float baseline[kTouchPinCount] = { 0 };
  int32_t peak[kTouchPinCount] = { 0 };
  int32_t combined_peak = 0;

  auto calibrateBaselines = [&]() {
    for (int i = 0; i < kTouchPinCount; ++i) {
      uint64_t sum = 0;
      for (int s = 0; s < 8; ++s) {
        sum += touchRead(kTouchPins[i]);
        vTaskDelay(pdMS_TO_TICKS(5));
      }
      uint32_t avg = (uint32_t)(sum / 8);
      baseline[i] = (float)avg;
      hist[i][0] = hist[i][1] = hist[i][2] = avg;
      peak[i] = 0;
    }
    combined_peak = 0;
  };

  calibrateBaselines();

  int consec_above = 0;
  bool latched = false;
  unsigned long last_cap_trigger_ms = 0;

  while (true) {
    unsigned long now = millis();

    // 1. Onboard KEY button (GPIO 14) short press toggles display
    bool key_pressed = (digitalRead(PIN_KEY_BTN) == LOW);
    if (key_pressed && !prev_key_pressed && (now - last_key_ms > 350)) {
      last_key_ms = now;
      ToggleDisplayFromInput();
    }
    prev_key_pressed = key_pressed;

    // 2. CST816S touchscreen tap (if Touch SKU)
    if (has_cst) {
      bool touched = ReadCST816STouched();
      if (touched && !prev_cst_touched && (now - last_cst_ms > 500)) {
        last_cst_ms = now;
        if (xSemaphoreTake(touchMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
          g_touch.cst_trigger_count++;
          xSemaphoreGive(touchMutex);
        }
        ToggleDisplayFromInput();
      }
      prev_cst_touched = touched;
    }

    // 3. Check live config changes from Touch Lab
    String mode;
    int threshold = 1200;
    bool need_recal = false;
    bool need_cycles = false;
    int new_cycles = active_cycles;
    if (xSemaphoreTake(touchMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      mode = g_touch.active_mode;
      threshold = g_touch.active_threshold;
      need_recal = g_touch.recalibrate_requested;
      g_touch.recalibrate_requested = false;
      need_cycles = g_touch.cycles_dirty;
      new_cycles = g_touch.active_cycles;
      g_touch.cycles_dirty = false;
      xSemaphoreGive(touchMutex);
    }

    if (need_cycles) {
      active_cycles = new_cycles;
      touchSetCycles(active_cycles, 0x1000);
      need_recal = true;
    }
    if (need_recal) {
      calibrateBaselines();
      consec_above = 0;
      latched = false;
    }

    // 4. Sample touch pins ONLY when capacitive touch is enabled or Touch Lab is actively open
    //    (avoids 30ms touchRead() stalls when touch is off!)
    bool touch_lab_open = (g_last_touch_lab_ms != 0 && (now - g_last_touch_lab_ms < 10000UL));
    if (mode == "off" && !touch_lab_open) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    uint32_t cur_raw[kTouchPinCount];
    int32_t cur_delta[kTouchPinCount];
    int32_t combined_delta = 0;

    for (int i = 0; i < kTouchPinCount; ++i) {
      uint32_t r = touchRead(kTouchPins[i]);
      cur_raw[i] = r;
      hist[i][hist_idx] = r;
      uint32_t smooth = (hist[i][0] + hist[i][1] + hist[i][2]) / 3;
      int32_t d = (int32_t)smooth - (int32_t)baseline[i];
      cur_delta[i] = d;
      if (d > peak[i]) peak[i] = d;
      if (d > 0) combined_delta += d;

      // Adaptive baseline: tracks slow environmental drift, freezes when finger near
      if (d < 0) {
        baseline[i] = baseline[i] * 0.94f + (float)smooth * 0.06f;
      } else if (d < max(120, threshold / 3)) {
        baseline[i] = baseline[i] * 0.992f + (float)smooth * 0.008f;
      }
    }
    hist_idx = (hist_idx + 1) % 3;
    if (combined_delta > combined_peak) combined_peak = combined_delta;

    // 5. Evaluate capacitive trigger with 2-sample confirm + hysteresis + cooldown
    bool triggered = false;
    if (mode != "off") {
      int32_t metric = 0;
      if (mode == "combined") {
        metric = combined_delta;
      } else {
        int target_pin = mode.toInt();
        for (int i = 0; i < kTouchPinCount; ++i) {
          if (kTouchPins[i] == target_pin) {
            metric = cur_delta[i];
            break;
          }
        }
      }

      if (!latched) {
        if (metric >= threshold) {
          consec_above++;
          if (consec_above >= 2 && (now - last_cap_trigger_ms > 800)) {
            latched = true;
            last_cap_trigger_ms = now;
            triggered = true;
            consec_above = 0;
          }
        } else {
          consec_above = 0;
        }
      } else if (metric < (threshold * 6) / 10) {
        latched = false;
      }
    }

    if (xSemaphoreTake(touchMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      for (int i = 0; i < kTouchPinCount; ++i) {
        g_touch.raw[i] = cur_raw[i];
        g_touch.baseline[i] = baseline[i];
        g_touch.delta[i] = cur_delta[i];
        g_touch.peak[i] = peak[i];
      }
      g_touch.combined_delta = combined_delta;
      g_touch.combined_peak = combined_peak;
      if (triggered) g_touch.trigger_count++;
      xSemaphoreGive(touchMutex);
    }

    if (triggered) {
      Serial.printf("Capacitive touch triggered! mode=%s\n", mode.c_str());
      ToggleDisplayFromInput();
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void PrintSystemInfo() {
  Serial.print("FreeHeap: ");
  Serial.println(ESP.getFreeHeap());
}

void ResetActionsTask(void* pvParameters) {
  const int buttonPin = global_settings.pin_reset_button;
  pinMode(buttonPin, INPUT);
  int consecutiveLowReads = 0;
  const int hard_threshold = global_settings.sec_press_hard_resset_button;
  const int soft_threshold = global_settings.sec_press_soft_resset_button;

  while (true) {
    // Clear the 5-power-cycle counter after 8s of healthy operation (skip write if already 0)
    if (!g_boot_counter_cleared && millis() > 8000) {
      Preferences prefs;
      if (prefs.begin("wl_boot", false)) {
        if (prefs.getUChar("cnt", 0) != 0) {
          prefs.putUChar("cnt", 0);
        }
        prefs.end();
      }
      g_boot_counter_cleared = true;
    }

    if (digitalRead(buttonPin) == LOW) {
      consecutiveLowReads++;
    } else {
      if (consecutiveLowReads > soft_threshold && consecutiveLowReads <= hard_threshold) {
        Serial.println("SOFT RESETTING");
        ClearWifiCredentials();
        ESP.restart();
      }
      consecutiveLowReads = 0;
    }

    if (consecutiveLowReads > hard_threshold) {
      Serial.println("HARD RESETTING");
      global_settings.DeleteFile();
      ClearWifiCredentials();
      ESP.restart();
    }

    vTaskDelay(pdMS_TO_TICKS(global_settings.ms_task_delay_resset_button));
  }
}


//////////////////////////// Setup & Loop ////////////////////////////

static bool CheckPowerCycleReset() {
  esp_reset_reason_t reason = esp_reset_reason();
  bool is_power_cycle = (reason == ESP_RST_POWERON || reason == ESP_RST_EXT);
  if (!is_power_cycle) return false;

  // Brief debounce so a magnetic USB cable snapping on doesn't double-count
  delay(400);

  Preferences prefs;
  if (!prefs.begin("wl_boot", false)) return false;
  uint8_t cnt = prefs.getUChar("cnt", 0) + 1;
  if (cnt >= 5) {
    prefs.putUChar("cnt", 0);
    prefs.end();
    Serial.println("5x power-cycle detected -> forcing Wi-Fi setup portal!");
    return true;
  }
  prefs.putUChar("cnt", cnt);
  prefs.end();
  Serial.printf("Power-cycle boot counter: %u/5\n", cnt);
  return false;
}

void setup() {
  // Enable board peripheral/LCD power rail (required on 5V pin / battery power)
  pinMode(PIN_POWER_ON, OUTPUT);
  digitalWrite(PIN_POWER_ON, HIGH);

  Serial.begin(115200);
  Serial.println("APP START");

  // Initialize SPIFFS first so rotation, brightness & color are known before first draw
  if (!SPIFFS.begin(true)) {
    Serial.println("An error occurred while mounting SPIFFS");
    delay(global_settings.ms_error_resset_delay);
    ESP.restart();
  }

  const Config& cfg = global_settings.GetConfig();
  g_text_color = HexToColor565(cfg.GetTextColorAsString());
  g_live_brightness = static_cast<uint8_t>(cfg.GetBrightness());

  esp_reset_reason_t boot_reason = esp_reset_reason();
  bool silent_reboot = (boot_reason == ESP_RST_SW || boot_reason == ESP_RST_TASK_WDT || boot_reason == ESP_RST_WDT);

  // Initialize TFT & PWM backlight (keep dark on silent self-heal reboots to avoid 3 AM flashes)
  tft.begin();
  g_shadow_fb = (uint16_t*)ps_malloc((size_t)kFbW * (size_t)kFbH * sizeof(uint16_t));
  // Bump ST7789 refresh rate to ~90 Hz (FRCTR2=0x05) so fast contiguous sprite pushes
  // avoid 55Hz/60Hz horizontal scanout tearing on the rotated 170x320 panel
  tft.writecommand(0xC6);
  tft.writedata(0x05);
  tft.setRotation(cfg.GetRotation());
  ledcSetup(BL_LEDC_CHANNEL, BL_LEDC_FREQ, BL_LEDC_RES);
  ledcAttachPin(PIN_TFT_BL, BL_LEDC_CHANNEL);
  SetBacklightPercent(silent_reboot ? 0 : g_live_brightness);
  MirrorFillScreen(TFT_BG);

  // Check if user power-cycled 5 times quickly (buttonless Wi-Fi reset)
  bool force_wifi_portal = CheckPowerCycleReset();
  if (force_wifi_portal) {
    ClearWifiCredentials();
  }

  // Monitor reset button & clear boot counter after 8s
  xTaskCreate(ResetActionsTask, "ResetActionsTask", 4096, NULL, 1, NULL);

  // Connect to Wi-Fi or run captive portal
  WiFiManagerTask(force_wifi_portal);

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Failed to connect to WiFi!");
    delay(global_settings.ms_error_resset_delay);
    ESP.restart();
  }

  // Sync Vienna local time via NTP (automatic CET/CEST)
  configTzTime(VIENNA_TZ, "at.pool.ntp.org", "pool.ntp.org", "time.cloudflare.com");
  if (silent_reboot && cfg.GetNightEnabled()) {
    // Wait briefly (dark) for NTP so Night Mode stays dark with zero flash on nightly reboots
    for (int i = 0; i < 40 && time(nullptr) < 1600000000L; ++i) {
      delay(100);
    }
  }

  // Create synchronization primitives
  dataMutex = xSemaphoreCreateMutex();
  touchMutex = xSemaphoreCreateMutex();

  // Re-register mDNS whenever Wi-Fi gets a new/renewed IP
  WiFi.onEvent([](WiFiEvent_t event) {
    if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
      g_need_mdns_restart = true;
    }
  });

  // Start always-on LAN settings server + Touch Lab + Web OTA on Core 0
  StartSettingsServer();
  xTaskCreatePinnedToCore(WebServerTask, "WebServerTask", 8192, NULL, 1, NULL, 0);

  // Start capacitive touch + CST816S + KEY button task on Core 0
  xTaskCreatePinnedToCore(TouchTask, "TouchTask", 4096, NULL, 1, NULL, 0);

  // Show <hostname>.local & IP for 8s on power-on boot (or indefinitely if unconfigured)
  bool show_info = (!silent_reboot) || global_settings.GetConfig().GetLinesRblAsString().isEmpty();
  if (show_info) {
    SetBacklightPercent(max((int)g_live_brightness, 40));
  }
  ShowStartupInfoScreen(show_info);

  pTraficManager = new TraficManager();
  p_screen = new Screen(global_settings.GetConfig().GetLinesCountAsInt(),
                        global_settings.cnt_screen_lines_per_rows,
                        global_settings.GetConfig().UseSmoothFont(),
                        false,
                        global_settings.GetConfig().GetUbahnBadge(),
                        global_settings.GetConfig().GetWeatherDivider());

  // Arm 90s hardware Task Watchdog (auto-reboots if TLS/Wi-Fi/render ever hangs)
  esp_task_wdt_init(90, true);

  // Pin network fetching to Core 0 and high-priority smooth rendering to dedicated Core 1
  xTaskCreatePinnedToCore(UpdateDataTask, "UpdateDataTask", 16384, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(ScreenUpdateTask, "ScreenUpdateTask", 16384, NULL, 3, NULL, 1);
}

void loop() {
  // Application runs entirely in FreeRTOS tasks.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
