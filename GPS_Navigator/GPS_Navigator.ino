/*
   ============================================================
   ESP32 HANDHELD GPS + COMPASS NAVIGATOR
   V4
   ============================================================

   FEATURES
   ------------------------------------------------------------
   GPS:        latitude, longitude, satellites, fix status
               (with timeout), speed, date, Sri Lanka time
   COMPASS:    QMC5883P, 0-359 degree heading, 8 directions,
               north arrow, hard + soft iron calibration saved
               to flash
   WAYPOINTS:  up to 400, add / edit / rename / delete,
               mark current position, stored in LittleFS,
               CSV import / export
   NAVIGATION: distance remaining, bearing, heading,
               LEFT / RIGHT / STRAIGHT, average speed, ETA,
               arrival time, trip distance + lifetime total
   WIFI:       normally OFF, hold ENTER 1.5 s to start,
               phone web page for waypoints and CSV
   BATTERY:    code included, disabled until divider is wired

   CONTROLS
   ------------------------------------------------------------
   ENTER (short) : open menu / select
   ENTER (hold)  : start Wi-Fi
   UP / DOWN     : move through lists
   BACK          : go back / stop navigation / Wi-Fi off

   CHANGES FROM V3
   ------------------------------------------------------------
   - Web server routes are registered and the server is started
     (it was never started in V3)
   - ENTER on the main screen opens the menu
   - Short ENTER presses act on release, so holding ENTER for
     Wi-Fi no longer also triggers a menu action
   - Per-button debounce
   - CSV import buffer moved off the stack (crash fix)
   - GPS fix expires when the position is older than 3 s
   - Distance only counts new GPS positions while moving
     (stops GPS drift adding distance while standing still)
   - QMC5883P soft reset uses bit 7 of register 0x0B
   - Calibration also scales X/Y (soft iron) for better accuracy
   - Trip distance (per navigation) + lifetime total (saved,
     resettable from the web page)
   - Apostrophes in names no longer break the edit page
   - Deleting / importing waypoints during navigation is safe
   - Distance is saved on arrival
   - Battery uses calibrated analogReadMilliVolts()
   - Wi-Fi name and password live in secrets.h (not on GitHub)

   ============================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <math.h>
#include <time.h>

// ============================================================
// WIFI CREDENTIALS
// ============================================================
// Copy secrets.example.h to secrets.h and set your own values.
// secrets.h is ignored by git, so your password stays private.

#if __has_include("secrets.h")
  #include "secrets.h"
#else
  #warning "secrets.h not found - using default Wi-Fi credentials. Copy secrets.example.h to secrets.h."
  #define NAV_WIFI_SSID     "ESP32-Navigator"
  #define NAV_WIFI_PASSWORD "change-me-123"   // must be at least 8 characters
#endif

const char* WIFI_SSID     = NAV_WIFI_SSID;
const char* WIFI_PASSWORD = NAV_WIFI_PASSWORD;

// ============================================================
// OLED
// ============================================================

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define OLED_ADDR     0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ============================================================
// PINS
// ============================================================

#define SDA_PIN    21
#define SCL_PIN    22

#define GPS_RX_PIN 16
#define GPS_TX_PIN 17

#define BTN_UP     25
#define BTN_DOWN   26
#define BTN_ENTER  27
#define BTN_BACK   32

HardwareSerial GPS(2);
TinyGPSPlus gps;

// ============================================================
// SETTINGS
// ============================================================

#define GPS_FIX_TIMEOUT_MS     3000   // fix is "lost" if no position for this long
#define MIN_MOVING_SPEED_KMH   1.5    // below this, GPS drift is ignored for distance
#define MAX_GPS_JUMP_M         1000.0 // reject impossible jumps between positions
#define ARRIVAL_RADIUS_M       15.0   // "ARRIVED" when this close to the waypoint
#define TURN_TOLERANCE_DEG     15.0   // within this = STRAIGHT
#define ENTER_HOLD_MS          1500   // hold ENTER this long to start Wi-Fi
#define DEBOUNCE_MS            25
#define UTC_OFFSET_SECONDS     19800  // Sri Lanka = UTC + 5:30

// Magnetic declination for your location in degrees (east positive).
// Look it up at https://www.ngdc.noaa.gov/geomag/calculators/magcalc.shtml
#define MAG_DECLINATION_DEG    0.0

// ============================================================
// BATTERY
// ============================================================
//
// Leave this 0 until the divider is connected.
//
// Battery + --- 100K ---+--- 100K --- GND
//                       |
//                     GPIO34

#define BATTERY_SENSE_ENABLED 0
#define BATTERY_ADC_PIN       34
#define BATTERY_R1            100000.0
#define BATTERY_R2            100000.0

// ============================================================
// QMC5883P
// ============================================================

#define QMC_ADDR       0x2C
#define QMC_CHIP_ID    0x00
#define QMC_X_LSB      0x01
#define QMC_STATUS     0x09
#define QMC_CONTROL_1  0x0A
#define QMC_CONTROL_2  0x0B

// ============================================================
// GLOBAL STATE
// ============================================================

WebServer server(80);
bool wifiMode = false;

// --- Waypoints ---
#define MAX_WAYPOINTS 400
#define WAYPOINT_FILE "/waypoints.csv"
#define WAYPOINT_TEMP "/waypoints.tmp"

struct Waypoint {
  String name;
  double lat;
  double lon;
};

Waypoint waypoints[MAX_WAYPOINTS];
int waypointCount = 0;

// --- Compass calibration (offset = hard iron, scale = soft iron) ---
float magOffsetX = 0.0, magOffsetY = 0.0, magOffsetZ = 0.0;
float magScaleX  = 1.0, magScaleY  = 1.0;
bool compassReady = false;
float heading = 0.0;

// --- GPS ---
double currentLat = 0.0;
double currentLon = 0.0;
double currentSpeedKmh = 0.0;
int satellites = 0;
bool gpsFix = false;
bool newPosition = false;   // true for one loop when a fresh GPS position arrives

// --- Clock (GPS time + millis since last GPS update) ---
uint32_t clockBaseEpoch = 0;
unsigned long clockBaseMillis = 0;
bool clockValid = false;

// --- Navigation ---
bool navigationActive = false;
int navigationWaypoint = -1;
double navigationDistance = 0.0;
double navigationBearing = 0.0;

double tripDistance = 0.0;       // distance travelled in the current navigation
double navigatedDistance = 0.0;  // lifetime total while navigating (saved to flash)

unsigned long navigationStartMillis = 0;
double lastNavLat = 0.0;
double lastNavLon = 0.0;
bool haveLastNavPosition = false;
unsigned long lastNavigationSave = 0;

Preferences prefs;

// --- UI ---
enum Screen {
  SCREEN_MAIN,
  SCREEN_MENU,
  SCREEN_WAYPOINTS,
  SCREEN_WAYPOINT_DETAIL,
  SCREEN_GPS,
  SCREEN_COMPASS,
  SCREEN_MARK_CONFIRM,
  SCREEN_NAVIGATION,
  SCREEN_BATTERY,
  SCREEN_WIFI
};

Screen currentScreen = SCREEN_MAIN;
int menuIndex = 0;
int waypointIndex = 0;

// ============================================================
// BUTTONS (debounced, with press / release events)
// ============================================================

struct Button {
  uint8_t pin;
  bool stable;              // debounced level (HIGH = not pressed)
  bool lastRead;            // raw level from the previous read
  unsigned long changedAt;  // when the raw level last changed
  bool pressed;             // true for one loop on press
  bool released;            // true for one loop on release
};

Button btnUp    = {BTN_UP,    HIGH, HIGH, 0, false, false};
Button btnDown  = {BTN_DOWN,  HIGH, HIGH, 0, false, false};
Button btnEnter = {BTN_ENTER, HIGH, HIGH, 0, false, false};
Button btnBack  = {BTN_BACK,  HIGH, HIGH, 0, false, false};

unsigned long enterDownAt = 0;
bool enterHoldTriggered = false;

// Read one button and set its pressed / released flags.
void updateButton(Button &b) {
  b.pressed = false;
  b.released = false;

  bool raw = digitalRead(b.pin);

  if (raw != b.lastRead) {
    b.lastRead = raw;
    b.changedAt = millis();
  }

  // Only accept the new level once it has been steady for DEBOUNCE_MS
  if (millis() - b.changedAt >= DEBOUNCE_MS && raw != b.stable) {
    b.stable = raw;
    if (raw == LOW) b.pressed = true;
    else            b.released = true;
  }
}

// After a blocking screen (calibration, messages), take the current
// button levels as the new baseline so no stale press fires.
void resyncButtons() {
  Button* all[] = {&btnUp, &btnDown, &btnEnter, &btnBack};
  for (Button* b : all) {
    b->stable = b->lastRead = digitalRead(b->pin);
    b->pressed = b->released = false;
  }
  // If ENTER is still held, don't treat its release as a short press
  enterHoldTriggered = (btnEnter.stable == LOW);
}

// ============================================================
// DISPLAY HELPERS
// ============================================================

void clearDisplay() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
}

// Inverted title bar across the top of the screen
void drawHeader(const String &title) {
  display.fillRect(0, 0, 128, 14, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(2, 3);
  display.print(title);
  display.setTextColor(SSD1306_WHITE);
}

void printCentered(const String &text, int y, int size = 1) {
  display.setTextSize(size);
  int16_t x1, y1;
  uint16_t w, h;
  display.getTextBounds(text, 0, y, &x1, &y1, &w, &h);
  display.setCursor((128 - w) / 2, y);
  display.print(text);
}

// Show a short full-screen message (blocking)
void showMessage(const String &line1, const String &line2, int ms) {
  clearDisplay();
  printCentered(line1, 18, 1);
  printCentered(line2, 36, 1);
  display.display();
  delay(ms);
  resyncButtons();
}

// ============================================================
// QMC5883P LOW LEVEL
// ============================================================

void qmcWrite(byte reg, byte value) {
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

byte qmcReadByte(byte reg) {
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  Wire.requestFrom(QMC_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}

bool initCompass() {
  byte chipID = qmcReadByte(QMC_CHIP_ID);
  Serial.print("QMC5883P chip ID: 0x");
  Serial.println(chipID, HEX);

  if (chipID != 0x80) {
    Serial.println("QMC5883P not detected");
    return false;
  }

  // Soft reset = bit 7 of control register 2
  qmcWrite(QMC_CONTROL_2, 0x80);
  delay(20);

  // Control 1 = 0x09: normal (continuous) mode, ODR 100 Hz, OSR 8
  qmcWrite(QMC_CONTROL_1, 0x09);
  delay(20);

  Serial.println("QMC5883P ready");
  return true;
}

// Read the raw X, Y, Z magnetometer values (6 bytes, little endian)
bool readMagRaw(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(QMC_ADDR);
  Wire.write(QMC_X_LSB);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(QMC_ADDR, (uint8_t)6) != 6) return false;

  uint8_t xl = Wire.read(), xh = Wire.read();
  uint8_t yl = Wire.read(), yh = Wire.read();
  uint8_t zl = Wire.read(), zh = Wire.read();

  x = (int16_t)((xh << 8) | xl);
  y = (int16_t)((yh << 8) | yl);
  z = (int16_t)((zh << 8) | zl);
  return true;
}

// ============================================================
// COMPASS CALIBRATION STORAGE
// ============================================================

void loadCompassCalibration() {
  prefs.begin("compass", true);
  magOffsetX = prefs.getFloat("ox", 0.0);
  magOffsetY = prefs.getFloat("oy", 0.0);
  magOffsetZ = prefs.getFloat("oz", 0.0);
  magScaleX  = prefs.getFloat("sx", 1.0);
  magScaleY  = prefs.getFloat("sy", 1.0);
  prefs.end();
  Serial.println("Compass calibration loaded");
}

void saveCompassCalibration() {
  prefs.begin("compass", false);
  prefs.putFloat("ox", magOffsetX);
  prefs.putFloat("oy", magOffsetY);
  prefs.putFloat("oz", magOffsetZ);
  prefs.putFloat("sx", magScaleX);
  prefs.putFloat("sy", magScaleY);
  prefs.end();
  Serial.println("Compass calibration saved");
}

// ============================================================
// HEADING
// ============================================================

// Returns 0-359 degrees. Hold the device flat (no tilt compensation).
float readHeading() {
  if (!compassReady) return heading;

  int16_t x, y, z;
  if (!readMagRaw(x, y, z)) return heading;

  // Remove the offset, then scale so X and Y have the same range
  float fx = (x - magOffsetX) * magScaleX;
  float fy = (y - magOffsetY) * magScaleY;

  float angle = atan2(fy, fx) * 180.0 / PI + MAG_DECLINATION_DEG;

  while (angle < 0)      angle += 360.0;
  while (angle >= 360.0) angle -= 360.0;

  return angle;
}

String getDirection(float h) {
  if (h >= 337.5 || h < 22.5) return "N";
  if (h < 67.5)  return "NE";
  if (h < 112.5) return "E";
  if (h < 157.5) return "SE";
  if (h < 202.5) return "S";
  if (h < 247.5) return "SW";
  if (h < 292.5) return "W";
  return "NW";
}

// ============================================================
// COMPASS CALIBRATION (15 s, rotate the device flat in circles)
// ============================================================

void calibrateCompass() {
  clearDisplay();
  drawHeader("CALIBRATION");
  display.setCursor(0, 20);
  display.setTextSize(1);
  display.println("Rotate device slowly");
  display.println("through all directions.");
  display.println();
  display.println("Calibration: 15 sec");
  display.println("BACK = cancel");
  display.display();
  delay(1500);

  int16_t x, y, z;
  int16_t minX = 32767, minY = 32767, minZ = 32767;
  int16_t maxX = -32768, maxY = -32768, maxZ = -32768;

  unsigned long start = millis();

  while (millis() - start < 15000) {

    if (digitalRead(BTN_BACK) == LOW) {
      showMessage("CANCELLED", "", 1000);
      return;
    }

    // Track the min / max seen on each axis
    if (readMagRaw(x, y, z)) {
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }

    clearDisplay();
    drawHeader("CALIBRATING");
    display.setCursor(0, 20);
    display.print("Time: ");
    display.print((millis() - start) / 1000);
    display.println(" / 15");
    display.println();
    display.println("Rotate device");
    display.display();

    delay(50);
  }

  float rangeX = ((float)maxX - (float)minX) / 2.0;
  float rangeY = ((float)maxY - (float)minY) / 2.0;

  // Not enough rotation (or no sensor data) -> keep the old calibration
  if (minX == 32767 || rangeX < 50 || rangeY < 50) {
    showMessage("FAILED", "Rotate more", 1500);
    return;
  }

  // Hard iron: centre of each axis
  magOffsetX = ((float)maxX + (float)minX) / 2.0;
  magOffsetY = ((float)maxY + (float)minY) / 2.0;
  magOffsetZ = ((float)maxZ + (float)minZ) / 2.0;

  // Soft iron: scale X and Y to the same average radius
  float avgRange = (rangeX + rangeY) / 2.0;
  magScaleX = avgRange / rangeX;
  magScaleY = avgRange / rangeY;

  saveCompassCalibration();
  showMessage("CALIBRATION", "SAVED", 1500);
}

// ============================================================
// GPS CLOCK
// ============================================================

// Days since 1970-01-01 for a calendar date (Howard Hinnant's algorithm)
int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int)doe - 719468;
}

uint32_t makeEpoch(int year, int month, int day, int hour, int minute, int second) {
  int64_t value = daysFromCivil(year, month, day) * 86400LL
                + hour * 3600 + minute * 60 + second;
  return value < 0 ? 0 : (uint32_t)value;
}

void updateGPSClock() {
  if (!gps.date.isValid() || !gps.time.isValid()) return;
  if (!gps.time.isUpdated()) return;

  // Some modules report year 2000 before they have real time
  if (gps.date.year() < 2024) return;

  uint32_t epoch = makeEpoch(gps.date.year(), gps.date.month(), gps.date.day(),
                             gps.time.hour(), gps.time.minute(), gps.time.second());
  if (epoch > 0) {
    clockBaseEpoch = epoch;
    clockBaseMillis = millis();
    clockValid = true;
  }
}

uint32_t getLocalEpoch() {
  if (!clockValid) return 0;
  uint32_t elapsed = (millis() - clockBaseMillis) / 1000;
  return clockBaseEpoch + elapsed + UTC_OFFSET_SECONDS;
}

// Format an epoch as HH:MM:SS or HH:MM
String formatTime(uint32_t epoch, bool withSeconds) {
  time_t t = epoch;
  struct tm* tmInfo = gmtime(&t);
  if (!tmInfo) return withSeconds ? "--:--:--" : "--:--";

  char buffer[16];
  if (withSeconds)
    snprintf(buffer, sizeof(buffer), "%02d:%02d:%02d", tmInfo->tm_hour, tmInfo->tm_min, tmInfo->tm_sec);
  else
    snprintf(buffer, sizeof(buffer), "%02d:%02d", tmInfo->tm_hour, tmInfo->tm_min);
  return String(buffer);
}

String getLocalTimeString() {
  if (!clockValid) return "--:--:--";
  return formatTime(getLocalEpoch(), true);
}

String getArrivalTime(double secondsFromNow) {
  if (!clockValid) return "--:--";
  if (secondsFromNow < 0) secondsFromNow = 0;
  if (secondsFromNow > 86400 * 7) secondsFromNow = 86400 * 7;
  return formatTime(getLocalEpoch() + (uint32_t)secondsFromNow, false);
}

// ============================================================
// GPS PROCESSING
// ============================================================

void processGPS() {
  while (GPS.available()) {
    gps.encode(GPS.read());
  }

  // isUpdated() must be checked BEFORE lat()/lng(), which clear it
  newPosition = false;
  if (gps.location.isUpdated()) {
    currentLat = gps.location.lat();
    currentLon = gps.location.lng();
    newPosition = true;
  }

  // isValid() never goes false after the first fix, so also check age
  gpsFix = gps.location.isValid() && gps.location.age() < GPS_FIX_TIMEOUT_MS;

  if (gps.speed.isValid() && gps.speed.age() < GPS_FIX_TIMEOUT_MS) {
    currentSpeedKmh = gps.speed.kmph();
    if (currentSpeedKmh < 0 || currentSpeedKmh > 500) currentSpeedKmh = 0;
  } else {
    currentSpeedKmh = 0;
  }

  if (gps.satellites.isValid()) {
    satellites = gps.satellites.value();
  }

  updateGPSClock();
}

// ============================================================
// GEO MATHS
// ============================================================

// Great-circle distance in metres (haversine)
double distanceMeters(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;
  double p1 = lat1 * PI / 180.0;
  double p2 = lat2 * PI / 180.0;
  double dp = (lat2 - lat1) * PI / 180.0;
  double dl = (lon2 - lon1) * PI / 180.0;
  double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return R * 2 * atan2(sqrt(a), sqrt(1 - a));
}

// Initial bearing from point 1 to point 2, 0-359 degrees
double calculateBearing(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * PI / 180.0;
  double p2 = lat2 * PI / 180.0;
  double dl = (lon2 - lon1) * PI / 180.0;
  double y = sin(dl) * cos(p2);
  double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
  double brng = atan2(y, x) * 180.0 / PI;
  return brng < 0 ? brng + 360.0 : brng;
}

// Wrap an angle into -180..180
float normalizeAngle(float angle) {
  while (angle > 180)  angle -= 360;
  while (angle < -180) angle += 360;
  return angle;
}

// ============================================================
// NAVIGATION
// ============================================================

String navigationTurn() {
  float difference = normalizeAngle(navigationBearing - heading);
  if (fabs(difference) <= TURN_TOLERANCE_DEG) return "STRAIGHT";
  return difference > 0 ? "RIGHT" : "LEFT";
}

void saveNavigationDistance() {
  prefs.begin("navigation", false);
  prefs.putDouble("distance", navigatedDistance);
  prefs.end();
}

void loadNavigationDistance() {
  prefs.begin("navigation", true);
  navigatedDistance = prefs.getDouble("distance", 0.0);
  prefs.end();
}

// One place to end navigation (BACK, web page, arrival, delete, import)
void stopNavigation() {
  if (!navigationActive) return;
  navigationActive = false;
  navigationWaypoint = -1;
  haveLastNavPosition = false;
  saveNavigationDistance();
}

void startNavigation(int index) {
  if (index < 0 || index >= waypointCount) return;

  if (!gpsFix) {
    showMessage("NO GPS FIX", "Try again outside", 1500);
    return;
  }

  navigationWaypoint = index;
  navigationActive = true;
  navigationStartMillis = millis();
  lastNavigationSave = millis();

  tripDistance = 0;   // the lifetime total is NOT reset here

  lastNavLat = currentLat;
  lastNavLon = currentLon;
  haveLastNavPosition = true;

  navigationDistance = distanceMeters(currentLat, currentLon, waypoints[index].lat, waypoints[index].lon);
  navigationBearing  = calculateBearing(currentLat, currentLon, waypoints[index].lat, waypoints[index].lon);

  currentScreen = SCREEN_NAVIGATION;
}

void updateNavigation() {
  if (!navigationActive) return;

  if (navigationWaypoint < 0 || navigationWaypoint >= waypointCount) {
    stopNavigation();
    return;
  }

  if (!gpsFix) return;

  Waypoint &wp = waypoints[navigationWaypoint];

  navigationDistance = distanceMeters(currentLat, currentLon, wp.lat, wp.lon);
  navigationBearing  = calculateBearing(currentLat, currentLon, wp.lat, wp.lon);

  // Count distance only for fresh GPS positions, and only while moving,
  // so GPS drift doesn't add distance while standing still
  if (newPosition) {
    if (haveLastNavPosition) {
      double d = distanceMeters(lastNavLat, lastNavLon, currentLat, currentLon);
      if (d < MAX_GPS_JUMP_M && currentSpeedKmh >= MIN_MOVING_SPEED_KMH) {
        tripDistance += d;
        navigatedDistance += d;
      }
    }
    lastNavLat = currentLat;
    lastNavLon = currentLon;
    haveLastNavPosition = true;
  }

  if (navigationDistance <= ARRIVAL_RADIUS_M) {
    String name = wp.name;
    stopNavigation();   // also saves the distance
    clearDisplay();
    printCentered("ARRIVED", 16, 2);
    printCentered(name, 40, 1);
    display.display();
    delay(2000);
    resyncButtons();
    currentScreen = SCREEN_MAIN;
  }
}

// Average speed of the current trip in km/h (includes stopped time)
double getNavigationAverageSpeed() {
  double elapsedHours = (millis() - navigationStartMillis) / 3600000.0;
  if (elapsedHours <= 0) return 0;
  return tripDistance / 1000.0 / elapsedHours;
}

// Seconds until arrival, or -1 when the speed is too low to estimate
double getNavigationETASeconds() {
  double avg = getNavigationAverageSpeed();
  if (avg < 0.5) return -1;
  return navigationDistance / 1000.0 / avg * 3600.0;
}

void periodicNavigationSave() {
  if (!navigationActive) return;
  if (millis() - lastNavigationSave >= 60000UL) {
    lastNavigationSave = millis();
    saveNavigationDistance();
  }
}

// ============================================================
// WAYPOINT STORAGE (CSV in LittleFS)
// ============================================================

bool saveWaypoints() {
  File file = LittleFS.open(WAYPOINT_FILE, FILE_WRITE);
  if (!file) return false;

  file.println("name,latitude,longitude");

  for (int i = 0; i < waypointCount; i++) {
    String name = waypoints[i].name;
    name.replace(",", " ");   // commas would break the CSV
    file.print(name);
    file.print(",");
    file.print(String(waypoints[i].lat, 7));
    file.print(",");
    file.println(String(waypoints[i].lon, 7));
  }

  file.close();
  return true;
}

// Parse "name,lat,lon". Skips blank lines, # comments and the header.
bool parseWaypointLine(String line, Waypoint &wp) {
  line.trim();
  if (line.length() == 0 || line.startsWith("#")) return false;

  String lower = line;
  lower.toLowerCase();
  if (lower.startsWith("name,")) return false;

  int c1 = line.indexOf(',');
  if (c1 < 1) return false;
  int c2 = line.indexOf(',', c1 + 1);
  if (c2 < 0) return false;

  String name      = line.substring(0, c1);
  String latString = line.substring(c1 + 1, c2);
  String lonString = line.substring(c2 + 1);
  name.trim();
  latString.trim();
  lonString.trim();

  if (name.length() == 0) return false;

  double lat = latString.toDouble();
  double lon = lonString.toDouble();
  if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) return false;

  wp.name = name;
  wp.lat = lat;
  wp.lon = lon;
  return true;
}

void loadWaypoints() {
  waypointCount = 0;

  if (!LittleFS.exists(WAYPOINT_FILE)) {
    saveWaypoints();   // create an empty file with just the header
    return;
  }

  File file = LittleFS.open(WAYPOINT_FILE, FILE_READ);
  if (!file) return;

  while (file.available() && waypointCount < MAX_WAYPOINTS) {
    Waypoint wp;
    if (parseWaypointLine(file.readStringUntil('\n'), wp)) {
      waypoints[waypointCount++] = wp;
    }
  }

  file.close();
  Serial.print("Loaded waypoints: ");
  Serial.println(waypointCount);
}

// Replace all waypoints with the ones in a CSV file.
// Returns the number imported, 0 if none were valid, -1 on error.
int importWaypointsFromFile(const char* filename) {
  File file = LittleFS.open(filename, FILE_READ);
  if (!file) return -1;

  // static: ~13 KB is too big for the 8 KB loop-task stack
  static Waypoint imported[MAX_WAYPOINTS];
  int count = 0;

  while (file.available() && count < MAX_WAYPOINTS) {
    Waypoint wp;
    if (parseWaypointLine(file.readStringUntil('\n'), wp)) {
      imported[count++] = wp;
    }
  }
  file.close();

  // Keep the current list if the file had nothing usable
  if (count == 0) return 0;

  // The waypoint list is about to change, so the active target is invalid
  stopNavigation();

  for (int i = 0; i < count; i++) {
    waypoints[i] = imported[i];
    imported[i].name = "";   // free the String memory
  }
  waypointCount = count;

  return saveWaypoints() ? count : -1;
}

bool addWaypoint(const String &name, double lat, double lon) {
  if (waypointCount >= MAX_WAYPOINTS) return false;
  if (lat < -90 || lat > 90 || lon < -180 || lon > 180) return false;

  waypoints[waypointCount].name = name;
  waypoints[waypointCount].lat = lat;
  waypoints[waypointCount].lon = lon;
  waypointCount++;

  return saveWaypoints();
}

bool deleteWaypoint(int index) {
  if (index < 0 || index >= waypointCount) return false;

  // Keep navigation pointing at the right waypoint
  if (navigationActive) {
    if (index == navigationWaypoint) stopNavigation();
    else if (index < navigationWaypoint) navigationWaypoint--;
  }

  for (int i = index; i < waypointCount - 1; i++) {
    waypoints[i] = waypoints[i + 1];
  }
  waypointCount--;
  waypoints[waypointCount].name = "";   // free the String memory

  return saveWaypoints();
}

bool markCurrentLocation() {
  if (!gpsFix || waypointCount >= MAX_WAYPOINTS) return false;
  return addWaypoint("MARK " + String(waypointCount + 1), currentLat, currentLon);
}

// ============================================================
// WEB PAGES
// ============================================================

// Escape text so it is safe inside HTML and quoted attributes
String htmlEscape(String s) {
  s.replace("&", "&amp;");
  s.replace("<", "&lt;");
  s.replace(">", "&gt;");
  s.replace("\"", "&quot;");
  s.replace("'", "&#39;");   // the forms use single-quoted attributes
  return s;
}

String webHeader() {
  return
    "<!DOCTYPE html><html><head>"
    "<meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>ESP32 Navigator</title>"
    "<style>"
    "body{font-family:Arial;margin:20px;background:#111;color:#eee}"
    "h1{font-size:24px}"
    "a,button{display:inline-block;padding:10px 14px;margin:4px;"
    "background:#333;color:#fff;text-decoration:none;border:0;border-radius:6px}"
    "input{padding:10px;margin:4px;width:90%;box-sizing:border-box}"
    "table{width:100%;border-collapse:collapse}"
    "td,th{padding:7px;border-bottom:1px solid #444;text-align:left}"
    ".card{background:#1d1d1d;padding:15px;margin:10px 0;border-radius:8px}"
    ".danger{background:#702020}"
    "</style></head><body>";
}

// Redirect the browser back to a page after an action
void redirectTo(const char* path) {
  server.sendHeader("Location", path);
  server.send(303);
}

String km(double meters) {
  return String(meters / 1000.0, 2) + " km";
}

void handleRoot() {
  String html = webHeader();
  html += "<h1>&#129517; ESP32 Navigator</h1>";

  // GPS
  html += "<div class='card'><b>GPS</b><br>";
  html += gpsFix ? "Fix: YES<br>" : "Fix: NO<br>";
  html += "Satellites: " + String(satellites) + "<br>";
  if (gpsFix) {
    html += "Latitude: " + String(currentLat, 7) + "<br>";
    html += "Longitude: " + String(currentLon, 7) + "<br>";
  }
  html += "Speed: " + String(currentSpeedKmh, 1) + " km/h<br>";
  html += "Time: " + getLocalTimeString() + "</div>";

  // Navigation
  html += "<div class='card'><b>Navigation</b><br>";
  if (navigationActive) {
    html += "Destination: " + htmlEscape(waypoints[navigationWaypoint].name) + "<br>";
    html += "Distance left: " + km(navigationDistance) + "<br>";
    html += "Trip distance: " + km(tripDistance) + "<br>";
    html += "Average speed: " + String(getNavigationAverageSpeed(), 1) + " km/h<br>";
    double eta = getNavigationETASeconds();
    if (eta >= 0) {
      html += "ETA: " + String(eta / 60.0, 0) + " min<br>";
      html += "Arrival: " + getArrivalTime(eta) + "<br>";
    }
    html += "<a href='/stopnav'>Stop navigation</a>";
  } else {
    html += "Navigation: OFF";
  }
  html += "</div>";

  // Waypoints
  html += "<div class='card'><b>Waypoints: " + String(waypointCount) + " / " + String(MAX_WAYPOINTS) + "</b><br>";
  html += "<a href='/waypoints'>Manage waypoints</a></div>";

  // Add waypoint
  html +=
    "<div class='card'><h3>Add waypoint</h3>"
    "<form action='/add' method='POST'>"
    "<input name='name' placeholder='Name' required>"
    "<input name='lat' placeholder='Latitude' inputmode='decimal' required>"
    "<input name='lon' placeholder='Longitude' inputmode='decimal' required>"
    "<button type='submit'>Add waypoint</button>"
    "</form></div>";

  // Import / export
  html +=
    "<div class='card'><h3>Import / Export</h3>"
    "<a href='/export'>Export CSV</a>"
    "<form action='/upload' method='POST' enctype='multipart/form-data'>"
    "<input type='file' name='file' accept='.csv' required>"
    "<button type='submit' onclick=\"return confirm('Replace ALL waypoints with this file?')\">Import CSV</button>"
    "</form>"
    "<p>Importing replaces all waypoints.</p></div>";

  // Lifetime distance
  html += "<div class='card'><h3>Total navigated distance</h3>";
  html += "Recorded: " + km(navigatedDistance) + "<br>";
  html += "<a class='danger' href='/resetnavdistance' onclick=\"return confirm('Reset total distance?')\">Reset total distance</a></div>";

  html += "</body></html>";
  server.send(200, "text/html", html);
}

void handleWaypoints() {
  String html = webHeader();
  html += "<h1>Waypoints</h1><a href='/'>Home</a>";
  html += "<table><tr><th>#</th><th>Name</th><th>Latitude</th><th>Longitude</th><th>Actions</th></tr>";

  for (int i = 0; i < waypointCount; i++) {
    html += "<tr><td>" + String(i + 1) + "</td>";
    html += "<td>" + htmlEscape(waypoints[i].name) + "</td>";
    html += "<td>" + String(waypoints[i].lat, 6) + "</td>";
    html += "<td>" + String(waypoints[i].lon, 6) + "</td>";
    html += "<td><a href='/edit?id=" + String(i) + "'>Edit</a>";
    html += "<a class='danger' href='/delete?id=" + String(i) + "' onclick=\"return confirm('Delete this waypoint?')\">Delete</a></td></tr>";
  }

  html += "</table><p>CSV format: name,latitude,longitude</p></body></html>";
  server.send(200, "text/html", html);
}

// Read and check the "id" argument; sends an error and returns -1 if bad
int getWaypointIdArg() {
  if (!server.hasArg("id")) {
    server.send(400, "text/plain", "Missing ID");
    return -1;
  }
  int index = server.arg("id").toInt();
  if (index < 0 || index >= waypointCount) {
    server.send(404, "text/plain", "Invalid waypoint");
    return -1;
  }
  return index;
}

void handleEdit() {
  int index = getWaypointIdArg();
  if (index < 0) return;

  String html = webHeader();
  html += "<h1>Edit waypoint</h1><form action='/update' method='POST'>";
  html += "<input type='hidden' name='id' value='" + String(index) + "'>";
  html += "<input name='name' value='" + htmlEscape(waypoints[index].name) + "' required>";
  html += "<input name='lat' value='" + String(waypoints[index].lat, 7) + "' inputmode='decimal' required>";
  html += "<input name='lon' value='" + String(waypoints[index].lon, 7) + "' inputmode='decimal' required>";
  html += "<button type='submit'>Save</button></form>";
  html += "<a href='/waypoints'>Cancel</a></body></html>";
  server.send(200, "text/html", html);
}

void handleAdd() {
  if (!server.hasArg("name") || !server.hasArg("lat") || !server.hasArg("lon")) {
    server.send(400, "text/plain", "Missing fields");
    return;
  }

  String name = server.arg("name");
  name.replace(",", " ");
  name.trim();

  if (name.length() == 0 ||
      !addWaypoint(name, server.arg("lat").toDouble(), server.arg("lon").toDouble())) {
    server.send(400, "text/plain", "Could not add waypoint (check coordinates or list is full)");
    return;
  }

  redirectTo("/waypoints");
}

void handleUpdate() {
  if (!server.hasArg("name") || !server.hasArg("lat") || !server.hasArg("lon")) {
    server.send(400, "text/plain", "Missing fields");
    return;
  }

  int index = getWaypointIdArg();
  if (index < 0) return;

  String name = server.arg("name");
  name.replace(",", " ");
  name.trim();
  double lat = server.arg("lat").toDouble();
  double lon = server.arg("lon").toDouble();

  if (name.length() == 0 || lat < -90 || lat > 90 || lon < -180 || lon > 180) {
    server.send(400, "text/plain", "Invalid name or coordinates");
    return;
  }

  waypoints[index].name = name;
  waypoints[index].lat = lat;
  waypoints[index].lon = lon;

  if (!saveWaypoints()) {
    server.send(500, "text/plain", "Could not save waypoints");
    return;
  }

  redirectTo("/waypoints");
}

void handleDelete() {
  int index = getWaypointIdArg();
  if (index < 0) return;
  deleteWaypoint(index);
  redirectTo("/waypoints");
}

void handleExport() {
  String csv = "name,latitude,longitude\n";
  for (int i = 0; i < waypointCount; i++) {
    String name = waypoints[i].name;
    name.replace(",", " ");
    csv += name + "," + String(waypoints[i].lat, 7) + "," + String(waypoints[i].lon, 7) + "\n";
  }
  server.sendHeader("Content-Disposition", "attachment; filename=waypoints.csv");
  server.send(200, "text/csv", csv);
}

// Called repeatedly while the file arrives: write it to a temp file
void handleUpload() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    Serial.print("Upload: ");
    Serial.println(upload.filename);
    if (LittleFS.exists(WAYPOINT_TEMP)) LittleFS.remove(WAYPOINT_TEMP);
    File file = LittleFS.open(WAYPOINT_TEMP, FILE_WRITE);
    if (file) file.close();
  }
  else if (upload.status == UPLOAD_FILE_WRITE) {
    File file = LittleFS.open(WAYPOINT_TEMP, FILE_APPEND);
    if (file) {
      file.write(upload.buf, upload.currentSize);
      file.close();
    }
  }
  else if (upload.status == UPLOAD_FILE_END) {
    Serial.print("Upload size: ");
    Serial.println(upload.totalSize);
  }
}

// Called once the upload has finished: import the temp file
void handleUploadDone() {
  if (!LittleFS.exists(WAYPOINT_TEMP)) {
    server.send(400, "text/plain", "No uploaded file");
    return;
  }

  int result = importWaypointsFromFile(WAYPOINT_TEMP);
  LittleFS.remove(WAYPOINT_TEMP);

  if (result < 0) {
    server.send(400, "text/plain", "Import failed");
    return;
  }

  String html = webHeader();
  if (result == 0)
    html += "<h1>Nothing imported</h1><p>No valid lines found. Your waypoints were not changed.</p>";
  else
    html += "<h1>Import complete</h1><p>Imported " + String(result) + " waypoints.</p>";
  html += "<a href='/waypoints'>View waypoints</a></body></html>";
  server.send(200, "text/html", html);
}

void handleStopNavigation() {
  stopNavigation();
  if (currentScreen == SCREEN_NAVIGATION) currentScreen = SCREEN_WIFI;
  redirectTo("/");
}

void handleResetNavigationDistance() {
  navigatedDistance = 0;
  saveNavigationDistance();
  redirectTo("/");
}

// Register the URL handlers once at boot
void setupWebServer() {
  server.on("/",                 HTTP_GET,  handleRoot);
  server.on("/waypoints",        HTTP_GET,  handleWaypoints);
  server.on("/edit",             HTTP_GET,  handleEdit);
  server.on("/add",              HTTP_POST, handleAdd);
  server.on("/update",           HTTP_POST, handleUpdate);
  server.on("/delete",           HTTP_GET,  handleDelete);
  server.on("/export",           HTTP_GET,  handleExport);
  server.on("/upload",           HTTP_POST, handleUploadDone, handleUpload);
  server.on("/stopnav",          HTTP_GET,  handleStopNavigation);
  server.on("/resetnavdistance", HTTP_GET,  handleResetNavigationDistance);
}

// ============================================================
// WIFI ON / OFF
// ============================================================

void startWiFi() {
  if (wifiMode) return;

  Serial.println("Starting WiFi...");
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
  delay(300);

  server.begin();   // start listening every time Wi-Fi is switched on

  Serial.print("WiFi IP: ");
  Serial.println(WiFi.softAPIP());

  wifiMode = true;
  currentScreen = SCREEN_WIFI;
}

void stopWiFi() {
  if (!wifiMode) return;

  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);

  wifiMode = false;
  currentScreen = SCREEN_MAIN;
  Serial.println("WiFi OFF");
}

// ============================================================
// BATTERY
// ============================================================

float readBatteryVoltage() {
#if BATTERY_SENSE_ENABLED
  // analogReadMilliVolts() uses the chip's factory calibration,
  // which is much more accurate than raw * 3.3 / 4095
  uint32_t totalMv = 0;
  const int samples = 20;
  for (int i = 0; i < samples; i++) {
    totalMv += analogReadMilliVolts(BATTERY_ADC_PIN);
    delayMicroseconds(200);
  }
  float adcVoltage = (totalMv / (float)samples) / 1000.0;
  return adcVoltage * ((BATTERY_R1 + BATTERY_R2) / BATTERY_R2);
#else
  return 0.0;
#endif
}

// Rough single-cell Li-ion voltage -> percentage
int batteryPercentage(float voltage) {
  if (voltage >= 4.20) return 100;
  if (voltage >= 4.10) return 90;
  if (voltage >= 4.00) return 80;
  if (voltage >= 3.90) return 65;
  if (voltage >= 3.80) return 50;
  if (voltage >= 3.70) return 35;
  if (voltage >= 3.60) return 20;
  if (voltage >= 3.50) return 10;
  return 0;
}

// ============================================================
// SCREENS
// ============================================================

void drawMainScreen() {
  clearDisplay();
  drawHeader("NAVIGATOR");

  // Time in the header (HH:MM)
  display.setTextSize(1);
  display.setCursor(68, 3);
  display.setTextColor(SSD1306_BLACK);
  display.print(getLocalTimeString().substring(0, 5));
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 18);
  display.print("GPS:");
  display.print(gpsFix ? "FIX" : "---");
  display.setCursor(70, 18);
  display.print("SAT:");
  display.print(satellites);

  if (gpsFix) {
    display.setCursor(0, 30);
    display.print("LAT ");
    display.print(currentLat, 4);
    display.setCursor(0, 40);
    display.print("LON ");
    display.print(currentLon, 4);
  } else {
    display.setCursor(0, 34);
    display.print("WAITING FOR GPS...");
  }

  display.setCursor(0, 51);
  display.print("SPD ");
  display.print(currentSpeedKmh, 1);
  display.print("km/h");
  display.setCursor(80, 51);
  display.print(getDirection(heading));

  display.display();
}

void drawGPSScreen() {
  clearDisplay();
  drawHeader("GPS INFO");
  display.setTextSize(1);

  display.setCursor(0, 17);
  display.print("FIX: ");
  display.print(gpsFix ? "YES" : "NO");
  display.setCursor(70, 17);
  display.print("SAT ");
  display.print(satellites);

  display.setCursor(0, 28);
  display.print("LAT:");
  if (gpsFix) display.print(currentLat, 6); else display.print("--");

  display.setCursor(0, 39);
  display.print("LON:");
  if (gpsFix) display.print(currentLon, 6); else display.print("--");

  display.setCursor(0, 50);
  display.print("SPD:");
  display.print(currentSpeedKmh, 1);
  display.print(" km/h");

  display.display();
}

void drawCompassScreen() {
  clearDisplay();
  drawHeader("COMPASS");

  int cx = 42, cy = 39, radius = 18;
  display.drawCircle(cx, cy, radius, SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(cx - 3, cy - radius - 9);
  display.print("N");

  // Arrow that always points to north
  float rad = -heading * PI / 180.0;
  int x2 = cx + (int)(sin(rad) * 15);
  int y2 = cy - (int)(cos(rad) * 15);
  display.drawLine(cx, cy, x2, y2, SSD1306_WHITE);

  // Arrow head
  float left = rad + 2.5, right = rad - 2.5;
  display.drawLine(x2, y2, x2 - (int)(sin(left) * 5),  y2 + (int)(cos(left) * 5),  SSD1306_WHITE);
  display.drawLine(x2, y2, x2 - (int)(sin(right) * 5), y2 + (int)(cos(right) * 5), SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(68, 22);
  display.print((int)heading);

  display.setTextSize(1);
  display.setCursor(75, 43);
  display.print(getDirection(heading));
  display.setCursor(68, 56);
  display.print("ENTER=CAL");

  display.display();
}

void drawNavigationScreen() {
  clearDisplay();

  if (!navigationActive) {
    drawHeader("NAVIGATION");
    printCentered("NOT NAVIGATING", 28, 1);
    display.display();
    return;
  }

  drawHeader(waypoints[navigationWaypoint].name.substring(0, 15));
  display.setTextSize(1);

  // Distance left
  display.setCursor(0, 17);
  display.print("DIST ");
  if (navigationDistance >= 1000) {
    display.print(navigationDistance / 1000.0, 2);
    display.print(" km");
  } else {
    display.print(navigationDistance, 0);
    display.print(" m");
  }

  // Average speed
  display.setCursor(0, 28);
  display.print("AVG  ");
  display.print(getNavigationAverageSpeed(), 1);
  display.print(" km/h");

  // ETA
  double eta = getNavigationETASeconds();
  display.setCursor(0, 39);
  display.print("ETA  ");
  if (eta < 0) {
    display.print("--");
  } else if (eta < 3600) {
    display.print((int)(eta / 60));
    display.print(" min");
  } else {
    display.print((int)(eta / 3600));
    display.print("h ");
    display.print(((int)eta % 3600) / 60);
    display.print("m");
  }

  // Arrival clock time
  display.setCursor(0, 50);
  display.print("ARR ");
  display.print(eta >= 0 ? getArrivalTime(eta) : String("--:--"));

  // Turn hint + heading (or GPS warning)
  display.setCursor(82, 39);
  display.print(gpsFix ? navigationTurn() : String("NO GPS"));
  display.setCursor(88, 50);
  display.print((int)heading);

  display.display();
}

void drawWaypointList() {
  clearDisplay();
  drawHeader("WAYPOINTS");

  if (waypointCount == 0) {
    printCentered("NO WAYPOINTS", 28, 1);
    display.display();
    return;
  }

  if (waypointIndex < 0) waypointIndex = 0;
  if (waypointIndex >= waypointCount) waypointIndex = waypointCount - 1;

  // Show 5 rows, keeping the selected row visible
  int start = waypointIndex;
  if (start > waypointCount - 5) start = max(0, waypointCount - 5);

  for (int i = 0; i < 5; i++) {
    int index = start + i;
    if (index >= waypointCount) break;
    int y = 17 + i * 9;

    if (index == waypointIndex) {
      display.fillRect(0, y - 1, 128, 9, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
    }

    display.setCursor(2, y);
    display.print(index + 1);
    display.print(". ");
    display.print(waypoints[index].name.substring(0, 17));
    display.setTextColor(SSD1306_WHITE);
  }

  display.display();
}

void drawWaypointDetail() {
  // The waypoint may have been deleted from the web page
  if (waypointIndex < 0 || waypointIndex >= waypointCount) {
    currentScreen = SCREEN_WAYPOINTS;
    drawWaypointList();
    return;
  }

  clearDisplay();
  Waypoint &wp = waypoints[waypointIndex];
  drawHeader(wp.name.substring(0, 18));

  display.setTextSize(1);
  display.setCursor(0, 18);
  display.print("LAT ");
  display.print(wp.lat, 6);
  display.setCursor(0, 30);
  display.print("LON ");
  display.print(wp.lon, 6);

  // Distance from here, if we have a fix
  if (gpsFix) {
    double d = distanceMeters(currentLat, currentLon, wp.lat, wp.lon);
    display.setCursor(0, 42);
    display.print("DIST ");
    if (d >= 1000) { display.print(d / 1000.0, 2); display.print(" km"); }
    else           { display.print(d, 0);          display.print(" m"); }
  }

  display.setCursor(0, 56);
  display.print("ENTER=NAV BACK=LIST");

  display.display();
}

const char* menuItems[] = {
  "Navigation",
  "Waypoints",
  "Mark Location",
  "GPS Info",
  "Compass",
  "Calibration",
  "Battery",
  "Wi-Fi"
};

const int menuCount = sizeof(menuItems) / sizeof(menuItems[0]);

void drawMenu() {
  clearDisplay();
  drawHeader("MENU");

  int start = menuIndex;
  if (start > menuCount - 5) start = max(0, menuCount - 5);

  for (int i = 0; i < 5; i++) {
    int index = start + i;
    if (index >= menuCount) break;
    int y = 17 + i * 9;

    if (index == menuIndex) {
      display.fillRect(0, y - 1, 128, 9, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
    }

    display.setCursor(3, y);
    display.print(menuItems[index]);
    display.setTextColor(SSD1306_WHITE);
  }

  display.display();
}

void drawBatteryScreen() {
  clearDisplay();
  drawHeader("BATTERY");

#if BATTERY_SENSE_ENABLED
  float voltage = readBatteryVoltage();
  int percent = batteryPercentage(voltage);

  display.setTextSize(1);
  display.setCursor(0, 20);
  display.print("Voltage: ");
  display.print(voltage, 2);
  display.print(" V");
  display.setCursor(0, 34);
  display.print("Level: ");
  display.print(percent);
  display.print("%");

  // Six-bar battery icon
  display.drawRect(0, 46, 100, 12, SSD1306_WHITE);
  display.fillRect(100, 50, 3, 4, SSD1306_WHITE);
  int bars = map(percent, 0, 100, 0, 6);
  for (int i = 0; i < bars; i++) {
    display.fillRect(3 + i * 16, 49, 13, 6, SSD1306_WHITE);
  }
#else
  printCentered("BATTERY SENSE", 23, 1);
  printCentered("NOT CONNECTED", 38, 1);
#endif

  display.display();
}

void drawWiFiScreen() {
  clearDisplay();
  drawHeader("WI-FI");
  display.setTextSize(1);

  if (!wifiMode) {
    printCentered("WIFI OFF", 28, 2);
    display.display();
    return;
  }

  display.setCursor(0, 18);
  display.print("SSID:");
  display.setCursor(0, 29);
  display.print(WIFI_SSID);
  display.setCursor(0, 40);
  display.print("IP: ");
  display.print(WiFi.softAPIP());
  display.setCursor(0, 53);
  display.print("BACK = OFF");

  display.display();
}

void drawMarkConfirm() {
  clearDisplay();
  drawHeader("MARK LOCATION");

  if (!gpsFix) {
    printCentered("NO GPS FIX", 27, 1);
    display.display();
    return;
  }

  printCentered("SAVE CURRENT", 19, 1);
  printCentered("LOCATION?", 31, 1);
  display.setCursor(10, 50);
  display.print("ENTER YES");
  display.setCursor(80, 50);
  display.print("BACK NO");

  display.display();
}

// ============================================================
// BUTTON ACTIONS
// ============================================================

void onBack() {
  switch (currentScreen) {
    case SCREEN_MAIN:
      break;                                   // nothing to go back to
    case SCREEN_NAVIGATION:
      stopNavigation();
      currentScreen = SCREEN_MAIN;
      break;
    case SCREEN_WAYPOINT_DETAIL:
      currentScreen = SCREEN_WAYPOINTS;
      break;
    case SCREEN_WIFI:
      stopWiFi();                              // also returns to main
      break;
    case SCREEN_MENU:
      currentScreen = SCREEN_MAIN;
      break;
    default:
      currentScreen = SCREEN_MENU;
      break;
  }
}

void onUp() {
  if (currentScreen == SCREEN_MENU) {
    menuIndex = (menuIndex - 1 + menuCount) % menuCount;
  } else if (currentScreen == SCREEN_WAYPOINTS && waypointCount > 0) {
    waypointIndex = (waypointIndex - 1 + waypointCount) % waypointCount;
  }
}

void onDown() {
  if (currentScreen == SCREEN_MENU) {
    menuIndex = (menuIndex + 1) % menuCount;
  } else if (currentScreen == SCREEN_WAYPOINTS && waypointCount > 0) {
    waypointIndex = (waypointIndex + 1) % waypointCount;
  }
}

void onMenuSelect() {
  switch (menuIndex) {
    case 0:  // Navigation
      currentScreen = navigationActive ? SCREEN_NAVIGATION : SCREEN_WAYPOINTS;
      break;
    case 1:  // Waypoints
      waypointIndex = 0;
      currentScreen = SCREEN_WAYPOINTS;
      break;
    case 2:  currentScreen = SCREEN_MARK_CONFIRM; break;
    case 3:  currentScreen = SCREEN_GPS;          break;
    case 4:  currentScreen = SCREEN_COMPASS;      break;
    case 5:  // Calibration
      calibrateCompass();
      currentScreen = SCREEN_COMPASS;
      break;
    case 6:  currentScreen = SCREEN_BATTERY;      break;
    case 7:  startWiFi();                         break;
  }
}

// Short ENTER press (fires on release so it doesn't clash with hold)
void onEnter() {
  switch (currentScreen) {
    case SCREEN_MAIN:
      currentScreen = SCREEN_MENU;
      break;

    case SCREEN_MENU:
      onMenuSelect();
      break;

    case SCREEN_WAYPOINTS:
      if (waypointCount > 0) currentScreen = SCREEN_WAYPOINT_DETAIL;
      break;

    case SCREEN_WAYPOINT_DETAIL:
      startNavigation(waypointIndex);
      break;

    case SCREEN_MARK_CONFIRM:
      if (markCurrentLocation()) {
        showMessage("LOCATION SAVED", waypoints[waypointCount - 1].name, 1500);
        waypointIndex = waypointCount - 1;   // highlight the new mark
        currentScreen = SCREEN_WAYPOINTS;
      } else {
        showMessage("SAVE FAILED", gpsFix ? "List full?" : "No GPS fix", 1200);
        currentScreen = SCREEN_MENU;
      }
      break;

    case SCREEN_COMPASS:
      calibrateCompass();
      break;

    default:
      break;
  }
}

void handleButtons() {
  updateButton(btnUp);
  updateButton(btnDown);
  updateButton(btnEnter);
  updateButton(btnBack);

  if (btnBack.pressed) { onBack(); return; }
  if (btnUp.pressed)   { onUp();   return; }
  if (btnDown.pressed) { onDown(); return; }

  // ENTER: start timing on press
  if (btnEnter.pressed) {
    enterDownAt = millis();
    enterHoldTriggered = false;
  }

  // ENTER held long enough -> Wi-Fi
  if (btnEnter.stable == LOW && !enterHoldTriggered &&
      millis() - enterDownAt >= ENTER_HOLD_MS) {
    enterHoldTriggered = true;
    startWiFi();
  }

  // ENTER released before the hold time -> normal short press
  if (btnEnter.released) {
    if (!enterHoldTriggered) onEnter();
    enterHoldTriggered = false;
  }
}

// ============================================================
// DISPLAY REFRESH (every 150 ms)
// ============================================================

void updateDisplay() {
  static unsigned long lastDisplay = 0;
  if (millis() - lastDisplay < 150) return;
  lastDisplay = millis();

  switch (currentScreen) {
    case SCREEN_MAIN:            drawMainScreen();       break;
    case SCREEN_MENU:            drawMenu();             break;
    case SCREEN_WAYPOINTS:       drawWaypointList();     break;
    case SCREEN_WAYPOINT_DETAIL: drawWaypointDetail();   break;
    case SCREEN_GPS:             drawGPSScreen();        break;
    case SCREEN_COMPASS:         drawCompassScreen();    break;
    case SCREEN_NAVIGATION:      drawNavigationScreen(); break;
    case SCREEN_MARK_CONFIRM:    drawMarkConfirm();      break;
    case SCREEN_BATTERY:         drawBatteryScreen();    break;
    case SCREEN_WIFI:            drawWiFiScreen();       break;
    default:                     drawMainScreen();       break;
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("================================");
  Serial.println("ESP32 NAVIGATOR V4");
  Serial.println("================================");

  // Buttons connect the pin to GND when pressed
  pinMode(BTN_UP,    INPUT_PULLUP);
  pinMode(BTN_DOWN,  INPUT_PULLUP);
  pinMode(BTN_ENTER, INPUT_PULLUP);
  pinMode(BTN_BACK,  INPUT_PULLUP);

  // I2C (OLED + compass share the bus)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  // OLED
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("OLED failed");
    while (true) delay(1000);
  }

  clearDisplay();
  printCentered("NAVIGATOR", 18, 2);
  printCentered("Starting...", 42, 1);
  display.display();
  delay(1000);

  // GPS
  GPS.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("GPS started at 9600");

  // File system (formats on first boot)
  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS failed");
  } else {
    Serial.println("LittleFS ready");
    loadWaypoints();
  }

  // Compass
  compassReady = initCompass();
  loadCompassCalibration();

  // Saved lifetime distance
  loadNavigationDistance();

#if BATTERY_SENSE_ENABLED
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
#endif

  // Wi-Fi starts OFF; routes are registered now, server starts with Wi-Fi
  WiFi.mode(WIFI_OFF);
  wifiMode = false;
  setupWebServer();

  resyncButtons();
  currentScreen = SCREEN_MAIN;
  Serial.println("System ready.");
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  processGPS();            // read GPS bytes, update position / fix
  updateNavigation();      // distance, bearing, arrival
  heading = readHeading(); // compass
  handleButtons();         // UI input

  if (wifiMode) {
    server.handleClient(); // phone web page
  }

  periodicNavigationSave();
  updateDisplay();

  delay(5);
}
