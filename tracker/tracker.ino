// ==========================================================
// ESP32 + SIM808 -> MQTT
// Jeneratör Takip Cihazı — Batarya Optimizeli Firmware
// Tracking (5 dk, 10 sn/mesaj) -> IDLE (4 günde bir wake)
//
// Topics:
//   Telemetry : iot/cihaz-21/telemetry
//   Status    : iot/cihaz-21/status
//   Log       : iot/cihaz-21/log
//   Cmd       : iot/cihaz-21/cmd
// ==========================================================

#define TINY_GSM_MODEM_SIM808
#include <TinyGsmClient.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <esp_sleep.h>
#include <math.h>

// ==========================================================
// KULLANİCİ AYARLARI  (sadece burayı düzenle)
// ==========================================================
#define DEVICE_ID   "cihaz-21"
#define APN         "internet"          // SIM kart APN
#define MQTT_BROKER "your-broker.com"   // MQTT broker adresi
#define MQTT_PORT    1883
#define MQTT_USER   ""
#define MQTT_PASS   ""

// ==========================================================
// PİNLER
// ==========================================================
#define AKU_ADC_PIN      34
#define GEN_PIN          35
#define SIM_PWRKEY_PIN    4
#define SIM_TX_PIN       17
#define SIM_RX_PIN       16

#define SerialMon  Serial
#define SerialAT   Serial1

// ==========================================================
// MQTT TOPICS
// ==========================================================
#define MQTT_TOPIC_TELEMETRY      "iot/" DEVICE_ID "/telemetry"
#define MQTT_TOPIC_STATUS         "iot/" DEVICE_ID "/status"
#define MQTT_TOPIC_LOG            "iot/" DEVICE_ID "/log"
#define MQTT_TOPIC_CMD            "iot/" DEVICE_ID "/cmd"

// ==========================================================
// ZAMANLAMA
// ==========================================================
#define PUBLISH_INTERVAL_TRACK   10000UL   // Jeneratör modunda yayın (10 sn)
#define TRACK_DURATION_MS       300000UL   // Tracking süresi (5 dk)
#define IDLE_INTERVAL_MS    345600000UL    // IDLE uyku arası (4 gün)
#define GPS_WARMUP_MS          3000UL      // GPS ısınma beklemesi
#define GPS_ACQ_WINDOW_NORMAL  60000UL     // Normal akü GPS arama penceresi
#define GPS_ACQ_WINDOW_LOW     30000UL     // Düşük akü GPS arama penceresi
#define GPS_ACQ_WINDOW_CRITICAL    0UL     // Kritik: GPS araması yapma
#define BATTERY_ACTIVE_WINDOW_NORMAL  180000UL  // 3 dk aktif pencere (normal)
#define BATTERY_ACTIVE_WINDOW_LOW      90000UL  // 1.5 dk aktif pencere (düşük)
#define BATTERY_ACTIVE_PUB_MS          60000UL  // Aktif pencerede yayın aralığı
#define BATTERY_HEARTBEAT_NORMAL       60000UL  // Normal heartbeat
#define BATTERY_HEARTBEAT_LOW         300000UL  // Düşük akü heartbeat (5 dk)

// ==========================================================
// AKÜ EŞİKLERİ  (12V Kurşun-Asit için tipik)
// ==========================================================
#define BAT_NORMAL_V    12.0f   // Normal çalışma eşiği
#define BAT_LOW_V       11.5f   // Düşük akü uyarı eşiği
#define BAT_CRITICAL_V  11.0f   // Kritik: kısa uyan-yat döngüsü

// Boşta voltaj ölçümü: modem susturulduktan bu kadar ms sonra ölç
#define BAT_IDLE_MEASURE_DELAY_MS  30000UL

// ==========================================================
// WATCHDOG & DİĞER
// ==========================================================
#define NET_WATCHDOG_MS         1200000UL // 20 dk yanıt yoksa reconnect
#define NET_WATCHDOG_MAX_TRIES  3
#define GEN_STATE_DEBOUNCE_MS   3000UL
#define ADC_REFERENCE_V         3.3f
#define BATTERY_VOLTAGE_SCALE   4.2f   // Gerilim bölücü oranı — karta göre ayarla
#define BATTERY_CAL_GAIN        1.0f
#define BATTERY_CAL_OFFSET_V    0.0f
#define BATTERY_DELTA_V         0.1f
#define GPS_DELTA_DEG           0.0001f // ~10 m eşiği
#define GENERATOR_RATED_KVA     5.0f
#define PREFS_NAMESPACE         "tracker"
#define USE_PWRKEY              1
#define ENABLE_VERBOSE_DEBUG    0

// ==========================================================
// STRUCTS & ENUMs
// ==========================================================
enum DeviceMode  { PRE_FIX, TRACKING, IDLE };
enum PowerPolicy { NORMAL_POLICY, LOW_POLICY, EVENT_ONLY };

struct GPSData {
  bool  fix     = false;
  float lat     = 0.0f;
  float lon     = 0.0f;
  float spd_kmh = 0.0f;
};

struct NetSnapshot {
  int    csq = 99, ber = 99, dbm = -999;
  String oper = "-", lac = "-", cid = "-";
  uint32_t updatedAtMs = 0;
};

// Dinamik akü profili — voltaja göre davranış parametreleri
struct BatteryProfile {
  uint32_t gpsWindowMs;          // GPS arama süresi üst sınırı
  uint32_t activeWindowMs;       // Uyanık kalma süresi
  uint32_t publishIntervalMs;    // Periyodik yayın aralığı
  uint32_t heartbeatIntervalMs;  // Heartbeat aralığı
  bool     modemSleepEnabled;    // Yayın aralarında modem uyku modu
  bool     skipModemIfCritical;  // Kritik voltajda modemi hiç açma
};

// ==========================================================
// GLOBALS
// ==========================================================
TinyGsm       modem(SerialAT);
TinyGsmClient gsmClient(modem);
PubSubClient  mqtt(gsmClient);
Preferences   prefs;

// Zaman
String g_lastUtc          = "-";
String g_lastWakeTime     = "-";
String g_lastSleepTime    = "-";
String g_nextWakeTime     = "-";
String g_lastGenStartTime = "-";
String g_lastGenStopTime  = "-";

// Akü voltaj: yük altı ve boşta
float g_batV_load = 0.0f;
float g_batV_idle = 0.0f;

// Runtime sayaçları
uint32_t g_generatorRuntimeSec = 0;
uint32_t g_batteryRuntimeSec   = 0;
uint32_t generatorOnStartMs    = 0;
uint32_t batteryOnStartMs      = 0;

// Network
uint32_t lastAnyPublishOkMs = 0;
int      netWatchdogStrikes = 0;

// Boot meta
uint32_t g_bootCount  = 0;
String   g_bootReason = "unknown";

// Mode / zamanlama
DeviceMode   mode         = PRE_FIX;
uint32_t     modeStartMs  = 0;
uint32_t     lastPubMs    = 0;
uint32_t     nextIdlePublish = 0;

// Fix hafızası
bool    g_lastFixValid = false;
float   g_lastFixLat   = 0.0f;
float   g_lastFixLon   = 0.0f;
float   g_lastFixSpd   = 0.0f;

// Durum bayrakları
bool         lastGenState     = false;
bool         firstFixReported = false;
PowerPolicy  g_powerPolicy    = NORMAL_POLICY;

// Telemetry delta izleme
bool     g_hasLastTelemetry  = false;
bool     g_lastTeleGenerator = false;
bool     g_lastTeleFix       = false;
float    g_lastTeleLat       = 0.0f;
float    g_lastTeleLon       = 0.0f;
float    g_lastTeleBatV      = 0.0f;
uint32_t g_lastTelemetryMs   = 0;

NetSnapshot g_netSnapshot;

// ==========================================================
// YARDIMCI: Akü voltaj ölçümü (yük altı — anlık)
// ==========================================================
static float readBatteryVoltage() {
  const uint16_t raw  = analogRead(AKU_ADC_PIN);
  const float    pinV = (raw / 4095.0f) * ADC_REFERENCE_V;
  const float    estV = pinV * BATTERY_VOLTAGE_SCALE;
  return (estV * BATTERY_CAL_GAIN) + BATTERY_CAL_OFFSET_V;
}

// "Boşta voltaj" ölçümü:
// Modem CSCLK=2 (derin uyku) durumuna alındıktan BAT_IDLE_MEASURE_DELAY_MS
// sonra ölçülür. Yük çökmesini gerçek deşarjdan ayırt eder.
static float measureBatteryVoltageIdle() {
  SerialAT.print("AT+CSCLK=2\r");
  delay(200);
  const uint32_t t0 = millis();
  while (millis() - t0 < BAT_IDLE_MEASURE_DELAY_MS) {
    delay(500);
    if (SerialMon.available()) SerialMon.read(); // konsol akışını temiz tut
  }
  const float v = readBatteryVoltage();
  SerialAT.print("AT+CSCLK=0\r");
  delay(300);
  return v;
}

static bool isGeneratorActive()  { return digitalRead(GEN_PIN) == HIGH; }
static bool isBatteryCritical(float v) { return (v > 0.5f) && (v < BAT_CRITICAL_V); }
static bool isBatteryLow(float v)      { return (v > 0.5f) && (v < BAT_LOW_V); }

// ==========================================================
// DİNAMİK AKÜ PROFİLİ
// Voltaja göre GPS penceresi, aktif pencere ve heartbeat aralığı döner.
// ==========================================================
static BatteryProfile getBatteryProfile(float batV) {
  if (isBatteryCritical(batV)) {
    // Kritik: modemi mümkün olduğunca kapalı tut
    return {
      /* gpsWindowMs         */ GPS_ACQ_WINDOW_CRITICAL,
      /* activeWindowMs      */ 0UL,
      /* publishIntervalMs   */ 0UL,
      /* heartbeatIntervalMs */ 0UL,
      /* modemSleepEnabled   */ true,
      /* skipModemIfCritical */ true
    };
  } else if (isBatteryLow(batV)) {
    // Düşük: kısa GPS penceresi, az yayın
    return {
      /* gpsWindowMs         */ GPS_ACQ_WINDOW_LOW,
      /* activeWindowMs      */ BATTERY_ACTIVE_WINDOW_LOW,
      /* publishIntervalMs   */ BATTERY_ACTIVE_PUB_MS * 2UL,  // 2x seyrek
      /* heartbeatIntervalMs */ BATTERY_HEARTBEAT_LOW,
      /* modemSleepEnabled   */ true,
      /* skipModemIfCritical */ false
    };
  } else {
    // Normal
    return {
      /* gpsWindowMs         */ GPS_ACQ_WINDOW_NORMAL,
      /* activeWindowMs      */ BATTERY_ACTIVE_WINDOW_NORMAL,
      /* publishIntervalMs   */ BATTERY_ACTIVE_PUB_MS,
      /* heartbeatIntervalMs */ BATTERY_HEARTBEAT_NORMAL,
      /* modemSleepEnabled   */ false,
      /* skipModemIfCritical */ false
    };
  }
}

// ==========================================================
// GÜÇ POLİTİKASI GÜNCELLEMESİ
// ==========================================================
static void updatePowerPolicy(bool generatorActive, float batV) {
  if (generatorActive) {
    g_powerPolicy = NORMAL_POLICY;
    return;
  }
  if (isBatteryCritical(batV)) {
    g_powerPolicy = EVENT_ONLY;
  } else if (isBatteryLow(batV)) {
    g_powerPolicy = LOW_POLICY;
  } else {
    g_powerPolicy = NORMAL_POLICY;
  }
}

// ==========================================================
// PERSISTENCE
// ==========================================================
static void persistPowerState() {
  prefs.begin(PREFS_NAMESPACE, false);
  prefs.putULong("gen_runtime_sec", g_generatorRuntimeSec);
  prefs.putULong("bat_runtime_sec", g_batteryRuntimeSec);
  prefs.putString("gen_last_start", g_lastGenStartTime);
  prefs.putString("gen_last_stop",  g_lastGenStopTime);
  prefs.putString("last_wake_time", g_lastWakeTime);
  prefs.putString("last_sleep_time",g_lastSleepTime);
  prefs.putString("next_wake_time", g_nextWakeTime);
  prefs.end();
}

static void loadPersistedState() {
  prefs.begin(PREFS_NAMESPACE, true);
  g_generatorRuntimeSec = prefs.getULong("gen_runtime_sec", 0);
  g_batteryRuntimeSec   = prefs.getULong("bat_runtime_sec", 0);
  g_lastGenStartTime    = prefs.getString("gen_last_start", "-");
  g_lastGenStopTime     = prefs.getString("gen_last_stop",  "-");
  g_lastWakeTime        = prefs.getString("last_wake_time", "-");
  g_lastSleepTime       = prefs.getString("last_sleep_time","-");
  g_nextWakeTime        = prefs.getString("next_wake_time", "-");
  g_bootCount           = prefs.getULong("boot_count", 0) + 1;
  g_lastFixValid        = prefs.getBool("last_fix_valid", false);
  g_lastFixLat          = prefs.getFloat("last_fix_lat", 0.0f);
  g_lastFixLon          = prefs.getFloat("last_fix_lon", 0.0f);
  g_lastFixSpd          = prefs.getFloat("last_fix_spd", 0.0f);
  prefs.end();

  prefs.begin(PREFS_NAMESPACE, false);
  prefs.putULong("boot_count", g_bootCount);
  prefs.end();
}

// ==========================================================
// MODEM YARDIMCILARI
// ==========================================================
static bool sendATWaitOK(const char* cmd, uint32_t timeoutMs) {
  while (SerialAT.available()) SerialAT.read();
  SerialAT.print(cmd); SerialAT.print("\r");
  const uint32_t t0 = millis();
  String s;
  while (millis() - t0 < timeoutMs) {
    while (SerialAT.available()) s += (char)SerialAT.read();
    if (s.indexOf("OK") >= 0) return true;
    if (s.indexOf("ERROR") >= 0) return false;
  }
  return false;
}

static bool beginModemAutoBaud() {
  SerialAT.begin(9600, SERIAL_8N1, SIM_RX_PIN, SIM_TX_PIN);
  delay(100);
  for (int i = 0; i < 5; i++) {
    if (sendATWaitOK("AT", 500)) return true;
    delay(300);
  }
  return false;
}

#if USE_PWRKEY
static void pressPwrKey() {
  pinMode(SIM_PWRKEY_PIN, OUTPUT);
  digitalWrite(SIM_PWRKEY_PIN, HIGH);
  delay(1200);
  digitalWrite(SIM_PWRKEY_PIN, LOW);
  delay(2000);
}
#endif

// Akü modunda modem uykuya alır (AT+CSCLK=2) — yayın aralarında kullan
static void modemEnterSleep() {
  sendATWaitOK("AT+CSCLK=2", 500);
}

// Modem uykudan çıkarır (UART aktivitesi ile)
static void modemExitSleep() {
  SerialAT.print("\r");
  delay(200);
  sendATWaitOK("AT+CSCLK=0", 500);
  delay(300);
}

// Deep sleep öncesi modemi düzgün kapat (güç tasarrufu + veri bütünlüğü)
static void modemShutdown() {
  mqtt.disconnect();
  delay(200);
  sendATWaitOK("AT+CGNSPWR=0", 1000); // GPS kapat
  sendATWaitOK("AT+SAPBR=0,1",  1500); // GPRS kapat
  sendATWaitOK("AT+CPOWD=1",    3000); // Modem güç kapatma
  delay(1000);
}

// ==========================================================
// GPRS & MQTT
// ==========================================================
static void ensureGPRS() {
  if (modem.isGprsConnected()) return;
  SerialMon.println("[GPRS] Bağlanılıyor...");
  for (int i = 0; i < 5; i++) {
    if (modem.gprsConnect(APN, "", "")) {
      SerialMon.println("[GPRS] Bağlantı OK");
      return;
    }
    delay(3000);
  }
  SerialMon.println("[GPRS] Bağlantı BAŞARISIZ");
}

static bool connectMQTT() {
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setKeepAlive(60);
  if (mqtt.connect(DEVICE_ID, MQTT_USER, MQTT_PASS)) {
    SerialMon.println("[MQTT] Bağlantı OK");
    lastAnyPublishOkMs = millis();
    return true;
  }
  SerialMon.print("[MQTT] Bağlantı başarısız, rc=");
  SerialMon.println(mqtt.state());
  return false;
}

static void logMessage(const String& msg) {
  SerialMon.println(msg);
  if (mqtt.connected()) {
    String payload = "{\"log\":\"" + msg + "\",\"utc\":\"" + g_lastUtc + "\"}";
    mqtt.publish(MQTT_TOPIC_LOG, payload.c_str(), false);
  }
}

// ==========================================================
// SİNYAL & OPERATÖR
// ==========================================================
static bool readCSQ_BER(int& csq, int& ber) {
  while (SerialAT.available()) SerialAT.read();
  SerialAT.print("AT+CSQ\r");
  const uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    if (SerialAT.find("+CSQ: ")) {
      String line = SerialAT.readStringUntil('\n'); line.trim();
      int c = line.indexOf(',');
      if (c > 0) {
        csq = line.substring(0, c).toInt();
        ber = line.substring(c + 1).toInt();
        return true;
      }
    }
  }
  return false;
}

static int csqToDbm(int csq) { return (csq == 99) ? -999 : (-113 + 2 * csq); }

static String readOperator() {
  while (SerialAT.available()) SerialAT.read();
  SerialAT.print("AT+COPS?\r");
  const uint32_t t0 = millis(); String s;
  while (millis() - t0 < 1500) {
    if (SerialAT.available()) s += (char)SerialAT.read();
    if (s.indexOf("+COPS:") >= 0 && s.indexOf("OK") >= 0) break;
  }
  int q1 = s.indexOf('"'), q2 = s.indexOf('"', q1 + 1);
  return (q1 >= 0 && q2 > q1) ? s.substring(q1 + 1, q2) : String("-");
}

static bool readLacCid(String& lac, String& cid) {
  while (SerialAT.available()) SerialAT.read();
  SerialAT.print("AT+CREG?\r");
  const uint32_t t0 = millis(); String s;
  while (millis() - t0 < 1500) {
    if (SerialAT.available()) s += (char)SerialAT.read();
    if (s.indexOf("+CREG:") >= 0 && s.indexOf("OK") >= 0) break;
  }
  int q1 = s.indexOf('"'), q2 = s.indexOf('"', q1 + 1);
  int q3 = s.indexOf('"', q2 + 1), q4 = s.indexOf('"', q3 + 1);
  if (q1 >= 0 && q2 > q1 && q3 >= 0 && q4 > q3) {
    lac = s.substring(q1 + 1, q2);
    cid = s.substring(q3 + 1, q4);
    return true;
  }
  return false;
}

// ==========================================================
// STATUS PUBLISH
// ==========================================================
static void publishStatus(const String& json) {
  if (!mqtt.connected()) {
    if (!modem.isGprsConnected()) ensureGPRS();
    connectMQTT();
  }
  if (mqtt.connected()) {
    mqtt.publish(MQTT_TOPIC_STATUS, json.c_str(), false);
    lastAnyPublishOkMs = millis();
  }
  SerialMon.println(String("[STATUS] ") + json);
}

// ==========================================================
// UTC PARSE & GÜNCELLEME
// ==========================================================
static bool parseCgnsinfUtcToIso(const String& field) {
  if (field.length() < 14) return false;
  int y  = field.substring(0, 4).toInt();
  int mo = field.substring(4, 6).toInt();
  int d  = field.substring(6, 8).toInt();
  int h  = field.substring(8, 10).toInt();
  int mi = field.substring(10, 12).toInt();
  int se = field.substring(12, 14).toInt();
  if (y < 2020 || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 || se > 59) return false;
  char buf[24];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02dZ", y, mo, d, h, mi, se);
  g_lastUtc = String(buf);
  return true;
}

static bool updateUtcFromGnss() {
  while (SerialAT.available()) SerialAT.read();
  SerialAT.print("AT+CGNSINF\r");
  const uint32_t t0 = millis(); String s;
  while (millis() - t0 < 1500) {
    while (SerialAT.available()) s += (char)SerialAT.read();
    if (s.indexOf("OK") >= 0 || s.indexOf("ERROR") >= 0) break;
  }
  int p = s.indexOf("+CGNSINF:");
  if (p >= 0) {
    int c1 = s.indexOf(',', p);
    int c2 = (c1 >= 0) ? s.indexOf(',', c1 + 1) : -1;
    int c3 = (c2 >= 0) ? s.indexOf(',', c2 + 1) : -1;
    if (c3 >= 0) {
      String utcField = s.substring(c2 + 1, c3); utcField.trim();
      if (parseCgnsinfUtcToIso(utcField)) {
        logMessage(String("[UTC] CGNSINF -> ") + g_lastUtc);
        return true;
      }
    }
  }

  // Fallback: AT+CGPSINF=2
  while (SerialAT.available()) SerialAT.read();
  SerialAT.print("AT+CGPSINF=2\r");
  const uint32_t t1 = millis(); s = "";
  while (millis() - t1 < 1500) {
    while (SerialAT.available()) s += (char)SerialAT.read();
    if (s.indexOf("OK") >= 0 || s.indexOf("ERROR") >= 0) break;
  }
  int q = s.indexOf(":");
  if (q >= 0) {
    int a1 = s.indexOf(',', q + 1); if (a1 < 0) goto fail;
    int a2 = s.indexOf(',', a1 + 1); if (a2 < 0) goto fail;
    String hhmmss = s.substring(a1 + 1, a2); hhmmss.trim();
    int a3 = s.indexOf(',', a2 + 1); if (a3 < 0) goto fail;
    String ddmmyy = s.substring(a2 + 1, a3); ddmmyy.trim();
    if (hhmmss.length() >= 6 && ddmmyy.length() >= 6) {
      int h  = hhmmss.substring(0, 2).toInt();
      int mi = hhmmss.substring(2, 4).toInt();
      int se = hhmmss.substring(4, 6).toInt();
      int d  = ddmmyy.substring(0, 2).toInt();
      int mo = ddmmyy.substring(2, 4).toInt();
      int y  = 2000 + ddmmyy.substring(4, 6).toInt();
      if (y >= 2020 && mo >= 1 && mo <= 12 && d >= 1 && d <= 31 && h < 24 && mi < 60 && se < 60) {
        char buf[24];
        snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02dZ", y, mo, d, h, mi, se);
        g_lastUtc = String(buf);
        logMessage(String("[UTC] CGPSINF=2 -> ") + g_lastUtc);
        return true;
      }
    }
  }
fail:
  logMessage("[UTC] Güncelleme başarısız, son değer korunuyor");
  return false;
}

// ==========================================================
// UTC -> Türkiye Saati (UTC+3)
// ==========================================================
static String getLocalTimeFromUtc(const String& utc) {
  if (utc.length() < 20) return utc;
  int y  = utc.substring(0, 4).toInt();
  int mo = utc.substring(5, 7).toInt();
  int d  = utc.substring(8, 10).toInt();
  int h  = utc.substring(11, 13).toInt();
  int mi = utc.substring(14, 16).toInt();
  int s  = utc.substring(17, 19).toInt();
  h += 3;
  if (h >= 24) { h -= 24; d++; }
  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d", y, mo, d, h, mi, s);
  return String(buf);
}

// ==========================================================
// JSON ÜRETİCİ — Birleşik (nested + flat alanlar)
// ==========================================================
static String makeJsonUnified(bool fix, float lat, float lon, float spdKmh,
                               int csq, int ber, int dbm,
                               const String& oper, const String& lac, const String& cid,
                               bool generatorRunning,
                               uint32_t totalGenSec, uint32_t totalBatSec,
                               float batVLoad, float batVIdle) {
  const String powerSource = generatorRunning ? "generator" : "battery";
  const float  genHours    = totalGenSec / 3600.0f;
  const float  batHours    = totalBatSec / 3600.0f;
  const bool   batteryLow      = isBatteryLow(batVLoad);
  const bool   batteryCritical = isBatteryCritical(batVLoad);

  String p = "{";
  p += "\"deviceId\":\"" DEVICE_ID "\",";
  p += "\"source\":\"live\",";
  p += "\"telemetry_utc\":\"" + g_lastUtc + "\",";
  p += "\"telemetry_local\":\"" + getLocalTimeFromUtc(g_lastUtc) + "\",";
  p += "\"boot_count\":" + String(g_bootCount) + ",";
  p += "\"boot_reason\":\"" + g_bootReason + "\",";
  p += "\"power_source\":\"" + powerSource + "\",";
  p += "\"generator_running\":" + String(generatorRunning ? "true" : "false") + ",";
  p += "\"generator_rated_kva\":" + String(GENERATOR_RATED_KVA, 1) + ",";
  p += "\"gen_hours\":" + String(genHours, 2) + ",";
  p += "\"bat_hours\":" + String(batHours, 2) + ",";
  p += "\"generator_last_start_utc\":\"" + g_lastGenStartTime + "\",";
  p += "\"generator_last_stop_utc\":\"" + g_lastGenStopTime + "\",";

  // Akü voltaj: yük altı ve boşta — deşarj vs çökme ayrıştırma
  p += "\"battery_v_load\":" + String(batVLoad, 3) + ",";
  p += "\"battery_v_idle\":" + String(batVIdle, 3) + ",";
  p += "\"battery_low\":" + String(batteryLow ? "true" : "false") + ",";
  p += "\"battery_critical\":" + String(batteryCritical ? "true" : "false") + ",";

  // GPS nesnesi
  p += "\"gps\":{";
  p += "\"fix\":" + String(fix ? "true" : "false") + ",";
  p += "\"method\":\"" + String(fix ? "GPS" : (g_lastFixValid ? "LAST_FIX" : "NO_FIX")) + "\",";
  p += "\"utc\":\"" + g_lastUtc + "\",";
  p += "\"lat\":" + String(lat, 6) + ",";
  p += "\"lon\":" + String(lon, 6) + ",";
  p += "\"speed_kmh\":" + String(spdKmh, 2);
  p += "},";

  // Sinyal nesnesi
  p += "\"signal\":{\"csq\":" + String(csq) + ",\"ber\":" + String(ber) + ",\"dbm\":" + String(dbm) + "},";
  p += "\"net\":{\"operator\":\"" + oper + "\",\"lac\":\"" + lac + "\",\"cid\":\"" + cid + "\"}";
  p += "}";
  return p;
}

// ==========================================================
// GPS OKUMA
// ==========================================================
static bool readGPS(GPSData& g) {
  float lat, lon, spd, alt, acc;
  int   vsat, usat, y, mo, d, h, mi, s;
  bool ok = modem.getGPS(&lat, &lon, &spd, &alt, &vsat, &usat, &acc, &y, &mo, &d, &h, &mi, &s);
  if (!ok) return false;
  g.fix     = (lat != 0.0f || lon != 0.0f);
  g.lat     = lat;
  g.lon     = lon;
  g.spd_kmh = spd * 3.6f;
  if (g.fix) {
    g_lastFixValid = true;
    g_lastFixLat   = lat;
    g_lastFixLon   = lon;
    g_lastFixSpd   = g.spd_kmh;
    prefs.begin(PREFS_NAMESPACE, false);
    prefs.putBool("last_fix_valid", true);
    prefs.putFloat("last_fix_lat", lat);
    prefs.putFloat("last_fix_lon", lon);
    prefs.putFloat("last_fix_spd", g.spd_kmh);
    prefs.end();
  }
  return true;
}

// ==========================================================
// NET SNAPSHOT (120 sn önbellek)
// ==========================================================
static NetSnapshot getNetSnapshot(bool forceRefresh) {
  const uint32_t now = millis();
  if (!forceRefresh && (now - g_netSnapshot.updatedAtMs) < 120000UL) {
    return g_netSnapshot;
  }
  int csq = 99, ber = 99;
  readCSQ_BER(csq, ber);
  g_netSnapshot.csq  = csq;
  g_netSnapshot.ber  = ber;
  g_netSnapshot.dbm  = csqToDbm(csq);
  g_netSnapshot.oper = readOperator();
  g_netSnapshot.lac  = "-";
  g_netSnapshot.cid  = "-";
  readLacCid(g_netSnapshot.lac, g_netSnapshot.cid);
  g_netSnapshot.updatedAtMs = now;
  return g_netSnapshot;
}

// ==========================================================
// TELEMETRİ YAYINLAMA
// ==========================================================
static bool shouldPublishTelemetry(const GPSData& g, bool generatorActiveNow,
                                   float batV, bool forcePublish) {
  const uint32_t now = millis();
  if (forcePublish || !g_hasLastTelemetry) return true;
  if (generatorActiveNow != g_lastTeleGenerator) return true;
  if (g.fix != g_lastTeleFix) return true;
  if (generatorActiveNow && (now - g_lastTelemetryMs >= BATTERY_HEARTBEAT_NORMAL)) return true;
  if (g.fix && g_lastTeleFix) {
    if (fabsf(g.lat - g_lastTeleLat) > GPS_DELTA_DEG ||
        fabsf(g.lon - g_lastTeleLon) > GPS_DELTA_DEG) return true;
  }
  if (!generatorActiveNow && g_lastTeleBatV > 0.0f && batV > 0.0f &&
      fabsf(batV - g_lastTeleBatV) >= BATTERY_DELTA_V) return true;
  return false;
}

static void recordTelemetrySent(const GPSData& g, bool generatorActiveNow, float batV) {
  g_hasLastTelemetry  = true;
  g_lastTeleGenerator = generatorActiveNow;
  g_lastTeleFix       = g.fix;
  g_lastTeleLat       = g.lat;
  g_lastTeleLon       = g.lon;
  g_lastTeleBatV      = batV;
  g_lastTelemetryMs   = millis();
}

static void publishTelemetry(const GPSData& gps, bool forcePublish = false) {
  const bool generatorActive = isGeneratorActive();

  // Jeneratör aktifken voltaj ölçümünü devre dışı bırak (geçersiz)
  const float batVLoad = generatorActive ? -1.0f : readBatteryVoltage();
  g_batV_load = batVLoad;

  if (!shouldPublishTelemetry(gps, generatorActive, batVLoad, forcePublish)) return;

  if (!mqtt.connected()) {
    if (!modem.isGprsConnected()) ensureGPRS();
    connectMQTT();
  }
  if (!mqtt.connected()) return;

  NetSnapshot net = getNetSnapshot(forcePublish);

  GPSData pub = gps;
  // Fix yoksa son bilinen konumu kullan (web harita marker kaybolmasın)
  if (!pub.fix && g_lastFixValid) {
    pub.lat     = g_lastFixLat;
    pub.lon     = g_lastFixLon;
    pub.spd_kmh = g_lastFixSpd;
  }

  uint32_t totalGenSec = g_generatorRuntimeSec +
      (generatorActive && generatorOnStartMs > 0 ? (millis() - generatorOnStartMs) / 1000 : 0);
  uint32_t totalBatSec = g_batteryRuntimeSec +
      (!generatorActive && batteryOnStartMs > 0 ? (millis() - batteryOnStartMs) / 1000 : 0);

  // bat_v_idle: daha önce ölçülmüşse kullan; jeneratöre geçişte -1
  const float batVIdle = generatorActive ? -1.0f : g_batV_idle;

  String json = makeJsonUnified(pub.fix, pub.lat, pub.lon, pub.spd_kmh,
                                net.csq, net.ber, net.dbm,
                                net.oper, net.lac, net.cid,
                                generatorActive, totalGenSec, totalBatSec,
                                batVLoad, batVIdle);

  if (mqtt.publish(MQTT_TOPIC_TELEMETRY, json.c_str(), false)) {
    lastAnyPublishOkMs = millis();
    recordTelemetrySent(pub, generatorActive, batVLoad);
    SerialMon.println("[TEL] Yayınlandı OK");
  } else {
    SerialMon.println("[TEL] Yayın BAŞARISIZ");
  }
}

// ==========================================================
// SONRAKI UYANMA ZAMANI HESAPLA
// ==========================================================
static void computeNextWakeTime() {
  if (g_lastUtc == "-") return;
  uint32_t h  = g_lastUtc.substring(11, 13).toInt();
  uint32_t m  = g_lastUtc.substring(14, 16).toInt();
  uint32_t d  = g_lastUtc.substring(8, 10).toInt();
  uint32_t mo = g_lastUtc.substring(5, 7).toInt();
  uint32_t y  = g_lastUtc.substring(0, 4).toInt();
  uint32_t addDays = IDLE_INTERVAL_MS / (24UL * 60UL * 60UL * 1000UL);
  d += addDays;
  if (d > 28) {
    bool shortMonth = (mo == 2 || mo == 4 || mo == 6 || mo == 9 || mo == 11);
    if (shortMonth && d > 30) { d = 1; mo++; }
    else if (!shortMonth && d > 31) { d = 1; mo++; }
    if (mo > 12) { mo = 1; y++; }
  }
  char buf[24];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02dZ", y, mo, d, h, m, 0);
  g_nextWakeTime = String(buf);
}

// ==========================================================
// DEEP SLEEP GİRİŞİ — Tüm periferiler kapatılır
// ==========================================================
static void goToDeepSleep(const String& reason, bool persist) {
  logMessage(reason);

  g_lastSleepTime = g_lastUtc;
  computeNextWakeTime();

  if (persist) persistPowerState();

  modemShutdown();

  publishStatus(String("{\"event\":\"sleep_enter\",\"utc\":\"") + g_lastUtc +
                "\",\"next_wake\":\"" + g_nextWakeTime + "\"}");

  delay(500);
  mqtt.disconnect();

  esp_sleep_enable_ext0_wakeup((gpio_num_t)GEN_PIN, 1);
  esp_sleep_enable_timer_wakeup((uint64_t)IDLE_INTERVAL_MS * 1000ULL);

  SerialMon.println("[SLEEP] Deep sleep başlatılıyor...");
  SerialMon.flush();
  esp_deep_sleep_start();
}

// ==========================================================
// SETUP
// ==========================================================
void setup() {
  SerialMon.begin(115200);
  delay(200);

  analogReadResolution(12);
  analogSetPinAttenuation(AKU_ADC_PIN, ADC_11db);
  pinMode(AKU_ADC_PIN, INPUT);
  pinMode(GEN_PIN, INPUT);

  loadPersistedState();
  firstFixReported = false;

  esp_sleep_wakeup_cause_t wakeReason = esp_sleep_get_wakeup_cause();
  switch (wakeReason) {
    case ESP_SLEEP_WAKEUP_EXT0:
      g_bootReason = "gpio_gen";
      SerialMon.println("[WAKE] Jeneratör GPIO tetikledi");
      break;
    case ESP_SLEEP_WAKEUP_TIMER:
      g_bootReason = "timer";
      SerialMon.println("[WAKE] Zamanlayıcı uyandırdı");
      break;
    default:
      g_bootReason = "normal";
      SerialMon.println("[WAKE] Normal/bilinmeyen neden");
      break;
  }

  esp_sleep_enable_ext0_wakeup((gpio_num_t)GEN_PIN, 1);
  lastGenState = isGeneratorActive();

  // Zamanlayıcıyla uyanan, jeneratörsüz, kritik akü => anında geri uyu
  if (!lastGenState && wakeReason == ESP_SLEEP_WAKEUP_TIMER) {
    const float quickBatV = readBatteryVoltage();
    g_batV_load = quickBatV;
    if (isBatteryCritical(quickBatV)) {
      SerialMon.print("[POWER] Kritik akü (");
      SerialMon.print(quickBatV, 2);
      SerialMon.println("V), tekrar deep sleep");
      esp_sleep_enable_ext0_wakeup((gpio_num_t)GEN_PIN, 1);
      esp_sleep_enable_timer_wakeup((uint64_t)IDLE_INTERVAL_MS * 1000ULL);
      SerialMon.flush();
      esp_deep_sleep_start();
    }
    SerialMon.print("[POWER] Akü uygun (");
    SerialMon.print(quickBatV, 2);
    SerialMon.println("V), devam ediliyor");
  }

  SerialMon.println("[FW] Generator Tracker — Batarya Optimizeli");

  // Modem başlatma
  if (!beginModemAutoBaud()) {
    SerialMon.println("[MODEM] AT yanıt yok, PWRKEY ile açılıyor...");
#if USE_PWRKEY
    pressPwrKey();
#endif
    delay(1000);
    if (!beginModemAutoBaud()) SerialMon.println("[MODEM] Hala yanıt yok!");
  }

  if (!modem.init()) SerialMon.println("[MODEM] init FAIL");
  else SerialMon.println(String("[MODEM] ") + modem.getModemInfo());

  sendATWaitOK("AT+CSCLK=0", 1000); // Normal çalışma — uyku yok
  sendATWaitOK("AT+CFUN=1",  2000);

  ensureGPRS();
  if (modem.enableGPS()) SerialMon.println("[GPS] Açık");
  else SerialMon.println("[GPS] Açma başarısız");

  updateUtcFromGnss();
  g_lastWakeTime = g_lastUtc;
  SerialMon.println("[WAKE] Uyanma zamanı: " + g_lastWakeTime);

  for (int i = 0; i < 5 && !mqtt.connected(); i++) {
    if (!modem.isGprsConnected()) ensureGPRS();
    if (!mqtt.connected()) connectMQTT();
    delay(1500);
  }

  publishStatus(String("{\"event\":\"boot\",\"reason\":\"") + g_bootReason +
                "\",\"boot_count\":" + String(g_bootCount) +
                ",\"bat_v\":" + String(g_batV_load, 3) + "}");

  if (wakeReason == ESP_SLEEP_WAKEUP_EXT0) {
    publishStatus("{\"event\":\"generator_wake\",\"msg\":\"Jeneratör GPIO ile uyanıldı\"}");
  }

  mode        = PRE_FIX;
  modeStartMs = millis();

  bool genPinState = isGeneratorActive();
  if (genPinState) {
    SerialMon.println("[BOOT] Jeneratör aktif -> TRACKING");
    mode             = TRACKING;
    modeStartMs      = millis();
    generatorOnStartMs = millis();

    modem.enableGPS();
    delay(GPS_WARMUP_MS);

    GPSData g = {};
    const uint32_t t0 = millis();
    while (millis() - t0 < GPS_ACQ_WINDOW_NORMAL) {
      if (readGPS(g) && g.fix) break;
      delay(500);
    }

    updateUtcFromGnss();
    g_lastGenStartTime = g_lastUtc;
    g_lastWakeTime     = g_lastUtc;

    publishStatus(String("{\"event\":\"gen_on\",\"gen_start_utc\":\"") + g_lastGenStartTime +
                  "\",\"gen_start_local\":\"" + getLocalTimeFromUtc(g_lastGenStartTime) + "\"}");
    publishTelemetry(g, true);
  } else {
    batteryOnStartMs = millis();
    SerialMon.println("[BOOT] Akü modu, sayaç başlatıldı");
  }

  lastAnyPublishOkMs = millis();
}

// ==========================================================
// LOOP
// ==========================================================
void loop() {
  if (mqtt.connected()) mqtt.loop();

  const uint32_t now = millis();

  // --- Jeneratör durumu: debounce ---
  bool generatorActive = isGeneratorActive();
  const bool externalPowerPresent = generatorActive;
  const float batteryVoltage = externalPowerPresent ? -1.0f : readBatteryVoltage();
  g_batV_load = batteryVoltage;
  updatePowerPolicy(generatorActive, batteryVoltage);

  static bool     stableGeneratorState   = false;
  static bool     rawGeneratorState      = false;
  static uint32_t rawGeneratorChangedAt  = 0;
  if (generatorActive != rawGeneratorState) {
    rawGeneratorState    = generatorActive;
    rawGeneratorChangedAt = millis();
  }
  if ((millis() - rawGeneratorChangedAt) >= GEN_STATE_DEBOUNCE_MS) {
    stableGeneratorState = rawGeneratorState;
  }
  generatorActive = stableGeneratorState;

  if (generatorActive && generatorOnStartMs == 0) {
    generatorOnStartMs = millis();
    SerialMon.println("[RUNTIME] Jeneratör aktif, sayaç başlatıldı");
  }

#if ENABLE_VERBOSE_DEBUG
  static uint32_t dbgT = 0;
  if (millis() - dbgT > 2000) {
    dbgT = millis();
    SerialMon.print("[DBG] gen="); SerialMon.print(generatorActive);
    SerialMon.print(" batV="); SerialMon.print(batteryVoltage, 3);
    SerialMon.print(" policy="); SerialMon.println(g_powerPolicy);
  }
#endif

  // --- Kritik akü -> anında uyu ---
  if (!externalPowerPresent && isBatteryCritical(batteryVoltage)) {
    publishStatus(String("{\"event\":\"battery_critical\",\"v_load\":") +
                  String(batteryVoltage, 3) + "}");
    goToDeepSleep("[SLEEP] Kritik akü -> deep sleep", true);
  }

  // --- Beslenme değişikliği ---
  if (generatorActive != lastGenState) {
    if (generatorActive) {
      // Aküden jeneratöre geçiş
      updateUtcFromGnss();
      g_lastGenStartTime = g_lastUtc;
      if (batteryOnStartMs > 0) {
        g_batteryRuntimeSec += (millis() - batteryOnStartMs) / 1000;
        batteryOnStartMs = 0;
      }
      if (generatorOnStartMs == 0) generatorOnStartMs = millis();
      persistPowerState();
      publishStatus(String("{\"event\":\"gen_on\",\"gen_start_utc\":\"") + g_lastGenStartTime +
                    "\",\"gen_start_local\":\"" + getLocalTimeFromUtc(g_lastGenStartTime) + "\"}");
      if (!modem.isGprsConnected()) ensureGPRS();
      if (!mqtt.connected()) connectMQTT();
    } else {
      // Jeneratörden aküye geçiş
      updateUtcFromGnss();
      g_lastGenStopTime = g_lastUtc;
      if (generatorOnStartMs > 0) {
        g_generatorRuntimeSec += (millis() - generatorOnStartMs) / 1000;
        generatorOnStartMs = 0;
      }
      if (batteryOnStartMs == 0) batteryOnStartMs = millis();
      persistPowerState();
      publishStatus(String("{\"event\":\"gen_off\",\"gen_stop_utc\":\"") + g_lastGenStopTime +
                    "\",\"gen_stop_local\":\"" + getLocalTimeFromUtc(g_lastGenStopTime) + "\"}");
      if (!modem.isGprsConnected()) ensureGPRS();
      if (!mqtt.connected()) connectMQTT();
    }
    lastGenState = generatorActive;
  }

  // --- Jeneratör açıldı: TRACKING moduna gir ---
  if (generatorActive && mode != TRACKING) {
    SerialMon.println("[MODE] Jeneratör aktif -> TRACKING");
    mode      = TRACKING;
    modeStartMs = now;
    modem.enableGPS();
    lastPubMs = 0;
  }

  // --- Jeneratör kapandı: aktif akü penceresi + deep sleep ---
  if (!generatorActive && mode != IDLE) {
    SerialMon.println("[MODE] Jeneratör kapandı -> IDLE + akü aktif penceresi");

    if (generatorOnStartMs > 0) {
      g_generatorRuntimeSec += (millis() - generatorOnStartMs) / 1000;
      generatorOnStartMs = 0;
      prefs.begin(PREFS_NAMESPACE, false);
      prefs.putULong("gen_runtime_sec", g_generatorRuntimeSec);
      prefs.putString("gen_last_stop",  g_lastGenStopTime);
      prefs.end();
    }

    g_lastSleepTime = g_lastUtc;
    computeNextWakeTime();

    // Akü profili al
    BatteryProfile profile = getBatteryProfile(batteryVoltage);

    mode = IDLE;
    modem.enableGPS();
    delay(GPS_WARMUP_MS);

    GPSData g = {};
    uint32_t lastSend   = 0;
    bool     fixFound   = false;
    uint32_t startActive = millis();

    // Boşta voltaj ölçümü — yayın öncesi modem sus, ölç, yeniden aç
    if (profile.modemSleepEnabled) {
      SerialMon.println("[BAT] Boşta voltaj ölçümü yapılıyor...");
      g_batV_idle = measureBatteryVoltageIdle();
      SerialMon.print("[BAT] idle_v="); SerialMon.print(g_batV_idle, 3);
      SerialMon.print(" load_v="); SerialMon.println(batteryVoltage, 3);
    }

    while (profile.activeWindowMs > 0 &&
           (millis() - startActive) < profile.activeWindowMs) {
      readGPS(g);
      const bool firstFixNow  = g.fix && !fixFound;
      const bool periodicDue  = (g_powerPolicy != EVENT_ONLY) &&
                                 ((millis() - lastSend) >= profile.publishIntervalMs);

      if (firstFixNow) {
        if (!modem.isGprsConnected()) ensureGPRS();
        if (!mqtt.connected()) connectMQTT();
        mqtt.loop();
        fixFound  = true;
        updateUtcFromGnss();
        if (g_lastWakeTime == "-") g_lastWakeTime = g_lastUtc;
        publishStatus(String("{\"event\":\"battery_first_fix\",\"utc\":\"") + g_lastUtc + "\"}");
        publishTelemetry(g, true);
        mqtt.loop();
        SerialMon.println("[MODE] Akü fix bulundu");
      }
      if (periodicDue) {
        if (!modem.isGprsConnected()) ensureGPRS();
        if (!mqtt.connected()) connectMQTT();
        mqtt.loop();
        publishTelemetry(g);
        mqtt.loop();
        publishStatus("{\"event\":\"battery_search\",\"msg\":\"Fix aranıyor\"}");
        lastSend = millis();
      }
      delay(500);
    }

    publishStatus(fixFound
      ? "{\"event\":\"battery_active_done\",\"result\":\"fix_found\"}"
      : "{\"event\":\"battery_active_done\",\"result\":\"no_fix\"}");

    goToDeepSleep("[SLEEP] Akü aktif penceresi tamamlandı, deep sleep", true);
  }

  // --- Jeneratör runtime: periyodik kaydet (1 dk) ---
  static uint32_t lastGenSave = 0;
  if (generatorActive) {
    if (millis() - lastGenSave >= 60000UL && generatorOnStartMs > 0) {
      const uint32_t tNow = millis();
      g_generatorRuntimeSec += (tNow - generatorOnStartMs) / 1000;
      generatorOnStartMs = tNow;
      prefs.begin(PREFS_NAMESPACE, false);
      prefs.putULong("gen_runtime_sec", g_generatorRuntimeSec);
      prefs.end();
      lastGenSave = millis();
    }
  } else {
    lastGenSave = millis();
  }

  // --- Akü runtime: periyodik kaydet (1 dk) ---
  static uint32_t lastBatSave = 0;
  if (!generatorActive) {
    if (millis() - lastBatSave >= 60000UL && batteryOnStartMs > 0) {
      const uint32_t tNow = millis();
      g_batteryRuntimeSec += (tNow - batteryOnStartMs) / 1000;
      batteryOnStartMs = tNow;
      prefs.begin(PREFS_NAMESPACE, false);
      prefs.putULong("bat_runtime_sec", g_batteryRuntimeSec);
      prefs.end();
      lastBatSave = millis();
    }
  } else {
    lastBatSave = millis();
  }

  // --- Jeneratör modunda periyodik telemetry ---
  static uint32_t lastGenPub = 0;
  if (generatorActive && millis() - lastGenPub >= PUBLISH_INTERVAL_TRACK) {
    GPSData g = {};
    readGPS(g);
    if (g.fix && !firstFixReported) {
      firstFixReported = true;
      updateUtcFromGnss();
      publishStatus(String("{\"event\":\"first_fix\",\"utc\":\"") + g_lastUtc + "\"}");
    }
    publishTelemetry(g);
    lastGenPub = millis();
  }

  // --- Network watchdog ---
  if ((now - lastAnyPublishOkMs) > NET_WATCHDOG_MS) {
    logMessage("[WD] MQTT yeniden başlatılıyor");
    mqtt.disconnect();
    delay(1000);
    if (!modem.isGprsConnected()) ensureGPRS();
    if (connectMQTT()) {
      netWatchdogStrikes = 0;
    } else {
      netWatchdogStrikes++;
      if (netWatchdogStrikes >= NET_WATCHDOG_MAX_TRIES) {
        if (generatorActive) {
          logMessage("[WD] Jeneratör aktif, restart engellendi, strike sıfırlandı");
          netWatchdogStrikes = 0;
        } else {
          logMessage("[WD] Çok fazla hata -> ESP.restart()");
          ESP.restart();
        }
      }
    }
    lastAnyPublishOkMs = millis();
  }

  // --- GPS & mode state machine ---
  GPSData g = {};
  if (mode != IDLE) readGPS(g);

  if (g.fix && !firstFixReported) {
    firstFixReported = true;
    updateUtcFromGnss();
    publishStatus(String("{\"event\":\"first_fix\",\"utc\":\"") + g_lastUtc + "\"}");
  }

  // PRE_FIX
  if (mode == PRE_FIX) {
    if (g.fix) {
      updateUtcFromGnss();
      logMessage("[MODE] PRE_FIX -> TRACKING");
      mode = TRACKING; modeStartMs = now; lastPubMs = 0;
      publishTelemetry(g, true);
    } else {
      static uint32_t lastGpsStatus = 0;
      if (now - lastGpsStatus >= 5000) {
        publishStatus(String("{\"event\":\"gps_search\",\"elapsed_s\":") +
                      String((now - modeStartMs) / 1000) + "}");
        lastGpsStatus = now;
      }
      if (now - lastPubMs >= PUBLISH_INTERVAL_TRACK) { lastPubMs = now; publishTelemetry(g); }
    }
  }
  // TRACKING
  else if (mode == TRACKING) {
    if (now - lastPubMs >= PUBLISH_INTERVAL_TRACK) { lastPubMs = now; publishTelemetry(g); }
    if (now - modeStartMs >= TRACK_DURATION_MS) {
      publishStatus("{\"event\":\"sleep_enter\"}");
      logMessage("[MODE] TRACKING -> IDLE");
      mode = IDLE; modem.disableGPS(); nextIdlePublish = now + IDLE_INTERVAL_MS;
    }
  }
  // IDLE
  else if (mode == IDLE) {
    if ((int32_t)(now - nextIdlePublish) >= 0) {
      publishStatus("{\"event\":\"idle_wake\",\"msg\":\"Akü modunda uyanıldı\"}");
      modem.enableGPS();
      delay(GPS_WARMUP_MS);

      const float curBatV = readBatteryVoltage();
      g_batV_load = curBatV;
      BatteryProfile profile = getBatteryProfile(curBatV);

      // Boşta voltaj ölçümü
      if (profile.modemSleepEnabled) {
        g_batV_idle = measureBatteryVoltageIdle();
        SerialMon.print("[BAT] IDLE idle_v="); SerialMon.print(g_batV_idle, 3);
        SerialMon.print(" load_v="); SerialMon.println(curBatV, 3);
      }

      uint32_t lastSend = 0;
      GPSData  g2 = {};
      bool     fixFound = false;
      const uint32_t startWait = millis();

      while (profile.activeWindowMs > 0 &&
             (millis() - startWait) < profile.activeWindowMs) {
        readGPS(g2);
        const bool firstFixNow = g2.fix && !fixFound;
        const bool periodicDue = (g_powerPolicy != EVENT_ONLY) &&
                                  ((millis() - lastSend) >= profile.publishIntervalMs);

        if (firstFixNow) {
          if (!modem.isGprsConnected()) ensureGPRS();
          if (!mqtt.connected()) connectMQTT();
          mqtt.loop();
          fixFound = true;
          updateUtcFromGnss();
          publishTelemetry(g2, true);
          publishStatus(String("{\"event\":\"idle_first_fix\",\"utc\":\"") + g_lastUtc + "\"}");
        }
        if (periodicDue) {
          if (!modem.isGprsConnected()) ensureGPRS();
          if (!mqtt.connected()) connectMQTT();
          mqtt.loop();
          publishTelemetry(g2);
          publishStatus("{\"event\":\"idle_search\",\"msg\":\"GPS fix bekleniyor\"}");
          lastSend = millis();
        }
        delay(1000);
      }

      publishStatus(fixFound
        ? "{\"event\":\"idle_active_done\",\"result\":\"fix_found\"}"
        : "{\"event\":\"idle_active_done\",\"result\":\"no_fix\"}");

      modem.disableGPS();
      persistPowerState();

      if (!generatorActive) {
        goToDeepSleep("[SLEEP] IDLE pencere bitti, deep sleep", true);
      } else {
        logMessage("[SLEEP] Jeneratör aktif, uyku iptal -> TRACKING");
        mode        = TRACKING;
        modeStartMs = millis();
      }
    }
  }

  // --- Heartbeat (voltaja göre değişken aralık) ---
  static uint32_t lastBeat = 0;
  BatteryProfile beatProfile = getBatteryProfile(g_batV_load > 0.5f ? g_batV_load : BAT_NORMAL_V);
  const uint32_t hbInterval = generatorActive ? BATTERY_HEARTBEAT_NORMAL
                                               : beatProfile.heartbeatIntervalMs;
  if (hbInterval > 0 && (now - lastBeat) > hbInterval) {
    lastBeat = now;
    mqtt.publish(MQTT_TOPIC_STATUS,
                 (String("{\"hb\":\"running\",\"bat_v_load\":") +
                  String(g_batV_load, 3) +
                  ",\"bat_v_idle\":" + String(g_batV_idle, 3) + "}").c_str(),
                 false);
  }
}
