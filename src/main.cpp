#include <Arduino.h>
#include <WiFi.h>
#include <Adafruit_NeoPixel.h>
#include <WebServer.h>
#include "SerialLog.h"

#ifndef RGB_LED_PIN
#define RGB_LED_PIN 48
#endif

namespace {

constexpr char TARGET_SSID[] = "Area 51";
constexpr char HOTSPOT_SSID[] = "esp32s31";
constexpr char HOTSPOT_PASSWORD[] = "12345678";
constexpr char BLE_DEVICE_NAME[] = "esp32s31";
constexpr uint8_t HOTSPOT_FALLBACK_CHANNEL = 1;
constexpr uint8_t HOTSPOT_MAX_CONNECTIONS = 4;
constexpr uint8_t PIR_SENSOR_PIN = 3;
constexpr uint32_t PIR_STATE_DEBOUNCE_MS = 50;
constexpr uint32_t PIR_CONFIRMATION_TIMEOUT_MS = 800;
constexpr uint32_t RSSI_ACTIVITY_MIN_DISPLAY_MS = 300;
constexpr uint8_t ACTIVITY_WINDOW_SAMPLES = 4;
constexpr uint8_t REQUIRED_CHANGE_SAMPLES = 2;
constexpr uint8_t REQUIRED_QUIET_SAMPLES = 2;
constexpr int SIGNAL_ACTIVITY_THRESHOLD_DB = 4;
constexpr int SIGNAL_QUIET_THRESHOLD_DB = 2;
constexpr uint32_t SCAN_MAX_MS_PER_CHANNEL = 100;
constexpr uint32_t SAMPLE_INTERVAL_MS = 50;

enum class LedState : uint8_t {
  Unknown,
  SearchingForNetwork,
  CollectingSamples,
  Quiet,
  Activity,
  Verified,
};

Adafruit_NeoPixel statusLed(1, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);
WebServer dashboardServer(80);
String targetBssid;
String targetSsid;
int targetChannel = 0;
int hotspotChannel = HOTSPOT_FALLBACK_CHANNEL;
int latestRssi = -127;
int latestSignalRange = 0;
int rssiWindow[ACTIVITY_WINDOW_SAMPLES] = {};
uint8_t windowCount = 0;
uint8_t nextWindowIndex = 0;
uint8_t changeCount = 0;
uint8_t clearCount = 0;
bool changeDetected = false;
bool targetAvailable = false;
bool pirActive = false;
bool pirCandidate = false;
bool pirRawStateLogged = false;
bool hasLoggedPirRawState = false;
bool pirConfirmed = false;
bool pirConfirmationTimedOut = false;
bool hotspotReady = false;
bool hasRssiSample = false;
bool hasSignalRange = false;
uint32_t pirCandidateSinceMs = 0;
uint32_t rssiActivityStartedAtMs = 0;
uint32_t lastRssiSampleAtMs = 0;
LedState displayedLedState = LedState::Unknown;

const char *getActivityStatus() {
  if (changeDetected && pirConfirmed) {
    return "pir_confirmed";
  }
  if (changeDetected) {
    return "rssi_variation";
  }
  if (!targetAvailable) {
    return "searching";
  }
  if (windowCount < ACTIVITY_WINDOW_SAMPLES) {
    return "calibrating";
  }
  return "quiet";
}

const char *getLedStatus() {
  if (changeDetected && pirConfirmed) {
    return "purple";
  }
  if (changeDetected) {
    return "yellow";
  }
  if (!targetAvailable) {
    return "green";
  }
  if (windowCount < ACTIVITY_WINDOW_SAMPLES) {
    return "blue";
  }
  return "cyan";
}

void handleStatusApi() {
  String json;
  json.reserve(256);
  json += "{\"target_ssid\":\"";
  json += TARGET_SSID;
  json += "\",\"target_available\":";
  json += targetAvailable ? "true" : "false";
  json += ",\"rssi_dbm\":";
  json += hasRssiSample ? String(latestRssi) : String("null");
  json += ",\"range_db\":";
  json += hasSignalRange ? String(latestSignalRange) : String("null");
  json += ",\"sample_age_ms\":";
  json += hasRssiSample ? String(millis() - lastRssiSampleAtMs) : String("null");
  json += ",\"rssi_activity\":";
  json += changeDetected ? "true" : "false";
  json += ",\"pir_active\":";
  json += pirActive ? "true" : "false";
  json += ",\"pir_confirmed\":";
  json += pirConfirmed ? "true" : "false";
  json += ",\"status\":\"";
  json += getActivityStatus();
  json += "\",\"led\":\"";
  json += getLedStatus();
  json += "\"}";
  dashboardServer.send(200, "application/json", json);
}

void handleDashboard() {
  static const char DASHBOARD_HTML[] PROGMEM = R"html(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32-S3 Motion Monitor</title>
  <style>
    body{font:16px system-ui,sans-serif;max-width:620px;margin:2rem auto;padding:0 1rem;background:#101820;color:#eef}
    h1{font-size:1.5rem}.card{background:#1b2935;border-radius:12px;padding:1rem;margin:1rem 0}
    .value{font-size:1.4rem;font-weight:700}.muted{color:#aab8c5}
  </style>
</head>
<body>
  <h1>ESP32-S3 Motion Monitor</h1>
  <p class="muted">Live Wi-Fi RSSI variation and HC-SR501 status</p>
  <div class="card">Status <div id="status" class="value">Loading...</div></div>
  <div class="card">Target AP <div id="target" class="value">--</div></div>
  <div class="card">RSSI <div id="rssi" class="value">--</div></div>
  <div class="card">Recent RSSI range <div id="range" class="value">--</div></div>
  <div class="card">PIR <div id="pir" class="value">--</div></div>
  <div class="card">LED state <div id="led" class="value">--</div></div>
  <script>
    async function refresh(){
      try{
        const response=await fetch('/api/status',{cache:'no-store'});
        const data=await response.json();
        document.getElementById('status').textContent=data.status.replace(/_/g,' ');
        document.getElementById('target').textContent=data.target_ssid+
          (data.target_available?' (available)':' (searching)');
        document.getElementById('rssi').textContent=
          data.rssi_dbm===null?'--':data.rssi_dbm+' dBm';
        document.getElementById('range').textContent=
          data.range_db===null?'--':data.range_db+' dB';
        document.getElementById('pir').textContent=
          data.pir_active?(data.pir_confirmed?'active / confirmed':'active'):'inactive';
        document.getElementById('led').textContent=data.led;
      }catch(error){
        document.getElementById('status').textContent='Connection interrupted; retrying';
      }
    }
    refresh();
    setInterval(refresh,500);
  </script>
</body>
</html>
)html";
  dashboardServer.send(200, "text/html; charset=utf-8",
                       FPSTR(DASHBOARD_HTML));
}

void startDashboardServer() {
  dashboardServer.on("/", HTTP_GET, handleDashboard);
  dashboardServer.on("/api/status", HTTP_GET, handleStatusApi);
  dashboardServer.onNotFound([]() {
    dashboardServer.send(404, "text/plain", "Not found");
  });
  waveRadarWebBegin(dashboardServer, HOTSPOT_SSID);
  dashboardServer.begin();
  Serial.printf("Dashboard: http://%s/\n",
                WiFi.softAPIP().toString().c_str());
  Serial.println("JSON status API: /api/status");
}

void updateHotspotChannel() {
  if (!hotspotReady || targetChannel < 1 || targetChannel > 13 ||
      targetChannel == hotspotChannel) {
    return;
  }

  if (WiFi.softAP(HOTSPOT_SSID, HOTSPOT_PASSWORD, targetChannel, false,
                  HOTSPOT_MAX_CONNECTIONS)) {
    hotspotChannel = targetChannel;
    Serial.printf("Hotspot moved to target AP channel %d; clients may need to reconnect.\n",
                  hotspotChannel);
  } else {
    Serial.printf("Could not move hotspot to target AP channel %d.\n",
                  targetChannel);
  }
}

void startHotspot() {
  hotspotChannel = targetChannel >= 1 && targetChannel <= 13
                       ? targetChannel
                       : HOTSPOT_FALLBACK_CHANNEL;
  if (!WiFi.softAP(HOTSPOT_SSID, HOTSPOT_PASSWORD, hotspotChannel, false,
                   HOTSPOT_MAX_CONNECTIONS)) {
    Serial.println("ERROR: Could not start the Wi-Fi hotspot.");
    return;
  }

  hotspotReady = true;
  Serial.printf("Hotspot \"%s\" started on channel %d.\n",
                HOTSPOT_SSID, hotspotChannel);
  Serial.println("Connect using WPA2-Personal and open http://192.168.4.1/");
  startDashboardServer();
}

void updateStatusLed() {
  LedState requestedState;
  if (changeDetected && pirConfirmed) {
    requestedState = LedState::Verified;
  } else if (changeDetected) {
    requestedState = LedState::Activity;
  } else if (!targetAvailable) {
    requestedState = LedState::SearchingForNetwork;
  } else if (windowCount < ACTIVITY_WINDOW_SAMPLES) {
    requestedState = LedState::CollectingSamples;
  } else {
    requestedState = LedState::Quiet;
  }

  if (requestedState == displayedLedState) {
    return;
  }
  displayedLedState = requestedState;

  uint32_t color = statusLed.Color(0, 255, 0);
  switch (requestedState) {
    case LedState::CollectingSamples:
      color = statusLed.Color(0, 0, 255);
      break;
    case LedState::Quiet:
      color = statusLed.Color(0, 255, 255);
      break;
    case LedState::Activity:
      color = statusLed.Color(255, 255, 0);
      break;
    case LedState::Verified:
      color = statusLed.Color(128, 0, 128);
      break;
    case LedState::SearchingForNetwork:
      color = statusLed.Color(0, 255, 0);
      break;
    case LedState::Unknown:
      return;
  }

  statusLed.setPixelColor(0, color);
  statusLed.show();
}

void updatePirState() {
  const uint32_t now = millis();
  const bool rawPirActive = digitalRead(PIR_SENSOR_PIN) == HIGH;
  if (!hasLoggedPirRawState || rawPirActive != pirRawStateLogged) {
    pirRawStateLogged = rawPirActive;
    hasLoggedPirRawState = true;
    Serial.printf("[PIR] GPIO%u raw=%s\n", PIR_SENSOR_PIN,
                  rawPirActive ? "HIGH" : "LOW");
  }

  if (rawPirActive != pirCandidate) {
    pirCandidate = rawPirActive;
    pirCandidateSinceMs = now;
  }
  if (pirCandidate != pirActive &&
      now - pirCandidateSinceMs >= PIR_STATE_DEBOUNCE_MS) {
    pirActive = pirCandidate;
    Serial.printf("[PIR] Debounced state=%s\n",
                  pirActive ? "ACTIVE" : "INACTIVE");
  }

  if (changeDetected && !pirConfirmed && !pirConfirmationTimedOut) {
    const uint32_t activityElapsedMs = now - rssiActivityStartedAtMs;
    if (pirActive &&
        activityElapsedMs >= RSSI_ACTIVITY_MIN_DISPLAY_MS &&
        activityElapsedMs <= PIR_CONFIRMATION_TIMEOUT_MS) {
      pirConfirmed = true;
      Serial.println("[VERIFY] RSSI variation confirmed by HC-SR501; LED is purple.");
      updateStatusLed();
    } else if (activityElapsedMs > PIR_CONFIRMATION_TIMEOUT_MS) {
      pirConfirmationTimedOut = true;
      Serial.println("[VERIFY] HC-SR501 did not confirm RSSI variation within 0.8 seconds.");
    }
  }
}

void listVisibleNetworks() {
  Serial.println("Scanning for visible Wi-Fi networks...");
  const int networkCount =
      WiFi.scanNetworks(false, false, false, SCAN_MAX_MS_PER_CHANNEL);
  if (networkCount < 0) {
    Serial.println("Wi-Fi scan failed.");
    WiFi.scanDelete();
    return;
  }

  if (networkCount == 0) {
    Serial.println("No Wi-Fi networks found.");
  } else {
    Serial.printf("Found %d network(s):\n", networkCount);
    int strongestTargetIndex = -1;
    int strongestTargetRssi = -127;
    for (int i = 0; i < networkCount; ++i) {
      Serial.printf("%d: %s | %ld dBm | channel %ld\n",
                    i + 1, WiFi.SSID(i).c_str(),
                    static_cast<long>(WiFi.RSSI(i)),
                    static_cast<long>(WiFi.channel(i)));
      const String scannedBssid = WiFi.BSSIDstr(i);
      if (WiFi.SSID(i) == TARGET_SSID &&
          (targetBssid.length() == 0 ||
           scannedBssid.equalsIgnoreCase(targetBssid)) &&
          WiFi.RSSI(i) > strongestTargetRssi) {
        strongestTargetIndex = i;
        strongestTargetRssi = WiFi.RSSI(i);
      }
    }

    if (strongestTargetIndex >= 0) {
      targetSsid = WiFi.SSID(strongestTargetIndex);
      targetBssid = WiFi.BSSIDstr(strongestTargetIndex);
      targetChannel = WiFi.channel(strongestTargetIndex);
      Serial.printf("Selected monitoring target: %s, channel %d\n",
                    targetBssid.c_str(), targetChannel);
    }
  }

  WiFi.scanDelete();
  updateHotspotChannel();
}

void resetSignalHistory() {
  windowCount = 0;
  nextWindowIndex = 0;
  changeCount = 0;
  clearCount = 0;
  changeDetected = false;
  pirConfirmed = false;
  pirConfirmationTimedOut = false;
  updateStatusLed();
  Serial.println("Signal history reset. Monitoring short-term Wi-Fi signal variation.");
}

bool readTargetRssi(int &rssi) {
  const char *ssidFilter = TARGET_SSID[0] == '\0' ? nullptr : TARGET_SSID;
  const int networkCount =
      WiFi.scanNetworks(false, false, false, SCAN_MAX_MS_PER_CHANNEL,
                        static_cast<uint8_t>(targetChannel), ssidFilter);
  if (networkCount < 0) {
    Serial.println("Wi-Fi scan failed.");
    WiFi.scanDelete();
    targetAvailable = false;
    updateStatusLed();
    return false;
  }

  int selectedNetwork = -1;
  int strongestRssi = -127;

  for (int i = 0; i < networkCount; ++i) {
    const String ssid = WiFi.SSID(i);
    const String bssid = WiFi.BSSIDstr(i);

    if (targetBssid.length() > 0) {
      if (!bssid.equalsIgnoreCase(targetBssid)) {
        continue;
      }
    } else if (TARGET_SSID[0] != '\0') {
      if (ssid != TARGET_SSID) {
        continue;
      }
    }

    const int candidateRssi = WiFi.RSSI(i);
    if (selectedNetwork < 0 || candidateRssi > strongestRssi) {
      selectedNetwork = i;
      strongestRssi = candidateRssi;
    }
  }

  if (selectedNetwork < 0) {
    WiFi.scanDelete();
    targetAvailable = false;
    updateStatusLed();
    return false;
  }

  if (targetBssid.length() == 0) {
    targetSsid = WiFi.SSID(selectedNetwork);
    targetBssid = WiFi.BSSIDstr(selectedNetwork);
    targetChannel = WiFi.channel(selectedNetwork);
    Serial.printf("Monitoring SSID \"%s\", BSSID %s, channel %d\n",
                  targetSsid.c_str(), targetBssid.c_str(), targetChannel);
  }

  targetAvailable = true;
  rssi = WiFi.RSSI(selectedNetwork);
  WiFi.scanDelete();
  updateHotspotChannel();
  updateStatusLed();
  return true;
}

void processRssi(int rssi) {
  latestRssi = rssi;
  hasRssiSample = true;
  lastRssiSampleAtMs = millis();
  rssiWindow[nextWindowIndex] = rssi;
  nextWindowIndex = (nextWindowIndex + 1) % ACTIVITY_WINDOW_SAMPLES;
  if (windowCount < ACTIVITY_WINDOW_SAMPLES) {
    ++windowCount;
  }

  if (windowCount < ACTIVITY_WINDOW_SAMPLES) {
    updateStatusLed();
    Serial.printf("Collecting signal samples %u/%u: %d dBm\n",
                  windowCount, ACTIVITY_WINDOW_SAMPLES, rssi);
    return;
  }

  int minimumRssi = rssiWindow[0];
  int maximumRssi = rssiWindow[0];
  for (uint8_t i = 1; i < ACTIVITY_WINDOW_SAMPLES; ++i) {
    minimumRssi = min(minimumRssi, rssiWindow[i]);
    maximumRssi = max(maximumRssi, rssiWindow[i]);
  }

  const int signalRange = maximumRssi - minimumRssi;
  latestSignalRange = signalRange;
  hasSignalRange = true;
  Serial.printf("RSSI %d dBm | recent range %d dB | ",
                rssi, signalRange);

  if (!changeDetected) {
    if (signalRange >= SIGNAL_ACTIVITY_THRESHOLD_DB) {
      if (++changeCount >= REQUIRED_CHANGE_SAMPLES) {
        changeDetected = true;
        rssiActivityStartedAtMs = millis();
        changeCount = 0;
        pirConfirmed = false;
        pirConfirmationTimedOut = false;
        updateStatusLed();
        Serial.println("RSSI variation detected; LED is yellow while waiting up to 0.8 seconds for PIR confirmation.");
        return;
      }
    } else {
      changeCount = 0;
    }
    updateStatusLed();
    Serial.println("no significant signal variation");
    return;
  }

  changeCount = 0;
  if (signalRange <= SIGNAL_QUIET_THRESHOLD_DB) {
    if (++clearCount >= REQUIRED_QUIET_SAMPLES) {
      changeDetected = false;
      clearCount = 0;
      pirConfirmed = false;
      pirConfirmationTimedOut = false;
      updateStatusLed();
      Serial.println("signal is stable again");
      return;
    }
  } else {
    clearCount = 0;
  }
  Serial.println("signal variation continues");
}

}  // namespace

void setup() {
  Serial.begin(115200);

  const uint32_t serialStart = millis();
  while (!Serial && millis() - serialStart < 3000) {
    delay(10);
  }
  delay(100);
  waveRadarBegin(BLE_DEVICE_NAME);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.println("ESP32-S3 Wi-Fi signal-change monitor");
  Serial.println("This measures RSSI variation; it cannot confirm or identify a person.");
  Serial.println("Monitoring SSID: \"Area 51\"");
  Serial.println("LED: green=searching, blue=collecting samples, cyan=stable, yellow=RSSI variation, purple=RSSI + PIR confirmed.");
  Serial.printf("Hotspot SSID: %s (WPA2-Personal, broadcast enabled).\n",
                HOTSPOT_SSID);
  Serial.printf("BLE serial: connect to \"%s\" and subscribe to TX notifications.\n",
                BLE_DEVICE_NAME);
  Serial.printf("HC-SR501 output: GPIO%u (allow warm-up after power-on).\n",
                PIR_SENSOR_PIN);
  Serial.println("Send 'l' over Serial to list nearby networks.");
  Serial.println("Send 'c' over Serial to reset the signal history.");
  pinMode(PIR_SENSOR_PIN, INPUT_PULLDOWN);
  statusLed.begin();
  statusLed.setBrightness(32);
  statusLed.clear();
  statusLed.show();
  updateStatusLed();
  listVisibleNetworks();
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();
  startHotspot();
  resetSignalHistory();
}

void loop() {
  if (hotspotReady) {
    dashboardServer.handleClient();
  }

  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());
    if (command == 'c' || command == 'C') {
      resetSignalHistory();
    } else if (command == 'l' || command == 'L') {
      listVisibleNetworks();
    }
  }

  updatePirState();
  if (hotspotReady) {
    dashboardServer.handleClient();
  }

  int rssi = 0;
  if (readTargetRssi(rssi)) {
    processRssi(rssi);
  } else if (targetBssid.length() == 0) {
    Serial.println("Configured SSID not found; retrying.");
  } else {
    Serial.printf("Target access point \"%s\" not found; retrying.\n",
                  targetSsid.c_str());
  }

  updatePirState();
  if (hotspotReady) {
    dashboardServer.handleClient();
  }
  delay(SAMPLE_INTERVAL_MS);
}
