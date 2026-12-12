#include <Arduino.h>
#include <esp_camera.h>
#include <esp_arduino_version.h>
#include <WiFi.h>
#include <Adafruit_NeoPixel.h>
#include <WebServer.h>
#include <img_converters.h>
#include <cstdlib>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include "camera_pins.h"
#include "SerialLog.h"

#ifndef RGB_LED_PIN
#define RGB_LED_PIN 48
#endif

namespace {

constexpr char TARGET_SSID[] = "Area 51";
constexpr char HOTSPOT_SSID[] = "esp32s31";
constexpr char HOTSPOT_PASSWORD[] = "12345678";
constexpr char BLE_DEVICE_NAME[] = "esp32s32";
constexpr uint8_t HOTSPOT_FALLBACK_CHANNEL = 1;
constexpr uint8_t HOTSPOT_MAX_CONNECTIONS = 4;
constexpr uint8_t PIR_SENSOR_PIN = 3;
constexpr uint32_t PIR_STATE_DEBOUNCE_MS = 50;
constexpr uint32_t PIR_CONFIRMATION_TIMEOUT_MS = 800;
constexpr uint32_t RSSI_VISION_WINDOW_MS = 4000;
constexpr uint32_t PIR_VISION_WINDOW_MS = 2000;
constexpr uint32_t PIR_VIDEO_WINDOW_MS = 5000;
constexpr uint8_t ACTIVITY_WINDOW_SAMPLES = 3;
constexpr uint8_t REQUIRED_CHANGE_SAMPLES = 1;
constexpr uint8_t REQUIRED_QUIET_SAMPLES = 3;
constexpr int SIGNAL_ACTIVITY_THRESHOLD_DB = 3;
constexpr int SIGNAL_QUIET_THRESHOLD_DB = 2;
constexpr uint32_t SCAN_MAX_MS_PER_CHANNEL = 50;
constexpr uint32_t RSSI_SCAN_INTERVAL_MS = 100;
constexpr uint32_t MOTION_SAMPLE_INTERVAL_MS = 40;
constexpr uint32_t BLE_CAMERA_FRAME_INTERVAL_MS = 40;
constexpr uint8_t BLE_CAMERA_JPEG_QUALITY = 50;
constexpr size_t MOTION_FRAME_WIDTH = 160;
constexpr size_t MOTION_FRAME_HEIGHT = 120;
constexpr size_t MOTION_SAMPLE_STRIDE = 4;
constexpr size_t MOTION_FRAME_BYTES =
    MOTION_FRAME_WIDTH * MOTION_FRAME_HEIGHT;
constexpr size_t MOTION_SAMPLE_COLUMNS =
    MOTION_FRAME_WIDTH / MOTION_SAMPLE_STRIDE;
constexpr size_t MOTION_SAMPLE_ROWS =
    MOTION_FRAME_HEIGHT / MOTION_SAMPLE_STRIDE;
constexpr uint8_t MOTION_PIXEL_DIFFERENCE_THRESHOLD = 24;
constexpr uint8_t MOTION_PERCENT_THRESHOLD = 5;
constexpr uint8_t MOTION_CONFIRM_FRAMES = 2;
constexpr uint8_t MOTION_CLEAR_FRAMES = 4;
constexpr uint8_t PERSON_CONFIRM_FRAMES = 3;
constexpr uint8_t WALKING_CONFIRM_FRAMES = 2;
constexpr uint8_t PERSON_MIN_HEIGHT_SAMPLES = 8;
constexpr uint8_t PERSON_MIN_WIDTH_SAMPLES = 3;
constexpr uint8_t PERSON_MAX_MOTION_PERCENT = 35;

enum class LedState : uint8_t {
  Unknown,
  Quiet,
  Activity,
  Verified,
};

enum class CameraWindowMode : uint8_t {
  Off,
  RssiVision,
  PirVideo,
};

Adafruit_NeoPixel statusLed(1, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);
WebServer dashboardServer(80);
portMUX_TYPE pirEventMux = portMUX_INITIALIZER_UNLOCKED;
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
bool cameraReady = false;
bool hasPreviousCameraFrame = false;
bool cameraMotionDetected = false;
bool cameraFeedWindowOpen = false;
bool computerVisionWindowOpen = false;
CameraWindowMode cameraWindowMode = CameraWindowMode::Off;
uint32_t cameraFeedWindowDurationMs = 0;
uint32_t computerVisionWindowStartedAtMs = 0;
uint32_t computerVisionWindowDurationMs = 0;
bool photoDecisionPending = false;
bool personEstimateDetected = false;
bool personEstimateCompleted = false;
bool rssiVisionSawMotion = false;
bool walkingEstimateKnown = false;
bool walkingEstimate = false;
bool hasPreviousMotionCenter = false;
bool hasConfirmedPhoto = false;
bool blePhotoPending = false;
volatile bool pirRisingEdgePending = false;
volatile uint32_t pirRisingEdgeAtMs = 0;
uint32_t pirCandidateSinceMs = 0;
uint32_t rssiActivityStartedAtMs = 0;
uint32_t cameraFeedWindowStartedAtMs = 0;
uint32_t lastPirMotionAtMs = 0;
uint32_t lastRssiSampleAtMs = 0;
uint32_t lastRssiScanAtMs = 0;
uint32_t lastMotionSampleAtMs = 0;
uint32_t lastBleCameraFrameAtMs = 0;
uint16_t bleCameraFrameSequence = 0;
uint16_t confirmedPhotoSequence = 0;
uint8_t *confirmedPhotoJpeg = nullptr;
size_t confirmedPhotoLength = 0;
uint8_t latestMotionPercent = 0;
uint8_t motionCandidateCount = 0;
uint8_t motionQuietCount = 0;
uint8_t personCandidateCount = 0;
uint8_t walkingMotionCount = 0;
int16_t previousMotionCenterX = 0;
int16_t previousMotionCenterY = 0;
uint8_t previousCameraFrame[MOTION_FRAME_BYTES] = {};
bool hasPirMotionEvent = false;
LedState displayedLedState = LedState::Unknown;

void IRAM_ATTR onPirRisingEdge() {
  portENTER_CRITICAL_ISR(&pirEventMux);
  pirRisingEdgeAtMs = millis();
  pirRisingEdgePending = true;
  portEXIT_CRITICAL_ISR(&pirEventMux);
}

bool isCameraFeedWindowOpen() {
  return cameraFeedWindowOpen &&
         millis() - cameraFeedWindowStartedAtMs < cameraFeedWindowDurationMs;
}

bool isComputerVisionWindowOpen() {
  return computerVisionWindowOpen &&
         millis() - computerVisionWindowStartedAtMs <
             computerVisionWindowDurationMs;
}

void startCameraFeedWindow(uint32_t now, CameraWindowMode mode) {
  if (cameraMotionDetected) {
    Serial.println("[CAMERA] Motion cleared.");
  }
  cameraWindowMode = mode;
  cameraFeedWindowDurationMs =
      mode == CameraWindowMode::RssiVision ? RSSI_VISION_WINDOW_MS
                                           : PIR_VIDEO_WINDOW_MS;
  computerVisionWindowStartedAtMs = now;
  computerVisionWindowDurationMs =
      mode == CameraWindowMode::RssiVision ? RSSI_VISION_WINDOW_MS
                                           : PIR_VISION_WINDOW_MS;
  computerVisionWindowOpen = true;
  cameraFeedWindowStartedAtMs = now;
  cameraFeedWindowOpen = true;
  hasPreviousCameraFrame = false;
  rssiVisionSawMotion = false;
  cameraMotionDetected = false;
  latestMotionPercent = 0;
  motionCandidateCount = 0;
  motionQuietCount = 0;
  personCandidateCount = 0;
  walkingMotionCount = 0;
  hasPreviousMotionCenter = false;
  photoDecisionPending = mode == CameraWindowMode::PirVideo;
  personEstimateDetected = false;
  personEstimateCompleted = false;
  walkingEstimateKnown = false;
  walkingEstimate = false;
  lastBleCameraFrameAtMs = now - BLE_CAMERA_FRAME_INTERVAL_MS;
  if (mode == CameraWindowMode::RssiVision) {
    Serial.println("[CAMERA] RSSI-triggered computer vision active for 4 seconds.");
  } else {
    Serial.println("[CAMERA] 5-second PIR-confirmed video started.");
  }
}

void stopRssiVisionWindow() {
  if (cameraWindowMode != CameraWindowMode::RssiVision ||
      !cameraFeedWindowOpen) {
    return;
  }

  const bool visionWasOpen = computerVisionWindowOpen;
  cameraFeedWindowOpen = false;
  computerVisionWindowOpen = false;
  cameraWindowMode = CameraWindowMode::Off;
  cameraFeedWindowDurationMs = 0;
  computerVisionWindowDurationMs = 0;
  hasPreviousCameraFrame = false;
  rssiVisionSawMotion = false;
  if (cameraMotionDetected) {
    Serial.println("[CAMERA] Motion cleared.");
  }
  cameraMotionDetected = false;
  latestMotionPercent = 0;
  motionCandidateCount = 0;
  motionQuietCount = 0;
  if (visionWasOpen) {
    Serial.println("[CAMERA] RSSI computer-vision analysis ended.");
  }
  Serial.println("[CAMERA] RSSI camera preview ended.");
}

void updateCameraFeedWindow() {
  const uint32_t now = millis();
  if (cameraWindowMode == CameraWindowMode::RssiVision &&
      rssiVisionSawMotion && !cameraMotionDetected &&
      motionQuietCount >= MOTION_CLEAR_FRAMES) {
    stopRssiVisionWindow();
  }

  if (computerVisionWindowOpen &&
      now - computerVisionWindowStartedAtMs >= computerVisionWindowDurationMs) {
    const CameraWindowMode expiredMode = cameraWindowMode;
    computerVisionWindowOpen = false;
    computerVisionWindowDurationMs = 0;
    hasPreviousCameraFrame = false;
    if (cameraMotionDetected) {
      Serial.println("[CAMERA] Motion cleared.");
    }
    cameraMotionDetected = false;
    latestMotionPercent = 0;
    motionCandidateCount = 0;
    motionQuietCount = 0;
    if (expiredMode == CameraWindowMode::RssiVision) {
      Serial.println("[CAMERA] RSSI computer-vision analysis ended.");
    } else if (expiredMode == CameraWindowMode::PirVideo) {
      Serial.println("[CAMERA] PIR-confirmed computer-vision analysis ended after 2 seconds.");
      if (photoDecisionPending) {
        photoDecisionPending = false;
        if (cameraReady) {
          personEstimateCompleted = true;
          Serial.println("[VISION] Person-like motion estimate: not detected (experimental); photo skipped.");
        } else {
          Serial.println("[VISION] Person estimate unavailable: camera is not initialized.");
        }
      }
    }
  }

  if (cameraFeedWindowOpen &&
      now - cameraFeedWindowStartedAtMs >= cameraFeedWindowDurationMs) {
    const CameraWindowMode expiredMode = cameraWindowMode;
    cameraFeedWindowOpen = false;
    cameraWindowMode = CameraWindowMode::Off;
    cameraFeedWindowDurationMs = 0;
    hasPreviousCameraFrame = false;
    if (cameraMotionDetected) {
      Serial.println("[CAMERA] Motion cleared.");
    }
    cameraMotionDetected = false;
    latestMotionPercent = 0;
    motionCandidateCount = 0;
    motionQuietCount = 0;
    if (expiredMode == CameraWindowMode::RssiVision) {
      Serial.println("[CAMERA] RSSI camera preview ended.");
    } else if (expiredMode == CameraWindowMode::PirVideo) {
      Serial.println("[CAMERA] 5-second PIR-confirmed video ended.");
    }
  }
}

const char *getActivityStatus() {
  if (changeDetected && pirConfirmed) {
    return "pir_confirmed";
  }
  if (changeDetected && pirConfirmationTimedOut) {
    return "rssi_unconfirmed";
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
  if (changeDetected && !pirConfirmationTimedOut) {
    return "yellow";
  }
  return "cyan";
}

void handleStatusApi() {
  String json;
  json.reserve(448);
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
  json += changeDetected && !pirConfirmationTimedOut ? "true" : "false";
  json += ",\"pir_active\":";
  json += pirActive ? "true" : "false";
  json += ",\"pir_confirmed\":";
  json += pirConfirmed ? "true" : "false";
  json += ",\"camera_ready\":";
  json += cameraReady ? "true" : "false";
  json += ",\"motion_detected\":";
  json += cameraMotionDetected ? "true" : "false";
  json += ",\"motion_percent\":";
  json += String(latestMotionPercent);
  json += ",\"photo_available\":";
  json += hasConfirmedPhoto ? "true" : "false";
  json += ",\"photo_sequence\":";
  json += String(confirmedPhotoSequence);
  json += ",\"camera_feed_active\":";
  json += isCameraFeedWindowOpen() ? "true" : "false";
  json += ",\"computer_vision_active\":";
  json += isComputerVisionWindowOpen() ? "true" : "false";
  json += ",\"person_estimate\":";
  json += personEstimateDetected ? "true" : "false";
  json += ",\"person_estimate_status\":\"";
  json += (!personEstimateCompleted
               ? "unknown"
               : (personEstimateDetected ? "detected" : "not_detected"));
  json += "\"";
  json += ",\"walking_estimate\":\"";
  json += walkingEstimateKnown ? (walkingEstimate ? "walking" : "not_walking")
                               : "unknown";
  json += "\"";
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
    .camera{display:block;width:100%;height:auto;background:#000;border-radius:8px}
  </style>
</head>
<body>
  <h1>ESP32-S3 Motion Monitor</h1>
  <p class="muted">Camera motion, Wi-Fi RSSI variation, and HC-SR501 status</p>
  <div class="card">Latest PIR-confirmed photo<img id="confirmedPhoto" class="camera" alt="Waiting for confirmed motion"></div>
  <div class="card">Status <div id="status" class="value">Loading...</div></div>
  <div class="card">Target AP <div id="target" class="value">--</div></div>
  <div class="card">RSSI <div id="rssi" class="value">--</div></div>
  <div class="card">Recent RSSI range <div id="range" class="value">--</div></div>
  <div class="card">PIR <div id="pir" class="value">--</div></div>
  <div class="card">Person-like motion estimate <div id="motion" class="value">--</div></div>
  <div class="card">Person estimate <div id="personEstimate" class="value">unknown</div></div>
  <div class="card">Changed image samples <div id="motionPercent" class="value">--</div></div>
  <div class="card">LED state <div id="led" class="value">--</div></div>
  <script>
    let displayedPhotoSequence = -1;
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
        document.getElementById('motion').textContent=!data.camera_ready?'camera unavailable':
          (data.motion_detected?'detected':'clear');
        document.getElementById('personEstimate').textContent=
          data.person_estimate_status.replace(/_/g,' ');
        document.getElementById('motionPercent').textContent=data.camera_ready?
          data.motion_percent+'%':'--';
        const confirmedPhoto=document.getElementById('confirmedPhoto');
        if(data.photo_available && data.photo_sequence!==displayedPhotoSequence){
          confirmedPhoto.src='/photo?sequence='+data.photo_sequence+'&t='+Date.now();
          confirmedPhoto.alt='Latest PIR-confirmed photo';
          displayedPhotoSequence=data.photo_sequence;
        }else if(!data.photo_available){
          confirmedPhoto.removeAttribute('src');
          confirmedPhoto.alt='Waiting for confirmed motion';
        }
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

void handleCameraCapture() {
  if (!cameraReady) {
    dashboardServer.send(503, "text/plain", "Camera is not initialized");
    return;
  }

  camera_fb_t *frame = esp_camera_fb_get();
  if (frame == nullptr) {
    Serial.println("ERROR: Could not acquire a frame for the camera preview.");
    dashboardServer.send(503, "text/plain", "Camera frame unavailable");
    return;
  }

  uint8_t *jpegBuffer = nullptr;
  size_t jpegLength = 0;
  const bool encoded = frame2jpg(frame, 70, &jpegBuffer, &jpegLength);
  esp_camera_fb_return(frame);
  if (!encoded || jpegBuffer == nullptr || jpegLength == 0) {
    std::free(jpegBuffer);
    Serial.println("ERROR: Could not encode a camera preview frame as JPEG.");
    dashboardServer.send(500, "text/plain", "JPEG conversion failed");
    return;
  }

  dashboardServer.sendHeader("Cache-Control", "no-store");
  dashboardServer.setContentLength(jpegLength);
  dashboardServer.send(200, "image/jpeg", "");
  const size_t sent = dashboardServer.client().write(jpegBuffer, jpegLength);
  std::free(jpegBuffer);
  if (sent != jpegLength) {
    Serial.printf("ERROR: Camera preview sent %u of %u bytes.\n",
                  static_cast<unsigned int>(sent),
                  static_cast<unsigned int>(jpegLength));
  }
}

void handleConfirmedPhoto() {
  if (!hasConfirmedPhoto || confirmedPhotoJpeg == nullptr ||
      confirmedPhotoLength == 0) {
    dashboardServer.send(404, "text/plain", "No PIR-confirmed photo yet");
    return;
  }

  dashboardServer.sendHeader("Cache-Control", "no-store");
  dashboardServer.setContentLength(confirmedPhotoLength);
  dashboardServer.send(200, "image/jpeg", "");
  const size_t sent =
      dashboardServer.client().write(confirmedPhotoJpeg, confirmedPhotoLength);
  if (sent != confirmedPhotoLength) {
    Serial.printf("ERROR: Confirmed photo sent %u of %u bytes.\n",
                  static_cast<unsigned int>(sent),
                  static_cast<unsigned int>(confirmedPhotoLength));
  }
}

void startDashboardServer() {
  dashboardServer.on("/", HTTP_GET, handleDashboard);
  dashboardServer.on("/api/status", HTTP_GET, handleStatusApi);
  dashboardServer.on("/capture", HTTP_GET, handleCameraCapture);
  dashboardServer.on("/photo", HTTP_GET, handleConfirmedPhoto);
  dashboardServer.onNotFound([]() {
    dashboardServer.send(404, "text/plain", "Not found");
  });
  waveRadarWebBegin(dashboardServer, HOTSPOT_SSID);
  dashboardServer.begin();
  Serial.printf("Dashboard: http://%s/\n",
                WiFi.softAPIP().toString().c_str());
  Serial.println("JSON status API: /api/status");
}

void startCamera() {
  Serial.printf("[CAMERA] Starting camera; PSRAM detected: %s\n",
                psramFound() ? "yes" : "no");
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAMERA_PIN_D0;
  config.pin_d1 = CAMERA_PIN_D1;
  config.pin_d2 = CAMERA_PIN_D2;
  config.pin_d3 = CAMERA_PIN_D3;
  config.pin_d4 = CAMERA_PIN_D4;
  config.pin_d5 = CAMERA_PIN_D5;
  config.pin_d6 = CAMERA_PIN_D6;
  config.pin_d7 = CAMERA_PIN_D7;
  config.pin_xclk = CAMERA_PIN_XCLK;
  config.pin_pclk = CAMERA_PIN_PCLK;
  config.pin_vsync = CAMERA_PIN_VSYNC;
  config.pin_href = CAMERA_PIN_HREF;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  config.pin_sccb_sda = CAMERA_PIN_SIOD;
  config.pin_sccb_scl = CAMERA_PIN_SIOC;
#else
  config.pin_sscb_sda = CAMERA_PIN_SIOD;
  config.pin_sscb_scl = CAMERA_PIN_SIOC;
#endif
  config.pin_pwdn = CAMERA_PIN_PWDN;
  config.pin_reset = CAMERA_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_GRAYSCALE;
  config.frame_size = FRAMESIZE_QQVGA;
  config.jpeg_quality = 12;
  config.fb_count = 1;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  const esp_err_t error = esp_camera_init(&config);
  if (error != ESP_OK) {
    Serial.printf(
        "ERROR: Camera initialization failed (%s, 0x%x); verify the camera sensor and pin map.\n",
        esp_err_to_name(error), static_cast<unsigned int>(error));
    return;
  }

  cameraReady = true;
  const sensor_t *sensor = esp_camera_sensor_get();
  if (sensor != nullptr) {
    Serial.printf("[CAMERA] Sensor PID: 0x%04x\n", sensor->id.PID);
  }
  Serial.println(
      "Camera initialized at 160x120 grayscale; 25 FPS capture/analysis is best-effort while a camera window is active.");
}

void captureConfirmedPhoto();

void updateMotionDetection() {
  if (!cameraReady || !isComputerVisionWindowOpen() ||
      millis() - lastMotionSampleAtMs < MOTION_SAMPLE_INTERVAL_MS) {
    return;
  }
  lastMotionSampleAtMs = millis();

  camera_fb_t *frame = esp_camera_fb_get();
  if (frame == nullptr) {
    Serial.println("ERROR: Could not acquire a camera frame.");
    return;
  }
  if (frame->format != PIXFORMAT_GRAYSCALE ||
      frame->len < MOTION_FRAME_BYTES) {
    Serial.println("ERROR: Camera returned an unexpected frame format or size.");
    esp_camera_fb_return(frame);
    return;
  }

  const uint8_t *pixels = frame->buf;
  if (!hasPreviousCameraFrame) {
    std::memcpy(previousCameraFrame, pixels, MOTION_FRAME_BYTES);
    hasPreviousCameraFrame = true;
    esp_camera_fb_return(frame);
    return;
  }

  size_t changedSamples = 0;
  int32_t sumX = 0;
  int32_t sumY = 0;
  size_t minX = MOTION_SAMPLE_COLUMNS;
  size_t minY = MOTION_SAMPLE_ROWS;
  size_t maxX = 0;
  size_t maxY = 0;
  for (size_t y = 0; y < MOTION_FRAME_HEIGHT; y += MOTION_SAMPLE_STRIDE) {
    for (size_t x = 0; x < MOTION_FRAME_WIDTH; x += MOTION_SAMPLE_STRIDE) {
      const size_t index = y * MOTION_FRAME_WIDTH + x;
      const int difference = std::abs(static_cast<int>(pixels[index]) -
                                      static_cast<int>(previousCameraFrame[index]));
      if (difference < MOTION_PIXEL_DIFFERENCE_THRESHOLD) {
        continue;
      }

      const size_t sampleX = x / MOTION_SAMPLE_STRIDE;
      const size_t sampleY = y / MOTION_SAMPLE_STRIDE;
      ++changedSamples;
      sumX += static_cast<int32_t>(sampleX);
      sumY += static_cast<int32_t>(sampleY);
      minX = min(minX, sampleX);
      minY = min(minY, sampleY);
      maxX = max(maxX, sampleX);
      maxY = max(maxY, sampleY);
    }
  }
  constexpr size_t SAMPLE_COUNT = MOTION_SAMPLE_COLUMNS * MOTION_SAMPLE_ROWS;
  latestMotionPercent = static_cast<uint8_t>(
      (changedSamples * 100U) / SAMPLE_COUNT);
  std::memcpy(previousCameraFrame, pixels, MOTION_FRAME_BYTES);
  esp_camera_fb_return(frame);

  bool personLikeMotion = false;
  int16_t motionCenterX = 0;
  int16_t motionCenterY = 0;
  if (changedSamples > 0) {
    const size_t motionWidth = maxX - minX + 1;
    const size_t motionHeight = maxY - minY + 1;
    personLikeMotion =
        latestMotionPercent >= MOTION_PERCENT_THRESHOLD &&
        latestMotionPercent <= PERSON_MAX_MOTION_PERCENT &&
        motionWidth >= PERSON_MIN_WIDTH_SAMPLES &&
        motionHeight >= PERSON_MIN_HEIGHT_SAMPLES &&
        motionHeight >= motionWidth;
    motionCenterX = static_cast<int16_t>(sumX / changedSamples);
    motionCenterY = static_cast<int16_t>(sumY / changedSamples);
  }

  if (personLikeMotion) {
    if (cameraWindowMode == CameraWindowMode::RssiVision) {
      rssiVisionSawMotion = true;
    }
    motionQuietCount = 0;
    if (motionCandidateCount < MOTION_CONFIRM_FRAMES) {
      ++motionCandidateCount;
    }
    if (!cameraMotionDetected &&
        motionCandidateCount >= MOTION_CONFIRM_FRAMES) {
      cameraMotionDetected = true;
      Serial.printf("[CAMERA] Motion detected (person-like region, %u%% changed samples).\n",
                    latestMotionPercent);
    }
  } else {
    motionCandidateCount = 0;
    if (motionQuietCount < MOTION_CLEAR_FRAMES) {
      ++motionQuietCount;
    }
    if (cameraMotionDetected &&
        motionQuietCount >= MOTION_CLEAR_FRAMES) {
      cameraMotionDetected = false;
      Serial.println("[CAMERA] Motion cleared.");
    }
  }

  if (!personLikeMotion) {
    personCandidateCount = 0;
    walkingMotionCount = 0;
    hasPreviousMotionCenter = false;
    return;
  }

  if (hasPreviousMotionCenter) {
    const int centerDisplacement =
        std::abs(static_cast<int>(motionCenterX) - previousMotionCenterX) +
        std::abs(static_cast<int>(motionCenterY) - previousMotionCenterY);
    if (centerDisplacement >= 2 &&
        walkingMotionCount < WALKING_CONFIRM_FRAMES) {
      ++walkingMotionCount;
    } else if (walkingMotionCount > 0) {
      --walkingMotionCount;
    }
  }
  previousMotionCenterX = motionCenterX;
  previousMotionCenterY = motionCenterY;
  hasPreviousMotionCenter = true;
  if (personCandidateCount < PERSON_CONFIRM_FRAMES) {
    ++personCandidateCount;
  }

  if (photoDecisionPending && personCandidateCount >= PERSON_CONFIRM_FRAMES) {
    personEstimateDetected = true;
    personEstimateCompleted = true;
    walkingEstimateKnown = true;
    walkingEstimate = walkingMotionCount >= WALKING_CONFIRM_FRAMES;
    photoDecisionPending = false;
    Serial.printf("[VISION] Person-like motion estimate: detected; walking: %s (experimental). Taking photo.\n",
                  walkingEstimate ? "yes" : "no");
    captureConfirmedPhoto();
  }
}

void captureConfirmedPhoto() {
  if (!cameraReady) {
    Serial.println("ERROR: Cannot capture a confirmed photo; camera is unavailable.");
    return;
  }

  camera_fb_t *frame = esp_camera_fb_get();
  if (frame == nullptr) {
    Serial.println("ERROR: Could not acquire a frame for the confirmed photo.");
    return;
  }

  uint8_t *jpegBuffer = nullptr;
  size_t jpegLength = 0;
  const bool encoded = frame2jpg(frame, BLE_CAMERA_JPEG_QUALITY, &jpegBuffer,
                                 &jpegLength);
  esp_camera_fb_return(frame);
  if (!encoded || jpegBuffer == nullptr || jpegLength == 0) {
    std::free(jpegBuffer);
    Serial.println("ERROR: Could not encode the confirmed photo as JPEG.");
    return;
  }

  std::free(confirmedPhotoJpeg);
  confirmedPhotoJpeg = jpegBuffer;
  confirmedPhotoLength = jpegLength;
  ++confirmedPhotoSequence;
  hasConfirmedPhoto = true;
  blePhotoPending = true;
  Serial.printf("[CAMERA] Captured person-estimated photo #%u (%u bytes).\n",
                static_cast<unsigned int>(confirmedPhotoSequence),
                static_cast<unsigned int>(confirmedPhotoLength));
}

void sendConfirmedPhotoOverBle() {
  if (!blePhotoPending || !SerialLog.cameraFeedSubscribed()) {
    return;
  }

  if (SerialLog.sendCameraFrame(bleCameraFrameSequence++, confirmedPhotoJpeg,
                                confirmedPhotoLength, true)) {
    blePhotoPending = false;
    Serial.printf("[BLE] Sent confirmed photo #%u.\n",
                  static_cast<unsigned int>(confirmedPhotoSequence));
  } else {
    Serial.println("ERROR: BLE could not send the confirmed photo.");
  }
}

void updateBleCameraFeed() {
  const uint32_t now = millis();
  if (!cameraReady || !isCameraFeedWindowOpen() ||
      !SerialLog.cameraFeedSubscribed() ||
      now - lastBleCameraFrameAtMs < BLE_CAMERA_FRAME_INTERVAL_MS) {
    return;
  }
  lastBleCameraFrameAtMs = now;

  camera_fb_t *frame = esp_camera_fb_get();
  if (frame == nullptr) {
    Serial.println("ERROR: Could not acquire a frame for the BLE camera feed.");
    return;
  }

  uint8_t *jpegBuffer = nullptr;
  size_t jpegLength = 0;
  const bool encoded = frame2jpg(frame, BLE_CAMERA_JPEG_QUALITY, &jpegBuffer,
                                 &jpegLength);
  esp_camera_fb_return(frame);
  if (!encoded || jpegBuffer == nullptr || jpegLength == 0) {
    std::free(jpegBuffer);
    Serial.println("ERROR: Could not encode a BLE camera frame as JPEG.");
    return;
  }

  if (!SerialLog.sendCameraFrame(bleCameraFrameSequence++, jpegBuffer,
                                 jpegLength)) {
    Serial.println("ERROR: BLE camera frame could not be sent.");
  }
  std::free(jpegBuffer);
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
  } else if (changeDetected && !pirConfirmationTimedOut) {
    requestedState = LedState::Activity;
  } else {
    requestedState = LedState::Quiet;
  }

  if (requestedState == displayedLedState) {
    return;
  }
  displayedLedState = requestedState;

  uint32_t color = statusLed.Color(0, 255, 0);
  switch (requestedState) {
    case LedState::Quiet:
      color = statusLed.Color(0, 255, 255);
      break;
    case LedState::Activity:
      color = statusLed.Color(255, 255, 0);
      break;
    case LedState::Verified:
      color = statusLed.Color(128, 0, 128);
      break;
    case LedState::Unknown:
      return;
  }

  statusLed.setPixelColor(0, color);
  statusLed.show();
}

void updatePirState() {
  const uint32_t now = millis();
  bool risingEdgePending = false;
  uint32_t risingEdgeAtMs = 0;
  portENTER_CRITICAL(&pirEventMux);
  if (pirRisingEdgePending) {
    risingEdgePending = true;
    risingEdgeAtMs = pirRisingEdgeAtMs;
    pirRisingEdgePending = false;
  }
  portEXIT_CRITICAL(&pirEventMux);
  if (risingEdgePending) {
    lastPirMotionAtMs = risingEdgeAtMs;
    hasPirMotionEvent = true;
    Serial.printf("[PIR] Rising edge latched at %lu ms.\n",
                  static_cast<unsigned long>(lastPirMotionAtMs));
  }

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
    const int32_t pirEventOffsetMs =
        static_cast<int32_t>(lastPirMotionAtMs - rssiActivityStartedAtMs);
    const bool pirEventCorrelates =
        hasPirMotionEvent &&
        pirEventOffsetMs >= 0 &&
        pirEventOffsetMs <= static_cast<int32_t>(PIR_CONFIRMATION_TIMEOUT_MS);
    if (pirEventCorrelates) {
      pirConfirmed = true;
      Serial.printf("[VERIFY] Fresh PIR rising edge %lu ms after RSSI; confirmed by HC-SR501. LED is purple.\n",
                    static_cast<unsigned long>(pirEventOffsetMs));
      updateStatusLed();
      startCameraFeedWindow(now, CameraWindowMode::PirVideo);
    } else if (activityElapsedMs > PIR_CONFIRMATION_TIMEOUT_MS) {
      pirConfirmationTimedOut = true;
      Serial.println("[VERIFY] HC-SR501 did not confirm RSSI activity within 0.8 seconds; LED is cyan.");
      updateStatusLed();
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
  hasPirMotionEvent = false;
  portENTER_CRITICAL(&pirEventMux);
  pirRisingEdgePending = false;
  portEXIT_CRITICAL(&pirEventMux);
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
        Serial.println("SIGNAL ACTIVITY detected (RSSI variation only); waiting for PIR confirmation.");
        startCameraFeedWindow(rssiActivityStartedAtMs,
                              CameraWindowMode::RssiVision);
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
    if (clearCount < REQUIRED_QUIET_SAMPLES) {
      ++clearCount;
    }
    if (clearCount >= REQUIRED_QUIET_SAMPLES) {
      if (pirConfirmed || pirConfirmationTimedOut) {
        changeDetected = false;
        clearCount = 0;
        pirConfirmed = false;
        pirConfirmationTimedOut = false;
        if (cameraWindowMode == CameraWindowMode::RssiVision) {
          stopRssiVisionWindow();
        }
        Serial.println("signal is stable again");
      } else {
        Serial.println("RSSI is stable; waiting for PIR confirmation.");
      }
      updateStatusLed();
      return;
    }
  } else {
    clearCount = 0;
  }
  if (pirConfirmationTimedOut) {
    Serial.println("RSSI activity remains unconfirmed; LED is cyan.");
  } else {
    Serial.println("signal variation continues");
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);

  const uint32_t serialStart = millis();
  while (!Serial && millis() - serialStart < 3000) {
    delay(10);
  }
  delay(100);
  Serial.println("[BOOT] ESP32-S3 N16R8 camera monitor starting.");
  Serial.println("[BOOT] Serial is mirrored to native USB CDC and UART0 (115200 baud).");
  waveRadarBegin(BLE_DEVICE_NAME);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.println("ESP32-S3 Wi-Fi signal-change monitor");
  Serial.println("RSSI detects signal variation; PIR and frame differencing confirm motion, not person identity.");
  Serial.println("Monitoring SSID: \"Area 51\"");
  Serial.println("LED: cyan=idle or PIR timeout, yellow=RSSI awaiting PIR, purple=RSSI + PIR confirmed.");
  Serial.printf("Hotspot SSID: %s (WPA2-Personal, broadcast enabled).\n",
                HOTSPOT_SSID);
  Serial.printf("BLE serial: connect to \"%s\" and subscribe to TX notifications.\n",
                BLE_DEVICE_NAME);
  Serial.printf("HC-SR501 output: GPIO%u (allow warm-up after power-on).\n",
                PIR_SENSOR_PIN);
  Serial.println("PIR rising edges are latched so Wi-Fi scans cannot miss short triggers.");
  Serial.println("Send 'l' over Serial to list nearby networks.");
  Serial.println("Send 'c' over Serial to reset the signal history.");
  Serial.println("RSSI starts a 4-second vision window; PIR confirmation starts a 5-second video with 2-second person estimation.");
  pinMode(PIR_SENSOR_PIN, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(PIR_SENSOR_PIN), onPirRisingEdge,
                  RISING);
  statusLed.begin();
  statusLed.setBrightness(32);
  statusLed.clear();
  statusLed.show();
  updateStatusLed();
  startCamera();
  listVisibleNetworks();
  WiFi.mode(WIFI_AP_STA);
  WiFi.disconnect();
  startHotspot();
  resetSignalHistory();
}

void loop() {
  updateCameraFeedWindow();
  updateMotionDetection();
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
  updateMotionDetection();
  if (hotspotReady) {
    dashboardServer.handleClient();
  }

  const uint32_t now = millis();
  const bool pirVideoActive =
      cameraFeedWindowOpen && cameraWindowMode == CameraWindowMode::PirVideo;
  if (!pirVideoActive &&
      now - lastRssiScanAtMs >= RSSI_SCAN_INTERVAL_MS) {
    lastRssiScanAtMs = now;
    int rssi = 0;
    if (readTargetRssi(rssi)) {
      processRssi(rssi);
    } else if (targetBssid.length() == 0) {
      Serial.println("Configured SSID not found; retrying.");
    } else {
      Serial.printf("Target access point \"%s\" not found; retrying.\n",
                    targetSsid.c_str());
    }
  }

  updatePirState();
  updateMotionDetection();
  if (hotspotReady) {
    dashboardServer.handleClient();
  }
  sendConfirmedPhotoOverBle();
  updateBleCameraFeed();
  delay(1);
}
