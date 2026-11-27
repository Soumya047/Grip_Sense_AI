/*
  ==========================================================
  GRIP SENSE AI - UPDATED CAMERA + LIGHT CONTROL FIRMWARE
  ESP32-S3 N16R8 + OV3660
  SSD1306 OLED + BH1750 + WS2812B 8-LED RING
  ==========================================================

  Dashboard:       http://<ESP32-IP>/
  Dashboard port:  80
  Camera stream:   http://<ESP32-IP>:81/stream

  OLED + BH1750 I2C: SDA GPIO 21, SCL GPIO 47
  BH1750 address: 0x23 (ADD to GND) or 0x5C (ADD to 3V3)
  WS2812B data:    GPIO 14

  Preview:         QVGA 320x240, lower-lag stream
  Still capture:   SVGA 800x600

  Required Arduino libraries:
  - Adafruit GFX Library
  - Adafruit SSD1306
  - FastLED

  TinyML: 96x96 RGB INT8 classifier (BAD=0, GOOD=1).
  Automatic inference runs periodically on the live camera frame.
*/

#include <Arduino.h>
#include "esp_camera.h"
#include "img_converters.h"
#include "TFLiteMicro_ArduinoESP32S3.h"
#include <WiFi.h>
#include <WebServer.h>
#include "esp_http_server.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <FastLED.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "gripsense_model_int8_model.h"

// ---------------- WI-FI ----------------
// Enter your NEW hotspot password here. The previously shared password has been exposed.
const char* WIFI_SSID = "12345678";
const char* WIFI_PASSWORD = "12345678";

// ---------------- OLED / I2C ----------------
#define I2C_SDA 21
#define I2C_SCL 47
#define OLED_ADDRESS 0x3C
#define OLED_WIDTH 128
#define OLED_HEIGHT 64

Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
bool oledReady = false;

// ---------------- BH1750 AMBIENT LIGHT SENSOR ----------------
#define BH1750_ADDR_LOW  0x23
#define BH1750_ADDR_HIGH 0x5C
uint8_t bhAddress = BH1750_ADDR_LOW;
bool bh1750Ready = false;
float ambientLux = -1.0f;
float filteredLux = -1.0f;
const float DARK_ON_LUX = 20.0f;
const float BRIGHT_OFF_LUX = 50.0f;
const unsigned long LUX_SAMPLE_MS = 1000;
unsigned long lastLuxRead = 0;
unsigned long lastOledUpdate = 0;

// ---------------- WS2812B RING ----------------
#define LED_PIN 14
#define NUM_LEDS 8
#define LED_BRIGHTNESS 45

CRGB leds[NUM_LEDS];

enum LightMode {
  LIGHT_AUTO,
  LIGHT_MANUAL_ON,
  LIGHT_MANUAL_OFF
};

LightMode lightMode = LIGHT_AUTO;
bool ringIsOn = false;

// ---------------- OV3660 CAMERA PINS ----------------
// Preserved from the user's previously working firmware.
#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5

#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11

#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

#define CAMERA_HMIRROR 1
#define CAMERA_VFLIP 1

// ---------------- SERVER / SHARED CAMERA LOCK ----------------
WebServer server(80);
httpd_handle_t streamServer = NULL;
SemaphoreHandle_t cameraMutex = NULL;

bool cameraReady = false;
bool wifiReady = false;

// ---------------- TINYML CLASSIFIER ----------------
static const int MODEL_INPUT_W = 96;
static const int MODEL_INPUT_H = 96;
static const uint32_t AUTO_INFER_INTERVAL_MS = 2500;
static const size_t JPEG_COPY_MAX = 180000;
bool modelReady = false;
bool hasPrediction = false;
bool inferenceBusy = false;
String predictionLabel = "WAITING";
float predictionConfidence = 0.0f;
uint32_t inferenceTimeMs = 0;
unsigned long lastInferenceAt = 0;

const uint32_t STREAM_FRAME_DELAY_MS = 150; // target about 6-7 FPS

// ==========================================================
// OLED
// ==========================================================

void oledMessage(const String &line1,
                 const String &line2 = "",
                 const String &line3 = "") {
  if (!oledReady) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("GRIP SENSE AI");
  display.println("---------------------");
  display.println(line1);
  if (line2.length()) display.println(line2);
  if (line3.length()) display.println(line3);
  display.display();
}

void startOLED() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println("[OLED] Not detected at 0x3C");
    return;
  }

  oledReady = true;
  oledMessage("Starting...");
  Serial.println("[OLED] OK at 0x3C");
}

// ==========================================================
// I2C SCANNER (OLED + BH1750)
// ==========================================================

void scanI2C() {
  Serial.println("[I2C] Scanning shared OLED + BH1750 bus...");
  bool foundAny = false;
  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();
    if (error == 0) {
      Serial.printf("[I2C] Device found at 0x%02X\\n", address);
      foundAny = true;
    }
  }
  if (!foundAny) Serial.println("[I2C] No I2C devices found");
}

// ==========================================================
// WHITE-ONLY RING CONTROL
// ==========================================================

void setRing(bool on) {
  ringIsOn = on;

  FastLED.setBrightness(LED_BRIGHTNESS);

  if (on) {
    // Every LED is white. No rainbow/status colours.
    fill_solid(leds, NUM_LEDS, CRGB(255, 255, 255));
  } else {
    FastLED.clear();
  }

  FastLED.show();
}

void startRing() {
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(LED_BRIGHTNESS);
  FastLED.clear();
  FastLED.show();

  ringIsOn = false;
  Serial.println("[RING] Initialised; white-only; OFF at boot");
}

String lightModeName() {
  if (lightMode == LIGHT_AUTO) return "AUTO";
  if (lightMode == LIGHT_MANUAL_ON) return "MANUAL ON";
  return "MANUAL OFF";
}

// ==========================================================
// BH1750 SENSOR
// ==========================================================

bool bhWrite(uint8_t command) {
  Wire.beginTransmission(bhAddress);
  Wire.write(command);
  return Wire.endTransmission() == 0;
}

bool startBH1750() {
  bool lowFound = false;
  bool highFound = false;
  for (int attempt = 1; attempt <= 3; attempt++) {
    Wire.beginTransmission(BH1750_ADDR_LOW);
    lowFound = (Wire.endTransmission() == 0);
    Wire.beginTransmission(BH1750_ADDR_HIGH);
    highFound = (Wire.endTransmission() == 0);
    if (lowFound || highFound) break;
    Serial.printf("[BH1750] Detection attempt %d/3 failed\n", attempt);
    delay(250);
  }
  if (!lowFound && !highFound) {
    bh1750Ready = false;
    Serial.println("[BH1750] NOT FOUND at 0x23 or 0x5C; check power, common GND, SDA=21, SCL=47, ADD");
    return false;
  }
  bhAddress = lowFound ? BH1750_ADDR_LOW : BH1750_ADDR_HIGH;
  if (!bhWrite(0x01)) {
    bh1750Ready = false;
    Serial.println("[BH1750] Power-on command failed");
    return false;
  }
  delay(10);
  if (!bhWrite(0x10)) {
    bh1750Ready = false;
    Serial.println("[BH1750] Measurement command failed");
    return false;
  }
  delay(180);
  bh1750Ready = true;
  Serial.printf("[BH1750] DETECTED at 0x%02X; auto thresholds ON<%.0f lux, OFF>%.0f lux\n", bhAddress, DARK_ON_LUX, BRIGHT_OFF_LUX);
  return true;
}

bool readBH1750(float &lux) {
  if (!bh1750Ready) return false;
  Wire.requestFrom((uint8_t)bhAddress, (uint8_t)2);
  if (Wire.available() < 2) return false;
  uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
  lux = raw / 1.2f;
  return true;
}

void updateLightSensor() {
  if (millis() - lastLuxRead < LUX_SAMPLE_MS) return;
  lastLuxRead = millis();
  static unsigned long lastRetry = 0;
  if (!bh1750Ready) {
    if (millis() - lastRetry >= 5000) {
      lastRetry = millis();
      Serial.println("[BH1750] Retrying sensor detection...");
      startBH1750();
    }
    if (lightMode == LIGHT_AUTO && ringIsOn) setRing(false);
    return;
  }
  float sample = 0.0f;
  if (!readBH1750(sample)) {
    Serial.println("[BH1750] Read failed; automatic control paused and ring switched OFF");
    bh1750Ready = false;
    filteredLux = -1.0f;
    if (lightMode == LIGHT_AUTO) setRing(false);
    return;
  }
  ambientLux = sample;
  if (filteredLux < 0) filteredLux = sample;
  else filteredLux = (0.70f * filteredLux) + (0.30f * sample);
  if (lightMode != LIGHT_AUTO) return;
  if (!ringIsOn && filteredLux < DARK_ON_LUX) {
    setRing(true);
    Serial.printf("[AUTO] %.1f lux (<20) -> WHITE RING ON\n", filteredLux);
  } else if (ringIsOn && filteredLux > BRIGHT_OFF_LUX) {
    setRing(false);
    Serial.printf("[AUTO] %.1f lux (>50) -> RING OFF\n", filteredLux);
  }
}

// ==========================================================
// OLED STATUS
// ==========================================================

void updateOLEDStatus() {
  if (!oledReady || millis() - lastOledUpdate < 1200) return;
  lastOledUpdate = millis();
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("GRIP SENSE AI");
  display.println("---------------------");
  display.print("AI: ");
  display.println(hasPrediction ? predictionLabel : (modelReady ? "SCANNING..." : "MODEL ERROR"));
  if (hasPrediction) {
    display.print("Confidence: ");
    display.print(predictionConfidence * 100.0f, 1);
    display.println("%");
  }
  display.print("Ring: "); display.println(ringIsOn ? "WHITE ON" : "OFF");
  display.print("WiFi: "); display.println(wifiReady ? "CONNECTED" : "OFFLINE");
  if (wifiReady) display.println(WiFi.localIP().toString());
  display.display();
}

// ==========================================================
// CAMERA INITIALISATION
// ==========================================================

bool startCamera() {
  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  // Smooth live preview, close to the user's original settings.
  config.frame_size = FRAMESIZE_QVGA; // 320 x 240
  config.jpeg_quality = 18;            // lower lag / moderate quality

  config.fb_count = psramFound() ? 2 : 1;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK) {
    Serial.printf("[CAMERA] Init failed: 0x%x\n", err);
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_hmirror(sensor, CAMERA_HMIRROR);
    sensor->set_vflip(sensor, CAMERA_VFLIP);
    sensor->set_framesize(sensor, FRAMESIZE_QVGA);
    sensor->set_quality(sensor, 18);
    // Leave exposure/white balance on camera auto defaults.
  }

  Serial.println("[CAMERA] OV3660 ready: QVGA preview, quality 18");
  return true;
}

// ==========================================================
// TINYML IMAGE CLASSIFICATION
// ==========================================================

bool initialiseTinyML() {
  Serial.println("[TFLM] Initialising Grip Sense AI model...");
  TFLMinterpreter = TFLMsetupModel<TFLMnumberOperators, 300000>(
      TFLM_gripsense_model_int8_model, TFLMgetResolver, true);
  if (!TFLMinterpreter || !TFLMinput || !TFLMoutput) {
    Serial.println("[TFLM] Model initialisation failed");
    return false;
  }
  if (TFLMinput->type != kTfLiteInt8 || TFLMoutput->type != kTfLiteInt8 ||
      TFLMinput->bytes < MODEL_INPUT_W * MODEL_INPUT_H * 3 ||
      TFLMoutput->bytes < 2) {
    Serial.printf("[TFLM] Unexpected tensor types/sizes. input type=%d bytes=%u output type=%d bytes=%u\n",
                  TFLMinput->type, (unsigned)TFLMinput->bytes,
                  TFLMoutput->type, (unsigned)TFLMoutput->bytes);
    return false;
  }
  Serial.printf("[TFLM] Ready. Input scale=%.8f zero=%d; output scale=%.8f zero=%d\n",
                TFLMinput->params.scale, TFLMinput->params.zero_point,
                TFLMoutput->params.scale, TFLMoutput->params.zero_point);
  return true;
}

bool classifyCurrentFrame() {
  if (!cameraReady || !modelReady || inferenceBusy) return false;
  inferenceBusy = true;
  unsigned long started = millis();

  // Copy a single JPEG frame while holding the camera lock, then release it
  // before decoding/inference so the live stream is blocked for less time.
  uint8_t *jpgCopy = nullptr;
  size_t jpgLength = 0;
  uint16_t frameW = 0, frameH = 0;
  if (cameraMutex && xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(2500)) != pdTRUE) {
    inferenceBusy = false;
    Serial.println("[AI] Camera busy; skipped this inference cycle");
    return false;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (fb && fb->format == PIXFORMAT_JPEG && fb->len <= JPEG_COPY_MAX) {
    jpgCopy = (uint8_t*)ps_malloc(fb->len);
    if (jpgCopy) {
      memcpy(jpgCopy, fb->buf, fb->len);
      jpgLength = fb->len;
      frameW = fb->width;
      frameH = fb->height;
    }
  }
  if (fb) esp_camera_fb_return(fb);
  if (cameraMutex) xSemaphoreGive(cameraMutex);

  if (!jpgCopy || !jpgLength || !frameW || !frameH) {
    if (jpgCopy) free(jpgCopy);
    inferenceBusy = false;
    Serial.println("[AI] Could not acquire/copy JPEG frame");
    return false;
  }

  size_t rgbBytes = (size_t)frameW * frameH * 3;
  uint8_t *rgb = (uint8_t*)ps_malloc(rgbBytes);
  if (!rgb || !fmt2rgb888(jpgCopy, jpgLength, PIXFORMAT_JPEG, rgb)) {
    free(jpgCopy);
    if (rgb) free(rgb);
    inferenceBusy = false;
    Serial.println("[AI] JPEG-to-RGB conversion failed");
    return false;
  }
  free(jpgCopy);

  // Training notebook uses image_size=(96,96), RGB, pixels 0..255,
  // and Rescaling(1/255) inside the network. Apply the model's INT8
  // input scale and zero point to the original 0..255 camera pixels.
  const float inScale = TFLMinput->params.scale;
  const int inZero = TFLMinput->params.zero_point;
  if (inScale <= 0.0f) {
    free(rgb);
    inferenceBusy = false;
    Serial.println("[AI] Invalid model input quantisation scale");
    return false;
  }

  int index = 0;
  for (int y = 0; y < MODEL_INPUT_H; y++) {
    uint32_t sy = ((uint32_t)y * frameH) / MODEL_INPUT_H;
    for (int x = 0; x < MODEL_INPUT_W; x++) {
      uint32_t sx = ((uint32_t)x * frameW) / MODEL_INPUT_W;
      const uint8_t *px = &rgb[((size_t)sy * frameW + sx) * 3];
      for (int c = 0; c < 3; c++) {
        int q = (int)lroundf((float)px[c] / inScale) + inZero;
        q = constrain(q, -128, 127);
        TFLMinput->data.int8[index++] = (int8_t)q;
      }
    }
  }
  free(rgb);

  if (!TFLMpredict()) {
    inferenceBusy = false;
    Serial.println("[AI] TFLM prediction failed");
    return false;
  }

  int8_t out0 = TFLMoutput->data.int8[0];
  int8_t out1 = TFLMoutput->data.int8[1];
  float outScale = TFLMoutput->params.scale;
  int outZero = TFLMoutput->params.zero_point;
  float score0 = ((int)out0 - outZero) * outScale;
  float score1 = ((int)out1 - outZero) * outScale;
  int best = (score1 > score0) ? 1 : 0; // 0=BAD, 1=GOOD

  predictionLabel = best == 1 ? "GOOD" : "BAD";
  predictionConfidence = best == 1 ? score1 : score0;
  predictionConfidence = constrain(predictionConfidence, 0.0f, 1.0f);
  inferenceTimeMs = millis() - started;
  hasPrediction = true;
  inferenceBusy = false;

  Serial.printf("[AI] %s | confidence %.1f%% | %lu ms | raw=%d,%d\n",
                predictionLabel.c_str(), predictionConfidence * 100.0f,
                (unsigned long)inferenceTimeMs, out0, out1);
  oledMessage("TYRE RESULT: " + predictionLabel,
              "Confidence: " + String(predictionConfidence * 100.0f, 1) + "%",
              "Advisory AI result");
  return true;
}

// ==========================================================
// DASHBOARD HTML
// ==========================================================

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Grip Sense AI | Inspection Console</title>
<style>
:root{--bg:#08141c;--panel:#122631;--panel2:#193541;--line:#2c4a56;--mint:#19d3a2;--text:#eff7f8;--muted:#a9bdc5}
*{box-sizing:border-box}
body{margin:0;background:radial-gradient(circle at top right,#173441 0,#08141c 48%);color:var(--text);font-family:Arial,Helvetica,sans-serif}
header{padding:18px 5%;background:#0d202a;border-bottom:1px solid var(--line);display:flex;align-items:center;justify-content:space-between;gap:12px}
.brand{font-size:22px;font-weight:800;letter-spacing:1px}.brand span{color:var(--mint)}
.pill{border:1px solid var(--line);border-radius:30px;padding:8px 12px;color:var(--mint);font-size:12px}
main{width:min(1200px,94%);margin:24px auto 50px}
h1{font-size:25px;margin:0 0 6px}.subtitle{color:var(--muted);margin:0 0 20px;font-size:14px}
.stats{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin-bottom:18px}
.stat,.card{background:linear-gradient(145deg,var(--panel),#10212a);border:1px solid var(--line);border-radius:16px}
.stat{padding:14px}.stat small{color:var(--muted);display:block;margin-bottom:7px}.stat strong{font-size:20px}
.layout{display:grid;grid-template-columns:1.2fr .8fr;gap:16px}
.card{padding:15px;min-width:0}.card h2{font-size:14px;letter-spacing:.7px;margin:0 0 12px;color:#dce9ed}
.media{width:100%;aspect-ratio:4/3;object-fit:contain;background:#02070a;border-radius:11px;display:block}
.placeholder{aspect-ratio:4/3;display:grid;place-items:center;background:#02070a;border-radius:11px;color:var(--muted);text-align:center;padding:20px}
.controls{display:flex;flex-wrap:wrap;gap:10px;margin-top:14px}
button{border:0;border-radius:10px;padding:13px 15px;font-weight:700;cursor:pointer;background:var(--panel2);color:white;flex:1;min-width:120px}
button.primary{background:var(--mint);color:#06221a}
button:disabled{opacity:.45;cursor:not-allowed}
.message{min-height:22px;color:var(--mint);font-size:14px;margin-top:13px}
.help{color:var(--muted);font-size:13px;line-height:1.7;margin-top:14px}
.full{margin-top:16px}
@media(max-width:800px){.layout{grid-template-columns:1fr}.stats{grid-template-columns:1fr 1fr}}
@media(max-width:420px){.stats{grid-template-columns:1fr}.brand{font-size:19px}}
</style>
</head>
<body>
<header>
 <div class="brand">GRIP <span>SENSE AI</span></div>
 <div class="pill">OV3660 CAMERA SYSTEM</div>
</header>
<main>
 <h1>Tyre Inspection Console</h1>
 <p class="subtitle">Live preview • Automatic TinyML tyre classification • White illumination</p>

 <section class="stats">
  <div class="stat"><small>Ambient light</small><strong id="lux">Reading...</strong></div>
  <div class="stat"><small>Ring light</small><strong id="ring">OFF</strong></div>
  <div class="stat"><small>Control mode</small><strong id="mode">AUTO</strong></div>
  <div class="stat"><small>AI tyre result</small><strong id="aiResult">WAITING</strong></div>
 </section>
 <section class="stats">
  <div class="stat"><small>AI confidence</small><strong id="aiConfidence">--</strong></div>
  <div class="stat"><small>Inference time</small><strong id="aiTime">--</strong></div>
  <div class="stat"><small>Model status</small><strong id="modelStatus">CHECKING</strong></div>
  <div class="stat"><small>Inspection mode</small><strong>AUTO</strong></div>
 </section>

 <section class="layout">
  <div class="card">
   <h2>LIVE CAMERA PREVIEW</h2>
   <img id="live" class="media" alt="Live camera feed">
   <div class="help">Keep the tyre tread steady and fill most of the camera view. Live preview is intentionally set to a lower resolution to reduce lag.</div>
  </div>
  <div class="card">
   <h2>CAPTURED TYRE IMAGE</h2>
   <div id="empty" class="placeholder">No image captured yet</div>
   <img id="photo" class="media" style="display:none" alt="Captured tyre image">
   <div class="controls">
    <button class="primary" id="capture" onclick="capturePhoto()">CAPTURE IMAGE</button>
    <button id="classify" onclick="classifyNow()">RUN AI NOW</button>
    <button id="download" onclick="downloadPhoto()" disabled>DOWNLOAD</button>
   </div>
   <div class="help">Captured still image uses a higher resolution than the live preview.</div>
  </div>
 </section>

 <section class="card full">
  <h2>ILLUMINATION CONTROL</h2>
  <div class="controls">
   <button class="primary" onclick="setLight('auto')">AUTO LIGHT</button>
   <button onclick="setLight('on')">WHITE LIGHT ON</button>
   <button onclick="setLight('off')">LIGHT OFF</button>
   <button onclick="refreshStream()">REFRESH CAMERA</button>
  </div>
  <div id="message" class="message">Connecting...</div>
  <div class="help">
    AUTO: ring turns ON below 20 lux and OFF above 50 lux. The gap prevents rapid switching.
    WHITE LIGHT ON and LIGHT OFF select manual control. The ring emits white light only.
  </div>
 </section>

 <section class="card full">
  <h2>SYSTEM GUIDE</h2>
  <div class="help">
   1. Place the tyre tread close to the camera and keep it steady, filling most of the preview.<br>
   2. The ESP32-S3 automatically classifies a camera frame approximately every 2.5 seconds. Use RUN AI NOW for an immediate test.<br>
   3. The result and confidence are shown here and on the OLED. CAPTURE IMAGE saves a high-resolution photo separately.<br>
   4. Keep lighting and camera distance similar to the training images. The model has only BAD and GOOD classes; it does not detect an empty scene.<br><br>
   This is an experimental visual classifier, not a calibrated tread-depth measurement or tyre roadworthiness certification.
  </div>
 </section>
</main>

<script>
let photoURL=null;
const live=document.getElementById('live');
const msg=document.getElementById('message');

function startStream(){
 const url='http://'+location.hostname+':81/stream';
 live.onerror=()=>msg.textContent='Camera stream unavailable. Check ESP32 and Wi-Fi.';
 live.src=url+'?t='+Date.now();
 msg.textContent='Camera stream connecting...';
}
async function capturePhoto(){
 const b=document.getElementById('capture');
 b.disabled=true;msg.textContent='Capturing high-resolution image...';
 try{
  const r=await fetch('/capture?t='+Date.now(),{cache:'no-store'});
  if(!r.ok)throw Error('HTTP '+r.status);
  const blob=await r.blob();
  if(photoURL)URL.revokeObjectURL(photoURL);
  photoURL=URL.createObjectURL(blob);
  const p=document.getElementById('photo');
  p.src=photoURL;p.style.display='block';
  document.getElementById('empty').style.display='none';
  document.getElementById('download').disabled=false;
  msg.textContent='Image captured ('+Math.round(blob.size/1024)+' KB).';
 }catch(e){msg.textContent='Capture failed: '+e.message;}
 b.disabled=false;
}
async function classifyNow(){
 const b=document.getElementById('classify');b.disabled=true;msg.textContent='Running TinyML inference...';
 try{const r=await fetch('/classify?t='+Date.now(),{cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);const d=await r.json();msg.textContent='AI result: '+d.result+' ('+(Number(d.confidence)*100).toFixed(1)+'%)';updateStatus();}
 catch(e){msg.textContent='AI classification failed: '+e.message;}
 b.disabled=false;
}
function downloadPhoto(){
 if(!photoURL)return;
 const a=document.createElement('a');
 a.href=photoURL;a.download='GripSense_Tyre_'+Date.now()+'.jpg';
 document.body.appendChild(a);a.click();a.remove();
}
async function setLight(state){
 try{
  const r=await fetch('/led?state='+state,{cache:'no-store'});
  if(!r.ok)throw Error('HTTP '+r.status);
  msg.textContent='White ring light '+state.toUpperCase();
  updateStatus();
 }catch(e){msg.textContent='Light control failed: '+e.message;}
}
function refreshStream(){
 live.src='';setTimeout(startStream,350);
}
async function updateStatus(){
 try{
  const r=await fetch('/health?t='+Date.now(),{cache:'no-store'});
  const d=await r.json();
  document.getElementById('ring').textContent=d.ring?'WHITE ON':'OFF';
  document.getElementById('mode').textContent=d.mode;
  document.getElementById('lux').textContent=d.bh1750 && Number(d.lux)>=0 ? Number(d.lux).toFixed(1)+' lux' : 'NOT FOUND';
   document.getElementById('aiResult').textContent=d.result||'WAITING';
   document.getElementById('aiConfidence').textContent=d.hasPrediction?(Number(d.confidence)*100).toFixed(1)+'%':'--';
   document.getElementById('aiTime').textContent=d.hasPrediction?d.inferenceMs+' ms':'--';
   document.getElementById('modelStatus').textContent=d.model?'READY':'ERROR';
 }catch(e){}
}
startStream();updateStatus();setInterval(updateStatus,2000);
</script>
</body>
</html>
)HTML";

// ==========================================================
// CAMERA STREAM HANDLER
// ==========================================================

static const char* STREAM_CONTENT_TYPE =
  "multipart/x-mixed-replace;boundary=gripsenseframe";

static esp_err_t streamHandler(httpd_req_t *req) {
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  char header[96];

  while (true) {
    if (cameraMutex &&
        xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(3000)) != pdTRUE) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      if (cameraMutex) xSemaphoreGive(cameraMutex);
      Serial.println("[STREAM] Frame capture failed");
      return ESP_FAIL;
    }

    res = httpd_resp_send_chunk(req, "\r\n--gripsenseframe\r\n",
                                strlen("\r\n--gripsenseframe\r\n"));

    if (res == ESP_OK) {
      int hlen = snprintf(header, sizeof(header),
                          "Content-Type: image/jpeg\r\n"
                          "Content-Length: %u\r\n\r\n",
                          (unsigned int)fb->len);
      res = httpd_resp_send_chunk(req, header, hlen);
    }

    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    }

    esp_camera_fb_return(fb);
    if (cameraMutex) xSemaphoreGive(cameraMutex);

    if (res != ESP_OK) break;
    vTaskDelay(pdMS_TO_TICKS(STREAM_FRAME_DELAY_MS));
  }

  return res;
}

void startStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.ctrl_port = 32769;
  config.max_open_sockets = 3;
  config.stack_size = 8192;
  config.lru_purge_enable = true;

  httpd_uri_t uri = {};
  uri.uri = "/stream";
  uri.method = HTTP_GET;
  uri.handler = streamHandler;
  uri.user_ctx = NULL;

  esp_err_t err = httpd_start(&streamServer, &config);
  if (err == ESP_OK) {
    httpd_register_uri_handler(streamServer, &uri);
    Serial.println("[STREAM] Started on port 81");
  } else {
    Serial.printf("[STREAM] Start failed: 0x%x\n", err);
  }
}

// ==========================================================
// HIGHER-RESOLUTION STILL CAPTURE
// ==========================================================

void captureHandler() {
  if (!cameraReady) {
    server.send(503, "text/plain", "Camera not ready");
    return;
  }

  if (cameraMutex &&
      xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(8000)) != pdTRUE) {
    server.send(503, "text/plain", "Camera busy; wait for stream and retry");
    return;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  camera_fb_t *fb = nullptr;

  // First try a higher-resolution still. Retry frame acquisition because
  // some OV3660 modules need extra settling time after framesize changes.
  if (sensor) {
    sensor->set_framesize(sensor, FRAMESIZE_SVGA); // 800 x 600
    sensor->set_quality(sensor, 12);
    delay(450);

    for (int attempt = 0; attempt < 3 && !fb; attempt++) {
      camera_fb_t *oldFrame = esp_camera_fb_get();
      if (oldFrame) esp_camera_fb_return(oldFrame);
      delay(120);
      fb = esp_camera_fb_get();
      if (!fb) {
        Serial.printf("[CAPTURE] SVGA frame attempt %d failed\n", attempt + 1);
        delay(180);
      }
    }
  }

  // Restore the low-lag live preview after obtaining the still frame.
  if (sensor) {
    sensor->set_framesize(sensor, FRAMESIZE_QVGA);
    sensor->set_quality(sensor, 18);
    delay(100);
  }

  // If SVGA acquisition failed, retry once at the known-working preview size.
  if (!fb) {
    Serial.println("[CAPTURE] Falling back to QVGA still");
    for (int attempt = 0; attempt < 2 && !fb; attempt++) {
      delay(150);
      fb = esp_camera_fb_get();
    }
  }

  if (!fb || fb->format != PIXFORMAT_JPEG) {
    if (fb) esp_camera_fb_return(fb);
    if (cameraMutex) xSemaphoreGive(cameraMutex);
    Serial.println("[CAPTURE] Failed: no JPEG framebuffer");
    server.send(500, "text/plain", "Camera returned no JPEG frame. Refresh camera and retry.");
    return;
  }

  const size_t imageLength = fb->len;
  WiFiClient client = server.client();
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Content-Disposition",
                    "inline; filename=GripSense_Tyre.jpg");
  server.setContentLength(imageLength);
  server.send(200, "image/jpeg", "");

  size_t totalSent = 0;
  const uint8_t *data = fb->buf;
  while (totalSent < imageLength && client.connected()) {
    size_t n = client.write(data + totalSent, imageLength - totalSent);
    if (n == 0) {
      delay(1);
      continue;
    }
    totalSent += n;
  }

  Serial.printf("[CAPTURE] %u bytes; sent %u bytes\n",
                (unsigned int)imageLength, (unsigned int)totalSent);

  esp_camera_fb_return(fb);
  if (cameraMutex) xSemaphoreGive(cameraMutex);
}

// ==========================================================
// LIGHT CONTROL ENDPOINT
// ==========================================================

void ledHandler() {
  if (!server.hasArg("state")) {
    server.send(400, "text/plain", "Missing state");
    return;
  }
  String state = server.arg("state");
  if (state == "on") {
    lightMode = LIGHT_MANUAL_ON;
    setRing(true);
    server.send(200, "text/plain", "White ring ON");
  } else if (state == "off") {
    lightMode = LIGHT_MANUAL_OFF;
    setRing(false);
    server.send(200, "text/plain", "Ring OFF");
  } else if (state == "auto") {
    lightMode = LIGHT_AUTO;
    if (bh1750Ready && filteredLux >= 0) {
      if (filteredLux < DARK_ON_LUX) setRing(true);
      else if (filteredLux > BRIGHT_OFF_LUX) setRing(false);
    } else {
      setRing(false);
    }
    server.send(200, "text/plain", "AUTO mode selected");
  } else {
    server.send(400, "text/plain", "Use state=on, state=off or state=auto");
  }
}

// ==========================================================
// HEALTH / DASHBOARD STATUS
// ==========================================================

void healthHandler() {
  String json = "{";
  json += "\"camera\":" + String(cameraReady ? "true" : "false");
  json += ",\"wifi\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false");
  json += ",\"psram\":" + String(psramFound() ? "true" : "false");
  json += ",\"bh1750\":" + String(bh1750Ready ? "true" : "false");
  json += ",\"lux\":" + String(filteredLux, 1);
  json += ",\"ring\":" + String(ringIsOn ? "true" : "false");
  json += ",\"mode\":\"" + lightModeName() + "\"";
  json += ",\"model\":" + String(modelReady ? "true" : "false");
  json += ",\"hasPrediction\":" + String(hasPrediction ? "true" : "false");
  json += ",\"result\":\"" + predictionLabel + "\"";
  json += ",\"confidence\":" + String(predictionConfidence, 4);
  json += ",\"inferenceMs\":" + String(inferenceTimeMs);
  json += "}";
  server.send(200, "application/json", json);
}

void classifyHandler() {
  if (!modelReady) {
    server.send(503, "application/json", "{\"error\":\"TinyML model not ready\"}");
    return;
  }
  if (!classifyCurrentFrame()) {
    server.send(503, "application/json", "{\"error\":\"Could not classify camera frame\"}");
    return;
  }
  String json = "{\"result\":\"" + predictionLabel + "\",\"confidence\":" + String(predictionConfidence, 4) + "}";
  server.send(200, "application/json", json);
}

// ==========================================================
// WI-FI
// ==========================================================

bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("[WIFI] Connecting");
  oledMessage("Connecting Wi-Fi...");

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 25000) {
    delay(300);
    Serial.print(".");
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\n[WIFI] Failed");
    oledMessage("Wi-Fi failed", "Check SSID/password");
    return false;
  }

  wifiReady = true;
  Serial.println("\n[WIFI] Connected");
  Serial.print("[WIFI] IP: ");
  Serial.println(WiFi.localIP());
  return true;
}

// ==========================================================
// SETUP
// ==========================================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("================================");
  Serial.println("GRIP SENSE AI - UPDATED FIRMWARE");
  Serial.println("ESP32-S3 N16R8 + OV3660");
  Serial.println("================================");
  Serial.printf("[BOOT] PSRAM: %s\n", psramFound() ? "YES" : "NO");

  startOLED();
  startRing();
  modelReady = initialiseTinyML();
  if (!modelReady) Serial.println("[TFLM] Model unavailable; camera/dashboard will still run");

  // OLED and BH1750 share the same I2C bus; startOLED() already called Wire.begin().
  scanI2C();
  startBH1750();

  cameraMutex = xSemaphoreCreateMutex();
  if (!cameraMutex) {
    Serial.println("[ERROR] Could not create camera mutex");
  }

  cameraReady = startCamera();
  if (!cameraReady) {
    oledMessage("Camera FAILED");
    return;
  }

  if (!connectWiFi()) {
    oledMessage("Wi-Fi FAILED");
    return;
  }

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/capture", HTTP_GET, captureHandler);
  server.on("/led", HTTP_GET, ledHandler);
  server.on("/health", HTTP_GET, healthHandler);
  server.on("/classify", HTTP_GET, classifyHandler);

  server.begin();
  Serial.println("[SERVER] Dashboard on port 80");

  startStreamServer();

  // Start in AUTO mode. Ring remains OFF until a valid lux reading is available.
  lightMode = LIGHT_AUTO;
  setRing(false);

  Serial.println("================================");
  Serial.println("[READY] Open this address in browser:");
  Serial.print("http://");
  Serial.println(WiFi.localIP());
  Serial.println("================================");

  oledMessage("SYSTEM READY",
              WiFi.localIP().toString(),
              modelReady ? "TinyML model ready" : "TinyML model ERROR");
}

// ==========================================================
// MAIN LOOP
// ==========================================================

void loop() {
  if (wifiReady) {
    server.handleClient();
  }

  updateLightSensor();

  if (modelReady && cameraReady && wifiReady &&
      millis() - lastInferenceAt >= AUTO_INFER_INTERVAL_MS && !inferenceBusy) {
    lastInferenceAt = millis();
    classifyCurrentFrame();
  }

  updateOLEDStatus();
  delay(2);
}