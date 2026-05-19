#include <Arduino.h>
#include <HardwareSerial.h>
#include <Adafruit_NeoPixel.h>
#include "TCS34725.h"
#include <ArduinoOTA.h>
#include <WiFiManager.h>
#include <WebServer.h>

// ── SK6812 RGBW LED ──────────────────────────────────────────────────────────
#define LED_DATA_PIN  5
#define SWITCH_PIN 21
#define NUM_LEDS      5
#define SHUTDOWN_TIME 300000
#define WB_R  1.476f
#define WB_G  1.000f
#define WB_B  1.090f
Adafruit_NeoPixel led(NUM_LEDS, LED_DATA_PIN, NEO_GRBW + NEO_KHZ800);

// ── GY-33 UART (TX only — LED brightness commands only) ──────────────────────
#define GY33_TX_PIN       1
#define GY33_RX_PIN      -1
#define GY33_BAUD      9600
#define LED_DEFAULT_LEVEL  5
bool wifiMode = false;
WebServer server(80);
uint16_t lastRawC = 0, lastRawR = 0, lastRawG = 0, lastRawB = 0;
bool lastPurpleFix = false;
HardwareSerial gy33Serial(1);

uint8_t manualR = 0, manualG = 0, manualB = 0, manualW = 0;

void setupWiFi() {
  wifiMode = true;

  for (int i = 0; i < NUM_LEDS; i++)
    led.setPixelColor(i, led.Color(20, 20, 0, 0));
  led.show();

  WiFiManager wm;
  if (!wm.autoConnect("EmilyBunny")) {
    Serial.println("WiFiManager failed, restarting...");
    ESP.restart();
  }

  for (int f = 0; f < 3; f++) {
    for (int i = 0; i < NUM_LEDS; i++)
      led.setPixelColor(i, led.Color(0, 20, 0, 0));
    led.show();
    delay(200);
    for (int i = 0; i < NUM_LEDS; i++)
      led.setPixelColor(i, led.Color(0, 0, 0, 0));
    led.show();
    delay(200);
  }

  Serial.print("Connected, IP: ");
  Serial.println(WiFi.localIP());

  ArduinoOTA.setHostname("bunny");
  ArduinoOTA.begin();

  server.on("/", []() {
    server.send(200, "text/html",
      "<!DOCTYPE html><html><head>"
      "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
      "<style>"
      "body{font-family:Arial;text-align:center;background:#222;color:#fff;margin-top:50px}"
      ".sl{width:80%;max-width:400px;margin:10px}"
      "</style></head><body>"
      "<h2>LED</h2>"
      "<div><span style=\"color:#f00\">R</span> "
      "<input type=range class=sl id=r min=0 max=255 oninput=\"s(this)\"> "
      "<span id=rv style=\"color:#f00\">0</span></div>"
      "<div><span style=\"color:#0f0\">G</span> "
      "<input type=range class=sl id=g min=0 max=255 oninput=\"s(this)\"> "
      "<span id=gv style=\"color:#0f0\">0</span></div>"
      "<div><span style=\"color:#00f\">B</span> "
      "<input type=range class=sl id=b min=0 max=255 oninput=\"s(this)\"> "
      "<span id=bv style=\"color:#00f\">0</span></div>"
      "<div><span style=\"color:#fff\">W</span> "
      "<input type=range class=sl id=w min=0 max=255 oninput=\"s(this)\"> "
      "<span id=wv style=\"color:#fff\">0</span></div>"
      "<script>"
      "function s(e){"
      "var r=document.getElementById('r').value,"
      "g=document.getElementById('g').value,"
      "b=document.getElementById('b').value,"
      "w=document.getElementById('w').value;"
      "rv.textContent=r;gv.textContent=g;"
      "bv.textContent=b;wv.textContent=w;"
      "fetch('/s?r='+r+'&g='+g+'&b='+b+'&w='+w);"
      "}"
      "</script></body></html>"
    );
  });

  server.on("/s", []() {
    if (server.hasArg("r")) manualR = (uint8_t)server.arg("r").toInt();
    if (server.hasArg("g")) manualG = (uint8_t)server.arg("g").toInt();
    if (server.hasArg("b")) manualB = (uint8_t)server.arg("b").toInt();
    if (server.hasArg("w")) manualW = (uint8_t)server.arg("w").toInt();
    for (int i = 0; i < NUM_LEDS; i++)
      led.setPixelColor(i, led.Color(manualR, manualG, manualB, manualW));
    led.show();
    server.send(200, "text/plain", "OK");
  });

  server.begin();
  Serial.println("Web server started");
}

void gy33SendCommand(uint8_t cmd) {
  uint8_t sum = (0xA5 + cmd) & 0xFF;
  gy33Serial.write(0xA5);
  gy33Serial.write(cmd);
  gy33Serial.write(sum);
  gy33Serial.flush();
  Serial.print(F("[GY33] Sent: A5 "));
  Serial.print(cmd, HEX);
  Serial.print(F(" "));
  Serial.println(sum, HEX);
}

void gy33SetLED(uint8_t level) {
  if (level > 11) level = 11;
  uint8_t hw = 0x6A - level;
  if (hw < 0x60) hw = 0x60;
  gy33SendCommand(hw);
}

// ── TCS34725 ─────────────────────────────────────────────────────────────────
TCS34725 tcs;

// ── RGBC → RGBW conversion ───────────────────────────────────────────────────
struct RGBW {
  uint8_t r8, g8, b8, w8;
};

RGBW lastRGBW = {0, 0, 0, 0};

RGBW rawToRGBW(uint16_t rawR, uint16_t rawG, uint16_t rawB, uint16_t rawC) {
  RGBW out = {0, 0, 0, 0};
  if (rawC == 0) return out;

  float r_bal = rawR * WB_R;
  float g_bal = rawG * WB_G;
  float b_bal = rawB * WB_B;

  float minVal = min(r_bal, min(g_bal, b_bal));

  float r_iso = r_bal - minVal;
  float g_iso = g_bal - minVal;
  float b_iso = b_bal - minVal;

  float peak = max(r_iso, max(g_iso, b_iso));

  float total_bal = r_bal + g_bal + b_bal;
  if (peak < 0.025f * total_bal) {
    out.w8 = 255;
    out.r8 = out.g8 = out.b8 = 0;
    return out;
  }

  if (b_iso < 0.15f * peak) {
    g_iso = min(g_iso * 1.6f, r_iso);
    peak  = max(r_iso, max(g_iso, b_iso));
  }
  else if (r_iso < 0.15f * peak && b_iso < g_iso) {
    b_iso *= 0.40f;
    peak  = max(r_iso, max(g_iso, b_iso));
  }
  else if (r_iso > 0.25f * peak && b_iso > 0.35f * peak && g_iso < 0.50f * peak) {
    r_iso *= 1.80f;
    peak  = max(r_iso, max(g_iso, b_iso));
  }
  else if (r_iso < 0.05f * peak && r_bal >= 0.70f * g_bal && b_bal >= 1.20f * r_bal) {
    r_iso = b_iso * 1.20f;
    peak  = max(r_iso, max(g_iso, b_iso));
  }

  float exponent = 1.8f;
  out.r8 = (uint8_t)(pow(r_iso / peak, exponent) * 255.0f);
  out.g8 = (uint8_t)(pow(g_iso / peak, exponent) * 255.0f);
  out.b8 = (uint8_t)(pow(b_iso / peak, exponent) * 255.0f);

  float whiteness = minVal / (minVal + peak);
  const float W_FLOOR = 0.80f;
  out.w8 = (whiteness > W_FLOOR)
      ? (uint8_t)(((whiteness - W_FLOOR) / (1.0f - W_FLOOR)) * 255.0f)
      : 0;

  bool purpleFixed = false;
  if (out.b8 > 200 && out.r8 < 40 && out.g8 < 80) {
    float rawRatio = (float)rawR / (float)max(rawB, (uint16_t)1);
    if (rawRatio > 0.35f) {
      out.r8 = (uint8_t)((float)out.b8 * min(rawRatio * 1.8f, 1.0f));
      out.g8 = 0;
      purpleFixed = true;
    }
  }
  lastPurpleFix = purpleFixed;

  return out;
}

// ── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  led.begin();
  led.setBrightness(255);
  for (int i = 0; i < NUM_LEDS; i++)
    led.setPixelColor(i, led.Color(0, 0, 0, 0));
  led.show();

  gy33Serial.begin(GY33_BAUD, SERIAL_8N1, GY33_RX_PIN, GY33_TX_PIN);
  delay(200);

  pinMode(SWITCH_PIN, INPUT);
  while (digitalRead(SWITCH_PIN) == LOW) {
    delay(10);
    if (millis() > 3000) {
      gy33SetLED(0);
      setupWiFi();
      break;
    }
  }

  if (!wifiMode) {
    gy33SetLED(LED_DEFAULT_LEVEL);
  }

  Wire.begin();
  if (!tcs.attach(Wire))
    Serial.println(F("ERROR: TCS34725 NOT FOUND!"));
  tcs.integrationTime(100);
  tcs.gain(TCS34725::Gain::X16);

  Serial.println(F("Color sensor ready"));
}

// ── Loop ─────────────────────────────────────────────────────────────────────
void loop() {
  if (tcs.available()) {
    TCS34725::RawData raw = tcs.raw();
    if (raw.c > 0) {
      lastRawC = raw.c; lastRawR = raw.r; lastRawG = raw.g; lastRawB = raw.b;
      RGBW rgbw = rawToRGBW(raw.r, raw.g, raw.b, raw.c);
      lastRGBW = rgbw;

      if (!wifiMode) {
        for (int i = 0; i < NUM_LEDS; i++)
          led.setPixelColor(i, led.Color(rgbw.r8, rgbw.g8, rgbw.b8, rgbw.w8));
        led.show();
      }

      Serial.print(F("raw C:")); Serial.print(raw.c);
      Serial.print(F(" R:")); Serial.print(raw.r);
      Serial.print(F(" G:")); Serial.print(raw.g);
      Serial.print(F(" B:")); Serial.print(raw.b);
      Serial.print(F("  →  R:")); Serial.print(rgbw.r8);
      Serial.print(F(" G:")); Serial.print(rgbw.g8);
      Serial.print(F(" B:")); Serial.print(rgbw.b8);
      Serial.print(F(" W:")); Serial.println(rgbw.w8);
    }
  }

  if (wifiMode) {
    ArduinoOTA.handle();
    server.handleClient();
  }

  if (millis() > SHUTDOWN_TIME) {
    const uint16_t FADE_DURATION = 5000;
    const uint16_t FADE_STEPS = 50;
    const uint16_t STEP_DELAY = FADE_DURATION / FADE_STEPS;

    for (uint16_t step = 0; step <= FADE_STEPS; step++) {
      float progress = (float)step / FADE_STEPS;
      uint8_t r = (uint8_t)(lastRGBW.r8 * (1.0f - progress));
      uint8_t g = (uint8_t)(lastRGBW.g8 * (1.0f - progress));
      uint8_t b = (uint8_t)(lastRGBW.b8 * (1.0f - progress));
      uint8_t w = (uint8_t)(lastRGBW.w8 * (1.0f - progress));

      for (int i = 0; i < NUM_LEDS; i++)
        led.setPixelColor(i, led.Color(r, g, b, w));
      led.show();
      delay(STEP_DELAY);
    }

    gy33SetLED(0);
    Serial.println("Shutting down...");
    pinMode(SWITCH_PIN, OUTPUT);
    digitalWrite(SWITCH_PIN, LOW);
  }
}
