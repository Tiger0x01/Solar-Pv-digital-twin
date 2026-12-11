/*
 * Project 7 - Solar PV Panel Performance Digital Twin  (Wokwi / ESP32)
 * ------------------------------------------------------------------
 * What this sketch does
 *   - reads irradiance (LDR), panel back temperature (DS18B20),
 *     a load knob and a dust knob, and two push buttons;
 *   - gets the panel's terminal voltage and current from a PANEL EMULATOR
 *     that stands in for the real panel + INA219 (Wokwi has neither);
 *   - runs the single-diode model on the measured irradiance and temperature
 *     to predict the power the panel should give at that same voltage;
 *   - compares measured vs predicted, raises a fault when the deviation
 *     stays above the threshold (default 15%) -> soiling / shading;
 *   - accumulates daily energy yield and a performance ratio;
 *   - publishes everything over MQTT for the dashboard.
 *
 * The emulator and the estimator use DIFFERENT parameter sets on purpose:
 * the emulator is the "physical" panel, the estimator only knows the
 * nameplate. That is what makes the fault detection real and not circular.
 */
#include <WiFi.h>
#include <PubSubClient.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <ESP32Servo.h>
#include "pv_model.h"

/* ---------------- configuration ---------------- */
#define WIFI_SSID     "Wokwi-GUEST"
#define WIFI_PASS     ""
#define WIFI_CHANNEL  6
#define MQTT_HOST     "broker.hivemq.com"
#define MQTT_PORT     1883
#define DEVICE_ID     "pv-twin-01"
#define FW_VERSION    "1.0.0"

#define PIN_POT_LOAD   34
#define PIN_POT_DUST   35
#define PIN_LDR_AO     32
#define PIN_DS18B20    14
#define PIN_BTN_SHADE  25
#define PIN_BTN_SWEEP  26
#define PIN_LED_ALARM  27
#define PIN_BUZZER     33
#define PIN_SERVO      13

/* LDR module constants - must match the attributes in diagram.json */
#define LDR_RL10_KOHM   2000.0f
#define LDR_GAMMA       0.7f
#define LDR_FIXED_OHM   10000.0f
#define LUX_PER_WM2     120.0f

/* resistive load range seen by the panel (electronic-load knob) */
#define LOAD_R_MIN      0.5f
#define LOAD_R_MAX      400.0f

/* timing */
#define SAMPLE_MS       500
#define PUBLISH_MS      2000
#define LCD_MS          2500
#define SWEEP_POINTS    64

/* nameplate the twin believes in (clean 20 W panel, 36 cells) */
PvParams PANEL_NOMINAL = { 36, 1.30f, 0.35f, 300.0f, 1.25f, 21.60f, 0.000625f, 1.121f };
/* the "physical" panel in the emulator: a bit older/dirtier than the nameplate */
PvParams PANEL_TRUE    = { 36, 1.35f, 0.45f, 250.0f, 1.28f, 21.75f, 0.000640f, 1.121f };

/* ---------------- state ---------------- */
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);
Servo trackerServo;
WiFiClient net;
PubSubClient mqtt(net);

float fG = 0, fT = 25, fV = 0, fI = 0;              // filtered measurements
float pMeas = 0, pExpAtV = 0, pExpMpp = 0;           // W
float vmp = 0, imp = 0, deviation = 0;               // V, A, fraction
float energyMeasWh = 0, energyIdealWh = 0, pr = 0;   // Wh, -
float dustLevel = 0, loadR = 0, servoAngle = 90;
bool  shade = false, fault = false, trackerOn = true;
bool  devValid = false;                              // deviation only where the model is valid
float fVPrev = 0;
int   faultStreak = 0;
float threshold = 0.15f;
uint32_t dayStartMs = 0, lastSampleMs = 0, lastPublishMs = 0, lastLcdMs = 0, samples = 0;
bool  filtersPrimed = false;
uint8_t lcdPage = 0;
char  topicTelemetry[64], topicIv[64], topicEvent[64], topicCmd[64], topicStatus[64], topicWhatif[64];

/* ---------------- small helpers ---------------- */
float readAdcAvg(uint8_t pin, uint8_t n = 8) {
  uint32_t acc = 0;
  for (uint8_t k = 0; k < n; k++) acc += analogRead(pin);
  return (float)acc / (float)n;
}

/* ADC counts -> lux for the wokwi photoresistor module, then lux -> W/m2 */
float readIrradiance() {
  float counts = readAdcAvg(PIN_LDR_AO);
  float v = counts / 4095.0f * 3.3f;
  if (v >= 3.3f) v = 3.299f;
  float rLdr = LDR_FIXED_OHM * v / (3.3f - v);          // ohm, AO sits across the LDR
  if (rLdr < 1.0f) rLdr = 1.0f;
  float lux = powf(LDR_RL10_KOHM * 1e3f * powf(10.0f, LDR_GAMMA) / rLdr, 1.0f / LDR_GAMMA);
  if (!isfinite(lux) || lux < 0) lux = 0;
  float g = lux / LUX_PER_WM2;
  if (g > 1200.0f) g = 1200.0f;
  return g;
}

float readPanelTemp() {
  ds18b20.requestTemperatures();
  float t = ds18b20.getTempCByIndex(0);
  if (t < -50.0f || t > 120.0f) t = 25.0f;              // sensor not ready
  return t;
}

/* PANEL EMULATOR + measurement chain (stand-in for panel + INA219).
 * Load knob -> load resistance -> operating point on the true I-V curve.
 * Dust knob and the shade button scale the light the panel really sees. */
void emulateAndMeasure(float g, float t, float dust, bool shaded) {
  loadR = LOAD_R_MIN * powf(LOAD_R_MAX / LOAD_R_MIN, constrain(analogRead(PIN_POT_LOAD) / 4095.0f, 0.0f, 1.0f));
  float gPanel = g * (1.0f - 0.85f * dust) * (shaded ? 0.45f : 1.0f);
  PvPoint op = pvOperatingPoint(PANEL_TRUE, gPanel, t, loadR);
  /* INA219 resolution/noise: +-0.4 % voltage, +-0.5 % current, plus offset */
  float nv = 1.0f + 0.004f * sinf(millis() * 0.013f);
  float ni = 1.0f + 0.005f * sinf(millis() * 0.017f + 1.3f);
  if (!filtersPrimed) { fV = op.V * nv; fI = op.I * ni; }
  else {
    fV = 0.25f * (op.V * nv) + 0.75f * fV;
    fI = 0.25f * (op.I * ni) + 0.75f * fI;
  }
  pMeas = fV * fI;
}

/* ---------------- twin ---------------- */
void updateTwin(float g, float t) {
  /* expected power at the SAME terminal voltage: this is what soiling detection
     must use, because it does not depend on where the load sits on the curve. */
  pExpAtV = pvPowerAtV(PANEL_NOMINAL, g, t, fV);
  PvPoint mpp = pvMpp(PANEL_NOMINAL, g, t);
  pExpMpp = mpp.P; vmp = mpp.V; imp = mpp.I;

  /* WHERE the comparison is meaningful.
     Near Voc the I-V curve is exponential: 0.1 V of model error is a 20-30 %
     current error, so a clean panel with the load knob turned up would look
     like soiling. The deviation is therefore only evaluated
       (a) below 0.90 Voc at the present G and T - the flat and knee part of
           the curve, where the model is well conditioned, and
       (b) while the operating point is settled: if the load knob moved, the
           filtered V and I are not on the same curve for a few samples.
     Outside that window dev_pct is reported as 0 with dev_valid = 0, and the
     alarm state is held (not cleared) so a real fault survives a knob turn. */
  float vocNow = pvVoc(PANEL_NOMINAL, g, t);
  bool inWindow = (vocNow > 1.0f) && (fV < 0.90f * vocNow);
  bool settled  = fabsf(fV - fVPrev) < 0.01f * vocNow;
  devValid = inWindow && settled;
  fVPrev = fV;

  if (!devValid) {
    deviation = 0.0f;
  } else {
    deviation = (pExpAtV > 0.5f) ? (pExpAtV - pMeas) / pExpAtV : 0.0f;

    /* ignore the first few samples: the filters are still filling and the
       alarm must not fire on start-up transients */
    if (samples < 12) { faultStreak = 0; }
    else if (deviation > threshold && pExpAtV > 0.5f) faultStreak++;
    else if (deviation < threshold * 0.8f) faultStreak = 0;

    if (!fault && faultStreak >= 3) {
      fault = true;
      Serial.println("ALARM,soiling_or_shading_detected");
      mqttPublishEvent("fault", deviation);
    } else if (fault && faultStreak == 0) {
      fault = false;
      Serial.println("ALARM,cleared");
      mqttPublishEvent("cleared", deviation);
    }
  }

  /* energy bookkeeping */
  uint32_t now = millis();
  float dt = (now - lastSampleMs) / 1000.0f;
  if (dt > 0.0f && dt < 10.0f) {
    energyMeasWh  += pMeas   * dt / 3600.0f;
    energyIdealWh += pExpMpp * dt / 3600.0f;
  }
  pr = (energyIdealWh > 0.001f) ? energyMeasWh / energyIdealWh : 0.0f;
  if (now - dayStartMs > 86400000UL) { dayStartMs = now; energyMeasWh = 0; energyIdealWh = 0; }
  samples++;
}

/* ---------------- MQTT ---------------- */
void mqttPublishEvent(const char *what, float dev) {
  if (!mqtt.connected()) return;
  char msg[160];
  snprintf(msg, sizeof(msg),
           "{\"event\":\"%s\",\"dev_pct\":%.1f,\"p_meas\":%.2f,\"p_exp\":%.2f,\"g\":%.0f,\"t\":%.1f}",
           what, dev * 100.0f, pMeas, pExpAtV, fG, fT);
  mqtt.publish(topicEvent, msg, false);
}

void publishTelemetry() {
  if (!mqtt.connected()) return;
  char msg[512];
  snprintf(msg, sizeof(msg),
    "{\"device\":\"%s\",\"fw\":\"%s\",\"ms\":%lu,\"v\":%.2f,\"i\":%.3f,\"p\":%.2f,"
    "\"g\":%.0f,\"t\":%.1f,\"p_exp\":%.2f,\"p_mpp\":%.2f,\"vmp\":%.2f,\"imp\":%.3f,"
    "\"dev_pct\":%.1f,\"dev_valid\":%d,\"thr\":%.2f,\"pr\":%.3f,\"e_wh\":%.3f,\"fault\":%d,\"shade\":%d,\"dust\":%.2f,"
    "\"load_r\":%.1f,\"servo\":%.0f,\"samples\":%lu}",
    DEVICE_ID, FW_VERSION, (unsigned long)millis(), fV, fI, pMeas,
    fG, fT, pExpAtV, pExpMpp, vmp, imp,
    deviation * 100.0f, devValid ? 1 : 0, threshold, pr, energyMeasWh, fault ? 1 : 0, shade ? 1 : 0, dustLevel,
    loadR, servoAngle, (unsigned long)samples);
  mqtt.publish(topicTelemetry, msg, false);
}

void publishIvCurve() {
  if (!mqtt.connected()) return;
  static float vs[SWEEP_POINTS], is[SWEEP_POINTS];
  pvCurve(PANEL_TRUE, fG * (1.0f - 0.85f * dustLevel) * (shade ? 0.45f : 1.0f), fT,
          vs, is, SWEEP_POINTS);
  char msg[1600];
  int n = snprintf(msg, sizeof(msg), "{\"g\":%.0f,\"t\":%.1f,\"n\":%d,\"v\":[",
                   fG, fT, SWEEP_POINTS);
  for (int k = 0; k < SWEEP_POINTS && n < (int)sizeof(msg) - 12; k++)
    n += snprintf(msg + n, sizeof(msg) - n, "%s%.2f", k ? "," : "", vs[k]);
  n += snprintf(msg + n, sizeof(msg) - n, "],\"i\":[");
  for (int k = 0; k < SWEEP_POINTS && n < (int)sizeof(msg) - 12; k++)
    n += snprintf(msg + n, sizeof(msg) - n, "%s%.3f", k ? "," : "", is[k]);
  snprintf(msg + n, sizeof(msg) - n, "]}");
  mqtt.publish(topicIv, msg, false);
  Serial.println("IV,curve_published");
}

void onCommand(char *topic, byte *payload, unsigned int len) {
  char cmd[48] = {0};
  unsigned int n = (len < sizeof(cmd) - 1) ? len : sizeof(cmd) - 1;
  memcpy(cmd, payload, n);
  Serial.print("CMD,"); Serial.println(cmd);

  if (strncmp(cmd, "sweep", 5) == 0)          publishIvCurve();
  else if (strncmp(cmd, "reset_energy", 12) == 0) { energyMeasWh = 0; energyIdealWh = 0; dayStartMs = millis(); }
  else if (strncmp(cmd, "tracker_on", 10) == 0)   trackerOn = true;
  else if (strncmp(cmd, "tracker_off", 11) == 0)  trackerOn = false;
  else if (strncmp(cmd, "whatif=", 7) == 0) {
    float g = 500, t = 25, d = 0; int sh = 0;
    if (sscanf(cmd + 7, "%f,%f,%f,%d", &g, &t, &d, &sh) >= 3)
      publishWhatIf(g, t, d, sh != 0);
  }
  else if (strncmp(cmd, "threshold=", 10) == 0) {
    float v = atof(cmd + 10);
    if (v > 0.01f && v < 0.90f) threshold = v;
  }
}


/* ---------------- what-if (no device state is touched) ---------------- */
/* cmd: whatif=<G>,<T>,<dust 0..1>,<shade 0|1>
   Answers with the power the twin predicts for those hypothetical conditions,
   at the load resistance the panel is driving now, on pvtwin/<dev>/whatif. */
void publishWhatIf(float g, float t, float dust, bool sh) {
  if (!mqtt.connected()) return;
  if (g < 0) g = 0; if (g > 1400) g = 1400;
  if (t < -20) t = -20; if (t > 90) t = 90;
  dust = constrain(dust, 0.0f, 1.0f);
  float gPanel = g * (1.0f - 0.85f * dust) * (sh ? 0.45f : 1.0f);
  PvPoint clean = pvMpp(PANEL_NOMINAL, g, t);
  PvPoint dirty = pvOperatingPoint(PANEL_NOMINAL, gPanel, t, loadR);
  float dev = (clean.P > 0.5f) ? (clean.P - dirty.P) / clean.P * 100.0f : 0.0f;
  char msg[260];
  snprintf(msg, sizeof(msg),
           "{\"g\":%.0f,\"t\":%.1f,\"dust\":%.2f,\"shade\":%d,\"load_r\":%.1f,"
           "\"p_clean_mpp\":%.2f,\"p_if_dirty\":%.2f,\"dev_pct\":%.1f,\"would_alarm\":%d}",
           g, t, dust, sh ? 1 : 0, loadR, clean.P, dirty.P, dev,
           (dev > threshold * 100.0f) ? 1 : 0);
  mqtt.publish(topicWhatif, msg, false);
  Serial.print("WHATIF,"); Serial.println(msg);
}

void mqttConnect() {
  if (mqtt.connected()) return;
  if (WiFi.status() != WL_CONNECTED) return;
  char clientId[40];
  snprintf(clientId, sizeof(clientId), "%s-%04X", DEVICE_ID, (unsigned)(millis() & 0xFFFF));
  Serial.print("MQTT connecting to "); Serial.print(MQTT_HOST); Serial.println(" ...");
  if (mqtt.connect(clientId, topicStatus, 0, true, "{\"state\":\"offline\"}")) {
    mqtt.publish(topicStatus, "{\"state\":\"online\"}", true);
    mqtt.subscribe(topicCmd);
    Serial.println("MQTT connected");
  } else {
    Serial.print("MQTT failed rc="); Serial.println(mqtt.state());
  }
}

/* ---------------- setup / loop ---------------- */
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("=== Project 7: Solar PV Digital Twin (Wokwi) ===");
  Serial.print("firmware "); Serial.println(FW_VERSION);

  analogReadResolution(12);
  pinMode(PIN_BTN_SHADE, INPUT_PULLUP);
  pinMode(PIN_BTN_SWEEP, INPUT_PULLUP);
  pinMode(PIN_LED_ALARM, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_LED_ALARM, LOW);

  ds18b20.begin();

  trackerServo.attach(PIN_SERVO, 500, 2400);
  trackerServo.write(90);

  snprintf(topicTelemetry, sizeof(topicTelemetry), "pvtwin/%s/telemetry", DEVICE_ID);
  snprintf(topicIv,        sizeof(topicIv),        "pvtwin/%s/iv",        DEVICE_ID);
  snprintf(topicEvent,     sizeof(topicEvent),     "pvtwin/%s/event",     DEVICE_ID);
  snprintf(topicCmd,       sizeof(topicCmd),       "pvtwin/%s/cmd",       DEVICE_ID);
  snprintf(topicStatus,    sizeof(topicStatus),    "pvtwin/%s/status",    DEVICE_ID);
  snprintf(topicWhatif,    sizeof(topicWhatif),    "pvtwin/%s/whatif",    DEVICE_ID);

  /* nameplate sanity check printed once, so the model can be eyeballed */
  PvPoint stc = pvMpp(PANEL_NOMINAL, 1000.0f, 25.0f);
  Serial.printf("MODEL CHECK  Voc=%.2f V  Isc=%.3f A  Pmp=%.2f W  Vmp=%.2f V  Imp=%.3f A\n",
                pvVoc(PANEL_NOMINAL, 1000.0f, 25.0f), pvCurrentAtV(PANEL_NOMINAL, 1000.0f, 25.0f, 0.0f),
                stc.P, stc.V, stc.I);

  WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);
  Serial.print("WiFi connecting");
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(200); Serial.print("."); }
  Serial.println(WiFi.status() == WL_CONNECTED ? " connected" : " NOT connected");

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onCommand);
  mqtt.setBufferSize(2048);

  dayStartMs = millis();
  lastSampleMs = millis();
}

void loop() {
  uint32_t now = millis();

  if (!mqtt.connected()) mqttConnect();
  mqtt.loop();

  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;

    shade = (digitalRead(PIN_BTN_SHADE) == LOW);
    if (digitalRead(PIN_BTN_SWEEP) == LOW) { publishIvCurve(); delay(250); }

    float g = readIrradiance();
    float t = readPanelTemp();
    dustLevel = constrain(readAdcAvg(PIN_POT_DUST) / 4095.0f, 0.0f, 1.0f);
    if (!filtersPrimed) { fG = g; fT = t; }
    else { fG = 0.3f * g + 0.7f * fG; fT = 0.2f * t + 0.8f * fT; }

    emulateAndMeasure(fG, fT, dustLevel, shade);
    filtersPrimed = true;
    updateTwin(fG, fT);

    digitalWrite(PIN_LED_ALARM, fault ? HIGH : LOW);
    if (fault) tone(PIN_BUZZER, 2000); else noTone(PIN_BUZZER);

    float frac = (now % 86400000UL) / 86400000.0f;
    servoAngle = trackerOn ? 90.0f + 60.0f * sinf(2.0f * PI * (frac - 0.5f)) : 90.0f;
    trackerServo.write((int)servoAngle);
  }

  if (now - lastPublishMs >= PUBLISH_MS) {
    lastPublishMs = now;
    publishTelemetry();
    Serial.printf("DATA,%lu,%.2f,%.3f,%.2f,%.0f,%.1f,%.2f,%.2f,%.1f,%.3f,%d\n",
                  (unsigned long)now, fV, fI, pMeas, fG, fT, pExpAtV, pExpMpp,
                  deviation * 100.0f, pr, fault ? 1 : 0);
  }

}
