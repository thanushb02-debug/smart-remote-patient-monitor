// STEP 6: adaptive sampling + offline detection (ONLINE / DEGRADED / OFFLINE)
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHTesp.h>
#include <ESP32Servo.h>
#include <esp_task_wdt.h>
#include <WiFi.h>
#include <PubSubClient.h>

// Put YOUR details here. Never share your keys!
#define BROKER   "io.adafruit.com"
#define MED_USER "Medical_account"
#define MED_KEY  "YOUR_MEDICAL_AIO_KEY"
#define FAC_USER "Facility_account"
#define FAC_KEY  "YOUR_FACILITY_AIO_KEY"

// Feed keys: check the "Key" column on each account's Feeds page
#define F_HR      "heart-rate"
#define F_SPO2    "spo2"
#define F_TEMP    "body"
#define F_BP      "bp"
#define F_DOSE    "dosage"
#define F_BED     "bed-angle"
#define F_MEDALERT "alerts"
#define F_MEDSUM  "medical-summary"
#define F_RATE    "sampling-rate"
#define F_STATUS  "system-status"
#define F_ROOM    "room-temp"
#define F_O2      "oxygen"
#define F_AQI     "aqi"
#define F_FACALERT "facility-alerts"
#define F_FACSUM  "facility-summary"

#define PIN_HR      34
#define PIN_SPO2    35
#define PIN_BTEMP   32
#define PIN_BP      33
#define PIN_O2      36
#define PIN_AQI     39
#define PIN_DHT     15
#define PIN_SERVO   18
#define PIN_BUZZER  25
#define PIN_RED     26
#define PIN_GREEN   27
#define PIN_CONFIRM 14
#define PIN_NETCUT  13
#define WDT_SECONDS 15

struct Vitals { int hr; int spo2; float bodyT; int bp; };
struct Env    { float roomT; float o2; int aqi; };
struct Data   { Vitals v; Env e; int level; bool online; uint32_t sampleId; int medLevel; };  // level: 0 normal, 1 warning, 2 critical
struct AlertMsg { bool medical; int level; char why[64]; };
const char *LEVELS[] = {"NORMAL", "WARNING", "CRITICAL"};
struct Command { char type; int value; };   // D = dose, B = bed, C = confirm button

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
DHTesp dht;
Servo bed;

Data latest = {{0, 0, 0, 0}, {NAN, 0, 0}, 0, false};   // shared, protected by dataMutex
QueueHandle_t vitalsQueue, envQueue, alertOutQueue;
WiFiClient netMed, netFac;
PubSubClient mqtt(netMed), mqttFac(netFac);   // mqtt = medical account
QueueHandle_t alertFacQueue;
SemaphoreHandle_t dataMutex, serialMutex, buttonSem;
volatile uint32_t muteUntil = 0;
QueueHandle_t cmdQueue;
volatile int doseNow = 0, pendingDose = 0, bedNow = 10;

// Step 6 globals
QueueHandle_t rateQueue, medBuf, facBuf, bpQueue;   // rate updates and offline buffers
struct MedRec { uint32_t t; Vitals v; };
struct FacRec { uint32_t t; Env e; };
const char *NET_NAMES[] = {"ONLINE", "DEGRADED", "OFFLINE"};
volatile int netState = 0;    // 0 ONLINE, 1 DEGRADED, 2 OFFLINE
volatile int failType = 0;    // 0 none, 1 Wi-Fi failed, 2 MQTT failed
volatile int bufCount = 0;    // readings waiting to be synced
volatile int failMode = 0;    // test button: 0 normal, 1 Wi-Fi cut, 2 broker blocked, 3 facility blocked
volatile bool netButton = false;

void IRAM_ATTR onNetCut() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last > 300) { netButton = true; last = now; }
}

void logLine(const char *text) {
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  Serial.println(text);
  xSemaphoreGive(serialMutex);
}

float readScaled(int pin, float low, float high) {
  return low + (analogRead(pin) / 4095.0) * (high - low);
}

void IRAM_ATTR onConfirm() {
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(buttonSem, &woken);
  if (woken) portYIELD_FROM_ISR();
}

// ---------- Task 1: patient vitals (rate changes while running) ----------
void vitalsTask(void *p) {
  esp_task_wdt_add(NULL);
  uint32_t period = 5000;   // ms. The control task changes it through rateQueue
  char line[80];
  while (true) {
    Vitals v;
    v.hr    = readScaled(PIN_HR, 40, 160);
    v.spo2  = readScaled(PIN_SPO2, 80, 100);
    v.bodyT = readScaled(PIN_BTEMP, 34, 42);

    xQueueOverwrite(vitalsQueue, &v);
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    v.bp = latest.v.bp;          // blood pressure comes from its own task
    latest.v = v;
    latest.sampleId++;
    xSemaphoreGive(dataMutex);

    snprintf(line, sizeof(line), "[VITALS] HR=%d SpO2=%d Temp=%.1f BP=%d (every %lu s)",
             v.hr, v.spo2, v.bodyT, v.bp, (unsigned long)(period / 1000));
    logLine(line);

    // Wait without blocking. A new rate from the queue ends the wait early.
    uint32_t start = millis();
    while (millis() - start < period) {
      if (Serial.read() == 'f') {   // watchdog demo: type f in the serial box
        logLine("Task frozen! Watchdog should restart the ESP32...");
        while (true) {}
      }
      esp_task_wdt_reset();
      uint32_t newPeriod;
      if (xQueueReceive(rateQueue, &newPeriod, pdMS_TO_TICKS(100)) == pdTRUE) period = newPeriod;
    }
  }
}

// ---------- Blood pressure task (its own task, every 2 s) ----------
void bpTask(void *p) {
  esp_task_wdt_add(NULL);
  while (true) {
    int bp = readScaled(PIN_BP, 80, 200);
    xQueueOverwrite(bpQueue, &bp);
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    latest.v.bp = bp;
    xSemaphoreGive(dataMutex);
    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

// ---------- Task 2: room conditions (every 2 s) ----------
void envTask(void *p) {
  esp_task_wdt_add(NULL);
  Env e = {NAN, 0, 0};
  char line[80];
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(2000));   // DHT22 needs 2 s between reads
    float t = dht.getTemperature();
    if (!isnan(t)) e.roomT = t;        // keep the last good value
    else logLine("[ENV] DHT22 read failed");
    e.o2  = readScaled(PIN_O2, 15, 25);
    e.aqi = readScaled(PIN_AQI, 0, 500);

    xQueueOverwrite(envQueue, &e);
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    latest.e = e;
    xSemaphoreGive(dataMutex);

    snprintf(line, sizeof(line), "[ENV] Room=%.1f O2=%.1f AQI=%d", e.roomT, e.o2, e.aqi);
    logLine(line);
    esp_task_wdt_reset();
  }
}

// ---------- Task 3: alerts (highest priority) ----------
// Adds one rule: keeps the worst level and writes down the reason
void rule(int &level, String &why, bool bad, int severity, const char *name) {
  if (!bad) return;
  if (severity > level) level = severity;
  if (why.indexOf(name) < 0) why += String(name) + " ";
}

int checkMedical(const Vitals &v, String &why) {
  int l = 0;
  rule(l, why, doseNow > 80, 2, "Dose");
  rule(l, why, doseNow > 50, 1, "Dose");
  rule(l, why, v.hr < 50 || v.hr > 130, 2, "HeartRate");
  rule(l, why, v.hr < 60 || v.hr > 100, 1, "HeartRate");
  rule(l, why, v.spo2 < 90, 2, "SpO2");
  rule(l, why, v.spo2 < 95, 1, "SpO2");
  rule(l, why, v.bodyT > 39, 2, "BodyTemp");
  rule(l, why, v.bodyT > 37.5, 1, "BodyTemp");
  rule(l, why, v.bp > 180, 2, "BP");
  rule(l, why, v.bp > 140 || v.bp < 90, 1, "BP");
  return l;
}

int checkFacility(const Env &e, String &why) {
  int l = 0;
  rule(l, why, e.o2 < 18, 2, "Oxygen");
  rule(l, why, e.o2 < 19.5 || e.o2 > 23.5, 1, "Oxygen");
  rule(l, why, e.aqi > 200, 2, "AQI");
  rule(l, why, e.aqi > 100, 1, "AQI");
  rule(l, why, e.roomT > 30 || e.roomT < 18, 1, "RoomTemp");
  return l;
}

// Send to the MQTT task only when the level changes
void sendIfChanged(bool medical, int level, int &last, const String &why) {
  if (level == last) return;
  AlertMsg m = {medical, level, ""};
  strlcpy(m.why, why.c_str(), sizeof(m.why));
  if (xQueueSend(medical ? alertOutQueue : alertFacQueue, &m, 0) == pdTRUE) last = level;
}

void alertTask(void *p) {
  esp_task_wdt_add(NULL);
  Vitals v = {75, 98, 36.8, 120};
  Env e = {NAN, 20.9, 50};
  uint32_t tick = 0;
  int lastMed = 0, lastFac = 0;
  while (true) {
    xQueueReceive(vitalsQueue, &v, pdMS_TO_TICKS(100));
    xQueuePeek(envQueue, &e, 0);
    int bpNow;
    if (xQueuePeek(bpQueue, &bpNow, 0) == pdTRUE) v.bp = bpNow;
    String medWhy, facWhy;
    int med = checkMedical(v, medWhy);
    int fac = checkFacility(e, facWhy);
    int level = max(med, fac);
    sendIfChanged(true, med, lastMed, medWhy);
    sendIfChanged(false, fac, lastFac, facWhy);

    xSemaphoreTake(dataMutex, portMAX_DELAY);
    latest.level = level;
    latest.medLevel = med;
    xSemaphoreGive(dataMutex);

    tick++;
    digitalWrite(PIN_GREEN, level == 0);
    digitalWrite(PIN_RED, level == 1 || (level == 2 && tick % 2));
    if (level == 2 && tick % 8 == 0 && millis() > muteUntil) tone(PIN_BUZZER, 1500, 150);
    else if (level != 2 && millis() > muteUntil) {   // network failure sounds, every 10 s
      int ph = tick % 100;
      if (failType == 1 && (ph == 0 || ph == 4)) tone(PIN_BUZZER, 1000, 80);   // Wi-Fi: 2 short beeps
      if (failType == 2 && ph == 0) tone(PIN_BUZZER, 500, 600);                // MQTT: 1 long beep
    }
    esp_task_wdt_reset();
  }
}

// ---------- Task 4: button (woken by semaphore, one action per press) ----------
void buttonTask(void *p) {
  esp_task_wdt_add(NULL);
  while (true) {
    if (xSemaphoreTake(buttonSem, pdMS_TO_TICKS(1000)) == pdTRUE) {
      vTaskDelay(pdMS_TO_TICKS(20));            // let the bounce settle
      if (digitalRead(PIN_CONFIRM) == LOW) {    // a real press
        Command c = {'C', 0};
        xQueueSend(cmdQueue, &c, 0);
        while (digitalRead(PIN_CONFIRM) == LOW) {   // wait for release
          esp_task_wdt_reset();
          vTaskDelay(pdMS_TO_TICKS(50));
        }
        vTaskDelay(pdMS_TO_TICKS(50));
      }
      xSemaphoreTake(buttonSem, 0);             // clear any extra signal
    }
    esp_task_wdt_reset();
  }
}

// ---------- Task 7: dose and bed control ----------
void notify(const String &text) {
  logLine(("[CONTROL] " + text).c_str());
  AlertMsg m = {true, 1, ""};
  strlcpy(m.why, text.c_str(), sizeof(m.why));
  xQueueSend(alertOutQueue, &m, 0);
}

void controlTask(void *p) {
  esp_task_wdt_add(NULL);
  int doseTarget = 0, bedTarget = 10, autoState = 0;
  uint32_t doseStep = 0, askTime = 0, bedPause = 0, bedStep = 0;
  bool emergency = false;
  bool autoRate = true;
  uint32_t manualMs = 30000, sentMs = 0, fastUntil = 0;
  Command c;

  while (true) {
    if (xQueueReceive(cmdQueue, &c, pdMS_TO_TICKS(30)) == pdTRUE) {
      if (c.type == 'D') {
        int want = constrain(c.value, 0, 100);
        pendingDose = 0;
        if (want > 80) {                       // critical: needs confirmation
          pendingDose = want;
          askTime = millis();
          doseTarget = max((int)doseNow, 80);
          notify("Dose " + String(want) + " needs CONFIRM button");
        } else {
          doseTarget = want;
        }
      } else if (c.type == 'B') {
        bedTarget = constrain(c.value, 0, 90);
        emergency = (bedTarget == 90);
      } else if (c.type == 'C') {
        if (pendingDose > 0) {
          doseTarget = pendingDose;
          pendingDose = 0;
          notify("Critical dose confirmed " + String(doseTarget));
        } else {
          muteUntil = millis() + 30000;
          logLine("[BUTTON] Alarm muted for 30 s");
        }
      } else if (c.type == 'S') {   // sampling slider: 0 = AUTO, otherwise 5 to 60 seconds
        if (c.value <= 0) {
          autoRate = true;
          logLine("[RATE] AUTO mode");
        } else {
          autoRate = false;
          manualMs = constrain(c.value, 5, 60) * 1000UL;
          logLine(("[RATE] Manual: every " + String(manualMs / 1000) + " s").c_str());
        }
      }
    }

    if (pendingDose > 0 && millis() - askTime > 20000) {
      pendingDose = 0;
      notify("Critical dose cancelled, not confirmed");
    }

    // Rate limit: dose rises by at most 10 every 2 s, but can drop at once
    if (doseTarget < doseNow) doseNow = doseTarget;
    else if (doseTarget > doseNow && millis() - doseStep >= 2000) {
      doseStep = millis();
      doseNow = min((int)doseNow + 10, doseTarget);
      logLine(("[CONTROL] Dose " + String(doseNow) + " mg/hr").c_str());
    }

    // Automatic bed position, only when the patient's condition changes
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    int spo2 = latest.v.spo2;
    int medLevel = latest.medLevel;
    xSemaphoreGive(dataMutex);

    // Sampling rate: fast (5 s) when abnormal, slow (30 s) when stable
    if (medLevel > 0) fastUntil = millis() + 60000;   // stay fast for 1 minute after
    uint32_t want = autoRate ? (millis() < fastUntil ? 5000 : 30000) : manualMs;
    if (want != sentMs) {
      sentMs = want;
      xQueueOverwrite(rateQueue, &want);
      logLine(("[RATE] Sampling every " + String(want / 1000) + " s").c_str());
    }
    int state = (spo2 == 0) ? 0 : (spo2 < 85) ? 2 : (spo2 < 92) ? 1 : 0;
    if (state != autoState) {
      autoState = state;
      if (state > 0) {
        bedTarget = (state == 2) ? 90 : 45;
        emergency = (state == 2);
        notify("Low SpO2, bed moving to " + String(bedTarget));
      }
    }

    // Smooth movement: 1 degree at a time, with a rest every 30 degrees
    if (bedNow != bedTarget && millis() >= bedPause && millis() - bedStep >= (emergency ? 20 : 60)) {
      bedStep = millis();
      bedNow += (bedTarget > bedNow) ? 1 : -1;
      bed.write(bedNow);
      if (!emergency && bedNow % 30 == 0) bedPause = millis() + 1000;
    }
    esp_task_wdt_reset();
  }
}

// Runs when a dashboard slider or button changes
void onMessage(char *topic, byte *payload, unsigned int len) {
  char dbg[90];
  snprintf(dbg, sizeof(dbg), "[IN] %s = %.*s", topic, (int)len, (const char *)payload);
  logLine(dbg);
  char text[12] = "";
  memcpy(text, payload, min(len, (unsigned int)11));
  Command c = {0, atoi(text)};
  if (strstr(topic, "/dosage")) c.type = 'D';
  else if (strstr(topic, "/bed-angle")) c.type = 'B';
  else if (strstr(topic, "/sampling-rate")) c.type = 'S';
  if (c.type) xQueueSend(cmdQueue, &c, 0);
}

// ---------- Task 6: MQTT communication ----------
double r1(double x) { return round(x * 10) / 10.0; }

bool sendFeed(PubSubClient &c, const char *user, const char *feed, const String &value) {
  String topic = String(user) + "/feeds/" + feed;
  return c.publish(topic.c_str(), value.c_str());
}

// Connects one account if needed. Waits longer after every failure (exponential backoff)
bool keepConnected(PubSubClient &c, const char *user, const char *key,
                   uint32_t &lastTry, uint32_t &delayMs, bool medical) {
  if (failMode == 2 || (failMode == 3 && !medical)) {   // test mode: blocked
    if (c.connected()) c.disconnect();
    return false;
  }
  if (c.connected()) return true;
  if (WiFi.status() != WL_CONNECTED || millis() - lastTry < delayMs) return false;
  lastTry = millis();
  String id = String(medical ? "med-" : "fac-") + String(random(100000));
  if (c.connect(id.c_str(), user, key)) {
    logLine(medical ? "[MQTT] Medical account connected" : "[MQTT] Facility account connected");
    delayMs = 5000;
    if (medical) {
      c.subscribe((String(user) + "/feeds/" F_DOSE).c_str());
      c.subscribe((String(user) + "/feeds/" F_BED).c_str());
      c.subscribe((String(user) + "/feeds/" F_RATE).c_str());
      // Ask for the last saved slider values, in case they were changed while offline
      c.publish((String(user) + "/feeds/" F_RATE "/get").c_str(), "");
      c.publish((String(user) + "/feeds/" F_BED "/get").c_str(), "");
      c.publish((String(user) + "/feeds/" F_DOSE "/get").c_str(), "");
    }
    return true;
  }
  delayMs = min(delayMs * 2, (uint32_t)120000);
  logLine(("[MQTT] Login failed, next try in " + String(delayMs / 1000) + " s").c_str());
  return false;
}

// Sends the oldest alert of one queue, at most one every 5 s
void sendAlert(QueueHandle_t q, PubSubClient &c, const char *user, const char *feed, uint32_t &last) {
  AlertMsg m;
  if (c.connected() && millis() - last > 5000 && xQueuePeek(q, &m, 0) == pdTRUE) {
    char text[100];
    snprintf(text, sizeof(text), "%s %s", LEVELS[m.level], m.why);
    if (sendFeed(c, user, feed, text)) {
      xQueueReceive(q, &m, 0);
      last = millis();
    }
  }
}

// Store a reading. If the buffer is full, the oldest reading is dropped.
void bufferPush(QueueHandle_t q, const void *rec) {
  if (xQueueSend(q, rec, 0) != pdTRUE) {
    char drop[64];
    xQueueReceive(q, drop, 0);
    xQueueSend(q, rec, 0);
  }
}

void mqttTask(void *p) {
  esp_task_wdt_add(NULL);
  uint32_t tryMed = 0, tryFac = 0, delayMed = 5000, delayFac = 5000;
  uint32_t lastWifi = millis(), delayWifi = 10000;
  uint32_t alertMed = 0, alertFac = 0;
  uint32_t nextSyncMed = 0, nextSyncFac = 0, syncDelayMed = 3000, syncDelayFac = 3000;
  uint32_t lastMedSend = 0, lastFacSend = millis(), lastSummary = millis(), lastId = 0;
  int lastState = -1;
  bool prevMedOk = false;
  float hr = 0, spo2 = 0, temp = 0, bp = 0, room = 0, o2 = 0, aqi = 0;
  int nMed = 0, nFac = 0, nRoom = 0;
  char text[120];

  while (true) {
    // Yellow button: 0 normal -> 1 Wi-Fi cut -> 2 broker blocked -> 3 facility blocked -> 0
    if (netButton) {
      netButton = false;
      failMode = (failMode + 1) % 4;
      if (failMode == 1) {
        logLine("[TEST] Wi-Fi cut");
        mqtt.disconnect();
        mqttFac.disconnect();
        WiFi.disconnect();
      } else if (failMode == 2) {
        logLine("[TEST] Wi-Fi back, broker blocked");
        WiFi.begin("Wokwi-GUEST", "", 6);
      } else if (failMode == 3) {
        logLine("[TEST] Only facility account blocked");
        tryMed = 0;
        delayMed = 5000;
      } else {
        logLine("[TEST] Network back to normal");
        tryMed = tryFac = 0;
        delayMed = delayFac = 5000;
      }
    }

    // Wi-Fi retry with exponential backoff
    if (WiFi.status() == WL_CONNECTED) {
      delayWifi = 10000;
    } else if (failMode != 1 && millis() - lastWifi > delayWifi) {
      lastWifi = millis();
      logLine(("[WIFI] Not connected, retrying (next wait " + String(delayWifi * 2 / 1000) + " s)").c_str());
      WiFi.disconnect();
      WiFi.begin("Wokwi-GUEST", "", 6);
      delayWifi = min(delayWifi * 2, (uint32_t)60000);
    }

    bool medOk = keepConnected(mqtt, MED_USER, MED_KEY, tryMed, delayMed, true);
    esp_task_wdt_reset();
    bool facOk = keepConnected(mqttFac, FAC_USER, FAC_KEY, tryFac, delayFac, false);
    mqtt.loop();
    mqttFac.loop();

    // Decide the system state
    bool wifiOk = (WiFi.status() == WL_CONNECTED);
    bool lowHeap = ESP.getFreeHeap() < 20000;
    int state, fail;
    if (!wifiOk)               { state = 2; fail = 1; }
    else if (!medOk && !facOk) { state = 2; fail = 2; }
    else if (!medOk || !facOk) { state = 1; fail = 2; }
    else if (lowHeap)          { state = 1; fail = 0; }
    else                       { state = 0; fail = 0; }
    netState = state;
    failType = fail;
    bufCount = uxQueueMessagesWaiting(medBuf) + uxQueueMessagesWaiting(facBuf);

    if (state != lastState || (medOk && !prevMedOk)) {
      if (state != lastState) logLine(("[NET] State: " + String(NET_NAMES[state])).c_str());
      if (medOk) sendFeed(mqtt, MED_USER, F_STATUS, NET_NAMES[state]);
      lastState = state;
    }
    prevMedOk = medOk;

    xSemaphoreTake(dataMutex, portMAX_DELAY);
    latest.online = medOk && facOk;
    Data d = latest;
    xSemaphoreGive(dataMutex);

    sendAlert(alertOutQueue, mqtt, MED_USER, F_MEDALERT, alertMed);
    sendAlert(alertFacQueue, mqttFac, FAC_USER, F_FACALERT, alertFac);

    // Medical: one upload per new sample, at most every 10 s (Adafruit free limit)
    if (d.sampleId != lastId && millis() - lastMedSend >= 10000) {
      lastId = d.sampleId;
      lastMedSend = millis();
      hr += d.v.hr; spo2 += d.v.spo2; temp += d.v.bodyT; bp += d.v.bp; nMed++;
      if (medOk && uxQueueMessagesWaiting(medBuf) == 0) {
        sendFeed(mqtt, MED_USER, F_HR, String(d.v.hr));
        sendFeed(mqtt, MED_USER, F_SPO2, String(d.v.spo2));
        sendFeed(mqtt, MED_USER, F_TEMP, String(d.v.bodyT, 1));
        sendFeed(mqtt, MED_USER, F_BP, String(d.v.bp));
        logLine("[MQTT] Medical data sent");
      } else {
        MedRec r = {millis() / 1000, d.v};
        bufferPush(medBuf, &r);
        logLine("[BUFFER] Medical reading stored");
      }
    }

    // Facility: every 10 s
    if (millis() - lastFacSend >= 10000) {
      lastFacSend = millis();
      o2 += d.e.o2; aqi += d.e.aqi; nFac++;
      if (!isnan(d.e.roomT)) { room += d.e.roomT; nRoom++; }
      if (facOk && uxQueueMessagesWaiting(facBuf) == 0) {
        if (!isnan(d.e.roomT)) sendFeed(mqttFac, FAC_USER, F_ROOM, String(d.e.roomT, 1));
        sendFeed(mqttFac, FAC_USER, F_O2, String(d.e.o2, 1));
        sendFeed(mqttFac, FAC_USER, F_AQI, String(d.e.aqi));
        logLine("[MQTT] Facility data sent");
      } else {
        FacRec r = {millis() / 1000, d.e};
        bufferPush(facBuf, &r);
        logLine("[BUFFER] Facility reading stored");
      }
    }

    // Sync missed readings: one every 3 s. If a send fails, wait longer each time.
    if (medOk && uxQueueMessagesWaiting(medBuf) > 0 && millis() >= nextSyncMed) {
      MedRec r;
      xQueuePeek(medBuf, &r, 0);
      snprintf(text, sizeof(text), "SYNC t=%lus HR=%d SpO2=%d Temp=%.1f BP=%d",
               (unsigned long)r.t, r.v.hr, r.v.spo2, r.v.bodyT, r.v.bp);
      if (sendFeed(mqtt, MED_USER, F_MEDSUM, text)) {
        xQueueReceive(medBuf, &r, 0);
        syncDelayMed = 3000;
        nextSyncMed = millis() + syncDelayMed;
        if (uxQueueMessagesWaiting(medBuf) == 0) logLine("[SYNC] Medical backlog finished");
      } else {
        syncDelayMed = min(syncDelayMed * 2, (uint32_t)60000);
        nextSyncMed = millis() + syncDelayMed;
        logLine("[SYNC] Medical send failed, backing off");
      }
    }
    if (facOk && uxQueueMessagesWaiting(facBuf) > 0 && millis() >= nextSyncFac) {
      FacRec r;
      xQueuePeek(facBuf, &r, 0);
      snprintf(text, sizeof(text), "SYNC t=%lus Room=%.1f O2=%.1f AQI=%d",
               (unsigned long)r.t, r.e.roomT, r.e.o2, r.e.aqi);
      if (sendFeed(mqttFac, FAC_USER, F_FACSUM, text)) {
        xQueueReceive(facBuf, &r, 0);
        syncDelayFac = 3000;
        nextSyncFac = millis() + syncDelayFac;
        if (uxQueueMessagesWaiting(facBuf) == 0) logLine("[SYNC] Facility backlog finished");
      } else {
        syncDelayFac = min(syncDelayFac * 2, (uint32_t)60000);
        nextSyncFac = millis() + syncDelayFac;
        logLine("[SYNC] Facility send failed, backing off");
      }
    }

    // Summary (average) every 2 minutes, one feed per team
    if (millis() - lastSummary >= 120000) {
      lastSummary = millis();
      if (medOk && nMed > 0) {
        snprintf(text, sizeof(text), "AVG HR=%.0f SpO2=%.0f Temp=%.1f BP=%.0f",
                 hr / nMed, spo2 / nMed, temp / nMed, bp / nMed);
        sendFeed(mqtt, MED_USER, F_MEDSUM, text);
      }
      if (facOk && nFac > 0) {
        snprintf(text, sizeof(text), "AVG Room=%.1f O2=%.1f AQI=%.0f",
                 nRoom ? room / nRoom : 0, o2 / nFac, aqi / nFac);
        sendFeed(mqttFac, FAC_USER, F_FACSUM, text);
      }
      logLine("[MQTT] Summaries sent");
      hr = spo2 = temp = bp = room = o2 = aqi = 0;
      nMed = nFac = nRoom = 0;
    }

    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ---------- Task 5: OLED display (lowest priority) ----------
void displayTask(void *p) {
  esp_task_wdt_add(NULL);
  while (true) {
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    Data d = latest;                   // quick copy, then release
    xSemaphoreGive(dataMutex);

    oled.clearDisplay();
    oled.setCursor(0, 0);
    oled.printf("HR:%d  SpO2:%d%%\n", d.v.hr, d.v.spo2);
    oled.printf("T:%.1fC BP:%d\n", d.v.bodyT, d.v.bp);
    oled.printf("Room:%.1f C\n", d.e.roomT);
    oled.printf("O2:%.1f%% AQI:%d\n", d.e.o2, d.e.aqi);
    if (netState == 2) oled.printf("LOGGING OFFLINE B:%d\n", bufCount);
    else oled.printf("Net:%s B:%d\n", NET_NAMES[netState], bufCount);
    oled.printf("Status: %s\n", LEVELS[d.level]);
    if (pendingDose > 0) oled.printf("CONFIRM DOSE %d?", pendingDose);
    else oled.printf("Dose:%d Bed:%d", doseNow, bedNow);
    oled.display();

    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

void setupWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms = WDT_SECONDS * 1000;
  cfg.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(WDT_SECONDS, true);
#endif
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_GREEN, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_CONFIRM, INPUT_PULLUP);
  pinMode(PIN_NETCUT, INPUT_PULLUP);

  dht.setup(PIN_DHT, DHTesp::DHT22);
  bed.attach(PIN_SERVO);
  bed.write(10);

  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("OLED not found");
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);

  vitalsQueue = xQueueCreate(1, sizeof(Vitals));
  envQueue    = xQueueCreate(1, sizeof(Env));
  dataMutex   = xSemaphoreCreateMutex();
  serialMutex = xSemaphoreCreateMutex();
  buttonSem   = xSemaphoreCreateBinary();
  alertOutQueue = xQueueCreate(10, sizeof(AlertMsg));

  WiFi.begin("Wokwi-GUEST", "", 6);
  mqtt.setServer(BROKER, 1883);
  mqttFac.setServer(BROKER, 1883);
  mqttFac.setSocketTimeout(5);
  alertFacQueue = xQueueCreate(10, sizeof(AlertMsg));
  mqtt.setCallback(onMessage);
  cmdQueue = xQueueCreate(10, sizeof(Command));
  rateQueue = xQueueCreate(1, sizeof(uint32_t));
  bpQueue = xQueueCreate(1, sizeof(int));
  medBuf = xQueueCreate(120, sizeof(MedRec));
  facBuf = xQueueCreate(120, sizeof(FacRec));
  mqtt.setSocketTimeout(5);
  attachInterrupt(digitalPinToInterrupt(PIN_CONFIRM), onConfirm, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_NETCUT), onNetCut, FALLING);

  setupWatchdog();
  Serial.println("System started");

  //                      function     name    stack  arg  priority handle core
  xTaskCreatePinnedToCore(alertTask,   "alert",   4096, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(buttonTask,  "button",  4096, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(controlTask, "control", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(bpTask,      "bp",      4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(vitalsTask,  "vitals",  4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(envTask,     "env",     4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(mqttTask,    "mqtt",    8192, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(displayTask, "display", 4096, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));   // all work is done in tasks
}
