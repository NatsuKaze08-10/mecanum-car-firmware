#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include "web_page.h"

// ============================================================
// 双机械臂 ESP32-S3 控制器
// 10 路独立舵机，无左右联动。
// ESP32-S3 只有 8 路 LEDC 硬件 PWM，因此这里使用 1 MHz
// 硬件定时器 + 10 个独立 GPIO 生成 50 Hz 软件定时 PWM。
// 每路脉宽完全独立，不依赖 Servo 库，也没有 Y 线并联。
// ============================================================

constexpr char AP_SSID[] = "ArmController";
constexpr char AP_PASS[] = "12345678";

constexpr int SERVO_COUNT = 10;
constexpr uint32_t SERVO_PERIOD_US = 20000;  // 50 Hz
constexpr uint32_t MOTION_FRAME_MS = 20;
constexpr uint32_t CLIENT_TIMEOUT_MS = 3000;

// 10 个独立 PWM 信号脚。均为 ESP32-S3 常见安全 GPIO。
// 如果你的板子这些脚被其他功能占用，只改这里，保持顺序不变。
constexpr uint8_t SERVO_PINS[SERVO_COUNT] = {
  4, 5, 6, 7, 8,      // 左臂：底座、肩、肘、腕、夹爪
  9, 10, 11, 12, 13   // 右臂：底座、肩、肘、腕、夹爪
};

// 可选：外接 MOS/继电器控制舵机电源。没有接就保持 -1。
// 急停时会切断该脚；普通“停止保持”不会断电。
constexpr int SERVO_POWER_PIN = -1;
constexpr bool SERVO_POWER_ACTIVE_HIGH = true;

enum class ServoType : uint8_t { MG996R, SG90 };

struct AxisConfig {
  const char* name;
  uint8_t pin;
  ServoType type;
  uint16_t minUs;
  uint16_t maxUs;
  uint8_t minDeg;
  uint8_t maxDeg;
  uint8_t homeDeg;
  bool reverse;
  float maxSpeedDps;
};

// 默认参数。第一次上机必须逐个架空测试并校准限位。
// MG996R：10..170°，复位 90°；SG90：0..90°，复位 0°。
// reverse=true 只改变物理转动方向，不改网页显示角度。
const AxisConfig AXES[SERVO_COUNT] = {
  {"左臂底座", SERVO_PINS[0], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 38.0f},
  {"左臂肩",   SERVO_PINS[1], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 32.0f},
  {"左臂肘",   SERVO_PINS[2], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 34.0f},
  {"左臂腕",   SERVO_PINS[3], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 38.0f},
  {"左夹爪",   SERVO_PINS[4], ServoType::SG90,   600, 2400,  0,  90,  0, false, 85.0f},

  {"右臂底座", SERVO_PINS[5], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 38.0f},
  {"右臂肩",   SERVO_PINS[6], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 32.0f},
  {"右臂肘",   SERVO_PINS[7], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 34.0f},
  {"右臂腕",   SERVO_PINS[8], ServoType::MG996R, 600, 2400, 10, 170, 90, false, 38.0f},
  {"右夹爪",   SERVO_PINS[9], ServoType::SG90,   600, 2400,  0,  90,  0, false, 85.0f}
};

WebServer server(80);

float currentDeg[SERVO_COUNT];
float targetDeg[SERVO_COUNT];
volatile uint16_t pulseUs[SERVO_COUNT];

hw_timer_t* servoTimer = nullptr;
volatile uint8_t isrPhase = 0;      // 0=周期起点，1=输出下降沿
volatile uint16_t isrEdgeUs = 0;
volatile bool servoPowerOn = false;

bool motionEnabled = true;
bool emergencyLatched = false;
uint16_t speedPercent = 45;
uint32_t lastClientMs = 0;
uint32_t lastMotionMs = 0;

uint16_t pulseForAngle(uint8_t id, float angle) {
  const AxisConfig& a = AXES[id];
  float span = (float)(a.maxDeg - a.minDeg);
  float t = span > 0.0f ? (angle - a.minDeg) / span : 0.0f;
  t = constrain(t, 0.0f, 1.0f);
  if (a.reverse) t = 1.0f - t;
  float us = a.minUs + t * (a.maxUs - a.minUs);
  return (uint16_t)(us + 0.5f);
}

void refreshPulseOutputs() {
  for (int i = 0; i < SERVO_COUNT; i++) {
    pulseUs[i] = pulseForAngle(i, currentDeg[i]);
  }
}

// 所有 10 路在周期起点同时拉高，然后按各自脉宽依次拉低。
void IRAM_ATTR servoPulseISR() {
  if (isrPhase == 0) {
    for (int i = 0; i < SERVO_COUNT; i++) digitalWrite(AXES[i].pin, HIGH);

    uint16_t next = 65535;
    for (int i = 0; i < SERVO_COUNT; i++) {
      uint16_t p = pulseUs[i];
      if (p < next) next = p;
    }
    isrEdgeUs = next;
    isrPhase = 1;
    timerWrite(servoTimer, 0);
    timerAlarm(servoTimer, next, false, 0);
    return;
  }

  for (int i = 0; i < SERVO_COUNT; i++) {
    if (pulseUs[i] <= isrEdgeUs) digitalWrite(AXES[i].pin, LOW);
  }

  uint16_t next = 65535;
  for (int i = 0; i < SERVO_COUNT; i++) {
    uint16_t p = pulseUs[i];
    if (p > isrEdgeUs && p < next) next = p;
  }

  if (next == 65535) {
    uint16_t remain = (uint16_t)(SERVO_PERIOD_US - isrEdgeUs);
    if (remain < 50) remain = 50;
    isrPhase = 0;
    timerWrite(servoTimer, 0);
    timerAlarm(servoTimer, remain, false, 0);
  } else {
    uint16_t delta = next - isrEdgeUs;
    isrEdgeUs = next;
    timerWrite(servoTimer, 0);
    timerAlarm(servoTimer, delta, false, 0);
  }
}

void setServoPower(bool on) {
  servoPowerOn = on;
  if (SERVO_POWER_PIN >= 0) {
    digitalWrite(SERVO_POWER_PIN, on == SERVO_POWER_ACTIVE_HIGH ? HIGH : LOW);
  }
}

void startServoPwm() {
  for (int i = 0; i < SERVO_COUNT; i++) {
    pinMode(AXES[i].pin, OUTPUT);
    digitalWrite(AXES[i].pin, LOW);
  }

  servoTimer = timerBegin(1000000);  // 1 tick = 1 us
  timerAttachInterrupt(servoTimer, &servoPulseISR);
  isrPhase = 0;
  isrEdgeUs = 0;
  timerWrite(servoTimer, 0);
  timerAlarm(servoTimer, 1000, false, 0);
}

void setTarget(uint8_t id, float angle) {
  if (id >= SERVO_COUNT || emergencyLatched) return;
  const AxisConfig& a = AXES[id];
  angle = constrain(angle, (float)a.minDeg, (float)a.maxDeg);
  targetDeg[id] = angle;
  lastClientMs = millis();
  motionEnabled = true;
  if (!servoPowerOn) setServoPower(true);
}

void homeAll() {
  if (emergencyLatched) return;
  for (int i = 0; i < SERVO_COUNT; i++) targetDeg[i] = AXES[i].homeDeg;
  lastClientMs = millis();
  motionEnabled = true;
  setServoPower(true);
}

void stopAndHold() {
  for (int i = 0; i < SERVO_COUNT; i++) targetDeg[i] = currentDeg[i];
  motionEnabled = false;
}

void emergencyStop() {
  emergencyLatched = true;
  stopAndHold();
  setServoPower(false);
}

void enableMotion() {
  emergencyLatched = false;
  for (int i = 0; i < SERVO_COUNT; i++) targetDeg[i] = currentDeg[i];
  lastClientMs = millis();
  motionEnabled = true;
  setServoPower(true);
}

void updateMotion(uint32_t nowMs) {
  static uint32_t lastMs = 0;
  float dt = lastMs == 0 ? 0.02f : (nowMs - lastMs) / 1000.0f;
  lastMs = nowMs;
  if (dt < 0.005f) dt = 0.005f;
  if (dt > 0.10f) dt = 0.10f;

  if (motionEnabled && nowMs - lastClientMs > CLIENT_TIMEOUT_MS) {
    stopAndHold();
  }

  float speedScale = speedPercent / 100.0f;
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (!motionEnabled) {
      targetDeg[i] = currentDeg[i];
      continue;
    }
    float diff = targetDeg[i] - currentDeg[i];
    float step = AXES[i].maxSpeedDps * speedScale * dt;
    if (fabsf(diff) <= step) currentDeg[i] = targetDeg[i];
    else currentDeg[i] += (diff > 0.0f ? step : -step);
  }
  refreshPulseOutputs();
}

String statusJson() {
  String j;
  j.reserve(1200);
  j += "{\"ok\":true,\"connected\":10,\"enabled\":";
  j += motionEnabled ? "true" : "false";
  j += ",\"estop\":";
  j += emergencyLatched ? "true" : "false";
  j += ",\"power\":";
  j += servoPowerOn ? "true" : "false";
  j += ",\"speed\":";
  j += String(speedPercent);
  j += ",\"uptime\":";
  j += String(millis());

  j += ",\"angles\":[";
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (i) j += ',';
    j += String(currentDeg[i], 1);
  }
  j += "],\"targets\":[";
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (i) j += ',';
    j += String(targetDeg[i], 1);
  }
  j += "],\"pulses\":[";
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (i) j += ',';
    j += String(pulseUs[i]);
  }
  j += "]}";
  return j;
}

void sendStatus() {
  server.send(200, "application/json; charset=utf-8", statusJson());
}

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", APP_PAGE);
}

void handleStatus() {
  lastClientMs = millis();
  sendStatus();
}

void handlePose() {
  bool touched = false;
  for (int i = 0; i < SERVO_COUNT; i++) {
    String key = "a" + String(i);
    if (server.hasArg(key)) {
      setTarget(i, server.arg(key).toFloat());
      touched = true;
    }
  }
  if (touched) lastClientMs = millis();
  sendStatus();
}

void handleSet() {
  if (server.hasArg("id") && server.hasArg("angle")) {
    int id = server.arg("id").toInt();
    if (id >= 0 && id < SERVO_COUNT) setTarget(id, server.arg("angle").toFloat());
  }
  sendStatus();
}

void handleHome() {
  homeAll();
  sendStatus();
}

void handleStop() {
  stopAndHold();
  sendStatus();
}

void handleEstop() {
  emergencyStop();
  sendStatus();
}

void handleEnable() {
  enableMotion();
  sendStatus();
}

void handleSpeed() {
  if (server.hasArg("value")) {
    speedPercent = constrain(server.arg("value").toInt(), 10, 100);
    lastClientMs = millis();
  }
  sendStatus();
}

void handleNotFound() {
  server.send(404, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"not found\"}");
}

void setup() {
  Serial.begin(115200);

  if (SERVO_POWER_PIN >= 0) {
    pinMode(SERVO_POWER_PIN, OUTPUT);
    digitalWrite(SERVO_POWER_PIN, SERVO_POWER_ACTIVE_HIGH ? LOW : HIGH);
  }

  for (int i = 0; i < SERVO_COUNT; i++) {
    currentDeg[i] = AXES[i].homeDeg;
    targetDeg[i] = AXES[i].homeDeg;
  }
  refreshPulseOutputs();
  startServoPwm();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  IPAddress ip = WiFi.softAPIP();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/pose", HTTP_GET, handlePose);
  server.on("/api/set", HTTP_GET, handleSet);
  server.on("/api/home", HTTP_GET, handleHome);
  server.on("/api/home", HTTP_POST, handleHome);
  server.on("/api/stop", HTTP_GET, handleStop);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/estop", HTTP_GET, handleEstop);
  server.on("/api/estop", HTTP_POST, handleEstop);
  server.on("/api/enable", HTTP_GET, handleEnable);
  server.on("/api/enable", HTTP_POST, handleEnable);
  server.on("/api/speed", HTTP_GET, handleSpeed);
  server.onNotFound(handleNotFound);
  server.begin();

  lastClientMs = millis();
  lastMotionMs = millis();
  delay(450);
  setServoPower(true);

  Serial.println();
  Serial.println("双机械臂控制器已启动");
  Serial.print("Wi-Fi: "); Serial.println(AP_SSID);
  Serial.print("密码: "); Serial.println(AP_PASS);
  Serial.print("网页: http://"); Serial.println(ip);
  Serial.println("10 路独立舵机 PWM: GPIO4..GPIO13");
}

void loop() {
  server.handleClient();
  uint32_t now = millis();
  if (now - lastMotionMs >= MOTION_FRAME_MS) {
    updateMotion(now);
    lastMotionMs = now;
  }
  delay(1);
}