/*
 * ESP32-S3 + TB6612FNG 串口单电机测试
 *
 * 适用：
 *   TB6612 #1 的 A 通道
 *   左前电机
 *
 * 接线：
 *   GPIO4  -> PWMA
 *   GPIO5  -> AIN1
 *   GPIO6  -> AIN2
 *   AO1/AO2 -> 左前电机
 *
 *   ESP32-S3 3.3V -> TB6612 VCC
 *   ESP32-S3 3.3V -> TB6612 STBY
 *   ESP32-S3 GND  -> 公共 GND
 *   电池正极 -> 保险丝 -> 开关 -> TB6612 VM
 *   电池负极 -> 公共 GND
 *
 * 串口波特率：115200
 *
 * 注意：
 *   1. 必须架空四轮。
 *   2. 只接 Type-C 时，TB6612 VM 没有电机电源，电机不会转；
 *      但可以通过万用表测 AIN1、AIN2、PWMA 的控制信号。
 *   3. 要测 AO1/AO2 和电机转动，必须给 TB6612 VM 接电池。
 *   4. 不要让 Type-C 的 5V 和降压模块的 5V 同时接到 ESP32。
 */

#include <Arduino.h>

constexpr int PIN_PWMA = 4;
constexpr int PIN_AIN1 = 5;
constexpr int PIN_AIN2 = 6;

constexpr int PWM_FREQ = 20000;
constexpr int PWM_RES = 8;
constexpr int MAX_DUTY = 150;
constexpr int STEP_DUTY = 20;

int currentDuty = 100;
int currentDirection = 0;  // 1=forward, -1=backward, 0=stop
unsigned long pulseStartMs = 0;
bool pulseMode = false;

void printHelp() {
  Serial.println();
  Serial.println("========================================");
  Serial.println(" ESP32-S3 + TB6612 串口单电机测试");
  Serial.println("========================================");
  Serial.println("接线：GPIO4=PWMA, GPIO5=AIN1, GPIO6=AIN2");
  Serial.println("电机：TB6612 #1 A通道 -> 左前电机");
  Serial.println();
  Serial.println("命令：");
  Serial.println("  f : 持续正转");
  Serial.println("  b : 持续反转");
  Serial.println("  s : 停止");
  Serial.println("  t : 正转 2 秒后自动停止");
  Serial.println("  + : PWM 占空比 +20");
  Serial.println("  - : PWM 占空比 -20");
  Serial.println("  d : 打印当前状态");
  Serial.println("  h : 显示帮助");
  Serial.println();
  Serial.println("当前 PWM 上限：150/255");
  Serial.println("测试前必须架空四轮！");
  Serial.println("========================================");
  Serial.println();
}

void applyPwm() {
  ledcWrite(PIN_PWMA, currentDuty);
}

void setForward() {
  currentDirection = 1;
  digitalWrite(PIN_AIN1, HIGH);
  digitalWrite(PIN_AIN2, LOW);
  applyPwm();
  Serial.print("FORWARD  duty=");
  Serial.println(currentDuty);
}

void setBackward() {
  currentDirection = -1;
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, HIGH);
  applyPwm();
  Serial.print("BACKWARD duty=");
  Serial.println(currentDuty);
}

void stopMotor() {
  currentDirection = 0;
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  Serial.println("STOP");
}

void printState() {
  Serial.print("STATE direction=");
  if (currentDirection > 0) {
    Serial.print("FORWARD");
  } else if (currentDirection < 0) {
    Serial.print("BACKWARD");
  } else {
    Serial.print("STOP");
  }

  Serial.print(" duty=");
  Serial.print(currentDirection == 0 ? 0 : currentDuty);
  Serial.print(" pinAIN1=");
  Serial.print(digitalRead(PIN_AIN1));
  Serial.print(" pinAIN2=");
  Serial.print(digitalRead(PIN_AIN2));
  Serial.println();
}

void handleCommand(char c) {
  switch (c) {
    case 'f':
    case 'F':
      pulseMode = false;
      setForward();
      break;

    case 'b':
    case 'B':
      pulseMode = false;
      setBackward();
      break;

    case 's':
    case 'S':
      pulseMode = false;
      stopMotor();
      break;

    case 't':
    case 'T':
      pulseStartMs = millis();
      pulseMode = true;
      setForward();
      Serial.println("PULSE: forward for 2 seconds");
      break;

    case '+':
      currentDuty = min(MAX_DUTY, currentDuty + STEP_DUTY);
      if (currentDirection != 0) applyPwm();
      Serial.print("DUTY=");
      Serial.println(currentDuty);
      break;

    case '-':
      currentDuty = max(0, currentDuty - STEP_DUTY);
      if (currentDirection != 0) applyPwm();
      Serial.print("DUTY=");
      Serial.println(currentDuty);
      break;

    case 'd':
    case 'D':
      printState();
      break;

    case 'h':
    case 'H':
    case '?':
      printHelp();
      break;

    case '\r':
    case '\n':
    case ' ':
      break;

    default:
      Serial.print("UNKNOWN: ");
      Serial.println(c);
      Serial.println("Send h for help.");
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);

  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_RES);
  ledcWrite(PIN_PWMA, 0);

  printHelp();
  Serial.println("BOOT OK");
}

void loop() {
  while (Serial.available() > 0) {
    handleCommand((char)Serial.read());
  }

  if (pulseMode && millis() - pulseStartMs >= 2000) {
    pulseMode = false;
    stopMotor();
    Serial.println("PULSE DONE");
  }

  delay(5);
}
