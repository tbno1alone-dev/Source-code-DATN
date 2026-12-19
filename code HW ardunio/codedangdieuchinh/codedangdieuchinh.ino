#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo sortingServo;

#define SENSOR_PIN_1  2
#define SENSOR_PIN_2  5
#define RPWM          3
#define LPWM          4
#define SERVO_PIN     6
#define RELAY_LIGHT   7

int motorSpeed = 50;
bool waitingForAI = false;

#define MAX_ITEMS 10
char cmdQueue[MAX_ITEMS];
int qHead = 0, qTail = 0, itemsOnBelt = 0;

bool lastIR1State = HIGH;
bool lastIR2State = HIGH;
unsigned long lastIR2Time = 0;

int servoState = 0;
unsigned long actionTimer = 0;
unsigned long targetDelay = 0;
char currentActionCmd;

int countRelay = 0, countIR = 0, count7Seg = 0, countReject = 0;
String motorStatus = "Motor: ON ";

unsigned long lastStatsTime = 0;

void setup() {
  Serial.begin(9600);
  lcd.init(); lcd.backlight();
  sortingServo.attach(SERVO_PIN);
  sortingServo.write(90);

  pinMode(SENSOR_PIN_1, INPUT_PULLUP);
  pinMode(SENSOR_PIN_2, INPUT_PULLUP);
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(RELAY_LIGHT, OUTPUT);

  digitalWrite(RELAY_LIGHT, LOW);   // Tắt đèn lúc đầu
  delay(500);
  runMotor();
  Serial.println("SYSTEM_READY");
  showStatus("Ready", "");  // ===== Nhận lệnh Reset từ GUI =====
  if (Serial.available() > 0) {
    char c = Serial.peek();
    if (c == 'R') {
      Serial.read();
      countRelay = 0;
      countIR = 0;
      count7Seg = 0;
      countReject = 0;
      sendStats();
      showStatus("Counters", "Reset");
    }
  }
}

void loop() {
  // ===== IR1 (đã sửa) =====
  bool currentIR1 = digitalRead(SENSOR_PIN_1);
  if (currentIR1 == HIGH && lastIR1State == LOW && !waitingForAI) {
    waitingForAI = true;
    stopMotor();
    digitalWrite(RELAY_LIGHT, HIGH);          // Bật đèn
    Serial.println("OBJECT_DETECTED");
    showStatus("IR1: Detected", "Waiting AI...");
    delay(100);                              // Giữ dừng ổn định
  }
  lastIR1State = currentIR1;

  // ===== Nhận lệnh =====
  if (Serial.available() > 0 && waitingForAI) {
    char cmd = Serial.read();
    if (cmd == '1' || cmd == '2' || cmd == '3' || cmd == '4') {
      if (itemsOnBelt < MAX_ITEMS) {
        cmdQueue[qTail] = cmd;
        qTail = (qTail + 1) % MAX_ITEMS;
        itemsOnBelt++;
      }
      digitalWrite(RELAY_LIGHT, LOW);       // Tắt đèn
      runMotor();
      waitingForAI = false;

      showStatus("IR1 saved: " + String(cmd), "Q=" + String(itemsOnBelt));
      sendStats();
    }
    while (Serial.available() > 0) Serial.read();
  }

  // ===== IR2 =====
  bool currentIR2 = digitalRead(SENSOR_PIN_2);
  if (currentIR2 == LOW && lastIR2State == HIGH && itemsOnBelt > 0 && servoState == 0 && (millis() - lastIR2Time > 600)) {
    currentActionCmd = cmdQueue[qHead];
    qHead = (qHead + 1) % MAX_ITEMS;
    itemsOnBelt--;
    lastIR2Time = millis();

    if (currentActionCmd == '1')      targetDelay = 6000;
    else if (currentActionCmd == '3') targetDelay = 5000;
    else if (currentActionCmd == '4') targetDelay = 500;
    else                              targetDelay = 6000;

    actionTimer = millis();
    servoState = 1;

    showStatus("IR2 took: " + String(currentActionCmd), "Q left=" + String(itemsOnBelt));
  }
  lastIR2State = currentIR2;

  // ===== FSM Servo =====
  if (servoState == 1 && (millis() - actionTimer >= targetDelay)) {
    if (currentActionCmd == '1') {
      countRelay++;
      sortingServo.write(5);
      showStatus("Servo Group 1", "5 deg");
    }
    else if (currentActionCmd == '2') {
      countIR++;
      sortingServo.write(90);
      showStatus("Servo Group 2", "90 deg");
    }
    else if (currentActionCmd == '3') {
      count7Seg++;
      sortingServo.write(10);
      showStatus("Servo Group 3", "10 deg");
    }
    else if (currentActionCmd == '4') {
      countReject++;
      sortingServo.write(0);
      showStatus("Servo Group 4", "Block 5s");
    }

    displayCount();
    actionTimer = millis();
    servoState = 2;
    sendStats();
  }

  unsigned long holdTime = (currentActionCmd == '4') ? 5000 : 500;
  if (servoState == 2 && (millis() - actionTimer >= holdTime)) {
    sortingServo.write(90);
    actionTimer = millis();
    servoState = 3;
    showStatus("Servo return", "to 90 deg");
  }

  if (servoState == 3 && (millis() - actionTimer >= 500)) {
    servoState = 0;
    qHead = 0;
    qTail = 0;
    itemsOnBelt = 0;
    showStatus("Ready", "Queue cleared");
    sendStats();
  }

  // Gửi stats định kỳ
  if (millis() - lastStatsTime > 800) {
    sendStats();
    lastStatsTime = millis();
  }
}

void runMotor() {
  motorStatus = "Motor: ON ";
  displayCount();
  analogWrite(RPWM, motorSpeed);
  analogWrite(LPWM, 0);
}

void stopMotor() {
  motorStatus = "Motor: OFF";
  displayCount();
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

void displayCount() {
  lcd.setCursor(0, 0);
  lcd.print(motorStatus); lcd.print("      ");
  lcd.setCursor(0, 1);
  lcd.print("1|"); lcd.print(countRelay);
  lcd.print("-2|"); lcd.print(countIR);
  lcd.print("-3|"); lcd.print(count7Seg);
  lcd.print("-4|"); lcd.print(countReject);
}

void showStatus(String line1, String line2) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(line1.substring(0, 16));
  lcd.setCursor(0, 1); lcd.print(line2.substring(0, 16));
}

void sendStats() {
  Serial.print("STATS:");
  Serial.print(countRelay); Serial.print(",");
  Serial.print(countIR); Serial.print(",");
  Serial.print(count7Seg); Serial.print(",");
  Serial.print(countReject); Serial.print(",");
  Serial.print(waitingForAI ? "WAIT" : "RUN"); Serial.print(",");
  Serial.println(motorStatus);
}
