#include <Arduino.h>
#include <Servo.h>

int LED_G = 9;
int LED_R = 8;
int buzzer = 10;
const int sensor = A0;

Servo myservo;
int servoPin = 6;

/* ===== PID PARAMETER ===== */
float Kp = 0.5;
float Ki = 0.1;
float Kd = 0;

/* ===== SERVO CONTROL ===== */
float setPoint = 0;      // target sudut servo (derajat)
float servoPos = 0;      // posisi servo aktual

float error = 0;
float lastError = 0;
float integral = 0;
float derivative = 0;
float pidOutput = 0;

unsigned long lastTime = 0;

void setup() {
  pinMode(LED_G, OUTPUT);
  pinMode(LED_R, OUTPUT);
  pinMode(buzzer, OUTPUT);

  myservo.attach(servoPin);
  myservo.write(0);

  Serial.begin(9600);
  lastTime = millis();
}

void loop() {
  unsigned long now = millis();
  float deltaTime = (now - lastTime) / 1000.0;
  if (deltaTime <= 0) deltaTime = 0.01;
  lastTime = now;

  int sensorValue = analogRead(sensor);

  /* ===== LOGIKA SETPOINT ===== */
  if (sensorValue > 200) {          // threshold sensor
    setPoint = 90;                  // target buka
    digitalWrite(LED_G, LOW);
    digitalWrite(LED_R, HIGH);
    digitalWrite(buzzer, HIGH);
  } else {
    setPoint = 0;                   // target tutup
    digitalWrite(LED_G, HIGH);
    digitalWrite(LED_R, LOW);
    digitalWrite(buzzer, LOW);
  }

  /* ===== HITUNG PID ===== */
  error = setPoint - servoPos;
  integral += error * deltaTime;
  derivative = (error - lastError) / deltaTime;

  pidOutput = (Kp * error) + (Ki * integral) + (Kd * derivative);

  servoPos += pidOutput;
  servoPos = constrain(servoPos, 0, 90);

  myservo.write(servoPos);

  lastError = error;

  /* ===== OUTPUT SERIAL PLOTTER ===== */
  Serial.print(setPoint);   // garis 1 → setpoint
  Serial.print(",");
  Serial.print(servoPos);   // garis 2 → posisi servo
  Serial.print(",");
  Serial.println(error);    // garis 3 → error

  delay(20);
}