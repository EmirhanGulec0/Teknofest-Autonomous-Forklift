#include <Wire.h>
// #include <MPU6050.h>
// #include <QTRSensors.h>
#include <math.h>
#include <Adafruit_ADXL345_U.h>

// ADXL345 nesnesi
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(123);

// ITG3200 I2C adresi
const int ITG3200_ADDR = 0x68;

// === MPU6050 ===
//MPU6050 mpu(0x68);
//float ax_offset = 0, ay_offset = 0, az_offset = 0;
//float pitch = 0, roll = 0;

// === QTR Sensor ===
// QTRSensors qtr;
// const uint8_t SensorCount = 8;
// uint16_t sensorValues[SensorCount];

const uint16_t DEADTIME_US = 1500; // 1–2 ms genelde güvenli

// const int clkPin = 50;
// const int dtPin = 51;
// volatile unsigned long dtCount = 0;
// unsigned long lastTime = 0;
// const int ppr = 20;
// const float wheelLength = 0.6;

int buzzerTriggerPin = 2;
int emergencyBtnPin = 3;
int resetBtnPin = 4;
int voltageSensorPin = A0;
int crashSensorPin = 7;

bool emergencyBtnValue = false;
bool resetBtnValue = false;
bool crashSensorValue = false;
bool isCrashed = false;
bool serialOnceReady = false;

int index = 0;

float voltage = 12.73;
float voltage_k = 1;
float qtrPosition = 0.0;
float speed = 0.0;

int alertLedPin1 = 8;
int alertLedPin2 = 9;

String serialBuffer = "";
bool receiving = false;
unsigned long lastSerialTime = 0;
const unsigned long serialTimeout = 2000;
bool serialReady = false;

int rightRPWM =  11;
int rightLPWM = 10;
int leftRPWM = 6;
int leftLPWM = 5;

unsigned long lastToggleTime = 0;
bool buzzerOn = false;

int latestPwm1 = 0;
int latestPwm2 = 0;

float ax, ay, az, gx, gy, gz;

//void calibrateMPU6050(int samples = 200) {
//  long ax_sum = 0, ay_sum = 0, az_sum = 0;
//  delay(1000);
//  for (int i = 0; i < samples; i++) {
//    int16_t ax, ay, az;
//    mpu.getAcceleration(&ax, &ay, &az);
//    ax_sum += ax;
//    ay_sum += ay;
//    az_sum += az;
//    delay(5);
//  }
//  ax_offset = (float)ax_sum / samples;
//  ay_offset = (float)ay_sum / samples;
//  az_offset = (float)az_sum / samples - 16384.0;
//}

void setMotorPair(uint8_t pinFwd, uint8_t pinRev, int pwm, int &latest) {
  // PWM aralığını sınırla
  pwm = constrain(pwm, -255, 255);

  // Yön değişiminde önce tamamen kapat + dead-time
  if ( (pwm > 0 && latest < 0) || (pwm < 0 && latest > 0) ) {
    analogWrite(pinFwd, 0);
    analogWrite(pinRev, 0);
    delayMicroseconds(DEADTIME_US);
  }

  if (pwm > 0) {
    // İLERİ: önce karşı bacağı sıfırla, sonra ileri bacağını sür
    analogWrite(pinRev, 0);
    analogWrite(pinFwd, pwm);
  } else if (pwm < 0) {
    // GERİ: önce karşı bacağı sıfırla, sonra geri bacağını sür
    analogWrite(pinFwd, 0);
    analogWrite(pinRev, -pwm);
  } else {
    // COAST (boşa alma): ikisini de 0 yap (fren istemiyorsan bu doğru)
    analogWrite(pinFwd, 0);
    analogWrite(pinRev, 0);
  }

  latest = pwm;
}

void waitForSerial() {
  while (!Serial) {
    digitalWrite(alertLedPin1, HIGH);
    delay(300);
    digitalWrite(alertLedPin1, LOW);
    delay(300);
  }

  digitalWrite(alertLedPin1, HIGH);
  delay(1000);
  digitalWrite(alertLedPin1, LOW);

  serialReady = true;
}

void setup() {
  Serial.begin(9600);

  pinMode(buzzerTriggerPin, OUTPUT);
  pinMode(emergencyBtnPin, INPUT);
  pinMode(resetBtnPin, INPUT);
  pinMode(crashSensorPin, INPUT);
  pinMode(alertLedPin1, OUTPUT);
  pinMode(alertLedPin2, OUTPUT);

  pinMode(rightRPWM, OUTPUT);
  pinMode(rightLPWM, OUTPUT);
  pinMode(leftRPWM, OUTPUT);
  pinMode(leftLPWM, OUTPUT);

  // pinMode(clkPin, INPUT);
  // pinMode(dtPin, INPUT);
  // attachInterrupt(digitalPinToInterrupt(dtPin), countDT, RISING);  // Her RISING'de say
  // lastTime = millis();

  // === MPU Başlat ===
  // delay(100);
  //if (!mpu.testConnection()) {
  //  digitalWrite(alertLedPin1, HIGH);
  //} else {
  //  mpu.initialize();
  //  calibrateMPU6050();
  //}
  // qtr.setTypeAnalog();
  // qtr.setSensorPins((const uint8_t[]){ A1, A2, A3, A4, A5, A6, A7, A8 }, SensorCount);
  // qtr.setEmitterPin(27);
  // analogRead() takes about 0.1 ms on an AVR.
  // 0.1 ms per sensor * 4 samples per sensor read (default) * 6 sensors
  // * 10 reads per calibrate() call = ~24 ms per calibrate() call.
  // Call calibrate() 400 times to make calibration take about 10 seconds.
  // bool blink = true;
  // Serial.println(F("Click reset button for start QTR calibration."));
  // while (1) {
  //   digitalWrite(alertLedPin2, HIGH);
  //   if (digitalRead(resetBtnPin)) { break; }
  // }
  // Serial.println(digitalRead(resetBtnPin));
  // for (uint16_t i = 0; i < 400; i++) {
  //   blink = i % 3 == 0 ? !blink : blink;
  //   digitalWrite(alertLedPin2, blink);
  //   qtr.calibrate();
  // }
  // digitalWrite(alertLedPin2, LOW);

  // ADXL345 başlat
  delay(200);
  int try_count = 0; 
  while(1) {
    if (!accel.begin()) {
      try_count++;
    } else {
      try_count = 10;
    }
    if (try_count == 10) break;
    delay(500);
  }

  // ITG3200 başlat
  Wire.beginTransmission(ITG3200_ADDR);
  Wire.write(0x3E);  // Power Management Register
  Wire.write(0x00);  // Cihazı aç
  Wire.endTransmission();

  delay(100);

  waitForSerial();
}

void emergencyStop(bool buzzerStatus = HIGH) {
  applyPwm(0, 0);
  digitalWrite(buzzerTriggerPin, buzzerStatus);
}

void handleSerialMessage(String msg) {
  int commaCount = 0;
  for (int i = 0; i < msg.length(); i++) {
    if (msg.charAt(i) == ',') commaCount++;
  }

  // Tek değer geldiyse (örneğin "1") sadece process olarak ele al
  if (commaCount == 0) {
    int process = msg.toInt();
    if (process == 1) {
      // process 1 → özel işlem (örneğin hazır mesajı)
      writeToSerialPort(1, voltage, isCrashed, emergencyBtnValue, ax, ay, az, gx, gy, gz);
      // Buraya başka işlemler de eklenebilir
    } else {
      Serial.print("<UNKNOWN_SINGLE_PROCESS:");
      Serial.print(process);
      Serial.println(">");
    }
    return;
  }

  // Eğer tam 4 virgül varsa (5 parametre), işlem yap
  if (commaCount == 3) {
    int c1 = msg.indexOf(',');
    int c2 = msg.indexOf(',', c1 + 1);
    int c3 = msg.indexOf(',', c2 + 1);

    String processStr = msg.substring(0, c1);
    String pwm1Str = msg.substring(c1 + 1, c2);
    String pwm2Str = msg.substring(c2 + 1, c3);
    String buzzerStr = msg.substring(c3 + 1);

    int process = processStr.toInt();
    int pwm1 = pwm1Str.toInt();
    int pwm2 = pwm2Str.toInt();
    int buzzerStatus = buzzerStr.toInt();

    if (process == 2) {
      if (!isCrashed && !crashSensorValue && !buzzerOn) {
        digitalWrite(buzzerTriggerPin, buzzerStatus);
        applyPwm(pwm1, pwm2);
      }
      writeToSerialPort(1, voltage, isCrashed, emergencyBtnValue, ax, ay, az, gx, gy, gz);
    } else {
      Serial.print("<IGNORED:PROCESS ");
      Serial.print(process);
      Serial.println(">");
    }
    return;
  }

  // Geçersiz format
  Serial.println("<FORMAT_ERROR>");
}

void applyPwm(int pwm1, int pwm2) {
  setMotorPair(rightRPWM, rightLPWM, pwm1, latestPwm1); // Sağ teker
  setMotorPair(leftRPWM,  leftLPWM,  pwm2, latestPwm2); // Sol teker
}

void loop() {
  emergencyBtnValue = digitalRead(emergencyBtnPin);
  resetBtnValue = digitalRead(resetBtnPin);
  // crashSensorValue = digitalRead(crashSensorPin);
  crashSensorValue = false;

  voltage = analogRead(voltageSensorPin) * voltage_k;

  // === MPU6050 ===
  //int16_t ax_raw, ay_raw, az_raw;
  //mpu.getAcceleration(&ax_raw, &ay_raw, &az_raw);
  //float ax = (ax_raw - ax_offset) / 16384.0;
  //float ay = (ay_raw - ay_offset) / 16384.0;
  //float az = (az_raw - az_offset) / 16384.0;

  //roll = atan2(ay, sqrt(ax * ax + az * az)) * 180 / PI;
  //pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180 / PI;

  sensors_event_t event;
  accel.getEvent(&event);

  // ADXL345 verileri (m/s^2)
  ax = event.acceleration.x;
  ay = event.acceleration.y;
  az = event.acceleration.z;

  // ITG3200 jiroskop verileri (raw)
  Wire.beginTransmission(ITG3200_ADDR);
  Wire.write(0x1D);  // Gyro X High byte adresi
  Wire.endTransmission();
  Wire.requestFrom(ITG3200_ADDR, 6);

  int16_t gx_raw = Wire.read() << 8 | Wire.read();
  int16_t gy_raw = Wire.read() << 8 | Wire.read();
  int16_t gz_raw = Wire.read() << 8 | Wire.read();

  // ITG3200 scale: 14.375 LSB/(°/s)
  gx = gx_raw / 14.375;
  gy = gy_raw / 14.375;
  gz = gz_raw / 14.375;

  if (!emergencyBtnValue) {
    emergencyStop();
    return;
  }
  if (resetBtnValue) {
    digitalWrite(buzzerTriggerPin, LOW);
    isCrashed = false;
  }
  if (crashSensorValue || isCrashed /*|| roll > 20 || pitch > 20*/) {
    isCrashed = true;
    emergencyStop();
    return;
  }

  // unsigned long currentTime = millis();
  // if (currentTime - lastTime >= 200) {
  //   speed = (dtCount * wheelLength) / ppr;
  //   dtCount = 0;
  //   lastTime = currentTime;
  // }

  if (latestPwm2 < 0 && latestPwm1 < 0) {
    if (millis() - lastToggleTime > 500) {  // 500 ms
      buzzerOn = !buzzerOn;
      digitalWrite(buzzerTriggerPin, buzzerOn ? HIGH : LOW);
      lastToggleTime = millis();
    }
  } else if (buzzerOn) {
    buzzerOn = false;
    digitalWrite(buzzerTriggerPin, LOW);
  }

  // Bağlantı koptuysa yeniden başlat
  if (!Serial && serialReady) {
    serialReady = false;
    Serial.end();
    delay(100);
    Serial.begin(9600);
  }

  // Bağlantı yeniden kurulduysa bekle ve devam et
  if (!serialReady && Serial) {
    waitForSerial();
  }

  // Bağlantı aktifse karakter karakter oku
  if (serialReady) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '<') {
        serialBuffer = "";  // Yeni mesaj başlat
        receiving = true;
      } else if (c == '>' && receiving) {
        receiving = false;
        handleSerialMessage(serialBuffer);  // Tam mesaj geldi, işle
        lastSerialTime = millis();          // Timeout reset
      } else if (receiving) {
        serialBuffer += c;  // Mesajı biriktir
      }
    }

    // Eğer uzun süre mesaj gelmediyse acil durdur
    if (millis() - lastSerialTime > serialTimeout) {
      emergencyStop(LOW);
      digitalWrite(alertLedPin1, HIGH);
      digitalWrite(alertLedPin2, HIGH);
    } else {
      digitalWrite(alertLedPin1, LOW);
      digitalWrite(alertLedPin2, LOW);
    }
  }

  delay(10);
}

void writeToSerialPort(int _label, float _voltage, bool _isCrashed, bool _emergencyBtnValue, float ax, float ay, float az, float gx, float gy, float gz) {
  if (index >= 1024) index = 0;
  Serial.println(
    String(_label) + "," + String(_voltage) + "," + String(_isCrashed) + "," + String(_emergencyBtnValue) + "," + String(ax) + "," + String(ay) + "," + String(az) + "," + String(gx) + "," + String(gy) + "," + String(gz)
  );
}

// void countDT() {
//   dtCount++;
// }
