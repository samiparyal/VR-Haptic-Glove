#include <Wire.h>
#include <MPU6050.h>
#include <ESP32Servo.h>

MPU6050 mpu;

const int potPins[5] = {32, 33, 34, 35, 25};
int potValues[5];

const int potMin[5] = {0, 0, 0, 0, 0};
const int potMax[5] = {1000, 1000, 1000, 1000, 1000};

const int servoPins[5] = {12, 13, 14, 27, 26};
Servo servos[5];

const int SERVO_OPEN_POS  = 180;
const int SERVO_BLOCK_POS = 0;

float pitchDeg = 0, rollDeg = 0, yawDeg = 0;
unsigned long lastTime = 0;

// imu
static const uint8_t MPU_ADDR = 0x68; 
bool imu_ok = false;

unsigned long last_imu_try_ms = 0;
const unsigned long IMU_RETRY_INTERVAL_MS = 200;

unsigned long last_warn_ms = 0;

int limitValue(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// ping mpu- true if ack
bool imuPing() {
  Wire.beginTransmission(MPU_ADDR);
  uint8_t err = Wire.endTransmission(true);
  return (err == 0);
}

// reinit imu
bool imuInitSafe() {
  Wire.end(); // Reset i2c peripheral 
  delay(5);
  Wire.begin();
  
  Wire.setClock(100000); //100khz // Slower clock (for stability)

  Wire.setTimeOut(20); // ms // prevent from freezing inside i2c
  mpu.initialize();

  if (!imuPing()) return false;
  return mpu.testConnection();
}

void readServoCommands();
void handleCommand(const String &cmd);

void setup() {
  Serial.begin(115200);
  imu_ok = imuInitSafe();

  for (int i = 0; i < 5; i++) {
    servos[i].attach(servoPins[i]);
    servos[i].write(SERVO_OPEN_POS);
  }
  lastTime = millis();
}

void loop() {

  for (int i = 0; i < 5; i++) {
    int raw = analogRead(potPins[i]);  // 0..4095
    raw = map(raw, 0, 4095, 0, 1023);   // 0..1023

    raw = limitValue(raw, potMin[i], potMax[i]);
    potValues[i] = map(raw, potMin[i], potMax[i], 0, 1023);
  }

  // read imu
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0f;
  lastTime = now;
  // periodically retry if not ok
  if (!imu_ok) {
    if (now - last_imu_try_ms >= IMU_RETRY_INTERVAL_MS) {
      last_imu_try_ms = now;
      imu_ok = imuInitSafe();
    }
    if (now - last_warn_ms >= 1000) {
      last_warn_ms = now;
      Serial.println("IMU NACK/FAIL (retrying)");
    }
  }

  if (imu_ok) {
    if (!imuPing()) {
      imu_ok = false;
    } else {
      int16_t ax, ay, az, gx, gy, gz;
      mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

      static int16_t pax = 0, pay = 0, paz = 0;
      ax = (ax + pax * 2) / 3;
      ay = (ay + pay * 2) / 3;
      az = (az + paz * 2) / 3;
      pax = ax; pay = ay; paz = az;

      float fax = (float)ax;
      float fay = (float)ay;
      float faz = (float)az;

      pitchDeg = atan2(-fay, sqrt(fax * fax + faz * faz)) * 180.0 / PI;
      rollDeg  = atan2( fax, sqrt(fay * fay + faz * faz)) * 180.0 / PI;

      float gyroYawRate = gz / 131.0f;
      yawDeg += gyroYawRate * dt;
      if (yawDeg > 360) yawDeg -= 360;
      if (yawDeg < -360) yawDeg += 360;
    }
  }

  // stream to blender
  for (int i = 0; i < 5; i++) {
    Serial.print(potValues[i]);
    Serial.print('&');
  }
  Serial.print(pitchDeg); Serial.print('&');
  Serial.print(rollDeg);  Serial.print('&');
  Serial.println(yawDeg);

  // rd cmds from blender
  readServoCommands();

  delay(10);
}void readServoCommands();
void handleCommand(const String &cmd);

//
void readServoCommands() {
  static String line = "";

  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n') {
      if (line.length() > 0) {
        handleCommand(line);
        line = "";
      }
    } else {
      line += c;
    }
  }
}

void handleCommand(const String &cmd) {
  if (!cmd.startsWith("F")) return;

  int finger = cmd.substring(1, 2).toInt();
  int colon  = cmd.indexOf(':');
  if (colon < 0) return;

  int brakecmdValue = cmd.substring(colon + 1).toInt();
  if (finger < 0 || finger > 4) return;

  if (brakecmdValue < 0) {
    servos[finger].write(SERVO_OPEN_POS);
  } else {
    servos[finger].write(SERVO_BLOCK_POS);
  }
}
