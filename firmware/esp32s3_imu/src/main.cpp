/*
 * 赤い IMU 基板 (ESP32-S3 + BNO055) 用ヨー角シリアル出力スケッチ
 *
 * 仮ピン割り当て（実基板の配線確認後に必要なら変更）:
 *   SDA = GPIO 37
 *   SCL = GPIO 38
 *
 * 出力形式 (115200 baud, 約 50Hz):
 *   timestamp_ms,yaw_deg,yaw_unwrapped_deg,pitch_deg,roll_deg,status
 * シリアルから 'z' を送ると、その時点の向きを新しい 0 度にリセットする。
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <cmath>

namespace {

// 仮: ESP32-S3 の I2C ピン（メモより SDA=37, SCL=38）
constexpr uint8_t SDA_PIN = 37;
constexpr uint8_t SCL_PIN = 38;

constexpr uint8_t BNO055_ADDR_PRIMARY = BNO055_ADDRESS_A;    // 0x28
constexpr uint8_t BNO055_ADDR_SECONDARY = BNO055_ADDRESS_B;  // 0x29
constexpr uint32_t SERIAL_BAUD_RATE = 115200;
constexpr uint32_t I2C_CLOCK_HZ = 100000;
constexpr uint32_t OUTPUT_INTERVAL_MS = 20;  // 約 50Hz
constexpr uint32_t SENSOR_RETRY_INTERVAL_MS = 3000;
constexpr uint32_t DATA_TIMEOUT_MS = 2000;
constexpr float PI_F = 3.14159265358979323846f;
constexpr float RADIANS_TO_DEGREES = 180.0f / PI_F;
constexpr float MIN_QUATERNION_NORM = 0.5f;
constexpr float MAX_QUATERNION_NORM = 1.5f;
constexpr uint8_t MAX_INVALID_SAMPLE_WARNINGS = 5;

// 回転方向が逆なら -1.0f に変更する
constexpr float YAW_DIRECTION_SIGN = 1.0f;

Adafruit_BNO055 bnoPrimary(55, BNO055_ADDR_PRIMARY, &Wire);
Adafruit_BNO055 bnoSecondary(55, BNO055_ADDR_SECONDARY, &Wire);
Adafruit_BNO055 *activeBno = nullptr;

bool sensorReady = false;
bool yawZeroInitialized = false;
bool hasCurrentYaw = false;
bool hasPreviousUnwrappedSample = false;
float yawOffsetDegrees = 0.0f;
float currentYawDegrees = 0.0f;
float previousRelativeYawDegrees = 0.0f;
float yawUnwrappedDegrees = 0.0f;
uint32_t lastSensorAttemptMs = 0;
uint32_t lastSensorDataMs = 0;
uint32_t lastOutputMs = 0;
uint32_t consecutiveInvalidSamples = 0;
bool dataTimeoutWarningPrinted = false;

struct EulerAngles {
  float yawDegrees;
  float pitchDegrees;
  float rollDegrees;
};

void printDebug(const char *message) {
  Serial.print("# ");
  Serial.println(message);
}

void initializeI2C() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
}

bool initializeSensor() {
  printDebug("BNO055 initialization started (ESP32-S3 SDA=37 SCL=38)");

  if (bnoPrimary.begin(OPERATION_MODE_NDOF)) {
    activeBno = &bnoPrimary;
    printDebug("BNO055 found at 0x28");
  } else if (bnoSecondary.begin(OPERATION_MODE_NDOF)) {
    activeBno = &bnoSecondary;
    printDebug("BNO055 found at 0x29");
  } else {
    activeBno = nullptr;
    printDebug("ERROR: BNO055 not found; check power, SDA/SCL pins, and address");
    return false;
  }

  activeBno->setExtCrystalUse(false);
  lastSensorDataMs = millis();
  dataTimeoutWarningPrinted = false;
  consecutiveInvalidSamples = 0;
  return true;
}

float normalizeDegrees360(float degrees) {
  float normalized = fmodf(degrees, 360.0f);
  if (normalized < 0.0f) {
    normalized += 360.0f;
  }
  if (normalized >= 360.0f) {
    normalized = 0.0f;
  }
  return normalized;
}

float normalizeDegrees180(float degrees) {
  return normalizeDegrees360(degrees + 180.0f) - 180.0f;
}

bool quaternionToEuler(float i, float j, float k, float real, EulerAngles &angles) {
  if (!(isfinite(i) && isfinite(j) && isfinite(k) && isfinite(real))) {
    return false;
  }
  const float normSquared = i * i + j * j + k * k + real * real;
  if (!isfinite(normSquared) || normSquared <= 0.0f) {
    return false;
  }
  const float norm = sqrtf(normSquared);
  if (!isfinite(norm) || norm < MIN_QUATERNION_NORM || norm > MAX_QUATERNION_NORM) {
    return false;
  }

  i /= norm;
  j /= norm;
  k /= norm;
  real /= norm;

  const float yawRadians = atan2f(2.0f * (real * k + i * j), 1.0f - 2.0f * (j * j + k * k));
  const float pitchArg = constrain(2.0f * (real * j - k * i), -1.0f, 1.0f);
  const float pitchRadians = asinf(pitchArg);
  const float rollRadians = atan2f(2.0f * (real * i + j * k), 1.0f - 2.0f * (i * i + j * j));

  angles.yawDegrees = normalizeDegrees360(yawRadians * RADIANS_TO_DEGREES * YAW_DIRECTION_SIGN);
  angles.pitchDegrees = pitchRadians * RADIANS_TO_DEGREES;
  angles.rollDegrees = rollRadians * RADIANS_TO_DEGREES;
  return isfinite(angles.yawDegrees) && isfinite(angles.pitchDegrees) && isfinite(angles.rollDegrees);
}

void updateYawUnwrap(float relativeYawDegrees) {
  if (!hasPreviousUnwrappedSample) {
    yawUnwrappedDegrees = relativeYawDegrees;
    hasPreviousUnwrappedSample = true;
  } else {
    const float delta = normalizeDegrees180(relativeYawDegrees - previousRelativeYawDegrees);
    yawUnwrappedDegrees += delta;
  }
  previousRelativeYawDegrees = relativeYawDegrees;
}

void printCsvSample(uint32_t timestampMs, const EulerAngles &angles, float relativeYawDegrees, int status) {
  Serial.print(timestampMs);
  Serial.print(',');
  Serial.print(relativeYawDegrees, 2);
  Serial.print(',');
  Serial.print(yawUnwrappedDegrees, 2);
  Serial.print(',');
  Serial.print(angles.pitchDegrees, 2);
  Serial.print(',');
  Serial.print(angles.rollDegrees, 2);
  Serial.print(',');
  Serial.println(status);
}

bool acquireAngles(EulerAngles &angles, int &status, bool &invalidSample) {
  invalidSample = false;
  if (activeBno == nullptr) {
    return false;
  }

  const imu::Quaternion quat = activeBno->getQuat();
  if (!quaternionToEuler(
          static_cast<float>(quat.x()),
          static_cast<float>(quat.y()),
          static_cast<float>(quat.z()),
          static_cast<float>(quat.w()),
          angles)) {
    invalidSample = true;
    return false;
  }

  uint8_t sys = 0, gyro = 0, accel = 0, mag = 0;
  activeBno->getCalibration(&sys, &gyro, &accel, &mag);
  status = static_cast<int>(sys);
  return true;
}

void processSerialCommands() {
  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());
    if (command == 'z' || command == 'Z') {
      if (!hasCurrentYaw) {
        printDebug("ERROR: cannot set yaw zero before valid sensor data");
        continue;
      }
      yawOffsetDegrees = currentYawDegrees;
      yawUnwrappedDegrees = 0.0f;
      previousRelativeYawDegrees = 0.0f;
      hasPreviousUnwrappedSample = true;
      yawZeroInitialized = true;
      printDebug("Yaw zero updated");
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  const uint32_t serialWaitStart = millis();
  while (!Serial && (millis() - serialWaitStart < 2000)) {
    delay(10);
  }
  Serial.println("timestamp_ms,yaw_deg,yaw_unwrapped_deg,pitch_deg,roll_deg,status");

  initializeI2C();
  lastSensorAttemptMs = millis();
  sensorReady = initializeSensor();
}

void loop() {
  const uint32_t now = millis();
  processSerialCommands();

  if (!sensorReady) {
    if (now - lastSensorAttemptMs >= SENSOR_RETRY_INTERVAL_MS) {
      lastSensorAttemptMs = now;
      sensorReady = initializeSensor();
    }
    delay(1);
    return;
  }

  if (now - lastOutputMs >= OUTPUT_INTERVAL_MS) {
    lastOutputMs = now;

    EulerAngles angles{};
    int status = 0;
    bool invalidSample = false;
    if (acquireAngles(angles, status, invalidSample)) {
      consecutiveInvalidSamples = 0;
      lastSensorDataMs = now;
      dataTimeoutWarningPrinted = false;
      currentYawDegrees = angles.yawDegrees;
      hasCurrentYaw = true;

      if (!yawZeroInitialized) {
        yawOffsetDegrees = currentYawDegrees;
        yawZeroInitialized = true;
        printDebug("Initial yaw zero set");
      }

      const float relativeYawDegrees = normalizeDegrees360(currentYawDegrees - yawOffsetDegrees);
      updateYawUnwrap(relativeYawDegrees);
      printCsvSample(now, angles, relativeYawDegrees, status);
    } else if (invalidSample) {
      if (consecutiveInvalidSamples < MAX_INVALID_SAMPLE_WARNINGS) {
        ++consecutiveInvalidSamples;
        if (consecutiveInvalidSamples == MAX_INVALID_SAMPLE_WARNINGS) {
          printDebug("WARNING: repeated invalid quaternion samples");
        }
      }
    }
  }

  if (lastSensorDataMs != 0 &&
      now - lastSensorDataMs >= DATA_TIMEOUT_MS &&
      !dataTimeoutWarningPrinted) {
    printDebug("WARNING: no valid BNO055 data for 2000 ms; retrying init");
    dataTimeoutWarningPrinted = true;
    sensorReady = false;
    lastSensorAttemptMs = now;
  }

  delay(1);
}
