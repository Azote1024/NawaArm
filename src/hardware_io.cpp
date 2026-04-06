#include "hardware_io.h"

#include "arm_config.h"

namespace {

float clampPressure(float pressureKPa) {
  if (pressureKPa < ArmConfig::kMinPressureKPa) return ArmConfig::kMinPressureKPa;
  if (pressureKPa > ArmConfig::kMaxPressureKPa) return ArmConfig::kMaxPressureKPa;
  return pressureKPa;
}

}  // namespace

void initializeHardware() {
  // 圧力センサ入力と電磁弁出力を初期化。
  for (uint8_t i = 0; i < ArmConfig::kNumMuscles; ++i) {
    pinMode(ArmConfig::kPressureSensorPins[i], INPUT);
    pinMode(ArmConfig::kSupplyPins[i], OUTPUT);
    pinMode(ArmConfig::kExhaustPins[i], OUTPUT);
  }

  // 関節角センサ入力を初期化。
  for (uint8_t i = 0; i < ArmConfig::kNumJoints; ++i) {
    pinMode(ArmConfig::kJointAnglePins[i], INPUT);
  }

  setAllValvesOff();
}

float readPressureKPa(uint8_t analogPin) {
  // A/D値をセンサ仕様に合わせてkPaへ換算。
  const int raw = analogRead(analogPin);
  const float v = (5.0f * static_cast<float>(raw)) / 1024.0f;
  const float p = (v * ArmConfig::kPressureScale) - ArmConfig::kPressureOffsetKPa;
  return clampPressure(p);
}

int readJointAngleRawAdc(uint8_t jointIndex) {
  if (jointIndex >= ArmConfig::kNumJoints) return 0;
  return analogRead(ArmConfig::kJointAnglePins[jointIndex]);
}

float readJointAngleRad(uint8_t jointIndex) {
  const int raw = readJointAngleRawAdc(jointIndex);
  return (static_cast<float>(raw) - static_cast<float>(ArmConfig::kJointAngleCenterAdc[jointIndex])) *
         ArmConfig::kJointAngleRadPerCount[jointIndex];
}

void setMuscleValve(uint8_t muscleIndex, bool supplyOn, bool exhaustOn) {
  if (muscleIndex >= ArmConfig::kNumMuscles) return;

  // 同一筋で給気・排気の同時ONを禁止。
  if (supplyOn && exhaustOn) {
    supplyOn = false;
    exhaustOn = false;
  }

  digitalWrite(ArmConfig::kSupplyPins[muscleIndex], supplyOn ? HIGH : LOW);
  digitalWrite(ArmConfig::kExhaustPins[muscleIndex], exhaustOn ? HIGH : LOW);
}

void setAllValvesOff() {
  for (uint8_t i = 0; i < ArmConfig::kNumMuscles; ++i) {
    digitalWrite(ArmConfig::kSupplyPins[i], LOW);
    digitalWrite(ArmConfig::kExhaustPins[i], LOW);
  }
}
