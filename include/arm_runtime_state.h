#pragma once

#include <Arduino.h>

#include "arm_config.h"

// このファイルは制御ループで共有する実行時状態を定義する。
// ハード依存コードとモデル計算コードの間で同じ状態を扱えるようにするための型。
struct JointState {
  float thetaTargetRad;
  float thetaCurrentRad;
  float thetaErrorRad;
  float stiffnessTarget;
  float lengthAgonistMm;
  float lengthAntagonistMm;
  float volumeAgonistMm3;
  float volumeAntagonistMm3;
  float pressureTargetAgonistKPa;
  float pressureTargetAntagonistKPa;
};

struct ArmRuntimeState {
  JointState joints[ArmConfig::kNumJoints] = {};
  float pressureCurrentKPa[ArmConfig::kNumMuscles] = {0.0f};
  bool valveSupplyState[ArmConfig::kNumMuscles] = {false};
  bool valveExhaustState[ArmConfig::kNumMuscles] = {false};
  uint32_t valveLastSwitchMs[ArmConfig::kNumMuscles] = {0};

  uint32_t lastControlMs = 0;
  uint32_t lastTelemetryMs = 0;

  // 実験ログ向けフラグ（bit0: safety override発生）。
  uint8_t anomalyFlags = 0;
  bool safetyOverrideActive = false;
  uint32_t safetyOverrideCount = 0;
};
