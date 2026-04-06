#pragma once

#include <Arduino.h>

#include "arm_runtime_state.h"

// このファイルは実機プラント/仮想プラントの共通インターフェースを定義する。
class IArmPlant {
 public:
  virtual ~IArmPlant() = default;
  virtual void Begin(ArmRuntimeState* state) = 0;
  virtual void ReadSensors(ArmRuntimeState* state) = 0;
  virtual void ApplyValves(const ArmRuntimeState& state) = 0;
  virtual void Step(ArmRuntimeState* state, float dtSec) = 0;
};

// 設定モードに応じて利用するプラント実装を返す。
IArmPlant& SelectPlant(ArmConfig::PlantMode mode);
