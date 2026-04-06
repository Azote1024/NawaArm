#include "arm_plant.h"

#include "arm_config.h"
#include "hardware_io.h"
#include "mckibben_model.h"

namespace {

// 実機I/Oを使うプラント実装。
class RealArmPlant final : public IArmPlant {
 public:
  void Begin(ArmRuntimeState* /*state*/) override {
    initializeHardware();
    setAllValvesOff();
  }

  void ReadSensors(ArmRuntimeState* state) override {
    for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
      state->pressureCurrentKPa[m] = readPressureKPa(ArmConfig::kPressureSensorPins[m]);
    }

    for (uint8_t j = 0; j < ArmConfig::kNumJoints; ++j) {
      state->joints[j].thetaCurrentRad = readJointAngleRad(j);
    }
  }

  void ApplyValves(const ArmRuntimeState& state) override {
    for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
      setMuscleValve(m, state.valveSupplyState[m], state.valveExhaustState[m]);
    }
  }

  void Step(ArmRuntimeState* /*state*/, float /*dtSec*/) override {}
};

// 仮想モデルで動作するプラント実装。
class VirtualArmPlant final : public IArmPlant {
 public:
  void Begin(ArmRuntimeState* state) override {
    for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
      state->pressureCurrentKPa[m] = ArmConfig::kMinPressureKPa;
    }
    for (uint8_t j = 0; j < ArmConfig::kNumJoints; ++j) {
      state->joints[j].thetaCurrentRad = 0.0f;
    }
  }

  void ReadSensors(ArmRuntimeState* /*state*/) override {
    // 仮想プラントではStepで更新した値をセンサ値としてそのまま使う。
  }

  void ApplyValves(const ArmRuntimeState& /*state*/) override {
    // 仮想プラントではGPIOを使わない。
  }

  void Step(ArmRuntimeState* state, float dtSec) override {
    for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
      const float pNow = state->pressureCurrentKPa[m];
      const float supplyTerm = state->valveSupplyState[m]
                                   ? ArmConfig::kVirtualPressureRiseRatePerSec *
                                         (ArmConfig::kSupplyPressureKPa - pNow)
                                   : 0.0f;
      const float exhaustTerm =
          state->valveExhaustState[m] ? ArmConfig::kVirtualPressureFallRatePerSec * pNow : 0.0f;
      const float leakTerm = ArmConfig::kVirtualLeakRatePerSec * pNow;

      const float dp = (supplyTerm - exhaustTerm - leakTerm) * dtSec;
      state->pressureCurrentKPa[m] =
          MckibbenModel::Clampf(pNow + dp, ArmConfig::kMinPressureKPa, ArmConfig::kMaxPressureKPa);
    }

    for (uint8_t j = 0; j < ArmConfig::kNumJoints; ++j) {
      const float thetaErr = state->joints[j].thetaTargetRad - state->joints[j].thetaCurrentRad;
      state->joints[j].thetaCurrentRad += thetaErr * ArmConfig::kVirtualThetaFollowRatePerSec * dtSec;
    }
  }
};

}  // namespace

IArmPlant& SelectPlant(ArmConfig::PlantMode mode) {
  static RealArmPlant realPlant;
  static VirtualArmPlant virtualPlant;
  if (mode == ArmConfig::PlantMode::kVirtualModel) {
    return virtualPlant;
  }
  return realPlant;
}
