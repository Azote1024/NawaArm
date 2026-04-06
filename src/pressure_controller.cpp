#include "pressure_controller.h"

#include <math.h>

#include "arm_config.h"

namespace PressureController {

void RunPressureFeedback(ArmRuntimeState* state, uint32_t nowMs) {
  state->anomalyFlags = 0;
  state->safetyOverrideActive = false;

  const float targetKPa[ArmConfig::kNumMuscles] = {
      state->joints[0].pressureTargetAgonistKPa,
      state->joints[0].pressureTargetAntagonistKPa,
      state->joints[1].pressureTargetAgonistKPa,
      state->joints[1].pressureTargetAntagonistKPa,
  };

  for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
    const float pNow = state->pressureCurrentKPa[m];
    const bool sensorInvalid = isnan(pNow) || isinf(pNow);
    const float err = targetKPa[m] - pNow;

    bool supplyOn = false;
    bool exhaustOn = false;

    if (sensorInvalid) {
      supplyOn = false;
      exhaustOn = true;
      state->anomalyFlags |= ArmConfig::kAnomalyFlagSensorInvalid;
      state->safetyOverrideActive = true;
    } else if (pNow > ArmConfig::kSafetyMaxPressureKPa) {
      supplyOn = false;
      exhaustOn = true;
      state->anomalyFlags |= ArmConfig::kAnomalyFlagSafetyOverride;
      state->safetyOverrideActive = true;
    } else {
      if (err > ArmConfig::kPressureDeadbandKPa) {
        supplyOn = true;
      } else if (err < -ArmConfig::kPressureDeadbandKPa) {
        exhaustOn = true;
      }
    }

    const bool stateChanged =
        (supplyOn != state->valveSupplyState[m]) || (exhaustOn != state->valveExhaustState[m]);
    if (stateChanged && (nowMs - state->valveLastSwitchMs[m] < ArmConfig::kValveMinSwitchIntervalMs)) {
      continue;
    }

    if (stateChanged) {
      state->valveLastSwitchMs[m] = nowMs;
    }

    state->valveSupplyState[m] = supplyOn;
    state->valveExhaustState[m] = exhaustOn;
  }

  if (state->safetyOverrideActive) {
    state->safetyOverrideCount += 1;
  }
}

}  // namespace PressureController
