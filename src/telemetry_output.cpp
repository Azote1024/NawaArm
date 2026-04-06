#include "telemetry_output.h"

#include "arm_config.h"

namespace TelemetryOutput {

void PrintHeader() {
  // ロガー互換のCSV列定義。
  Serial.println("t_ms,p0,p1,p2,p3,pt0,pt1,pt2,pt3,s0,e0,s1,e1,s2,e2,s3,e3,exp_id,profile_id,anomaly_flags,safety_active,safety_count");
}

void PrintRow(const ArmRuntimeState& state, uint32_t nowMs) {
  Serial.print(nowMs);
  Serial.print(",");

  for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
    Serial.print(state.pressureCurrentKPa[m], 2);
    Serial.print(",");
  }

  const float targetKPa[ArmConfig::kNumMuscles] = {
      state.joints[0].pressureTargetAgonistKPa,
      state.joints[0].pressureTargetAntagonistKPa,
      state.joints[1].pressureTargetAgonistKPa,
      state.joints[1].pressureTargetAntagonistKPa,
  };

  for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
    Serial.print(targetKPa[m], 2);
    Serial.print(",");
  }

  for (uint8_t m = 0; m < ArmConfig::kNumMuscles; ++m) {
    Serial.print(state.valveSupplyState[m] ? 1 : 0);
    Serial.print(",");
    Serial.print(state.valveExhaustState[m] ? 1 : 0);
    if (m + 1 < ArmConfig::kNumMuscles) {
      Serial.print(",");
    }
  }

  Serial.print(",");
  Serial.print(ArmConfig::kExperimentId);
  Serial.print(",");
  Serial.print(static_cast<uint8_t>(ArmConfig::kExperimentProfile));
  Serial.print(",");
  Serial.print(state.anomalyFlags);
  Serial.print(",");
  Serial.print(state.safetyOverrideActive ? 1 : 0);
  Serial.print(",");
  Serial.print(state.safetyOverrideCount);
  Serial.println();
}

}  // namespace TelemetryOutput
