#include <Arduino.h>

#include "arm_config.h"
#include "arm_plant.h"
#include "arm_runtime_state.h"
#include "mckibben_model.h"
#include "pressure_controller.h"
#include "telemetry_output.h"

// このファイルは制御ループの入口のみを担当する。
// 各処理は責務別モジュールへ分割し、mainは実行順序のオーケストレーションに集中する。
namespace {

ArmRuntimeState gState;
IArmPlant* gPlant = nullptr;

}  // namespace

void setup() {
  Serial.begin(115200);

  gPlant = &SelectPlant(ArmConfig::kPlantMode);
  gPlant->Begin(&gState);

  TelemetryOutput::PrintHeader();
}

void loop() {
  const uint32_t nowMs = millis();
  if (nowMs - gState.lastControlMs < ArmConfig::kControlPeriodMs) {
    return;
  }
  gState.lastControlMs = nowMs;

  const float tSec = static_cast<float>(nowMs) * 0.001f;
  const float dtSec = static_cast<float>(ArmConfig::kControlPeriodMs) * 0.001f;

  MckibbenModel::UpdateTargets(&gState, tSec);
  gPlant->ReadSensors(&gState);
  MckibbenModel::UpdatePressureTargetsFromAngleFeedback(&gState);
  PressureController::RunPressureFeedback(&gState, nowMs);
  gPlant->ApplyValves(gState);
  gPlant->Step(&gState, dtSec);

  if (nowMs - gState.lastTelemetryMs >= ArmConfig::kTelemetryPeriodMs) {
    gState.lastTelemetryMs = nowMs;
    TelemetryOutput::PrintRow(gState, nowMs);
  }
}
