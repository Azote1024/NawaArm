#pragma once

#include <Arduino.h>

#include "arm_runtime_state.h"

// このファイルはシリアル出力の列定義と出力関数を宣言する。
namespace TelemetryOutput {

void PrintHeader();
void PrintRow(const ArmRuntimeState& state, uint32_t nowMs);

}  // namespace TelemetryOutput
