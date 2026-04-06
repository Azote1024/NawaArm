#pragma once

#include <Arduino.h>

#include "arm_runtime_state.h"

// このファイルは圧力制御の弁ON/OFF決定ロジックを宣言する。
namespace PressureController {

void RunPressureFeedback(ArmRuntimeState* state, uint32_t nowMs);

}  // namespace PressureController
