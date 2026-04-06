#include <Arduino.h>
#include <unity.h>

#include "arm_config.h"
#include "arm_runtime_state.h"
#include "pressure_controller.h"

// PlatformIOのテストではsrc配下が常にリンクされるわけではないため、
// ここで実装を取り込んで単体テスト対象を明示する。
#include "../../src/pressure_controller.cpp"

// このテストファイルは、安全上限圧超過時に強制排気へ遷移することを検証する。

void test_safety_override_forces_exhaust_and_sets_flag() {
  ArmRuntimeState state{};

  // 目標圧は任意。現在圧を安全上限超過にして安全経路を発火させる。
  state.joints[0].pressureTargetAgonistKPa = 100.0f;
  state.joints[0].pressureTargetAntagonistKPa = 100.0f;
  state.joints[1].pressureTargetAgonistKPa = 100.0f;
  state.joints[1].pressureTargetAntagonistKPa = 100.0f;

  state.pressureCurrentKPa[0] = ArmConfig::kSafetyMaxPressureKPa + 10.0f;
  state.pressureCurrentKPa[1] = 0.0f;
  state.pressureCurrentKPa[2] = 0.0f;
  state.pressureCurrentKPa[3] = 0.0f;

  PressureController::RunPressureFeedback(&state, 1000);

  TEST_ASSERT_FALSE(state.valveSupplyState[0]);
  TEST_ASSERT_TRUE(state.valveExhaustState[0]);
  TEST_ASSERT_TRUE((state.anomalyFlags & ArmConfig::kAnomalyFlagSafetyOverride) != 0);
  TEST_ASSERT_TRUE(state.safetyOverrideActive);
  TEST_ASSERT_EQUAL_UINT32(1, state.safetyOverrideCount);
}

void setup() {
  delay(2000);
  UNITY_BEGIN();
  RUN_TEST(test_safety_override_forces_exhaust_and_sets_flag);
  UNITY_END();
}

void loop() {}
