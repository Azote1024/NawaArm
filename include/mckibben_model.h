#pragma once

#include <Arduino.h>

#include "arm_runtime_state.h"

// このファイルは人工筋モデルの純計算を宣言する。
// I/Oを持たないため、式の検証や将来の差し替えがしやすい。
namespace MckibbenModel {

float Clampf(float v, float lo, float hi);
float EstimateVolumeFromLength(float lengthMm);

void ThetaAndStiffnessToPressureTargets(float thetaRad,
                                        float stiffness,
                                        float* pAgonistKPa,
                                        float* pAntagonistKPa);

void UpdateTargets(ArmRuntimeState* state, float timeSec);
void UpdatePressureTargetsFromAngleFeedback(ArmRuntimeState* state);

}  // namespace MckibbenModel
