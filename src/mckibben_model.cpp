#include "mckibben_model.h"

#include <math.h>

#include "arm_config.h"

namespace {

constexpr float kPi = 3.14159265f;

}  // namespace

namespace MckibbenModel {

float Clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float EstimateVolumeFromLength(float lengthMm) {
  // 幾何モデルが破綻しない範囲に筋長を制限して容積を推定。
  float l = Clampf(lengthMm, 85.0f, ArmConfig::kFiberLengthMm);
  const float dMuscleMm =
      (ArmConfig::kFiberLengthMm * sinf(acosf(l / ArmConfig::kFiberLengthMm))) / (ArmConfig::kTurns * kPi);
  const float dInnerMm = dMuscleMm - 2.8f;
  return (dInnerMm * dInnerMm * kPi * l) / 4.0f;
}

void ThetaAndStiffnessToPressureTargets(float thetaRad,
                                        float stiffness,
                                        float* pAgonistKPa,
                                        float* pAntagonistKPa) {
  // 角度と剛性から主働筋/拮抗筋の基準圧を逆算する。
  const float xTargetMm = thetaRad * ArmConfig::kPulleyDiameterMm * 0.5f;

  const float common = (2.0f * ArmConfig::kAlpha) / ArmConfig::kNaturalLengthMm;
  const float ln2 = ArmConfig::kNaturalLengthMm * ArmConfig::kNaturalLengthMm;

  const float CA = -1.0f * (((2.0f * ArmConfig::kAlpha * (ArmConfig::kLooseLengthMm + xTargetMm)) / ln2) - common);
  const float CB = -1.0f * (((2.0f * ArmConfig::kAlpha * (ArmConfig::kLooseLengthMm - xTargetMm)) / ln2) - common);

  const float cAgo = 1.0f - ((ArmConfig::kLooseLengthMm + xTargetMm) / ArmConfig::kNaturalLengthMm);
  const float cAnt = 1.0f - ((ArmConfig::kLooseLengthMm - xTargetMm) / ArmConfig::kNaturalLengthMm);

  const float CC = ArmConfig::kAlpha * cAgo * cAgo + ArmConfig::kBeta;
  const float CD = ArmConfig::kAlpha * cAnt * cAnt + ArmConfig::kBeta;

  const float denom = (CA * CD + CB * CC);
  if (fabsf(denom) < 1.0e-9f) {
    *pAgonistKPa = ArmConfig::kMinPressureKPa;
    *pAntagonistKPa = ArmConfig::kMinPressureKPa;
    return;
  }

  float pAgo = ((CD * stiffness) / denom) / 1000000.0f;
  float pAnt = ((CC * stiffness) / denom) / 1000000.0f;

  pAgo = Clampf(pAgo, ArmConfig::kMinPressureKPa, ArmConfig::kMaxPressureKPa);
  pAnt = Clampf(pAnt, ArmConfig::kMinPressureKPa, ArmConfig::kMaxPressureKPa);

  *pAgonistKPa = pAgo;
  *pAntagonistKPa = pAnt;
}

void UpdateTargets(ArmRuntimeState* state, float timeSec) {
  for (uint8_t j = 0; j < ArmConfig::kNumJoints; ++j) {
    const float omega = 2.0f * kPi * ArmConfig::kSinFrequencyHz;
    state->joints[j].thetaTargetRad = ArmConfig::kTargetAngleOffsetRad[j] +
                                      ArmConfig::kTargetAngleAmplitudeRad[j] *
                                          sinf(omega * timeSec + ArmConfig::kTargetAnglePhaseRad[j]);
    state->joints[j].stiffnessTarget = ArmConfig::kTargetJointStiffness[j];

    const float xTargetMm = state->joints[j].thetaTargetRad * ArmConfig::kPulleyDiameterMm * 0.5f;
    state->joints[j].lengthAgonistMm = ArmConfig::kNaturalLengthMm - ArmConfig::kLooseLengthMm - xTargetMm;
    state->joints[j].lengthAntagonistMm = ArmConfig::kNaturalLengthMm - ArmConfig::kLooseLengthMm + xTargetMm;

    state->joints[j].volumeAgonistMm3 = EstimateVolumeFromLength(state->joints[j].lengthAgonistMm);
    state->joints[j].volumeAntagonistMm3 = EstimateVolumeFromLength(state->joints[j].lengthAntagonistMm);
  }
}

void UpdatePressureTargetsFromAngleFeedback(ArmRuntimeState* state) {
  for (uint8_t j = 0; j < ArmConfig::kNumJoints; ++j) {
    float baseAgo = ArmConfig::kMinPressureKPa;
    float baseAnt = ArmConfig::kMinPressureKPa;
    ThetaAndStiffnessToPressureTargets(state->joints[j].thetaCurrentRad,
                                       state->joints[j].stiffnessTarget,
                                       &baseAgo,
                                       &baseAnt);

    state->joints[j].thetaErrorRad = state->joints[j].thetaTargetRad - state->joints[j].thetaCurrentRad;
    const float bias = Clampf(fabsf(state->joints[j].thetaErrorRad) * ArmConfig::kAngleToPressureGainKPaPerRad,
                              0.0f,
                              ArmConfig::kMotionPressureBiasMaxKPa);

    float pAgo = baseAgo;
    float pAnt = baseAnt;

    if (state->joints[j].thetaErrorRad > ArmConfig::kAngleDeadbandRad) {
      pAgo = baseAgo + bias;
      pAnt = baseAnt - bias;
    } else if (state->joints[j].thetaErrorRad < -ArmConfig::kAngleDeadbandRad) {
      pAgo = baseAgo - bias;
      pAnt = baseAnt + bias;
    }

    state->joints[j].pressureTargetAgonistKPa =
        Clampf(pAgo, ArmConfig::kMinPressureKPa, ArmConfig::kMaxPressureKPa);
    state->joints[j].pressureTargetAntagonistKPa =
        Clampf(pAnt, ArmConfig::kMinPressureKPa, ArmConfig::kMaxPressureKPa);
  }
}

}  // namespace MckibbenModel
