#pragma once

#include <Arduino.h>

namespace ArmConfig {

enum class PlantMode : uint8_t {
	kRealHardware = 0,
	kVirtualModel = 1,
};

// 実験プロファイル。
// 同じコードベースで実験条件を切り替えやすくするため、代表値をプリセット化する。
enum class ExperimentProfile : uint8_t {
	kCalibrationSafe = 0,
	kLowRiskHardware = 1,
	kHardwareNominal = 2,
};

// ログ上で実験条件を識別するためのID。必要に応じて更新する。
constexpr uint16_t kExperimentId = 1;

// 現在使用する実験プロファイル。
constexpr ExperimentProfile kExperimentProfile = ExperimentProfile::kHardwareNominal;

// ------------------------------------------------------------- //

// 実機/仮想の切替。実機試験時はkRealHardwareへ変更する。
// 仮想モデルは単純な一次遅れ近似で筋圧力のダイナミクスを模倣する。実機ではこの設定は無視される。
// 仮想はArduinoシミュレータでの動作確認用。実機での性能評価は必ずkRealHardwareで行うこと。
constexpr PlantMode kPlantMode = PlantMode::kRealHardware;

// ------------------------------------------------------------- //

constexpr uint8_t kNumJoints = 2;
constexpr uint8_t kNumMuscles = 4;

// 2関節・4筋の圧力センサ入力ピン。
constexpr uint8_t kPressureSensorPins[kNumMuscles] = {A0, A1, A2, A3};

// 関節角センサ入力ピン（肩・肘）。
constexpr uint8_t kJointAnglePins[kNumJoints] = {A10, A11};

// 筋ごとの電磁弁ピン（給気・排気）。
// インデックス対応:
//   0 = Joint0 Agonist  (J0主働筋)
//   1 = Joint0 Antagonist (J0拮抗筋)
//   2 = Joint1 Agonist  (J1主働筋)
//   3 = Joint1 Antagonist (J1拮抗筋)
// 例: kSupplyPins[0] は J0主働筋の給気弁, kExhaustPins[0] は同筋の排気弁。
constexpr uint8_t kExhaustPins[kNumMuscles] = {51, 47, 43, 39};
constexpr uint8_t kSupplyPins[kNumMuscles] = {53, 49, 45, 41};

constexpr float kSupplyPressureKPa = 500.0f;

// 仮想人工筋の圧力ダイナミクス設定（一次遅れ近似）。
constexpr float kVirtualPressureRiseRatePerSec = 4.0f;
constexpr float kVirtualPressureFallRatePerSec = 6.0f;
constexpr float kVirtualLeakRatePerSec = 0.03f;
constexpr float kVirtualThetaFollowRatePerSec = 5.0f;

// MIS2500-150Gの電圧→圧力換算係数。
constexpr float kPressureOffsetKPa = 51.0f;
constexpr float kPressureScale = 1034.120f / 4.5f;

// 目標関節角の軌道設定（sin波）。
// プロファイルに応じて振幅・周波数・剛性を切り替える。
constexpr float kSinFrequencyHz =
	(kExperimentProfile == ExperimentProfile::kCalibrationSafe) ? 0.5f
	: (kExperimentProfile == ExperimentProfile::kLowRiskHardware) ? 1.0f
																 : 2.0f;
constexpr float kTargetAngleOffsetRad[kNumJoints] = {0.0f, 0.0f};
constexpr float kTargetAngleAmplitudeRad[kNumJoints] = {
	(kExperimentProfile == ExperimentProfile::kCalibrationSafe) ? 0.1745f
	: (kExperimentProfile == ExperimentProfile::kLowRiskHardware) ? 0.2618f
																  : 0.5236f,
	(kExperimentProfile == ExperimentProfile::kCalibrationSafe) ? 0.1745f
	: (kExperimentProfile == ExperimentProfile::kLowRiskHardware) ? 0.2618f
																  : 0.5236f,
};
constexpr float kTargetAnglePhaseRad[kNumJoints] = {0.0f, 1.5707963f};

// 目標関節剛性（参照式と同じ単位系）。
constexpr float kTargetJointStiffness[kNumJoints] = {
	(kExperimentProfile == ExperimentProfile::kCalibrationSafe) ? 1800.0f
	: (kExperimentProfile == ExperimentProfile::kLowRiskHardware) ? 3000.0f
																  : 4500.0f,
	(kExperimentProfile == ExperimentProfile::kCalibrationSafe) ? 1800.0f
	: (kExperimentProfile == ExperimentProfile::kLowRiskHardware) ? 3000.0f
																  : 4500.0f,
};

// 角度フィードバックで駆動方向を決めるための設定。
// 誤差|theta_target-theta_current|がこの値以下なら方向切替しない。
constexpr float kAngleDeadbandRad = 0.02f;
// 角度誤差を圧力バイアスへ変換するゲイン[kPa/rad]。
constexpr float kAngleToPressureGainKPaPerRad = 140.0f;
// 角度誤差で追加する圧力バイアスの上限[kPa]。
constexpr float kMotionPressureBiasMaxKPa = 120.0f;

// McKibben筋+プーリモデルのパラメータ（実機で要調整）。
constexpr float kPulleyDiameterMm = 30.0f;
constexpr float kNaturalLengthMm = 100.0f;
constexpr float kLooseLengthMm = 10.0f;
constexpr float kFiberLengthMm = 110.4f;
constexpr float kTurns = 1.9833f;

constexpr float kAlpha = 0.00079655f;
constexpr float kBeta = -0.0004066f;

// 制御時に扱う圧力範囲。
constexpr float kMinPressureKPa = 0.0f;
constexpr float kMaxPressureKPa = 550.0f;

// 安全措置: この圧力を超えた筋は目標値によらず強制排気する。
constexpr float kSafetyMaxPressureKPa = 400.0f;

// ON/OFF弁制御のデッドバンド。
constexpr float kPressureDeadbandKPa = 8.0f;

// 弁の最小開閉時間。これ未満では状態を切り替えない。
constexpr uint32_t kValveMinSwitchIntervalMs = 20;

// 角度センサの暫定キャリブレーション値（実機で同定）。
constexpr int kJointAngleCenterAdc[kNumJoints] = {512, 512};
constexpr float kJointAngleRadPerCount[kNumJoints] = {0.0052f, 0.0052f};

// 制御周期を少し短くし、弁の切替判定は高頻度で実行する。
constexpr uint32_t kControlPeriodMs = 5;
constexpr uint32_t kTelemetryPeriodMs = 50;

// 異常フラグ定義（anomaly_flags列）。
// bit0: 安全上限圧超過による強制排気が発生。
constexpr uint8_t kAnomalyFlagSafetyOverride = 0x01;
// bit1: センサ値異常（NaN/Inf）を検知。
constexpr uint8_t kAnomalyFlagSensorInvalid = 0x02;

}  // namespace ArmConfig
