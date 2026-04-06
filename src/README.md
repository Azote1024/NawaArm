# src構成メモ

このディレクトリは、各 `.cpp` を責務ごとに分割しています。

- `main.cpp`
  - 制御ループの入口。処理順序のオーケストレーションのみを担当。
- `hardware_io.cpp`
  - 実機のピンI/Oアクセス。
- `mckibben_model.cpp`
  - 人工筋モデルの純計算。
- `pressure_controller.cpp`
  - 弁のON/OFF決定ロジック。
- `arm_plant.cpp`
  - 実機プラント/仮想プラントの実装と切替。
- `telemetry_output.cpp`
  - CSVテレメトリ出力。

運用上の注意:

- 実験条件は `include/arm_config.h` を変更する。
- 実験プロファイルは `ArmConfig::kExperimentProfile` で切り替える。
- ログ列を変更した場合は `tools/serial_csv_logger.py` のヘッダ解釈ルールも確認する。
- `telemetry_output.cpp` には実験ID・プロファイルID・異常フラグを出力している。

異常フラグ（anomaly_flags）:

- bit0 (`ArmConfig::kAnomalyFlagSafetyOverride`): 安全上限圧超過による強制排気が発生
