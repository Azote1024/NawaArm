# Serial CSV Logger (uv)

## Setup
Run in this directory:

```powershell
uv init
uv add pyserial
uv sync
```

If this project is already initialized, only `uv sync` is needed after pulling updates.

## Run

```powershell
uv run python serial_csv_logger.py --port COM8 --baud 115200 --duration 10
```

Custom output path:

```powershell
uv run python serial_csv_logger.py --port COM8 --baud 115200 --duration 10 --output logs/run1.csv
```

Validation + recovery example:

```powershell
uv run python serial_csv_logger.py --port COM8 --baud 115200 --duration 10 --on-error restart --inject-header
```

## Error handling modes

- drop: malformed rows are skipped (dataset is repaired by removal)
- restart: malformed row detected -> clear file, restart duration counter, reacquire from that point
- stop: abort immediately when malformed row is detected

Validation checks:

- column count
- timestamp parse and strictly increasing order
- pressure/target columns parse as float
- valve columns parse as 0 or 1
- metadata columns (experiment/profile/anomaly/counter) parse as integer

Note:

- The logger reads the header row (`t_ms,...`) and validates rows according to column names.
- If firmware telemetry columns are extended, the logger follows the new header automatically.

Anomaly flag bits:

- bit0: safety override (pressure exceeded safety max and forced exhaust was applied)
- bit1: invalid sensor value detected (NaN/Inf)

## Troubleshooting

If you see `module 'serial' has no attribute 'Serial'`, the wrong package (`serial`) is installed.
Use:

```powershell
uv remove serial
uv add pyserial
uv sync
```
