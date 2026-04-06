#!/usr/bin/env python3
"""One-way serial CSV logger for Arduino telemetry.

This script only reads from the serial port and writes raw CSV lines to a file.
No commands are sent back to the device.

使い方：

初回セットアップ（toolsディレクトリ内）
    uv init
    uv add pyserial
    uv sync

例: COM5を20秒ロギング
    uv run python serial_csv_logger.py --port COM5 --baud 115200 --duration 20
保存先を指定したい場合
    uv run python serial_csv_logger.py --port COM5 --baud 115200 --duration 20 --output logs/run1.csv

"""


from __future__ import annotations

import argparse
import datetime as dt
from pathlib import Path
import sys
import time
from typing import Optional

try:
    from serial import Serial, SerialException
except Exception as exc:
    print(
        "Failed to import pyserial. Run 'uv add pyserial' and ensure package 'serial' is not installed.",
        file=sys.stderr,
    )
    raise SystemExit(3) from exc


DEFAULT_HEADER = [
    "t_ms",
    "p0",
    "p1",
    "p2",
    "p3",
    "pt0",
    "pt1",
    "pt2",
    "pt3",
    "s0",
    "e0",
    "s1",
    "e1",
    "s2",
    "e2",
    "s3",
    "e3",
    "exp_id",
    "profile_id",
    "anomaly_flags",
    "safety_active",
    "safety_count",
]
DEFAULT_HEADER_LINE = ",".join(DEFAULT_HEADER)


def build_default_output_path() -> Path:
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    return Path("logs") / f"telemetry_{stamp}.csv"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Log Arduino CSV telemetry from serial port for a fixed duration."
    )
    parser.add_argument("--port", required=True, help="Serial port (example: COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument(
        "--duration",
        type=float,
        required=True,
        help="Logging duration in seconds (example: 20)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=build_default_output_path(),
        help="Output CSV path (default: logs/telemetry_YYYYMMDD_HHMMSS.csv)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=1.0,
        help="Serial read timeout in seconds (default: 1.0)",
    )
    parser.add_argument(
        "--on-error",
        choices=["drop", "restart", "stop"],
        default="drop",
        help=(
            "Error handling mode: drop=skip bad line, restart=clear output and restart duration, "
            "stop=abort on first bad line"
        ),
    )
    parser.add_argument(
        "--expected-columns",
        type=int,
        default=len(DEFAULT_HEADER),
        help=f"Expected CSV column count for data rows (default: {len(DEFAULT_HEADER)})",
    )
    parser.add_argument(
        "--inject-header",
        action="store_true",
        help="Write default CSV header if the device does not send a header line.",
    )
    parser.add_argument(
        "--timestamp-reset-gap-ms",
        type=int,
        default=5000,
        help=(
            "If timestamp goes backwards by at least this gap, treat as device reset and "
            "resync monotonic check (default: 5000ms)"
        ),
    )
    return parser.parse_args()


def is_header_line(line: str) -> bool:
    return line.startswith("t_ms,")


def validate_data_line(
    line: str,
    expected_columns: int,
    last_timestamp_ms: Optional[int],
    header_columns: Optional[list[str]],
) -> tuple[bool, str, Optional[int]]:
    cols = [c.strip() for c in line.split(",")]
    if len(cols) != expected_columns:
        return False, f"column_count={len(cols)} expected={expected_columns}", None

    try:
        timestamp = int(cols[0])
    except ValueError:
        return False, "timestamp_parse", None

    if last_timestamp_ms is not None and timestamp <= last_timestamp_ms:
        return False, f"timestamp_not_increasing prev={last_timestamp_ms} now={timestamp}", None

    # ヘッダがある場合は列名ベースで検証を切り替える。
    if header_columns is not None and len(header_columns) == expected_columns:
        for idx in range(1, expected_columns):
            name = header_columns[idx]
            value = cols[idx]
            if name.startswith("s") or name.startswith("e") or name.endswith("_active"):
                try:
                    iv = int(value)
                except ValueError:
                    return False, f"int_parse_col={idx}", None
                if iv not in (0, 1):
                    return False, f"binary_flag_col={idx} value={iv}", None
            elif name.startswith("p") or name.startswith("pt"):
                try:
                    float(value)
                except ValueError:
                    return False, f"float_parse_col={idx}", None
            else:
                # IDやカウンタ系は整数を期待する。
                try:
                    int(value)
                except ValueError:
                    return False, f"int_parse_col={idx}", None
    else:
        # ヘッダなし時は旧フォーマット互換。
        # 17列: 従来フォーマット
        # 22列以上: 先頭17列を従来規則、末尾は整数列として扱う。
        for idx in range(1, 9):
            try:
                float(cols[idx])
            except ValueError:
                return False, f"float_parse_col={idx}", None

        # 弁状態列（s/e）は0/1を期待。
        valve_end = min(expected_columns, 17)
        for idx in range(9, valve_end):
            try:
                v = int(cols[idx])
            except ValueError:
                return False, f"int_parse_col={idx}", None
            if v not in (0, 1):
                return False, f"binary_flag_col={idx} value={v}", None

        # 拡張メタデータ列は整数値として検証。
        for idx in range(17, expected_columns):
            try:
                int(cols[idx])
            except ValueError:
                return False, f"int_parse_col={idx}", None

    return True, "ok", timestamp


def main() -> int:
    args = parse_args()
    if args.duration <= 0:
        print("duration must be > 0", file=sys.stderr)
        return 2
    if args.expected_columns < 10:
        print("expected-columns must be >= 10", file=sys.stderr)
        return 2

    args.output.parent.mkdir(parents=True, exist_ok=True)

    line_count = 0
    dropped_count = 0
    error_count = 0
    restart_count = 0
    started_at = None
    last_timestamp_ms = None
    header_line = None
    header_columns = None
    header_written = False
    expected_columns = args.expected_columns

    print(f"Open serial: port={args.port}, baud={args.baud}")
    print("Mode: read-only logging (no TX)")
    print(
        f"Validation: expected_columns={args.expected_columns}, on_error={args.on_error}, "
        f"inject_header={args.inject_header}, timestamp_reset_gap_ms={args.timestamp_reset_gap_ms}"
    )

    try:
        with Serial(args.port, args.baud, timeout=args.timeout) as ser, args.output.open(
            "w", encoding="utf-8", newline=""
        ) as f:
            # Drop one potentially truncated line right after opening.
            ser.readline()

            while True:
                raw = ser.readline()
                if not raw:
                    if started_at is not None and (time.monotonic() - started_at) >= args.duration:
                        break
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if is_header_line(line):
                    header_line = line
                    header_columns = [c.strip() for c in header_line.split(",")]
                    expected_columns = len(header_columns)
                    if not header_written:
                        f.write(header_line + "\n")
                        header_written = True
                    # ヘッダ再送はArduino再起動の可能性があるため、時刻単調チェックをリセットする。
                    last_timestamp_ms = None
                    continue

                if args.inject_header and not header_written:
                    f.write(DEFAULT_HEADER_LINE + "\n")
                    header_written = True

                # Arduino再起動やポート再接続でmillis()が巻き戻る場合に自動再同期する。
                split_cols = [c.strip() for c in line.split(",")]
                ts_candidate = None
                if split_cols:
                    try:
                        ts_candidate = int(split_cols[0])
                    except ValueError:
                        ts_candidate = None
                if (
                    ts_candidate is not None
                    and last_timestamp_ms is not None
                    and ts_candidate < last_timestamp_ms
                    and (last_timestamp_ms - ts_candidate) >= args.timestamp_reset_gap_ms
                ):
                    print(
                        "[info] timestamp reset detected -> resync monotonic check "
                        f"prev={last_timestamp_ms} now={ts_candidate}",
                        file=sys.stderr,
                    )
                    last_timestamp_ms = None

                ok, reason, timestamp_ms = validate_data_line(
                    line,
                    expected_columns=expected_columns,
                    last_timestamp_ms=last_timestamp_ms,
                    header_columns=header_columns,
                )
                if not ok:
                    error_count += 1
                    if args.on_error == "drop":
                        dropped_count += 1
                        print(f"[warn] dropped malformed row: {reason}", file=sys.stderr)
                        continue
                    if args.on_error == "restart":
                        restart_count += 1
                        print(
                            f"[warn] malformed row -> restart capture window: {reason}",
                            file=sys.stderr,
                        )
                        f.seek(0)
                        f.truncate(0)
                        line_count = 0
                        dropped_count = 0
                        last_timestamp_ms = None
                        header_columns = None if header_line is None else [c.strip() for c in header_line.split(",")]
                        started_at = time.monotonic()
                        if header_line is not None:
                            f.write(header_line + "\n")
                            header_written = True
                        elif args.inject_header:
                            f.write(DEFAULT_HEADER_LINE + "\n")
                            header_written = True
                        else:
                            header_written = False
                        continue

                    print(f"[error] malformed row: {reason}", file=sys.stderr)
                    return 4

                if started_at is None:
                    started_at = time.monotonic()
                    print("Logging started")

                f.write(line + "\n")
                line_count += 1
                last_timestamp_ms = timestamp_ms

                if (time.monotonic() - started_at) >= args.duration:
                    break

    except SerialException as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("Interrupted by user", file=sys.stderr)
        return 130

    print(f"Saved: {args.output}")
    print(f"Lines(valid): {line_count}")
    print(f"Errors: {error_count}")
    print(f"Dropped: {dropped_count}")
    print(f"Restarts: {restart_count}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
