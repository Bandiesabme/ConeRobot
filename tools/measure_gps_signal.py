#!/usr/bin/env python3
"""
==============================================================================
GPS Signal & Satellite Count Measurement Tool (5-Minute A/B Test)
==============================================================================
Subscribes to `/gps/status` (and `/fix`) from `lc29h_gps_node` for a fixed
duration (default: 300 seconds = 5 minutes) and computes Mean, Min, and Max for:
  - Number of Satellites (Sats)
  - GNSS Signal Strength (C/N0 average in dB-Hz, plus Top-16 C/N0 & >=35 dB-Hz count)
  - HDOP & RTK Fix Mode Breakdown (RTK FIX / RTK FLOAT / 3D FIX / NO FIX)

Designed for comparing robot configurations (e.g., Cone ON vs Cone OFF).

Usage:
    python3 tools/measure_gps_signal.py
    python3 tools/measure_gps_signal.py --label cone_on
    python3 tools/measure_gps_signal.py --label cone_off --duration 300
==============================================================================
"""

import argparse
import csv
import datetime
import os
import re
import sys
import time
from collections import Counter
from typing import Dict, List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


RE_FIX = re.compile(r'Fix:\s*([^|]+)')
RE_SATS = re.compile(r'Sats:\s*(\d+)')
RE_HDOP = re.compile(r'HDOP:\s*([0-9]+(?:\.[0-9]+)?)')
RE_CN0_AVG = re.compile(r'C/N0:\s*avg\s+([0-9]+(?:\.[0-9]+)?)\s*dB-Hz')
RE_STRONG = re.compile(r'(\d+)/(\d+)\s+sats\s+>=35')
RE_TOP_AVG = re.compile(r'top\d+\s+([0-9]+(?:\.[0-9]+)?)')


def parse_gps_status(text: str) -> Dict[str, Optional[float]]:
    """Parses satellite count, C/N0 signal (dB-Hz), HDOP, and fix label from /gps/status."""
    fix_m = RE_FIX.search(text)
    sats_m = RE_SATS.search(text)
    hdop_m = RE_HDOP.search(text)
    cn0_m = RE_CN0_AVG.search(text)
    strong_m = RE_STRONG.search(text)
    top_m = RE_TOP_AVG.search(text)

    return {
        "fix_mode": fix_m.group(1).strip() if fix_m else "UNKNOWN",
        "sats": int(sats_m.group(1)) if sats_m else None,
        "hdop": float(hdop_m.group(1)) if hdop_m else None,
        "signal_dbhz": float(cn0_m.group(1)) if cn0_m else None,
        "strong_sats": int(strong_m.group(1)) if strong_m else None,
        "tracked_sats": int(strong_m.group(2)) if strong_m else None,
        "top16_dbhz": float(top_m.group(1)) if top_m else None,
    }


def _stats(values: List[float]) -> Optional[Dict[str, float]]:
    if not values:
        return None
    return {
        "mean": sum(values) / len(values),
        "min": min(values),
        "max": max(values),
        "count": len(values),
    }


class GPSSignalMeasurer(Node):
    """Collects 1 Hz /gps/status telemetry for a fixed duration and prints summary stats."""

    def __init__(self, duration_sec: float, label: str, csv_path: Optional[str]) -> None:
        super().__init__('gps_signal_measurer')
        self.duration_sec = float(duration_sec)
        self.label = label.strip()
        self.csv_path = csv_path

        self.start_time: Optional[float] = None
        self.is_finished = False
        self.total_samples = 0

        self.sats_samples: List[int] = []
        self.signal_samples: List[float] = []
        self.top16_samples: List[float] = []
        self.strong_samples: List[int] = []
        self.tracked_samples: List[int] = []
        self.hdop_samples: List[float] = []
        self.fix_counts: Counter = Counter()

        self.csv_file = None
        self.csv_writer = None
        if self.csv_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.csv_path)), exist_ok=True)
            self.csv_file = open(self.csv_path, mode='w', newline='', encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                'Timestamp_ISO',
                'Elapsed_Sec',
                'Label',
                'Fix_Mode',
                'Sats_Used',
                'Tracked_Sats',
                'Strong_Sats_35dBHz',
                'Signal_Avg_dBHz',
                'Signal_Top16_dBHz',
                'HDOP',
            ])
            self.csv_file.flush()

        self.sub = self.create_subscription(String, '/gps/status', self._status_cb, 10)
        self.timer = self.create_timer(0.25, self._check_timer)

        print("\n" + "=" * 72)
        title_suffix = f" [{self.label}]" if self.label else ""
        print(f"  🛰️  CONE ROBOT — GPS SIGNAL & SATELLITE BENCHMARK{title_suffix}")
        print("=" * 72)
        mins = self.duration_sec / 60.0
        print(f"  Duration : {self.duration_sec:.0f}s ({mins:.1f} min) | Topic: /gps/status")
        if self.csv_path:
            print(f"  CSV Log  : {self.csv_path}")
        print("  Waiting for first /gps/status message (Ctrl+C to stop early)...\n")

    def _status_cb(self, msg: String) -> None:
        if self.is_finished:
            return

        now = time.monotonic()
        if self.start_time is None:
            self.start_time = now

        elapsed = now - self.start_time
        parsed = parse_gps_status(msg.data)
        self.total_samples += 1

        fix_mode = str(parsed["fix_mode"])
        self.fix_counts[fix_mode] += 1

        if parsed["sats"] is not None:
            self.sats_samples.append(int(parsed["sats"]))
        if parsed["signal_dbhz"] is not None:
            self.signal_samples.append(float(parsed["signal_dbhz"]))
        if parsed["top16_dbhz"] is not None:
            self.top16_samples.append(float(parsed["top16_dbhz"]))
        if parsed["strong_sats"] is not None:
            self.strong_samples.append(int(parsed["strong_sats"]))
        if parsed["tracked_sats"] is not None:
            self.tracked_samples.append(int(parsed["tracked_sats"]))
        if parsed["hdop"] is not None and parsed["hdop"] < 99.0:
            self.hdop_samples.append(float(parsed["hdop"]))

        if self.csv_writer:
            self.csv_writer.writerow([
                datetime.datetime.now().isoformat(timespec='seconds'),
                f"{elapsed:.2f}",
                self.label,
                fix_mode,
                parsed["sats"] if parsed["sats"] is not None else '',
                parsed["tracked_sats"] if parsed["tracked_sats"] is not None else '',
                parsed["strong_sats"] if parsed["strong_sats"] is not None else '',
                f"{parsed['signal_dbhz']:.1f}" if parsed["signal_dbhz"] is not None else '',
                f"{parsed['top16_dbhz']:.1f}" if parsed["top16_dbhz"] is not None else '',
                f"{parsed['hdop']:.2f}" if parsed["hdop"] is not None else '',
            ])
            self.csv_file.flush()

        sats_str = f"{parsed['sats']:2d}" if parsed["sats"] is not None else "--"
        sig_str = f"{parsed['signal_dbhz']:4.1f} dB-Hz" if parsed["signal_dbhz"] is not None else "  -- dB-Hz"
        el_m, el_s = divmod(int(elapsed), 60)
        tot_m, tot_s = divmod(int(self.duration_sec), 60)
        pct = min(100.0, (elapsed / max(1.0, self.duration_sec)) * 100.0)

        sys.stdout.write(
            f"\r  [{el_m:02d}:{el_s:02d} / {tot_m:02d}:{tot_s:02d}] ({pct:5.1f}%) "
            f"| Fix: {fix_mode:<12} | Sats: {sats_str} | Signal: {sig_str}   "
        )
        sys.stdout.flush()

        if elapsed >= self.duration_sec:
            self._finish()

    def _check_timer(self) -> None:
        if self.is_finished or self.start_time is None:
            return
        if (time.monotonic() - self.start_time) >= self.duration_sec:
            self._finish()

    def _finish(self) -> None:
        if self.is_finished:
            return
        self.is_finished = True
        print("\n")
        self.print_summary()
        rclpy.try_shutdown()

    def print_summary(self) -> None:
        elapsed = (time.monotonic() - self.start_time) if self.start_time is not None else 0.0
        sats_st = _stats([float(x) for x in self.sats_samples])
        sig_st = _stats(self.signal_samples)
        top_st = _stats(self.top16_samples)
        strong_st = _stats([float(x) for x in self.strong_samples])
        tracked_st = _stats([float(x) for x in self.tracked_samples])
        hdop_st = _stats(self.hdop_samples)

        print("=" * 72)
        label_str = f" | Label: {self.label}" if self.label else ""
        print(f"  📊 GPS SIGNAL BENCHMARK RESULTS ({elapsed:.1f}s, {self.total_samples} samples{label_str})")
        print("=" * 72)

        if self.total_samples == 0:
            print("  ❌ No /gps/status messages received!")
            print("     Make sure lc29h_gps_node (or robot.launch.py) is running.")
            print("=" * 72 + "\n")
            return

        print(f"  {'Metric':<34} | {'Mean':>9} | {'Min':>9} | {'Max':>9}")
        print("-" * 72)

        if sats_st:
            print(
                f"  {'Satellites (Used / Active)':<34} | "
                f"{sats_st['mean']:9.2f} | {sats_st['min']:9.0f} | {sats_st['max']:9.0f}"
            )
        if tracked_st:
            print(
                f"  {'Satellites (Total Tracked)':<34} | "
                f"{tracked_st['mean']:9.2f} | {tracked_st['min']:9.0f} | {tracked_st['max']:9.0f}"
            )
        if strong_st:
            print(
                f"  {'Strong Satellites (>=35 dB-Hz)':<34} | "
                f"{strong_st['mean']:9.2f} | {strong_st['min']:9.0f} | {strong_st['max']:9.0f}"
            )
        if sig_st:
            print(
                f"  {'GNSS Signal Avg (dB-Hz)':<34} | "
                f"{sig_st['mean']:9.2f} | {sig_st['min']:9.2f} | {sig_st['max']:9.2f}"
            )
        else:
            print(f"  {'GNSS Signal Avg (dB-Hz)':<34} | {'N/A':>9} | {'N/A':>9} | {'N/A':>9}")
        if top_st:
            print(
                f"  {'GNSS Signal Top-16 (dB-Hz)':<34} | "
                f"{top_st['mean']:9.2f} | {top_st['min']:9.2f} | {top_st['max']:9.2f}"
            )
        if hdop_st:
            print(
                f"  {'HDOP (Lower is better)':<34} | "
                f"{hdop_st['mean']:9.2f} | {hdop_st['min']:9.2f} | {hdop_st['max']:9.2f}"
            )

        print("-" * 72)
        print("  Fix Quality Breakdown:")
        for mode, cnt in self.fix_counts.most_common():
            pct = (cnt / self.total_samples) * 100.0
            print(f"    • {mode:<18}: {pct:5.1f}% ({cnt}/{self.total_samples})")
        print("=" * 72 + "\n")

    def destroy_node(self) -> None:
        if self.csv_file is not None:
            try:
                self.csv_file.close()
            except Exception:
                pass
            self.csv_file = None
        super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Measure GNSS satellite count and C/N0 signal (Mean/Min/Max) over a fixed duration."
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=300.0,
        help="Measurement duration in seconds (default: 300 = 5 minutes).",
    )
    parser.add_argument(
        '--label',
        type=str,
        default='',
        help="Optional run label (e.g. 'cone_on' or 'cone_off') shown in summary & CSV filename.",
    )
    parser.add_argument(
        '--no-csv',
        action='store_true',
        help="Disable saving the per-second CSV log in tools/logs/.",
    )
    args, _ = parser.parse_known_args()

    csv_path = None
    if not args.no_csv:
        ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        safe_label = re.sub(r'[^a-zA-Z0-9_-]+', '_', args.label.strip()).strip('_')
        suffix = f"_{safe_label}" if safe_label else ""
        log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
        csv_path = os.path.join(log_dir, f"gps_signal_{ts}{suffix}.csv")

    rclpy.init()
    node = GPSSignalMeasurer(duration_sec=args.duration, label=args.label, csv_path=csv_path)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if not node.is_finished:
            print("\n\n⏹️ Measurement stopped early. Computing summary for collected samples...\n")
            node.print_summary()
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
