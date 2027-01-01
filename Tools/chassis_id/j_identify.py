#!/usr/bin/env python3
"""Estimate chassis yaw inertia from short open-loop torque pulses.

Expected CSV columns (names can be changed on the command line):
    time_s, torque_nm, omega_rad_s

For each detected pulse:
    J = integral(torque * dt) / delta(omega)

Only the Python standard library is used so the script can run on a bare
Python installation.

Example:
    python Tools/chassis_id/j_identify.py log.csv
    python Tools/chassis_id/j_identify.py log.csv --time-unit ms
    python Tools/chassis_id/j_identify.py --selftest
"""

from __future__ import annotations

import argparse
import csv
import math
import random
import statistics
import sys
from dataclasses import dataclass


@dataclass(frozen=True)
class PulseResult:
    index: int
    start_s: float
    end_s: float
    impulse_nms: float
    delta_omega_rad_s: float
    inertia_kg_m2: float


@dataclass(frozen=True)
class Params:
    threshold_frac: float = 0.10
    min_pulse_ms: float = 10.0
    pre_ms: float = 20.0
    post_ms: float = 20.0
    min_domega: float = 0.05


def _resolve_column(spec: str, header: list[str]) -> int:
    """Resolve a header name (case-insensitive) or a 0-based column index."""
    # Prefer an exact name match, then a case-insensitive name match.
    for i, name in enumerate(header):
        if name == spec:
            return i
    lowered = spec.lower()
    for i, name in enumerate(header):
        if name.lower() == lowered:
            return i

    # Otherwise treat the value as a 0-based data column index.
    try:
        index = int(spec)
    except ValueError:
        raise ValueError(
            f"column {spec!r} was not found in the CSV header: {header}"
        ) from None
    if 0 <= index < len(header):
        return index
    raise ValueError(
        f"column index {index} is out of range for a CSV with {len(header)} columns"
    )


def _linear_fit(xs: list[float], ys: list[float]):
    """Ordinary least-squares line y = slope*x + intercept, or None."""
    n = len(xs)
    if n < 2:
        return None
    mean_x = sum(xs) / n
    mean_y = sum(ys) / n
    denominator = sum((x - mean_x) ** 2 for x in xs)
    if denominator <= 0.0:
        return None
    slope = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / denominator
    return slope, mean_y - slope * mean_x


def _fit_at(xs: list[float], ys: list[float], at: float):
    fit = _linear_fit(xs, ys)
    if fit is None:
        return None
    slope, intercept = fit
    return slope * at + intercept


def analyze(
    times: list[float],
    torque: list[float],
    omega: list[float],
    params: Params = Params(),
) -> tuple[list[PulseResult], list[str], float]:
    """Return accepted pulse results, rejection reasons and the torque baseline."""
    n = len(times)
    if n < 3 or len(torque) != n or len(omega) != n:
        raise ValueError("not enough valid samples (need at least 3 matching rows)")

    # Median of all samples is robust as long as pulses occupy less than half
    # of the recording. Refine it using only samples below the pulse threshold.
    seed_baseline = statistics.median(torque)
    seed_residual = [value - seed_baseline for value in torque]
    seed_peak = max(abs(value) for value in seed_residual)
    if seed_peak <= 0.0:
        raise ValueError("torque signal is constant; cannot estimate a pulse")
    quiet = [
        value
        for value, residual in zip(torque, seed_residual)
        if abs(residual) <= params.threshold_frac * seed_peak
    ]
    if not quiet:
        raise ValueError(
            "cannot estimate the torque baseline: no samples below the pulse threshold"
        )
    baseline = statistics.median(quiet)
    residual = [value - baseline for value in torque]
    peak = max(abs(value) for value in residual)
    if peak <= 0.0:
        raise ValueError("torque is constant after baseline removal")
    threshold = params.threshold_frac * peak

    # Find contiguous runs above the threshold.
    events: list[tuple[int, int]] = []
    i = 0
    while i < n:
        if abs(residual[i]) > threshold:
            j = i
            while j + 1 < n and abs(residual[j + 1]) > threshold:
                j += 1
            events.append((i, j))
            i = j + 1
        else:
            i += 1
    if not events:
        raise ValueError(
            f"no pulse found above {params.threshold_frac:.3g} * peak torque"
        )

    min_duration_s = params.min_pulse_ms * 1.0e-3
    pre_s = params.pre_ms * 1.0e-3
    post_s = params.post_ms * 1.0e-3
    results: list[PulseResult] = []
    rejected: list[str] = []

    for pulse_index, (first, last) in enumerate(events, start=1):
        if times[last] - times[first] < min_duration_s:
            rejected.append(
                f"pulse {pulse_index}: shorter than --min-pulse-ms"
            )
            continue

        # Integrate from the sample just before the pulse to the sample just
        # after it. This includes both event edges and avoids dropping half a
        # sample interval at a rising/falling edge.
        i0 = first - 1
        i1 = last + 1
        if i0 < 0 or i1 >= n:
            rejected.append(
                f"pulse {pulse_index}: touches the start/end of the recording"
            )
            continue
        t0 = times[i0]
        t1 = times[i1]

        # Estimate omega at the integration boundaries by extrapolating a
        # line fitted to the quiet samples before/after the pulse.
        pre_t: list[float] = []
        pre_w: list[float] = []
        k = i0 - 1
        while k >= 0 and times[k] >= t0 - pre_s:
            pre_t.append(times[k])
            pre_w.append(omega[k])
            k -= 1
        pre_t.reverse()
        pre_w.reverse()

        post_t: list[float] = []
        post_w: list[float] = []
        k = i1 + 1
        while k < n and times[k] <= t1 + post_s:
            post_t.append(times[k])
            post_w.append(omega[k])
            k += 1

        if len(pre_t) < 2 or len(post_t) < 2:
            rejected.append(
                f"pulse {pulse_index}: not enough samples in --pre-ms/--post-ms windows"
            )
            continue
        omega_start = _fit_at(pre_t, pre_w, t0)
        omega_end = _fit_at(post_t, post_w, t1)
        if omega_start is None or omega_end is None:
            rejected.append(f"pulse {pulse_index}: omega fit failed")
            continue

        # Trapezoidal integral of the baseline-removed torque.
        impulse = 0.0
        for k in range(i0, i1):
            impulse += 0.5 * (residual[k] + residual[k + 1]) * (
                times[k + 1] - times[k]
            )

        delta_omega = omega_end - omega_start
        if abs(delta_omega) < params.min_domega:
            rejected.append(
                f"pulse {pulse_index}: |delta omega| = {delta_omega:.4g} rad/s "
                f"is below --min-domega"
            )
            continue
        if impulse * delta_omega <= 0.0:
            rejected.append(
                f"pulse {pulse_index}: torque impulse and delta omega have opposite signs"
            )
            continue
        inertia = impulse / delta_omega
        if not math.isfinite(inertia) or inertia <= 0.0:
            rejected.append(f"pulse {pulse_index}: non-positive inertia")
            continue

        results.append(
            PulseResult(
                index=len(results) + 1,
                start_s=t0,
                end_s=t1,
                impulse_nms=impulse,
                delta_omega_rad_s=delta_omega,
                inertia_kg_m2=inertia,
            )
        )

    return results, rejected, baseline


def _load_csv(
    path: str,
    time_col: str,
    torque_col: str,
    omega_col: str,
    time_unit: str,
) -> tuple[list[float], list[float], list[float], int]:
    with open(path, newline="", encoding="utf-8-sig") as handle:
        reader = csv.reader(handle)
        try:
            raw_header = next(reader)
        except StopIteration:
            raise ValueError("CSV file is empty") from None
        header = [cell.strip() for cell in raw_header]
        if not header:
            raise ValueError("CSV file has no header row")
        time_index = _resolve_column(time_col, header)
        torque_index = _resolve_column(torque_col, header)
        omega_index = _resolve_column(omega_col, header)

        times: list[float] = []
        torque: list[float] = []
        omega: list[float] = []
        skipped = 0
        for row in reader:
            if not row or all(not cell.strip() for cell in row):
                continue
            try:
                t = float(row[time_index].strip())
                mz = float(row[torque_index].strip())
                wz = float(row[omega_index].strip())
            except (IndexError, ValueError):
                skipped += 1
                continue
            if not (math.isfinite(t) and math.isfinite(mz) and math.isfinite(wz)):
                skipped += 1
                continue
            times.append(t * (1.0e-3 if time_unit == "ms" else 1.0))
            torque.append(mz)
            omega.append(wz)

    if len(times) < 3:
        raise ValueError(
            "need at least 3 valid data rows after the header "
            f"({skipped} invalid row(s) were skipped)"
        )
    for index in range(1, len(times)):
        if times[index] <= times[index - 1]:
            raise ValueError(
                f"time must be strictly increasing (sample {index + 1}: "
                f"{times[index]} <= {times[index - 1]})"
            )
    return times, torque, omega, skipped


def _print_results(
    results: list[PulseResult],
    rejected: list[str],
    baseline: float,
    skipped_rows: int,
) -> None:
    print(f"torque baseline: {baseline:.6g} N*m")
    if skipped_rows:
        print(f"invalid rows skipped: {skipped_rows}")
    if rejected:
        print(f"pulses rejected: {len(rejected)}")
        for reason in rejected:
            print(f"  - {reason}")
    if not results:
        return

    print("")
    print(
        f"{'#':>3} {'start_s':>10} {'end_s':>10} {'impulse_Nms':>14} "
        f"{'domega_rad_s':>14} {'J_kg_m2':>10}"
    )
    for result in results:
        print(
            f"{result.index:>3d} {result.start_s:>10.4f} {result.end_s:>10.4f} "
            f"{result.impulse_nms:>14.5f} {result.delta_omega_rad_s:>14.6f} "
            f"{result.inertia_kg_m2:>10.4f}"
        )

    values = [result.inertia_kg_m2 for result in results]
    median = statistics.median(values)
    mean = statistics.fmean(values)
    spread = statistics.stdev(values) if len(values) > 1 else 0.0
    print("")
    print(
        f"J estimate over {len(values)} pulse(s): median={median:.4f} "
        f"mean={mean:.4f} stdev={spread:.4f} kg*m^2"
    )


def _simulate_pulse_train(
    j_true: float,
    damping: float,
    torque_noise: float,
    omega_noise: float,
) -> tuple[list[float], list[float], list[float]]:
    """Synthetic 500 Hz pulse response with known inertia (for --selftest)."""
    dt = 0.002
    n = int(2.6 / dt) + 1
    times = [i * dt for i in range(n)]

    # (start_s, duration_s, torque_nm)
    pulses = [
        (0.5, 0.06, 3.0),
        (1.0, 0.06, -3.0),
        (1.5, 0.06, 4.0),
        (2.0, 0.06, -4.0),
    ]
    clean_torque = [0.0] * n
    for start, duration, amplitude in pulses:
        for i, t in enumerate(times):
            if start <= t < start + duration:
                clean_torque[i] = amplitude

    omega = [0.0] * n
    w = 0.0
    for i in range(n):
        omega[i] = w
        torque = clean_torque[i]
        if damping > 0.0:
            steady = torque / damping
            w = steady + (w - steady) * math.exp(-damping * dt / j_true)
        else:
            w += torque * dt / j_true

    rng = random.Random(12345)
    measured_torque = [
        value + 0.2 + rng.gauss(0.0, torque_noise) for value in clean_torque
    ]
    measured_omega = [value + 0.1 + rng.gauss(0.0, omega_noise) for value in omega]
    return times, measured_torque, measured_omega


def _run_selftest(params: Params) -> bool:
    expected_j = 2.5
    cases = [
        ("ideal", 0.0, 0.0, 0.0, 0.01),
        ("noisy/damped", 0.05, 0.005, 0.002, 0.05),
    ]
    all_ok = True
    for name, damping, torque_noise, omega_noise, tolerance in cases:
        times, torque, omega = _simulate_pulse_train(
            expected_j, damping, torque_noise, omega_noise
        )
        results, rejected, baseline = analyze(times, torque, omega, params)
        print(f"--- selftest: {name} ---")
        _print_results(results, rejected, baseline, 0)
        if len(results) != 4:
            print(f"FAIL: expected 4 pulses, got {len(results)}")
            all_ok = False
            continue
        values = [result.inertia_kg_m2 for result in results]
        median = statistics.median(values)
        error = abs(median - expected_j) / expected_j
        print(
            f"expected J={expected_j:.4f} kg*m^2, median error={error * 100:.2f}% "
            f"(limit {tolerance * 100:.0f}%)"
        )
        if error > tolerance:
            print("FAIL: median error above tolerance")
            all_ok = False
    print("selftest result:", "PASS" if all_ok else "FAIL")
    return all_ok


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Estimate chassis yaw inertia from short yaw-torque pulses "
            "(uses only the Python standard library)."
        ),
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("csv_path", nargs="?", help="CSV file with time/torque/omega columns")
    parser.add_argument(
        "--selftest",
        action="store_true",
        help="run a synthetic known-inertia check and exit",
    )
    parser.add_argument(
        "--time-col", default="time_s", help="time column name or 0-based index"
    )
    parser.add_argument(
        "--torque-col", default="torque_nm", help="yaw torque column name or 0-based index"
    )
    parser.add_argument(
        "--omega-col", default="omega_rad_s", help="yaw rate column name or 0-based index"
    )
    parser.add_argument(
        "--time-unit", choices=("s", "ms"), default="s", help="unit of the time column"
    )
    parser.add_argument(
        "--threshold-frac",
        type=float,
        default=Params.threshold_frac,
        help="pulse detection threshold as a fraction of peak |torque|",
    )
    parser.add_argument(
        "--min-pulse-ms",
        type=float,
        default=Params.min_pulse_ms,
        help="reject pulses shorter than this",
    )
    parser.add_argument(
        "--pre-ms",
        type=float,
        default=Params.pre_ms,
        help="omega fit window before each pulse",
    )
    parser.add_argument(
        "--post-ms",
        type=float,
        default=Params.post_ms,
        help="omega fit window after each pulse",
    )
    parser.add_argument(
        "--min-domega",
        type=float,
        default=Params.min_domega,
        help="ignore pulses whose |delta omega| is below this (rad/s)",
    )
    return parser


def _params_from_args(args: argparse.Namespace) -> Params:
    if not 0.0 < args.threshold_frac < 1.0:
        raise ValueError("--threshold-frac must be in (0, 1)")
    if args.min_pulse_ms <= 0.0:
        raise ValueError("--min-pulse-ms must be positive")
    if args.pre_ms <= 0.0 or args.post_ms <= 0.0:
        raise ValueError("--pre-ms and --post-ms must be positive")
    if args.min_domega < 0.0:
        raise ValueError("--min-domega must be non-negative")
    return Params(
        threshold_frac=args.threshold_frac,
        min_pulse_ms=args.min_pulse_ms,
        pre_ms=args.pre_ms,
        post_ms=args.post_ms,
        min_domega=args.min_domega,
    )


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    try:
        params = _params_from_args(args)
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    if args.selftest:
        if args.csv_path:
            print("error: do not pass a CSV path together with --selftest", file=sys.stderr)
            return 2
        return 0 if _run_selftest(params) else 1

    if not args.csv_path:
        print("error: provide a CSV path, or use --selftest", file=sys.stderr)
        return 2

    try:
        times, torque, omega, skipped = _load_csv(
            args.csv_path,
            args.time_col,
            args.torque_col,
            args.omega_col,
            args.time_unit,
        )
        results, rejected, baseline = analyze(times, torque, omega, params)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    print(f"CSV: {args.csv_path}")
    _print_results(results, rejected, baseline, skipped)
    if not results:
        print("error: no accepted pulse; nothing to report", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
