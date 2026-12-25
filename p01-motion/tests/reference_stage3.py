#!/usr/bin/env python3
"""Independent floating-point reference check for the p01-motion core.

This oracle assumes exact scheduled ticks and does not model injected callback
dispatch latency or modeled pin-write delay, so it remains zero-latency only.
Latency, debounce, and polarity expectations live in tests/test_latency_limit.c
and the latency runs in the regression tests.
"""

import math
import os
import random
import subprocess
import sys
from dataclasses import dataclass

SPEEDS = [100, 250, 500, 1000, 2000, 4000]
ACCELS = [100, 1000, 10000, 100000]
CUM_SPEEDS = [100, 1000, 2000, 4000]
CUM_ACCELS = [100, 1000, 100000]
CUM_LENGTHS = [1, 100, 10000, 1000000]
SEED = 0x5EED1234


@dataclass
class Move:
    mode: str
    speed: int
    accel: int
    dist: int
    group: str


def make_interval_moves(rng):
    moves = []
    for speed in SPEEDS:
        for accel in ACCELS:
            n_acc_cap = (speed * speed) // (2 * accel)
            crit = 2 * n_acc_cap
            for i in range(20):
                if crit == 0:
                    dist = rng.randint(1, 2000)
                elif crit <= 4000:
                    if i % 2 == 0:
                        dist = rng.randint(1, max(1, crit))
                    else:
                        upper = min(8000, max(crit + 1, crit * 2 + 200))
                        dist = rng.randint(crit + 1, upper)
                else:
                    if i < 16:
                        dist = rng.randint(1, 4000)
                    elif crit + 1000 <= 20000:
                        dist = rng.randint(crit + 1, crit + 1000)
                    else:
                        dist = rng.randint(1, 4000)
                moves.append(Move("F", speed, accel, dist, "interval"))
    return moves


def make_cumulative_moves():
    moves = []
    for speed in CUM_SPEEDS:
        for accel in CUM_ACCELS:
            for dist in CUM_LENGTHS:
                moves.append(Move("L", speed, accel, dist, "cumulative"))
    return moves


def reference_profile(dist, vmax, accel):
    """Return T(n) in seconds using the floating-point spec formulas."""
    n_acc_cap = (vmax * vmax) // (2 * accel)
    n_dec_cap = n_acc_cap
    t_acc = vmax / accel
    s_acc = (vmax * vmax) / (2.0 * accel)

    if dist <= n_acc_cap + n_dec_cap:
        n_acc = dist // 2
        n_dec = dist - n_acc
        t_total = 2.0 * math.sqrt(dist / accel)
    else:
        n_acc = n_acc_cap
        n_dec = n_dec_cap
        t_total = dist / vmax + vmax / accel

    def time_at(n):
        if n == 0:
            return 0.0
        if n <= n_acc:
            return math.sqrt((2.0 * n) / accel)
        if n > dist - n_dec:
            return t_total - math.sqrt((2.0 * (dist - n)) / accel)
        return t_acc + (n - s_acc) / vmax

    return time_at


def parse_runner_output(text, move_count):
    full = {}
    last = {}
    counts = {}
    current_id = None
    current_times = None
    done = False

    for line in text.splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "M":
            current_id = int(parts[1])
            current_times = []
        elif parts[0] == "T":
            if current_times is None:
                raise RuntimeError("T line without M header")
            current_times.append(int(parts[1]))
        elif parts[0] == "E":
            mid = int(parts[1])
            counts[mid] = int(parts[2])
            last[mid] = int(parts[3])
            if current_id == mid:
                full[mid] = current_times
                current_id = None
                current_times = None
        elif parts[0] == "DONE":
            done = True

    if not done or len(last) != move_count:
        raise RuntimeError(
            f"runner output incomplete: done={done} results={len(last)}/{move_count}"
        )
    return full, last, counts


def main():
    rng = random.Random(SEED)
    moves = make_interval_moves(rng) + make_cumulative_moves()
    runner = os.environ.get("STAGE3_RUNNER", "build/stage3_runner.exe")
    if not os.path.exists(runner):
        print(f"runner not found: {runner}", file=sys.stderr)
        return 2

    lines = [f"{m.mode} {m.speed} {m.accel} {m.dist}" for m in moves]
    proc = subprocess.run(
        [runner],
        input="\n".join(lines) + "\n",
        text=True,
        capture_output=True,
        check=False,
    )
    if proc.returncode != 0:
        print(proc.stderr, file=sys.stderr, end="")
        print(f"runner failed with exit code {proc.returncode}", file=sys.stderr)
        return 2

    full, last, counts = parse_runner_output(proc.stdout, len(moves))

    stats = {}
    for speed in SPEEDS:
        stats[speed] = {
            "moves": 0,
            "intervals": 0,
            "worst_abs": 0.0,
            "worst_rel": 0.0,
            "worst_cum": 0.0,
        }
    overall = {
        "moves": 0,
        "intervals": 0,
        "worst_abs": 0.0,
        "worst_rel": 0.0,
        "worst_cum": 0.0,
    }
    errors = []

    for move_id, move in enumerate(moves, start=1):
        ref = reference_profile(move.dist, move.speed, move.accel)
        speed_stat = stats[move.speed]
        speed_stat["moves"] += 1
        overall["moves"] += 1

        if counts.get(move_id) != move.dist:
            errors.append(
                f"move {move_id}: emitted {counts.get(move_id)} rises, "
                f"expected {move.dist}"
            )

        if move.group == "interval":
            actual_times = full.get(move_id)
            if actual_times is None:
                errors.append(f"move {move_id}: missing full edge output")
                continue

            prev_actual = 0
            interval_count = min(len(actual_times), move.dist)
            for k in range(1, interval_count + 1):
                actual_time = actual_times[k - 1]
                actual_interval = actual_time - prev_actual
                prev_actual = actual_time
                ideal_interval = (ref(k) - ref(k - 1)) * 1e6
                abs_err = abs(actual_interval - ideal_interval)
                rel_err = (abs_err / ideal_interval) * 100.0

                speed_stat["intervals"] += 1
                overall["intervals"] += 1
                if abs_err > speed_stat["worst_abs"]:
                    speed_stat["worst_abs"] = abs_err
                if abs_err > overall["worst_abs"]:
                    overall["worst_abs"] = abs_err
                if rel_err > speed_stat["worst_rel"]:
                    speed_stat["worst_rel"] = rel_err
                if rel_err > overall["worst_rel"]:
                    overall["worst_rel"] = rel_err

            actual_last = actual_times[-1] if actual_times else 0
        else:
            actual_last = last.get(move_id, 0)

        ideal_last = ref(move.dist) * 1e6
        cum_err = abs(actual_last - ideal_last)
        if cum_err > speed_stat["worst_cum"]:
            speed_stat["worst_cum"] = cum_err
        if cum_err > overall["worst_cum"]:
            overall["worst_cum"] = cum_err

    print("speed   moves  intervals  worst_interval_abs_us  "
          "worst_interval_rel_pct  worst_cumulative_us")
    for speed in SPEEDS:
        st = stats[speed]
        print(
            f"{speed:5d} {st['moves']:7d} {st['intervals']:10d} "
            f"{st['worst_abs']:22.9f} {st['worst_rel']:23.9f} "
            f"{st['worst_cum']:20.9f}"
        )
    print(
        f"overall {overall['moves']:5d} {overall['intervals']:10d} "
        f"{overall['worst_abs']:22.9f} {overall['worst_rel']:23.9f} "
        f"{overall['worst_cum']:20.9f}"
    )

    for message in errors[:20]:
        print(f"ERROR: {message}")
    if len(errors) > 20:
        print(f"ERROR: {len(errors) - 20} more errors")

    passed = (
        not errors
        and overall["worst_abs"] <= 1.01
        and overall["worst_rel"] < 1.0
        and overall["worst_cum"] <= 1.0
    )
    print(f"stage3 status={'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
