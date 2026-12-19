#!/usr/bin/env python3
"""Tests for sim_sender.c, checked with ../p02-serial-protocol/spec_decoder.py."""

import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SIM = os.path.join(ROOT, "sim_sender.exe")
DECODER = os.path.join(os.path.dirname(ROOT), "p02-serial-protocol", "spec_decoder.py")

FAILURES = 0

KNOWN_STATUSES = ("OK", "BAD_COBS", "BAD_LENGTH", "BAD_TYPE", "BAD_CRC", "OVERFLOW")
ERROR_STATUSES = ("BAD_COBS", "BAD_LENGTH", "BAD_TYPE", "BAD_CRC", "OVERFLOW")


def check(name, cond, detail=""):
    global FAILURES
    if cond:
        print(f"PASS {name}" + (f": {detail}" if detail else ""))
    else:
        print(f"FAIL {name}" + (f": {detail}" if detail else ""))
        FAILURES += 1


def run_case(tmp, args):
    stream_path = os.path.join(tmp, "stream.bin")
    manifest_path = os.path.join(tmp, "manifest.txt")
    cmd = [SIM] + args + ["--manifest", manifest_path]
    with open(stream_path, "wb") as out:
        res = subprocess.run(cmd, stdout=out, stderr=subprocess.PIPE, check=True)
    stats_text = res.stderr.decode().strip()
    with open(stream_path, "rb") as fh:
        data = fh.read()
    dec = subprocess.run(
        [sys.executable, DECODER, "--stream", stream_path],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=True,
    )
    events = []
    for line in dec.stdout.decode().splitlines():
        parts = line.split()
        if not parts:
            continue
        status = parts[1]
        fields = {}
        for tok in parts[2:]:
            k, v = tok.split("=")
            fields[k] = int(v)
        events.append({"status": status, **fields})
    generated = []
    with open(manifest_path, "r") as fh:
        for line in fh:
            p = line.split()
            if len(p) != 7:
                raise ValueError(f"bad manifest line: {line!r}")
            faults = []
            if p[6] != "-":
                for tok in p[6].split(","):
                    faults.append((tok[0], int(tok[1:])))
            generated.append(
                {
                    "seq": int(p[0]),
                    "timestamp_us": int(p[1]),
                    "x": int(p[2]),
                    "y": int(p[3]),
                    "adc": int(p[4]),
                    "fate": p[5],
                    "faults": faults,
                    "emitted": p[5] != "skipped",
                    "accepted": p[5] == "accepted",
                }
            )
    return data, events, generated, stats_text


def status_counts(label, events):
    counts = {s: 0 for s in KNOWN_STATUSES}
    unknown = []
    for ev in events:
        if ev["status"] in counts:
            counts[ev["status"]] += 1
        else:
            unknown.append(ev["status"])
    print(f"statuses {label}: " + " ".join(f"{s}={counts[s]}" for s in KNOWN_STATUSES))
    check(f"{label}_statuses_known", not unknown,
          f"unknown={sorted(set(unknown))}")
    return counts


def seq_gaps(ok_events):
    total = 0
    prev = None
    for ev in ok_events:
        if prev is not None:
            total += (ev["seq"] - prev - 1) & 0xFF
        prev = ev["seq"]
    return total


def region_of(idx):
    if idx <= 1:
        return "header"
    if idx <= 17:
        return "payload"
    return "crc_delim"


def main():
    tmp = tempfile.mkdtemp(prefix="sim_sender_test_")

    # Test 1: no faults -> every frame decodes to generated values.
    data, events, gen, stats = run_case(
        tmp, ["--count", "300", "--seed", "42", "--pps", "100"]
    )
    status_counts("clean300", events)
    ok = [e for e in events if e["status"] == "OK"]
    errs = [e for e in events if e["status"] in ERROR_STATUSES]
    same = len(ok) == len(gen) and all(
        (e["seq"], e["timestamp_us"], e["x"], e["y"], e["adc"])
        == (g["seq"], g["timestamp_us"], g["x"], g["y"], g["adc"])
        for e, g in zip(ok, gen)
    )
    check("clean_decode_all_match", same, f"OK={len(ok)} generated={len(gen)}")
    check("clean_no_errors", len(errs) == 0, f"errors={len(errs)}")
    gap = seq_gaps(ok)
    check("clean_gaps_zero", gap == 0, f"seq_gaps={gap}")
    check("clean_bytes_22_each", len(data) == 22 * len(gen), f"bytes={len(data)}")

    # Test 2: skips only -> gaps equal skipped packets, no rejected frames.
    data, events, gen, stats = run_case(
        tmp, ["--count", "300", "--seed", "7", "--skip", "0.03"]
    )
    status_counts("skip", events)
    ok = [e for e in events if e["status"] == "OK"]
    errs = [e for e in events if e["status"] in ERROR_STATUSES]
    skipped = sum(1 for g in gen if g["fate"] == "skipped")
    emitted = [g for g in gen if g["fate"] != "skipped"]
    gap = seq_gaps(ok)
    check("skip_no_errors", len(errs) == 0, f"errors={len(errs)}")
    check("skip_ok_equals_emitted", len(ok) == len(emitted), f"OK={len(ok)} emitted={len(emitted)}")
    check("skip_gap_equals_skipped", gap == skipped, f"seq_gaps={gap} skipped={skipped}")

    # Test 3: faults on, five seeds. Expected gaps come from the sender's
    # manifest fates, not from decoder output.
    fate_names = ("skipped", "corruption", "dropped_byte", "merged_delimiter", "accepted")
    corrupt_index_hist = {i: 0 for i in range(22)}
    region_hist = {"header": 0, "payload": 0, "crc_delim": 0}
    for seed in (123, 124, 125, 126, 127):
        data, events, gen, stats = run_case(
            tmp,
            [
                "--count", "400", "--seed", str(seed),
                "--corrupt", "0.02", "--drop", "0.005", "--skip", "0.02",
            ],
        )
        status_counts(f"faults_seed{seed}", events)
        ok = [e for e in events if e["status"] == "OK"]
        errs = [e for e in events if e["status"] in ERROR_STATUSES]
        counts = {name: 0 for name in fate_names}
        accepted_idx = []
        for idx, g in enumerate(gen):
            counts[g["fate"]] += 1
            if g["accepted"]:
                accepted_idx.append(idx)
            for kind, byte_idx in g["faults"]:
                if kind == "c":
                    corrupt_index_hist[byte_idx] += 1
                    region_hist[region_of(byte_idx)] += 1
        skipped = counts["skipped"]
        emitted = len(gen) - skipped
        accepted = counts["accepted"]
        lost = emitted - accepted
        # Only losses between the first and last accepted packet become gaps.
        leading = accepted_idx[0] if accepted_idx else len(gen)
        trailing = (len(gen) - 1 - accepted_idx[-1]) if accepted_idx else 0
        expected_gap = (
            accepted_idx[-1] - accepted_idx[0] + 1 - len(accepted_idx)
            if accepted_idx else 0
        )
        gap = seq_gaps(ok)
        accepted_keys = [
            (e["seq"], e["timestamp_us"], e["x"], e["y"], e["adc"]) for e in ok
        ]
        manifest_keys = [
            (gen[i]["seq"], gen[i]["timestamp_us"], gen[i]["x"], gen[i]["y"], gen[i]["adc"])
            for i in accepted_idx
        ]
        decoder_timestamps = [e["timestamp_us"] for e in ok]
        manifest_timestamps = [gen[i]["timestamp_us"] for i in accepted_idx]
        fate_sum = counts["corruption"] + counts["dropped_byte"] + counts["merged_delimiter"]
        print(
            f"faults seed={seed}: fates skipped={counts['skipped']} "
            f"corruption={counts['corruption']} dropped_byte={counts['dropped_byte']} "
            f"merged_delimiter={counts['merged_delimiter']} accepted={counts['accepted']} "
            f"| emitted={emitted} lost={lost} ({counts['corruption']}+{counts['dropped_byte']}"
            f"+{counts['merged_delimiter']}={fate_sum})"
        )
        print(
            f"faults seed={seed} reconcile: gaps={gap} leading={leading} trailing={trailing} "
            f"gaps+leading+trailing={gap + leading + trailing} | "
            f"skipped+lost={skipped}+{lost}={skipped + lost}"
        )
        check(f"faults_seed{seed}_decode_matches_manifest_accepted",
              accepted_keys == manifest_keys,
              f"OK={len(ok)} manifest_accepted={accepted}")
        check(f"faults_seed{seed}_accepted_timestamps_match",
              decoder_timestamps == manifest_timestamps,
              f"decoder_ts={len(decoder_timestamps)} manifest_ts={len(manifest_timestamps)}")
        check(f"faults_seed{seed}_rejected_present", len(errs) > 0,
              f"rejected_events={len(errs)} stats=[{stats}]")
        check(f"faults_seed{seed}_gap_reconciles", gap == expected_gap,
              f"seq_gaps={gap} expected_gap_from_manifest={expected_gap}")
        check(f"faults_seed{seed}_total_reconciles",
              gap + leading + trailing == skipped + lost,
              f"{gap}+{leading}+{trailing}={gap + leading + trailing} "
              f"skipped+lost={skipped}+{lost}={skipped + lost}")

    print("corruption_index_histogram: "
          + " ".join(f"{i}={corrupt_index_hist[i]}" for i in range(22)))
    print("corruption_region_histogram: "
          f"header(0-1)={region_hist['header']} "
          f"payload(2-17)={region_hist['payload']} "
          f"crc_delim(18-21)={region_hist['crc_delim']} "
          f"total={sum(region_hist.values())}")
    for region in ("header", "payload", "crc_delim"):
        check(f"corruption_region_{region}_at_least_10",
              region_hist[region] >= 10,
              f"count={region_hist[region]}")

    # Test 3b: only payload/CRC bytes (2..20) are corrupted. BAD_CRC must be
    # the dominant status.
    data, events, gen, stats = run_case(
        tmp,
        ["--count", "400", "--seed", "500", "--corrupt", "0.1",
         "--corrupt-min", "2", "--corrupt-max", "20"],
    )
    pc_counts = status_counts("payload_crc_only", events)
    bad_crc_dominant = pc_counts["BAD_CRC"] > 0 and all(
        pc_counts["BAD_CRC"] > pc_counts[s]
        for s in KNOWN_STATUSES if s != "BAD_CRC"
    )
    check("payload_crc_only_bad_crc_dominant", bad_crc_dominant,
          " ".join(f"{s}={pc_counts[s]}" for s in KNOWN_STATUSES))
    bad_fault_regions = [
        (g["seq"], kind, idx)
        for g in gen for kind, idx in g["faults"]
        if not 2 <= idx <= 20
    ]
    check("payload_crc_only_faults_in_range", not bad_fault_regions,
          f"out_of_range={len(bad_fault_regions)}")

    # Test 4: clean 600 packets crosses two sequence rollovers (255->0 twice).
    data, events, gen, stats = run_case(
        tmp, ["--count", "600", "--seed", "11", "--pps", "100"]
    )
    status_counts("clean600", events)
    ok = [e for e in events if e["status"] == "OK"]
    rollovers = sum(1 for i in range(1, len(ok)) if ok[i]["seq"] < ok[i - 1]["seq"])
    gap = seq_gaps(ok)
    check("clean600_ok_600", len(ok) == 600 and len(gen) == 600,
          f"OK={len(ok)} generated={len(gen)}")
    check("clean600_two_rollovers", rollovers == 2, f"rollovers={rollovers}")
    check("clean600_gaps_zero", gap == 0, f"seq_gaps={gap}")

    # Test 5: timestamp wrap past 2^32.
    start = 4294963200  # 0xFFFFF000, 4096 us below 2^32
    interval = 1000
    data, events, gen, stats = run_case(
        tmp,
        ["--count", "50", "--seed", "9", "--start-ts", str(start),
         "--interval-us", str(interval)],
    )
    status_counts("wrap", events)
    ok = [e for e in events if e["status"] == "OK"]
    dts = [((ok[i]["timestamp_us"] - ok[i - 1]["timestamp_us"]) & 0xFFFFFFFF)
           for i in range(1, len(ok))]
    wrapped = any(ok[i]["timestamp_us"] < ok[i - 1]["timestamp_us"] for i in range(1, len(ok)))
    check("wrap_crossed", wrapped, f"first={ok[0]['timestamp_us']} last={ok[-1]['timestamp_us']}")
    check("wrap_dt_constant", len(ok) == 50 and all(d == interval for d in dts),
          f"distinct_dts={sorted(set(dts))}")
    dec_ts = [e["timestamp_us"] for e in ok]
    man_ts = [g["timestamp_us"] for g in gen]
    check("wrap_timestamps_match_manifest", dec_ts == man_ts,
          f"decoder={len(dec_ts)} manifest={len(man_ts)} "
          f"first={dec_ts[0]} last={dec_ts[-1]}")

    print(f"failures={FAILURES}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
