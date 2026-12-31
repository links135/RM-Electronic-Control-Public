"""Analyze frozen wheelmix CSVs using a preregistered JSON trial plan."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

MASK = (1 << 32) - 1
WHEELS = range(4)
FIELDS = ["cycle", "tick_ms", "dwt", "valid", "policy_flags", "x", "y", "w"]
FIELDS += [f"{stem}{i}" for stem in ("feedback_tick", "target", "current", "pid_rpm") for i in WHEELS]


def number(value, label, low=0, high=math.inf):
    if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{label} must be finite and in [{low}, {high}]")
    return value


def vector(values, label, size, low=0):
    if not isinstance(values, list) or len(values) != size:
        raise ValueError(f"{label}: expected {size} numbers")
    return [number(v, label, low) for v in values]


def read_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if not set(FIELDS) <= set(reader.fieldnames or ()) or len(set(reader.fieldnames)) != len(reader.fieldnames):
            raise ValueError(f"{path}: missing or repeated column")
        rows = []
        for row in reader:
            values = {}
            for name in FIELDS:
                try:
                    value = float(row[name]) if name.startswith("target") else int(row[name])
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"{path}:{reader.line_num}: invalid {name}") from exc
                if name in ("cycle", "tick_ms", "dwt") or name.startswith("feedback_tick"):
                    number(value, name, 0, MASK)
                elif name == "valid":
                    number(value, name, 0, 15)
                elif name == "policy_flags":
                    if value not in (0, 1, 2, 128, 129, 130):
                        raise ValueError(f"{path}:{reader.line_num}: invalid policy_flags")
                elif name.startswith("target"):
                    number(value, name, -math.inf)
                else:
                    number(value, name, -32768, 32767)
                values[name] = value
            rows.append(values)
        return rows


def elapsed(previous, current, hz):
    return ((current["dwt"] - previous["dwt"]) & MASK) * 1000.0 / hz


def common_feedback(row):
    return row["valid"] == 15 and all(
        ((row["tick_ms"] - row[f"feedback_tick{i}"]) & MASK) <= 12 for i in WHEELS
    )


def continuous_pair(previous, current, hz, max_gap):
    cycle_step = (current["cycle"] - previous["cycle"]) & MASK
    tick_step = (current["tick_ms"] - previous["tick_ms"]) & MASK
    dt = elapsed(previous, current, hz)
    # HAL millisecond timestamps quantize each endpoint. Reject a reset,
    # a stale DWT counter, and DWT wrap inconsistent with HAL time.
    return cycle_step == 1 and 0 < dt <= max_gap and abs(tick_step - dt) <= 1.05


def find_window(rows, expected, tolerance, hz, window_ms, coverage, max_gap):
    # Analyze the whole first verified plateau. Truncating at the minimum
    # duration would hide clipping late in the same plateau.
    segments, segment = [], []
    plateau = 0
    previous = None
    elapsed_in_segment = 0.0
    for row in rows:
        eligible = row["policy_flags"] in (0, 2) and all(
            abs(row[axis] - center) <= width
            for axis, center, width in zip("xyw", expected, tolerance)
        )
        if not eligible:
            if segment:
                segments.append((plateau, segment, elapsed_in_segment))
            segment = []
            previous = None
            elapsed_in_segment = 0.0
            plateau += 1
            continue
        if previous is not None and segment:
            dt = elapsed(previous, row, hz)
            hal_span = (row["tick_ms"] - segment[0]["tick_ms"]) & MASK
            contiguous = (
                continuous_pair(previous, row, hz, max_gap)
                and row["policy_flags"] == previous["policy_flags"]
                and abs(hal_span - (elapsed_in_segment + dt)) <= 1.25
            )
            if contiguous:
                elapsed_in_segment += dt
            else:
                segments.append((plateau, segment, elapsed_in_segment))
                segment = []
                elapsed_in_segment = 0.0
        segment.append(row)
        previous = row
    if segment:
        segments.append((plateau, segment, elapsed_in_segment))

    spans = {}
    for group, _, _ in segments:
        spans[group] = spans.get(group, 0) + 1
    for group, seq, duration in segments:
        if duration + 1e-8 < window_ms:
            continue
        # A gap inside the same requested action can hide both clipping
        # and tracking errors. Do not promote the clean tail to a pass.
        if spans[group] != 1:
            return None
        ratio = sum(common_feedback(row) for row in seq) / len(seq)
        if ratio < coverage:
            return None
        return seq, duration, ratio
    return None


def wheel_metrics(rows, i, hz):
    errors = [row[f"target{i}"] - row[f"pid_rpm{i}"] for row in rows if common_feedback(row)]
    codes = [row[f"current{i}"] for row in rows]
    edges, start = [], None
    for j, code in enumerate(codes + [0]):
        if abs(code) >= 9900:
            if start is None:
                start = j
        elif start is not None:
            end = j - 1
            span = sum(elapsed(rows[k - 1], rows[k], hz) for k in range(start + 1, end + 1))
            edges.append({
                "first_cycle": rows[start]["cycle"], "last_cycle": rows[end]["cycle"],
                "samples": end - start + 1, "span_ms": span,
                "left_censored": start == 0, "right_censored": end == len(rows) - 1,
            })
            start = None
    absolute = sorted(map(abs, errors))
    return {
        "wheel": i,
        "error_samples": len(errors),
        "mean_signed_error_rpm": mean(errors) if errors else None,
        "p95_abs_error_rpm": absolute[math.ceil(.95 * len(absolute)) - 1] if errors else None,
        "near_limit_samples": sum(abs(v) >= 9900 for v in codes),
        "positive_near_limit_samples": sum(v >= 9900 for v in codes),
        "negative_near_limit_samples": sum(v <= -9900 for v in codes),
        "at_or_over_limit_samples": sum(abs(v) >= 10000 for v in codes),
        "near_limit_fraction": sum(abs(v) >= 9900 for v in codes) / len(rows),
        "longest_near_limit_span_ms": max((e["span_ms"] for e in edges), default=0),
        "longest_near_limit_samples": max((e["samples"] for e in edges), default=0),
        "episodes": edges,
    }


def analyze(rows, trial, settings, gates):
    result = {key: trial[key] for key in ("id", "group", "level", "csv")}
    result["kind"] = trial.get("kind", "steady")
    window = find_window(
        rows, vector(trial["expected_xyw"], "expected_xyw", 3, -math.inf),
        vector(trial["tolerance_xyw"], "tolerance_xyw", 3), **settings,
    )
    if window is None:
        return {**result, "status": "invalid", "reason": "no qualifying stable window"}
    selected, duration, ratio = window
    wheels = [wheel_metrics(selected, i, settings["hz"]) for i in WHEELS]
    peak, wheel = max((abs(row[f"target{i}"]), i) for row in selected for i in WHEELS)
    reason, censored = [], False
    for i, metrics in enumerate(wheels):
        for key, limit in (
            ("p95_abs_error_rpm", gates["p95_abs_error_rpm"][i]),
            ("near_limit_fraction", gates["near_limit_fraction"]),
            ("longest_near_limit_span_ms", gates["near_limit_span_ms"]),
        ):
            if metrics[key] > limit:
                reason.append(f"wheel {i}: {key} exceeds threshold")
        censored |= any(e["left_censored"] or e["right_censored"] for e in metrics["episodes"])
    if trial.get("kind", "steady") != "steady":
        status = "diagnostic"
    elif reason:
        status = "fail"
    elif censored:
        status = "inconclusive"
        reason.append("near-limit episode touches the analysis boundary")
    elif peak == 0:
        status = "diagnostic"
        reason.append("zero-load baseline")
    else:
        status = "pass"
    return {
        **result, "status": status, "reasons": reason, "peak_target_rpm": peak,
        "peak_target_wheel": wheel, "first_cycle": selected[0]["cycle"],
        "last_cycle": selected[-1]["cycle"], "window_ms": duration,
        "common_feedback_fraction": ratio, "samples": len(selected), "wheels": wheels,
    }


def bracket(levels, trials, repeats):
    points = []
    for level in levels:
        selected = [t for t in trials if t["level"] == level and t["status"] != "diagnostic" and t.get("kind", "steady") == "steady"]
        eligible = [t for t in selected if t["status"] in ("pass", "fail")]
        states = {t["status"] for t in eligible}
        if len(states) > 1:
            status = "mixed"
        elif len(eligible) >= repeats and len(eligible) == len(selected):
            status = eligible[0]["status"]
        else:
            status = "unconfirmed"
        peaks = [t["peak_target_rpm"] for t in eligible]
        points.append({
            "level": level, "status": status, "eligible_trials": len(eligible),
            "total_trials": len(selected), "observed_peak_target_range_rpm": [min(peaks), max(peaks)] if peaks else None,
        })
    confirmed = [p for p in points if p["status"] in ("pass", "fail")]
    ordering_conflict = any(
        a["status"] == "fail" and b["status"] == "pass"
        for i, a in enumerate(confirmed) for b in confirmed[i + 1:]
    )
    passes = [i for i,p in enumerate(points) if p["status"] == "pass"]
    fails = [i for i,p in enumerate(points) if p["status"] == "fail"]
    result = {"levels": points, "status": "insufficient", "candidate_interval_rpm": None}
    if any(p["status"] == "mixed" for p in points):
        result["status"] = "mixed_repeats"
    elif ordering_conflict:
        result["status"] = "nonmonotonic"
    elif passes:
        lo = max(passes)
        lower = points[lo]["observed_peak_target_range_rpm"][0]
        result["observed_repeated_pass_rpm"] = lower
        if any(p["status"] != "pass" for p in points[:lo]):
            result["status"] = "missing_lower_levels"
        elif not fails:
            result["status"] = "pass_only"
        else:
            hi = min(fails)
            upper = points[hi]["observed_peak_target_range_rpm"][0]
            if hi != lo + 1:
                result["status"] = "missing_intermediate_levels"
            elif upper <= points[lo]["observed_peak_target_range_rpm"][1]:
                result["status"] = "overlapping_measured_load"
            else:
                result["status"] = "bracketed"
                result["candidate_interval_rpm"] = [lower, upper]
    return result


def run(plan, folder):
    settings = {
        "hz": number(plan["hclk_hz"], "hclk_hz", 1),
        "window_ms": number(plan.get("window_ms", 300), "window_ms", 1),
        "coverage": number(plan.get("min_common_feedback", .95), "min_common_feedback", .01, 1),
        "max_gap": number(plan.get("max_gap_ms", 5), "max_gap_ms", .001),
    }
    limits = plan["thresholds"]
    gates = {
        "p95_abs_error_rpm": vector(limits["p95_abs_error_rpm"], "p95_abs_error_rpm", 4),
        "near_limit_fraction": number(limits["near_limit_fraction"], "near_limit_fraction", 0, 1),
        "near_limit_span_ms": number(limits["near_limit_span_ms"], "near_limit_span_ms"),
    }
    repeats = plan.get("min_repeats", 3)
    if type(repeats) is not int or repeats < 2:
        raise ValueError("min_repeats must be an integer >= 2")
    groups = plan["groups"]
    if not groups:
        raise ValueError("register at least one group")
    for label, levels in groups.items():
        if not levels or len(set(levels)) != len(levels) or not all(isinstance(v, str) for v in levels):
            raise ValueError(f"{label}: group needs unique ordered string levels")
    seen_ids, seen_files, results = set(), set(), []
    for trial in plan["trials"]:
        path = (folder / trial["csv"]).resolve()
        if trial["id"] in seen_ids or path in seen_files:
            raise ValueError("trial IDs and CSV paths must be unique")
        # Refuse identical CSV bytes as independent repeats.
        fingerprint = hashlib.sha256(path.read_bytes()).digest()
        if fingerprint in seen_files:
            raise ValueError(f"duplicate CSV content: {path}")
        seen_ids.add(trial["id"])
        seen_files.update((path, fingerprint))
        if trial["group"] not in groups or trial["level"] not in groups[trial["group"]]:
            raise ValueError(f"unregistered group/level: {trial['id']}")
        if trial.get("kind", "steady") not in ("steady", "diagnostic"):
            raise ValueError(f"invalid kind: {trial['id']}")
        results.append(analyze(read_rows(path), trial, settings, gates))
    brackets = {g: bracket(levels, [t for t in results if t["group"] == g], repeats)
                for g, levels in groups.items()}
    common = [b["candidate_interval_rpm"] for b in brackets.values()]
    # The limiting group defines the conservative bracket for a common cap.
    overall = [min(v[0] for v in common), min(v[1] for v in common)] if all(common) else None
    return {"settings": settings, "thresholds": gates, "min_repeats": repeats,
            "trials": results, "groups": brackets, "common_candidate_interval_rpm": overall}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    try:
        report = run(json.loads(args.plan.read_text(encoding="utf-8-sig")), args.plan.parent)
        with args.report.open("x", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2, ensure_ascii=False, allow_nan=False)
            stream.write("\n")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(f"trials={len(report['trials'])}, common_candidate_interval_rpm={report['common_candidate_interval_rpm']}")


if __name__ == "__main__":
    main()
