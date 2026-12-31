"""Replay synthetic Z01/D01/M01 cases through the real analysis CLI."""
import csv
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import analyze_wheelmix_csv as analysis

HERE = Path(__file__).resolve().parent
INPUTS = {"Z01": (0, 0, 0), "D01": (500, 300, 0), "M01": (500, 300, 600)}


def synthesize(case, name):
    x, y, w = INPUTS[name]
    spin = .2 * w
    targets = (-x+y-spin, -x-y-spin, x-y-spin, x+y-spin)
    for n in range(420):
        if case == "missing_row" and name == "M01" and n == 100:
            continue
        row = dict(cycle=n, tick_ms=n, dwt=n*168000, valid=15,
                   policy_flags=0, x=x, y=y, w=w)
        for i, target in enumerate(targets):
            error = 1 if name == "Z01" else 20
            if case == "static_motion" and name == "Z01":
                error = 35
            if case == "tracking_error" and name == "D01" and i == 2:
                error = 140
            row[f"target{i}"] = target
            row[f"pid_rpm{i}"] = int(target) - error
            row[f"feedback_tick{i}"] = n
            row[f"current{i}"] = 0 if name == "Z01" else 800
        if case == "late_single_clip" and name == "M01" and n == 350:
            row["current1"] = -10000
        yield row


def fixture(folder, case):
    plan = json.loads((HERE/"wheelmix_first_round.template.json").read_text("utf8"))
    plan["thresholds"]["p95_abs_error_rpm"] = [100]*4  # synthetic only
    for trial in plan["trials"]:
        name = trial["id"]
        trial["expected_xyw"] = list(INPUTS[name])
        trial["tolerance_xyw"] = [0, 0, 0]
        with (folder/trial["csv"]).open("w", newline="", encoding="utf8") as f:
            writer = csv.DictWriter(f, fieldnames=analysis.FIELDS)
            writer.writeheader()
            writer.writerows(synthesize(case, name))
    (folder/"plan.json").write_text(json.dumps(plan), "utf8")
    subprocess.run([sys.executable,"-B",str(HERE/"analyze_wheelmix_csv.py"),
                    "plan.json","report.json"], cwd=folder, check=True,
                   stdout=subprocess.DEVNULL)
    return json.loads((folder/"report.json").read_text("utf8"))


def first_round_gate(folder, report):
    # Synthetic proxy for the required human static and motion checks.
    # 5 rpm is only the synthetic fixture's registered static noise band.
    results = {item["id"]: item for item in report["trials"]}
    z = results["Z01"]
    rows = analysis.read_rows(folder/"Z01.csv")
    static_ok = z["status"] == "diagnostic" and all(
        all(row[f"target{i}"] == 0 and row[f"current{i}"] == 0
            and abs(row[f"pid_rpm{i}"]) <= 5 for i in analysis.WHEELS)
        for row in rows
    )
    if not static_ok:
        return "repeat_Z01"
    for name in ("D01", "M01"):
        trial = results[name]
        if trial["status"] != "pass" or any(w["near_limit_samples"] for w in trial["wheels"]):
            return f"repeat_{name}"
    return "eligible_for_next_level"


def main():
    cases = {
        "nominal": "eligible_for_next_level", "static_motion": "repeat_Z01",
        "tracking_error": "repeat_D01", "late_single_clip": "repeat_M01",
        "missing_row": "repeat_M01",
    }
    with TemporaryDirectory(prefix="wheelmix_first_round_") as work:
        for case, expected in cases.items():
            folder = Path(work)/case
            folder.mkdir()
            report = fixture(folder, case)
            states = [t["status"] for t in report["trials"]]
            actual = first_round_gate(folder, report)
            assert actual == expected, (case, actual, states)
            assert report["common_candidate_interval_rpm"] is None
            if case == "late_single_clip":
                w = report["trials"][2]["wheels"][1]
                assert w["at_or_over_limit_samples"] == 1
                assert w["longest_near_limit_span_ms"] == 0
            print(case, *states, actual)


if __name__ == "__main__":
    main()
