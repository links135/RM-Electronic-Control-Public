"""Synthetic regression tests. Run with Python 3 from any directory."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import analyze_wheelmix_csv as analysis


SETTINGS = dict(hz=168000000, window_ms=300, coverage=.95, max_gap=5)
GATES = dict(p95_abs_error_rpm=[100]*4, near_limit_fraction=.05, near_limit_span_ms=10)


def trace(count=301, peak=1000, error=10, start=0):
    out = []
    for n in range(count):
        row = dict(cycle=(0xfffffffe+n)&analysis.MASK, tick_ms=n, valid=15,
                   dwt=(0xffff0000+168000*n+start)&analysis.MASK,
                   policy_flags=0, x=1000, y=500, w=0)
        for i in analysis.WHEELS:
            row.update({f"feedback_tick{i}": n, f"target{i}": peak,
                        f"pid_rpm{i}": peak-error, f"current{i}": 700})
        out.append(row)
    return out


def trial(level, serial=0):
    return dict(id=f"{level}{serial}", group="dry-cw", level=level,
                csv=f"{level}{serial}.csv", expected_xyw=[1000,500,0],
                tolerance_xyw=[0,0,0])


class WheelMixTests(unittest.TestCase):
    def evaluate(self, rows, level="lo"):
        return analysis.analyze(rows, trial(level), SETTINGS, GATES)

    def test_exact_window_and_wrap(self):
        result = self.evaluate(trace())
        self.assertEqual(result["status"], "pass")
        self.assertAlmostEqual(result["window_ms"], 300)
        self.assertEqual(result["wheels"][0]["p95_abs_error_rpm"], 10)
        self.assertEqual(self.evaluate(trace(300))["status"], "invalid")

    def test_no_bridge_across_missing_row_late_cycle_or_tuner(self):
        rows = trace()
        self.assertEqual(self.evaluate(rows[:145] + rows[146:])["status"], "invalid")
        for row in rows[150:]:
            row["dwt"] = (row["dwt"] + 6*168000) & analysis.MASK
        self.assertEqual(self.evaluate(rows)["status"], "invalid")
        rows = trace()
        rows[150]["policy_flags"] = 128
        self.assertEqual(self.evaluate(rows)["status"], "invalid")

    def test_feedback_coverage_and_age(self):
        rows = trace()
        for row in rows[30:45]:
            row["feedback_tick0"] = row["tick_ms"] - 13
        result = self.evaluate(rows)
        self.assertEqual(result["status"], "pass")
        self.assertEqual(result["wheels"][0]["error_samples"], 286)
        rows[45]["valid"] = 14
        self.assertEqual(self.evaluate(rows)["status"], "invalid")

    def test_one_sample_and_censored_saturation(self):
        rows = trace()
        rows[150]["current0"] = -10000
        result = self.evaluate(rows)
        w = result["wheels"][0]
        self.assertEqual(result["status"], "pass")
        self.assertEqual((w["at_or_over_limit_samples"],w["longest_near_limit_samples"],
                          w["longest_near_limit_span_ms"]), (1,1,0))
        rows[0]["current0"] = 9900
        self.assertEqual(self.evaluate(rows)["status"], "inconclusive")
        for row in rows[200:212]:
            row["current1"] = 9950
        self.assertEqual(self.evaluate(rows)["status"], "fail")

    def test_bracket_refuses_gaps_and_nonmonotonicity(self):
        lo = self.evaluate(trace(), "lo")
        hi = self.evaluate(trace(peak=2000,error=101), "hi")
        evidence = [lo]*3+[hi]*3
        self.assertEqual(analysis.bracket(["lo","hi"],evidence,3)["candidate_interval_rpm"], [1000,2000])
        self.assertEqual(analysis.bracket(["lo","mid","hi"],evidence,3)["status"], "missing_intermediate_levels")
        self.assertEqual(analysis.bracket(["hi","lo"],evidence,3)["status"], "nonmonotonic")
        self.assertEqual(analysis.bracket(["lo","hi"],[lo]*3,3)["status"], "pass_only")
        self.assertEqual(analysis.bracket(["lo","hi"],[lo]*2+[hi]*3,3)["status"], "insufficient")
        self.assertEqual(analysis.bracket(["lo","hi"],[lo]*3+[hi]*3+
                         [{**lo,"status":"fail"}],3)["levels"][0]["status"],"mixed")

    def test_late_clipping_and_bad_feedback_are_not_trimmed(self):
        rows = trace(550)
        for row in rows[450:471]:
            row["current0"] = 10000
        result = self.evaluate(rows)
        self.assertEqual(result["status"], "fail")
        self.assertEqual(result["last_cycle"], rows[-1]["cycle"])
        self.assertEqual(result["wheels"][0]["longest_near_limit_span_ms"], 20)
        for row in rows[450:]:
            row["valid"] = 14
        self.assertEqual(self.evaluate(rows)["status"], "invalid")

    def test_long_tail_does_not_hide_gap_or_hal_reset(self):
        rows = trace(700)
        self.assertEqual(self.evaluate(rows[:100] + rows[101:])["status"], "invalid")
        for row in rows[100:]:
            row["tick_ms"] -= 100
            for i in analysis.WHEELS:
                row[f"feedback_tick{i}"] -= 100
        self.assertEqual(self.evaluate(rows)["status"], "invalid")

    def test_both_clocks_can_wrap_and_clock_drift_cannot(self):
        rows = trace()
        for row in rows:
            row["tick_ms"] = (row["tick_ms"] - 100) & analysis.MASK
            for i in analysis.WHEELS:
                row[f"feedback_tick{i}"] = row["tick_ms"]
        self.assertEqual(self.evaluate(rows)["status"], "pass")
        rows = trace()
        for n, row in enumerate(rows):
            row["dwt"] = (0xffff0000 + 169000*n) & analysis.MASK
        self.assertEqual(self.evaluate(rows)["status"], "invalid")

    def test_no_cap_for_mixed_later_or_unmeasured_lower_level(self):
        lo = self.evaluate(trace(), "lo")
        hi = self.evaluate(trace(peak=2000, error=101), "hi")
        extra = {**hi, "level": "later"}
        result = analysis.bracket(["lo","hi","later"],
                                  [lo]*3+[hi]*3+[extra,{**extra,"status":"pass"}],3)
        self.assertEqual(result["status"], "mixed_repeats")
        self.assertIsNone(result["candidate_interval_rpm"])
        result = analysis.bracket(["base","lo","hi"], [lo]*3+[hi]*3, 3)
        self.assertEqual(result["status"], "missing_lower_levels")
        self.assertIsNone(result["candidate_interval_rpm"])

    def test_cli_multiple_files_and_duplicate(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            trials=[]
            for level, peak, error in [("lo",1000,10),("hi",2000,101)]:
                for i in range(3):
                    spec=trial(level, i)
                    with (root/spec["csv"]).open("w",newline="",encoding="utf8") as f:
                        writer=csv.DictWriter(f,fieldnames=analysis.FIELDS)
                        writer.writeheader()
                        writer.writerows(trace(peak=peak,error=error,start=i))
                    trials.append(spec)
            plan=dict(hclk_hz=SETTINGS["hz"],thresholds=GATES,
                      groups={"dry-cw":["lo","hi"]},trials=trials)
            (root/"plan.json").write_text(json.dumps(plan),"utf8")
            cmd=[sys.executable,"-B",analysis.__file__,"plan.json","out.json"]
            subprocess.run(cmd,cwd=root,check=True,capture_output=True)
            report=json.loads((root/"out.json").read_text("utf8"))
            self.assertEqual(report["common_candidate_interval_rpm"],[1000,2000])
            (root/"lo1.csv").write_bytes((root/"lo0.csv").read_bytes())
            failure=subprocess.run(cmd,cwd=root,capture_output=True,text=True)
            self.assertNotEqual(failure.returncode,0)
            self.assertIn("duplicate CSV content",failure.stderr)


if __name__ == "__main__":
    unittest.main()
