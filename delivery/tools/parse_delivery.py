"""Parse one packaged trial using only Python's standard library."""
import argparse
import csv
import zlib
import json
from pathlib import Path
import struct
import subprocess
import sys

from parse_trace_sync import paired

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("trial")
parser.add_argument("output", type=Path, help="new output directory")
args = parser.parse_args()
if not args.trial or not all(c.isascii() and (c.isalnum() or c == "_") for c in args.trial):
    parser.error("use a packaged filename prefix")
historical = args.trial == "hoblock_run02"
source = ROOT / "logs" / ("history" if historical else "acceptance")

def paths(section):
    return tuple(source / f"{args.trial}_{section}_{side}.hex" for side in ("A", "B"))

base = 0x200091A4 if historical else 0x200091D4
main = paired(*paths("main"), base, 60600)
run = struct.unpack_from("<I", main, 32)[0]
stop = paired(*paths("stop"), 0x20008E5C, 724)
if struct.unpack_from("<I", stop, 8)[0] != run:
    parser.error("handover run differs from primary")
result = {"run": run, "rcbreak": "not archived for historical layout"}
if not historical:
    words = struct.unpack("<8I", paired(*paths("rcbreak"), 0x20009164, 32))
    if not any(words):
        result["rcbreak"] = None
    else:
        magic, record_run, cycle, exit_id, tick, gap, fifo, pair = words
        first_block_cycle = struct.unpack_from("<I", stop, 68)[0]
        if magic != 0x31424352 or record_run != run or cycle != first_block_cycle:
            parser.error("RC break does not match the first HO_BLOCK record")
        result["rcbreak"] = dict(cycle=cycle, exit_id=exit_id, tick=tick, gap_ms=gap,
                                 rf0r=fifo, seq_before=pair & 255, seq_after=(pair >> 8) & 255,
                                 mode_before=(pair >> 16) & 255, mode_after=pair >> 24)

args.output.mkdir(parents=True, exist_ok=False)
tools = Path(__file__).resolve().parent
command = [sys.executable, "-E", "-s", "-B", str(tools / "parse_trace.py"), str(paths("main")[0]),
           hex(base), str(args.output / "main.csv"), str(paths("main")[1])]
strict = subprocess.run(command, capture_output=True, text=True)
if strict.returncode:
    reason = strict.stderr.strip()
    if args.trial != "rcseq_run07" or reason != "invalid header, clock or loss":
        parser.error(reason)
    # This archived run has repeated DWT stamps. Preserve only cycle-domain data.
    magic, version, hs, rs, cap, count, nxt, state = struct.unpack_from("<8I", main)
    if (magic, version, hs, rs, cap, state) != (0x31474F4C, 27, 576, 48, 1200, 3):
        parser.error("unexpected untimed primary layout")
    if not 0 < count <= cap or nxt >= cap:
        parser.error("invalid untimed ring bounds")
    with (args.output / "main.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow("cycle flags target rpm sum1 out1 sum2 out2".split())
        for n in range(count):
            slot = (nxt - count + n) % cap
            offset = hs + slot * rs
            row = main[offset:offset + rs]
            expected = struct.unpack_from("<H", main, 58176 + slot * 2)[0]
            if zlib.crc32(row) & 65535 != expected:
                parser.error("untimed row CRC mismatch")
            values = struct.unpack("<6I6f", row)
            writer.writerow((values[0], *values[5:]))
    (args.output / "main.json").write_text(json.dumps(
        {"run": run, "rows": count, "timing_valid": False,
         "strict_error": reason, "scope": "cycle order only"}, indent=2) + "\n", encoding="utf-8")
else:
    print(strict.stdout, end="")
subprocess.run([sys.executable, "-B", str(tools / "parse_handover.py"), *map(str, paths("stop")),
                "0x20008E5C", str(run), str(args.output / "handover.csv")], check=True)
(args.output / "rcbreak.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
