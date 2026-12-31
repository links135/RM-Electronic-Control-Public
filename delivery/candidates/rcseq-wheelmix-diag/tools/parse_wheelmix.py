"""Decode two independent Keil SAVE exports of the frozen wheel-mix log."""
import argparse
import csv
import math
from pathlib import Path
import struct

BASE = 0x10000000
CAP = 840
HEADER = struct.Struct("<6I")
ROW = struct.Struct("<7I4f15h2B")
SIZE = HEADER.size + CAP * ROW.size

def read_hex(path):
    data = {}
    base = 0
    ended = False
    for line in path.read_text(encoding="ascii").splitlines():
        if not line.strip():
            continue
        record = bytes.fromhex(line[1:])
        if ended or not line.startswith(":") or len(record) < 5 or len(record) != record[0] + 5 or sum(record) & 255:
            raise ValueError(f"Invalid Intel HEX record in {path}")
        length, high, low, kind = record[:4]
        payload = record[4:-1]
        if kind == 0:
            start = base + (high << 8) + low
            for index, value in enumerate(payload, start):
                if index in data or not BASE <= index < BASE + SIZE:
                    raise ValueError("Overlapping data or unexpected address")
                data[index] = value
        elif kind in (2, 4) and length == 2:
            base = int.from_bytes(payload, "big") << (4 if kind == 2 else 16)
        elif kind == 1 and length == 0:
            ended = True
        elif kind not in (3, 5) or length != 4:
            raise ValueError("Unexpected Intel HEX record type")
    if not ended or len(data) != SIZE:
        raise ValueError("Incomplete dump")
    return bytes(data[i] for i in range(BASE, BASE + SIZE))

def decode(blob):
    magic, run, state, count, cycles, stride = HEADER.unpack_from(blob)
    if magic != 0x32584D57 or run == 0 or state != 2 or not 0 < count <= CAP or stride != 1:
        raise ValueError("Expected a completed, nonempty capture")
    rows = list(ROW.iter_unpack(blob[HEADER.size:HEADER.size + count * ROW.size]))
    for j, row in enumerate(rows):
        if row[-2] > 15 or (row[-1] & 0x7f) > 2 or not all(map(math.isfinite, row[7:11])):
            raise ValueError("Invalid row")
        if j and (row[0] - rows[j-1][0]) & 0xffffffff != stride:
            raise ValueError("Nonconsecutive capture rows")
    return run, cycles, rows

def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("a", "b", "csv"):
        p.add_argument(name, type=Path)
    p.add_argument("--run", required=True, type=int, help="run read from this capture before export")
    a = p.parse_args()
    if a.a.resolve() == a.b.resolve():
        p.error("Provide two different export files")
    data = read_hex(a.a)
    if data != read_hex(a.b):
        p.error("Exports differ")
    run, cycles, rows = decode(data)
    if run != a.run:
        p.error(f"Run mismatch: expected {a.run}, got {run}")
    columns = ["cycle", "tick_ms", "dwt"]  + [f"{name}{i}" for name in ("feedback_tick", "target") for i in range(4)]
    columns += ["x", "y", "w"] + [f"{name}{i}" for name in ("rpm", "current") for i in range(4)]
    columns += [f"pid_rpm{i}" for i in range(4)] + ["valid", "policy_flags"]
    with a.csv.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)
    print(f"run={run} rows={len(rows)} max_commit_cycles={cycles}")

if __name__ == "__main__":
    main()
