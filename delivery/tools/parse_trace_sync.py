"""Check two SYNC exports against two V2.7 exports and produce a cycle table."""
import argparse
import csv
import math
import struct
import subprocess
import sys
from pathlib import Path

def read_hex(path, base, length):
    buf = bytearray(length)
    seen = bytearray(len(buf))
    upper = 0
    eof = False
    for line in Path(path).read_text(encoding="ascii").splitlines():
        if not line.strip():
            continue
        if eof or not line.startswith(":"):
            raise SystemExit("invalid HEX framing")
        rec = bytes.fromhex(line[1:])
        if len(rec) < 5 or rec[0] + 5 != len(rec) or sum(rec) & 255:
            raise SystemExit("HEX checksum or length")
        size, addr, kind = struct.unpack_from(">BHB", rec)
        payload = rec[4:-1]
        if kind == 0:
            i = upper + addr - base
            if i < 0 or i + size > len(buf) or any(seen[i:i+size]):
                raise SystemExit("out of range or overlap")
            buf[i:i+size] = payload
            seen[i:i+size] = bytes([1])*size
        elif kind in (2,4) and size == 2 and not addr:
            upper = int.from_bytes(payload,"big") << (16 if kind == 4 else 4)
        elif kind == 1 and not size and not addr:
            eof = True
        elif kind not in (3,5) or size != 4 or addr:
            raise SystemExit("invalid HEX record")
    if not eof or not all(seen):
        raise SystemExit("missing EOF or incomplete image")
    return buf


CONTROL = struct.Struct("<4I7f")
MODE = struct.Struct("<3I12f")
SIZE = 32 + 128 * CONTROL.size + 48 * MODE.size

def paired(first, second, base, length):
    first = Path(first)
    data = read_hex(first, base, length)
    if first.samefile(second) or data != read_hex(second, base, length):
        raise SystemExit("two distinct matching exports required")
    return data

def delta(stamp, edge):
    return ((stamp - edge + (1 << 31)) & 0xffffffff) - (1 << 31)

def decode(sync, primary):
    _, version, _, _, _, count, next_slot, state, run, hz, wheel, _, kind = struct.unpack_from("<13I", primary)
    primary_edge, = struct.unpack_from("<I", primary, 64)
    magic, layout, sync_run, ctrl_count, mode_count, post, closed, edge = struct.unpack_from("<8I", sync)
    if (version, state, wheel, kind, hz) != (27, 3, 0, 5, 168000000):
        raise SystemExit("primary must be the frozen wheel-0 follow-exit capture")
    if (magic, layout, sync_run, post, closed, edge) != (0x434e5953, 1, run, 96, 1, primary_edge):
        raise SystemExit("SYNC layout mismatch, incomplete capture or different run")
    if not 96 <= ctrl_count or not 96 <= count <= 1200:
        raise SystemExit("invalid row count")
    primary_cycles = set()
    for n in range(count):
        slot = (next_slot - count + n) % 1200
        primary_cycles.add(struct.unpack_from("<I", primary, 576 + slot * 48)[0])
    out = []
    offset = 32 + 128 * CONTROL.size
    modes = {}
    for n in range(max(0, mode_count - 48), mode_count):
        stamp, seq, row_run, *values = MODE.unpack_from(sync, offset + n % 48 * MODE.size)
        if row_run == run:
            if seq & 1 or seq in modes or not all(map(math.isfinite, values)):
                raise SystemExit("invalid mode row")
            modes[seq] = (delta(stamp, edge), *values)
    previous_cycle = None
    for n in range(max(0, ctrl_count - 128), ctrl_count):
        stamp, cycle, before, after, *values = CONTROL.unpack_from(sync, 32 + n % 128 * CONTROL.size)
        if cycle not in primary_cycles or (previous_cycle is not None and cycle != (previous_cycle + 1) & 0xffffffff):
            raise SystemExit("SYNC cycles do not align with primary")
        previous_cycle = cycle
        if not all(map(math.isfinite, values)):
            raise SystemExit("invalid allocator row")
        x, y, w, *q = values
        expected = (-x+y-.2*w, -x-y-.2*w, x-y-.2*w, x+y-.2*w)
        allocator_match = all(abs(a-b) <= .01 for a,b in zip(expected,q))
        dt = delta(stamp, edge)
        mode = modes.get(before)
        if before != after or before & 1:
            verdict = "publication_overlap"
        elif not allocator_match:
            verdict = "allocator_mismatch"
        elif mode is None:
            verdict = "no_follow_publish"
        elif mode[0] > dt or tuple(mode[-3:]) != (x, y, w):
            verdict = "publish_mismatch"
        else:
            verdict = "matched"
        out.append((cycle, dt * 1000 / hz, before, after, verdict, *values,
                    *((mode[0] * 1000 / hz, *mode[1:]) if verdict == "matched" else ())))
    return out

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("primary_a")
    parser.add_argument("primary_b")
    parser.add_argument("primary_base", type=lambda x: int(x, 0))
    parser.add_argument("sync_a")
    parser.add_argument("sync_b")
    parser.add_argument("sync_base", type=lambda x: int(x, 0))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.suffix.lower() != ".csv":
        raise SystemExit("output must use .csv")
    primary_output = args.output.with_name(args.output.stem + ".primary.csv")
    subprocess.run([sys.executable, str(Path(__file__).with_name("parse_trace.py")),
                    args.primary_a, hex(args.primary_base), str(primary_output), args.primary_b],
                   check=True)
    primary = paired(args.primary_a, args.primary_b, args.primary_base, 60600)
    sync = paired(args.sync_a, args.sync_b, args.sync_base, SIZE)
    rows = decode(sync, primary)
    with args.output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("cycle", "allocator_ms", "seq_before", "seq_after", "match",
                         "X", "Y", "W", "q0", "q1", "q2", "q3", "publish_ms",
                         "yaw_ref", "yaw_err", "yaw_err_ramped", "yaw_err_filtered",
                         "angle_out", "gyro_raw", "gyro_filtered", "rate_out_after_deadzone",
                         "W_smooth", "published_X", "published_Y", "published_W"))
        writer.writerows(rows)

if __name__ == "__main__":
    main()
