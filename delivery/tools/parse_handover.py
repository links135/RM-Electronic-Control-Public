"""Compare two CHO1 Keil dumps and export the handover ring chronologically."""
import argparse
import csv
import struct

from parse_trace_sync import paired

ROW = struct.Struct("<III6hf6H4B")
CAPACITY = 16
SIZE = 20 + ROW.size * CAPACITY


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("first")
    parser.add_argument("second")
    parser.add_argument("base", type=lambda x: int(x, 0))
    parser.add_argument("run", type=int, help="run ID from the validated primary log")
    parser.add_argument("output")
    args = parser.parse_args()
    data = paired(args.first, args.second, args.base, SIZE)
    magic, version, run, count, peak = struct.unpack_from("<5I", data)
    if magic != 0x314f4843 or version not in (2, 3) or run != args.run or not count:
        parser.error("missing CHO1 rows, wrong format or different trial")
    print(f"peak_gate_cycles={peak}")
    ring_start = 2 if version == 3 else 1
    ring_size = CAPACITY - ring_start
    retained = [0, *range(max(1, count - ring_size), count)]
    slots = [ring_start + (n - 1) % ring_size if n else 0 for n in retained]
    if version == 3:
        block = ROW.unpack_from(data, 20 + ROW.size)
        if block[-3]:
            if block[-4] != 3 or block[-3] not in (5, 6, 7, 8, 9):
                parser.error("invalid first HO_BLOCK record")
            print(f"first_block_cycle={block[1]} reason={block[-3]} detail={block[-1] >> 1} ages_ms={block[10:16]}")
            slots.append(1)
            origin = ROW.unpack_from(data, 20)[0]
            slots.sort(key=lambda slot: (ROW.unpack_from(data, 20 + ROW.size * slot)[0] - origin) & 0xffffffff)
    with open(args.output, "w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("stamp", "cycle", "epoch", "rpm0", "rpm1", "rpm2", "rpm3",
                         "stick_x", "stick_y", "gyro_z", "age0_ms", "age1_ms",
                         "age2_ms", "age3_ms", "gyro_age_ms", "yaw_age_ms",
                         "state", "reason", "fresh_mask", "dwell_tracking"))
        for slot in slots:
            writer.writerow(ROW.unpack_from(data, 20 + ROW.size * slot))


if __name__ == "__main__":
    main()
