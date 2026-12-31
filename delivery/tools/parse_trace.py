"""Decode a frozen chassis V2.6/V2.7 HEX export, Python standard library."""
import csv
import math
import struct
import sys
from pathlib import Path
import hashlib
import json
import runpy
import zlib

def read_hex(path, base):
    buf = bytearray(60600)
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

if len(sys.argv) not in (4,5):
    raise SystemExit("parse_trace.py input.hex 0xBASE output.csv [second.hex]")
base = int(sys.argv[2],0)
def export_info(path):
    path=Path(path)
    return dict(name=path.name,mtime_ns=path.stat().st_mtime_ns,
                file_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
exports=[export_info(sys.argv[1])]
data = read_hex(sys.argv[1],base)
if len(sys.argv) == 5:
    if Path(sys.argv[1]).samefile(sys.argv[4]) or read_hex(sys.argv[4],base) != data:
        raise SystemExit("two distinct matching exports required")
    exports.append(export_info(sys.argv[4]))
else:
    print("single file only: repeat read unverified")
print("SHA256",hashlib.sha256(data).hexdigest())
head = struct.unpack_from("<48I",data)
magic, version, hs, rs, cap, count, nxt, state, run, hz, wheel, trigger, kind, overwritten, dropped, status = head[:16]
if version not in (26, 27) or (magic, hs, rs, cap, state) != (0x31474F4C, 576, 48, 1200, 3):
    raise SystemExit("wrong layout or not frozen")
if not (0 < count <= cap and nxt == (count + overwritten) % cap
        and (count == cap or not overwritten) and wheel < 4 and hz == 168000000
        and not dropped and not status & 4):
    raise SystemExit("invalid header, clock or loss")
meta = struct.unpack_from("<16I", data, 192)
mode_count, pending, pending_stamp, overflow, hooks, stack, commit, armed, late, frames, arm, pending_count, edge_ms, r0, r1, crc = meta
raw = data[:544]
raw[28:32] = raw[252:256] = bytes(4)
if zlib.crc32(raw) != crc:
    raise SystemExit("device header CRC")
extra = struct.unpack_from("<32I", data, 448)
(age_trigger, age_freeze, age_max, timeouts, timeout_ms, trial, mode_id, motion_id,
 depth, drain, stack_max, stack_total, zero, restart, last_ms, freeze_ms,
 active, last_mode, arm_delay, resets) = extra[:20]
freeze_cost, header_cost, final_work, final_period, final_drain, final_stack, final_commit, tail_crc = extra[24:]
if zlib.crc32(data[544:572]) != tail_crc:
    raise SystemExit("timing CRC")
before, queue_wait, exit_wait, first_overflow = extra[20:24]
if (trial & ~63 or before > head[27] or exit_wait > queue_wait or depth>16 or mode_id>frames or motion_id>frames
        or age_freeze > age_max or age_trigger > age_max
        or (freeze_ms - last_ms if frames else freeze_ms - armed) % 2**32 != age_freeze
        or final_period == 0 or final_period >= 0x80000000 or final_work > final_period
        or freeze_cost > final_work or header_cost > freeze_cost):
    raise SystemExit("invalid trial or timing metadata")
total = count + overwritten
seal_cost,seal_work,seal_period,timeout_row,warning_row,seal_crc=struct.unpack_from("<6I",data,60576)
if (zlib.crc32(data[60576:60596])!=seal_crc or
        not 0 < seal_period < 0x80000000 or not seal_cost<=seal_work<=seal_period):
    raise SystemExit("invalid seal timing or CRC")
if (not zero and (r0 or r1)) or (zero and kind and (r0-head[16])%2**32!=r1):
    raise SystemExit("invalid target timestamp")
allowed_arms = (1, 2, 5) if version == 27 else (1, 2)
exit_mode = 3 if arm == 5 else 1
if (status & ~127 or arm not in allowed_arms or (kind and kind != arm)
        or head[20] > total or head[43] > total or head[44] > total
        or mode_count > frames or head[17] > frames or pending > frames
        or bool(pending) != bool(status & 64) or bool(pending_count) != bool(pending)
        or (kind and (edge_ms-armed) % 2**32 >= 60000)):
    raise SystemExit("inconsistent acquisition summary")
events = [struct.unpack_from("<3I",data,256+12*(i%16))
          for i in range(max(0,mode_count-16),mode_count)]
last = 0
for stamp,frame,desc in events:
    if not last < frame <= frames or desc & ~0xff03ff:
        raise SystemExit("invalid mode history")
    if frame == head[17] and (stamp != head[16] or desc & 255 != exit_mode):
        raise SystemExit("edge does not match mode history")
    last = frame
for i in range(count):
    slot = (nxt-count+i) % cap
    pos = hs + slot * rs
    if zlib.crc32(data[pos:pos+rs]) & 65535 != struct.unpack_from("<H", data, 58176+2*slot)[0]:
        raise SystemExit(f"device record CRC at {i}")
reason = head[47]
if reason not in (1,2,3) or (reason == 1) != (not status & 2) or (reason == 3 and kind):
    raise SystemExit("inconsistent freeze reason")
rows = [struct.unpack_from("<6I6f", data, hs + ((nxt-count+i) % cap)*rs) for i in range(count)]
marks = [i for i,r in enumerate(rows) if r[5] & 32]
if kind:
    if (len(marks) != 1 or rows[marks[0]][0] != trigger or not head[17]
            or (not status & 2 and marks[0] > 100) or (marks[0] < 100) != bool(status & 1)
            or count - marks[0] > 1100 or (not status & 2 and count - marks[0] != 1100)):
        raise SystemExit("inconsistent trigger or window")
    r = rows[marks[0]]
    if kind == 2 and (r[6] != 0 or abs(r[7]) >= 500 or r[5] & (4|16|64) or not r[5] & 128):
        raise SystemExit("invalid low-speed trigger")
elif marks or trigger or not status & 2:
    raise SystemExit("unexpected trigger or missing freeze reason")
def delta(a, b):
    return (a-b) & 0xffffffff

for i,r in enumerate(rows):
    f = r[5]
    if i and (delta(r[0],rows[i-1][0]) != 1 or not 0 < delta(r[1],rows[i-1][1]) < 0x80000000):
        raise SystemExit("cycle gap or ambiguous time")
    if i and delta(rows[i-1][4],rows[i-1][1]) > delta(r[1],rows[i-1][1]):
        raise SystemExit("overlapping control cycles")
    if (not f & 1 or bool(f & 2) == bool(f & 4) or not all(map(math.isfinite,r[6:]))
            or not delta(r[2],r[1]) <= delta(r[3],r[1]) <= delta(r[4],r[1]) < 0x80000000
            or (f & 64 and f >> 7) or (not f & 64 and f >> 8 >= hz // 1000 * 10)):
        raise SystemExit(f"invalid row {i}")
failures = sum(not (r[5] & 8) for r in rows)
if not failures <= head[20] <= failures + overwritten:
    raise SystemExit("CAN failure count disagrees with retained rows")
if kind:
    mark = rows[marks[0]]
    if delta(mark[2], head[16]) >= 0x80000000:
        raise SystemExit("edge after PID sample or ambiguous clock")
    if events and events[0][1] <= head[17] and not any(e[1] == head[17] for e in events):
        raise SystemExit("missing edge in retained mode history")
if (not 0 <= timeout_row <= warning_row <= total+1 or bool(timeout_row)!=bool(timeouts)
        or (age_max>=30 or any(head[33:36])) and not warning_row):
    raise SystemExit("invalid RC observation ordinals")
window_loss=timeout_row>overwritten or age_freeze>=100 or age_trigger>=100 or bool(trial&4)
rc_history=dict(arm_timeouts=timeouts,arm_gaps=head[18],arm_max_age_ms=age_max,
                last_timeout_row=timeout_row,last_warning_row=warning_row,
                first_retained_row=overwritten+1,window_loss=window_loss,
                window_warning=warning_row>overwritten,trial_loss=bool(trial&4))
issues = []
if not kind or status & (1|2|8|64) or overflow or head[20] or any(head[36:40]):
    issues.append("incomplete/ambiguous event, loss or CAN fault")
if any(r[5] & (4|16|64) for r in rows):
    issues.append("tuner, changed PID inputs or uncertain feedback")
if window_loss:
    issues.append("RC timeout including trailing silence")
invalid=[]
if not zero:invalid.append("target_never_zero")
if last_mode!=exit_mode or mode_id:invalid.append("ordinary_mode_not_held")
if restart or motion_id:invalid.append("restart_or_stick")
if window_loss:invalid.append("rc_timeout")
if kind and any(i >= head[17] and (d&255 != exit_mode or not d&256) for _,i,d in events):
    invalid.append("mode_or_stick_history")
if zero and any(r[6] != 0 for r in rows if delta(r[0],zero) < 0x80000000):
    invalid.append("wheel_target_restarted")
grade = "C" if issues else "A"
if seal_work>=hz//1000 or seal_period>=hz//500 or warning_row>overwritten or final_period >= hz//500 or final_work >= hz//1000 or len(sys.argv) != 5 or status or head[43] or head[44] or mode_count > 16 or late:
    if grade == "A":
        grade = "B"
    issues.append("single file, warning, timing or sequence exception")
analysis=runpy.run_path(str(Path(__file__).with_name("trace_analysis.py")))
grade,feedback,trial_info=analysis["analyze"](rows,hz,head[16],kind,trial,grade,issues,invalid)
trial_info["target_zero_ms"]=r1*1000/hz if zero and kind and arm_delay<12000 else None
timing=dict(seal_us=seal_cost*1e6/hz,seal_work_us=seal_work*1e6/hz,seal_period_us=seal_period*1e6/hz,
            period_before_freeze_us=before*1e6/hz,freeze_period_us=final_period*1e6/hz,
            peak_period_us=max(head[27],final_period,seal_period)*1e6/hz,
            queue_wait_max_us=queue_wait*1e6/hz,exit_wait_us=exit_wait*1e6/hz if head[17] else None,
            first_overflow_ms=first_overflow if overflow else None,
            freeze_us=freeze_cost*1e6/hz,header_crc_us=header_cost*1e6/hz,
            work_us=final_work*1e6/hz,stack_us=final_stack*1e6/hz,
            commit_us=final_commit*1e6/hz,drain_us=final_drain*1e6/hz)
report=Path(sys.argv[3]).with_suffix(".json")
if report.exists() or report.resolve()==Path(sys.argv[3]).resolve():
    raise SystemExit("choose a new CSV and JSON filename")
print("RC history",rc_history)
print("quality",grade,issues)
print("feedback",feedback)
print("trial",trial_info)
print("timing",timing)
print(dict(zip("age_trigger age_freeze age_max timeouts timeout_ms trial mode_id motion_id queue_peak drain_max stack_max stack_total zero restart last_ms freeze_ms active last_mode arm_delay resets".split(),extra[:20])))
print(dict(zip("freeze_us header_crc_us final_work_us final_period_us final_drain_us final_stack_us final_commit_us".split(),
               [x*1e6/hz for x in extra[24:31]])))
print("events (stamp,rx_id,mode,center,gap,seq)",[(t,i,d&255,(d>>8)&1,(d>>9)&1,d>>16) for t,i,d in events])
print(dict(zip("mode_count pending_id pending_stamp overflow max_hook_sum stack_words max_commit armed_ms late frames arm pending_count edge_ms".split(),meta[:13])))
print(dict(zip("run hz wheel trigger kind overwritten dropped status exit_stamp exit_rx_id gaps rejected tx_fail tx_error tx_esr tx_tsr max_begin max_end max_to_tx max_period fb0 fb1 fb2 fb3 rc_max_ms rc_short rc_seq_jump rc_repeat rx_err1 rx_err2 bad1 bad2 irq1 irq2 max_work work_over period_long max_pid_hook settle_late freeze_reason".split(),head[8:])))
with open(sys.argv[3],"x",newline="",encoding="utf-8") as out:
    w = csv.writer(out)
    w.writerow("cycle,elapsed_us,period_us,hal_us,flags,target,rpm,sum1,out1,sum2,out2,fb_age_us,t_begin,t_pid,t_req,t_ret".split(","))
    ticks = 0
    for i,r in enumerate(rows):
        step = delta(r[1],rows[i-1][1]) if i else 0
        ticks += step
        f = r[5]
        w.writerow([r[0],ticks*1e6/hz,step*1e6/hz if i else "",delta(r[4],r[3])*1e6/hz,f&255,
                    *r[6:10],*(r[10:12] if f&2 else ["",""]),"" if f&64 else (f>>8)*1e6/hz,*r[1:5]])

with report.open('x',encoding='utf8') as out:
    json.dump(dict(version=version,run=run,wheel=wheel,trigger_kind=kind,
                   arm_kind=arm,exit_mode=exit_mode,
                   sha256=hashlib.sha256(data).hexdigest(),dual_read=len(sys.argv)==5,
                   data_quality=grade,trial_validity=trial_info["validity"],trial_outcome=trial_info["outcome"],
                   quality=grade,issues=issues,feedback=feedback,trial=trial_info,
                   timing=timing,rc_history=rc_history,exports=exports,
                   independent_reads_verified=False,thresholds=analysis["LIMITS"],events=events),
              out,indent=2,allow_nan=False)
