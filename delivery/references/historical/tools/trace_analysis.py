"""V2.6 offline diagnostics for one selected wheel. All time thresholds in ms."""
import math
import statistics

LIMITS = dict(min_ratio=0.80, reject_ratio=0.50, warn_gap=2.5, reject_gap=5.0,
              crossing_window=20, spin_rpm=500, spin_ms=50, spin_band=0.25,
              still_rpm=50, still_ms=50, reverse_rpm=100, reverse_ms=10,
              boundary_ms=1.5, restart_rpm=80, restart_ms=3)

def percentile(values, p):
    return sorted(values)[math.ceil(len(values)*p)-1] if values else None

def signed(t, origin):
    return ((t-origin+0x80000000)&0xffffffff)-0x80000000

def analyze(rows, hz, edge, kind, trial, grade, issues, invalid=()):
    cfg=LIMITS
    ms=1000/hz
    samples=[]
    longest=repeat=0
    ages=[]
    for r in rows:
        flags=r[5]
        if not flags & 64:
            ages.append((flags>>8)*ms)
        if flags & 128 and not flags & 64:
            repeat=0
            # Use the CAN feedback callback time, not the control read time.
            samples.append((signed(r[2]-(flags>>8),edge)*ms,r[7]))
        else:
            repeat+=1
            longest=max(longest,repeat)
    gaps=[b[0]-a[0] for a,b in zip(samples,samples[1:])]
    ratio=len(samples)/len(rows)
    if any(g<=0 for g in gaps):
        raise SystemExit("non-monotonic feedback timestamps")
    worst=max(gaps,default=0)
    post=[s for s in samples if s[0]>=0] if kind else []
    pre=[s for s in samples if -100<=s[0]<0] if kind else []
    median=statistics.median(v for _,v in pre) if pre else 0
    sign=1 if median>=0 else -1
    # Check every band transition, real zero crossing and reverse peak.
    # Count new callback times against local control opportunities.
    centers=set()
    bursts=[]
    still=None
    stops=[]
    rebounds=[]
    moving=None
    prev=None
    for i,(t,v) in enumerate(post):
        v*=sign
        if prev is None or (v>0)!=(prev>0) or (v<0)!=(prev<0) or (abs(v)<=cfg["still_rpm"])!=(abs(prev)<=cfg["still_rpm"]):
            centers.add(t)
        if v<=-cfg["reverse_rpm"]:
            if prev is None or prev>-cfg["reverse_rpm"]:
                bursts.append([])
            bursts[-1].append(i)
        if abs(v)<=cfg["still_rpm"]:
            moving=None
            if still is None:still=t
            if t-still>=cfg["still_ms"] and (not stops or stops[-1]!=still):
                stops.append(still)
                centers.add(t)
        else:
            still=None
            # Require continuous fresh high readings before enabling hysteresis.
            if moving and not moving["confirmed"] and (
                    abs(v)<cfg["restart_rpm"] or t-moving["end_ms"]>cfg["boundary_ms"]):
                moving=None
            if stops and moving is None and abs(v)>=cfg["restart_rpm"]:
                moving=dict(start_ms=t,peak_rpm=abs(v),end_ms=t,confirmed=False)
            if moving:
                moving.update(end_ms=t,peak_rpm=max(moving["peak_rpm"],abs(v)))
                if not moving["confirmed"] and t-moving["start_ms"]>=cfg["restart_ms"]:
                    moving["confirmed"]=True
                    rebounds.append(moving)
                    centers.update((moving["start_ms"],t))
        prev=v
    events=[]
    for indices in bursts:
        first,last=indices[0],indices[-1]
        burst=[(post[i][0],-post[i][1]*sign) for i in indices]
        start,end=burst[0][0],burst[-1][0]
        peak_time,peak=max(burst,key=lambda x:x[1])
        centers.update((start,end,peak_time))
        pairs=list(zip(burst,burst[1:]))
        gap=max((b-a for (a,_),(b,_) in pairs),default=0)
        left=start-post[first-1][0] if first else None
        right=post[last+1][0]-end if last+1<len(post) else None
        truncated=left is None or right is None
        lower=end-start
        upper=None if truncated else lower+left+right
        sparse=max(gap,left or 0,right or 0)>cfg["boundary_ms"]
        if truncated:category="reverse_unfinished"
        elif len(indices)==1:category="single_sample_reverse"
        elif sparse or lower<cfg["reverse_ms"]<upper:category="reverse_uncertain"
        elif lower>=cfg["reverse_ms"]:category="reverse"
        else:category="reverse_pulse"
        confirmed=category in ("reverse","reverse_pulse")
        angle=sum((b-a)*(v+w)*0.003 for (a,v),(b,w) in pairs)
        events.append(dict(start_ms=start,end_ms=end,peak_rpm=peak,
                           reverse_sample_count=len(indices),category=category,
                           reverse_confirmed=confirmed,event_truncated=truncated,
                           post_event_coverage_ms=post[-1][0]-end,
                           duration_lower_ms=lower,duration_upper_ms=upper,
                           duration_ms=lower if confirmed else None,
                           pulse=category=="reverse_pulse" if confirmed else None,
                           angle_deg=angle if confirmed else None,max_gap_ms=gap,
                           left_gap_ms=left,right_gap_ms=right,sparse=sparse))
    win=cfg["crossing_window"]
    windows=[]
    for t in sorted(centers):
        segment=[r for r in rows if abs(signed(r[2],edge)*ms-t)<=win]
        fresh=sum((r[5]&192)==128 and abs(signed(r[2]-(r[5]>>8),edge)*ms-t)<=win for r in segment)
        windows.append((t,fresh/len(segment) if segment else 0))
    local=min((x[1] for x in windows),default=None)
    coverage=min(ratio,local if local is not None else 1.0)
    if coverage<cfg["reject_ratio"] or worst>=cfg["reject_gap"] or longest>=5:
        grade="C"
        issues.append("feedback sparse globally or near motion transition")
    elif coverage<cfg["min_ratio"] or worst>=cfg["warn_gap"] or longest>=2 or any(e["sparse"] for e in events):
        if grade=="A": grade="B"
        issues.append("feedback cadence warning")
    metrics=dict(fresh=len(samples),rows=len(rows),fresh_ratio=ratio,
                 repeat_rows=sum(not (r[5]&192) for r in rows),
                 unknown_rows=sum(bool(r[5]&64) for r in rows),
                 longest_without_new=longest,max_age_ms=max(ages,default=None),
                 p95_gap_ms=percentile(gaps,.95),p99_gap_ms=percentile(gaps,.99),
                 max_gap_ms=max(gaps,default=None),near_stop_ratio=local,critical_windows=windows)
    reasons=list(invalid)
    if not kind:reasons.append("no_trigger")
    if trial&1:reasons.append("mode_changed")
    if trial&(2|16|32):reasons.append("new_motion")
    if trial&4:reasons.append("link_loss")
    if trial&8:reasons.append("target_not_zero_in_time")
    if not pre or pre[-1][0]-pre[0][0]<cfg["spin_ms"] or pre[-1][0]<-cfg["reject_gap"]:
        reasons.append("pre_window_short")
    elif abs(median)<cfg["spin_rpm"]:reasons.append("initial_speed_low")
    elif any(abs(v-median)>abs(median)*cfg["spin_band"] for _,v in pre):
        reasons.append("initial_speed_unstable")
    settled=still if stops and stops[-1]==still else None
    sustained=next((e["start_ms"] for e in events if e["category"]=="reverse"),None)
    unresolved=next((key for key in ("reverse_unfinished","reverse_uncertain","single_sample_reverse")
                     if any(e["category"]==key for e in events)),None)
    truncated=any(e["event_truncated"] for e in events) or moving is not None
    if grade=="C":label="insufficient_evidence"
    elif not kind or not post or post[-1][0]<cfg["still_ms"]:label="window_short"
    elif abs(median)<cfg["spin_rpm"]:label="initial_speed_low"
    elif unresolved:label=unresolved
    elif moving is not None:label="rebound_unfinished"
    elif sustained is not None:label="reverse" if settled is not None else "reverse_unsettled"
    elif events:label="reverse_pulse"
    elif rebounds:label="rebound"
    elif settled is not None:label="settled"
    elif still is not None:label="window_short"
    elif min(v*sign for _,v in post)>=cfg["spin_rpm"]:label="continued_rotation"
    else:label="unsettled"
    if label=="window_short":reasons.append(label)
    valid="invalid" if reasons else ("unknown" if grade=="C" else "valid")
    quantitative=grade=="A" and valid=="valid" and label!="unsettled" and not unresolved and not truncated
    info=dict(pre_rpm=median,pre_samples=len(pre),post_samples=len(post),
              first_settled_ms=stops[0] if stops else None,settled_ms=settled,
              reverse_ms=sustained,peak_reverse_rpm=max([0]+[-v*sign for _,v in post]),
              reverse_count=len(events),reverse_events=events,
              event_truncated=truncated,
              reverse_confirmed=bool(events) and not unresolved,
              reverse_duration_ms=None if unresolved else sum(e["duration_ms"] for e in events),
              reverse_angle_deg=sum(e["angle_deg"] for e in events) if quantitative else None,
              rebound_count=len(rebounds),rebounds=rebounds,
              validity=valid,reasons=reasons,outcome=label,quantitative=quantitative)
    if not quantitative:
        for e in events:e["angle_deg"]=None
    return grade,metrics,info
