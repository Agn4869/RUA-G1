"""Read-only CSV analysis. No command generation or automatic parameter writes."""
import csv
import json
import math
import statistics
import sys


def analyze(rows):
    # Labels must come from an independent observation (not the navigation command).
    groups={}
    for row in rows:
        trial=row["trial"]
        phase=row["observed"]
        stamp,cmd,speed=[float(row[k]) for k in ("time_s","cmd_mps","measured_mps")]
        if (not trial or phase not in ("still","moving","transition")
                or not all(map(math.isfinite,(stamp,cmd,speed))) or not 0<=cmd<=.25):
            raise ValueError("invalid sample")
        seq=groups.setdefault(trial,[])
        if seq and not 0<stamp-seq[-1][0]<=.2:
            raise ValueError("missing or unordered sample")
        seq.append((stamp,cmd,abs(speed),phase))
    idle=[]
    moving=[]
    starts={}
    for trial,seq in groups.items():
        speeds={v for _,v,_,_ in seq if v}
        if len(speeds)!=1 or seq[0][1]!=0 or seq[0][3]!="still" or seq[-1][1]!=0:
            raise ValueError("need one bounded speed plateau per trial")
        v=speeds.pop()
        plateau=[r for r in seq if r[1]]
        if (plateau[-1][0]-plateau[0][0]<1 or seq[-1][0]-plateau[-1][0]<.5
                or seq[-1][3]!="still" or any(c==0 for t,c,_,_ in seq if plateau[0][0]<t<plateau[-1][0])):
            raise ValueError("short or incomplete trial")
        idle.extend(s for _,c,s,p in seq if not c and p=="still")
        active=[s for t,_,s,p in plateau if t>=plateau[-1][0]-.5 and p=="moving"]
        success=all(p=="moving" for t,_,_,p in plateau if t>=plateau[-1][0]-.5)
        starts.setdefault(v,[]).append(success)
        if success:
            moving.extend(active)
    reliable=[v for v,trials in starts.items() if len(trials)>=3 and all(trials)]
    noise=max(idle,default=None)
    slow=min(moving,default=None)
    threshold=None
    if reliable and noise is not None and slow is not None and noise<slow:
        threshold=statistics.mean([noise,slow])
    return dict(trials={v:[sum(a),len(a)] for v,a in starts.items()},
                lowest_repeatable_mps=min(reliable,default=None),stationary_peak_mps=noise,
                slowest_moving_mps=slow,review_only_stop_mps=threshold,applied=False)


if __name__=="__main__":
    with open(sys.argv[1],encoding="utf-8-sig",newline="") as f:
        print(json.dumps(analyze(csv.DictReader(f)),indent=2))
