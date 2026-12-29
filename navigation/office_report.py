"""Check recorded action results independently from Nav2 and GUI messages."""
from pathlib import Path
import json
import math
import sys


def evaluate(path):
    events=[]
    speeds=[]
    positions=[]
    paths=0
    for line in path.open(encoding="utf8"):
        row=json.loads(line)
        if row["event"]=="state":
            positions.append(row["pose"])
            speeds.append(row["speed"])
        elif row["event"]=="path":
            paths+=int(bool(row["points"]))
        else:
            events.append(row)
    results=[e for e in events if e["event"]=="result"]
    reasons=[e.get("reason") for e in events]
    statuses=[e["status"] for e in results]
    errors=[math.dist(e["pose"][:2],e["goal"][:2]) for e in results]
    ok=bool(speeds) and all(0<=v<=.25 and abs(w)<=.35 and not(v and w) for v,w in speeds)
    ok=ok and bool(events) and events[-1].get("speed")==[0.,0.]
    case=path.stem
    if case in ("absolute","relative","replace","bend"):
        ok=ok and paths>0 and statuses==([5,4] if case=="replace" else [4])
        ok=ok and results[-1]["reached"] and errors[-1]<=.09 and results[-1]["yaw_error"]<=.15
        if case=="bend":
            ok=ok and min(p[1] for p in positions)<3.4
    elif case=="unreachable":
        ok=ok and "unsafe" in reasons and all(s==[0.,0.] for s in speeds)
    else:
        expected=dict(cancel="user",pose="stale",clock="stale",cloud="stale",yaw="YAW_STOP",
                      arm="ARM_NOT_RELEASED",detour="blocked")
        ok=ok and any(v for v,w in speeds) and all(not e["reached"] for e in results)
        if case in expected:
            ok=ok and statuses==[5] and expected[case] in reasons
            if case=="cancel":
                ok=ok and "duplicate" in reasons
        elif case=="node":
            ok=ok and statuses in ([],[5],[6]) and "accepted" in [e["event"] for e in events]
        elif case=="blocked":
            ok=ok and statuses in ([5],[6]) and positions[-1][0]<-1.8
        else:
            raise ValueError(case)
    return dict(case=case,passed=bool(ok),statuses=statuses,paths=paths,
                errors_m=[round(e,4) for e in errors],events=events)


if __name__=="__main__":
    rows=[evaluate(p) for p in sorted(Path(sys.argv[1]).glob("*.jsonl"))]
    print(json.dumps(rows,indent=2))
    sys.exit(0 if rows and all(r["passed"] for r in rows) else 1)
