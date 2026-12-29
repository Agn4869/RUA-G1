"""Run acceptance scenarios against only the isolated office worker."""
import sys
import json
import subprocess
from pathlib import Path
from time import monotonic

folder=Path(sys.argv[1])
cases=sys.argv[2:] or ["absolute","relative","replace","cancel","blocked","unreachable","pose","cloud","clock","node","arm","yaw","detour","bend"]
for case in cases:
    proc=subprocess.Popen([sys.executable,"-B",str(Path(__file__).with_name("nav_sim.py")),str(folder),"--test"]+(["--bend"] if case=="bend" else []),
                          text=True,stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    def send(op, **kw):
        print(json.dumps(dict(op=op,**kw)),file=proc.stdin,flush=True)
    t=monotonic()
    changed=False
    result=[]
    with (folder/(case+".jsonl")).open("w") as log:
        for line in proc.stdout:
            if not line.startswith("{"):
                continue
            log.write(line)
            d=json.loads(line)
            ev=d["event"]
            if ev not in ("state","path"):
                result.append(d)
            if ev=="ready":
                if case=="bend":
                    send("go",x=-.25,y=3.55)
                elif case=="detour":
                    send("go",x=.65,y=4.05)
                elif case=="relative":
                    send("relative",x=1.)
                elif case=="unreachable":
                    send("go",x=0.,y=0.)
                else:
                    send("go",x=-.65,y=3.15)
                    if case=="cancel":
                        send("go",x=-.65,y=3.15)
            if ev=="state" and d["pose"][0]>-2.23 and not changed:
                changed=True
                if case=="replace":
                    send("go",x=-1.45,y=3.15)
                if case=="cancel":
                    send("stop")
                if case=="blocked":
                    send("block")
                if case in ("pose","cloud","clock","node","arm","yaw"):
                    send("fault",kind=case)
            if (ev=="result" and (case!="replace" or d["status"]!=5)
                    or ev=="reject" and d["reason"]!="duplicate" or monotonic()-t>36):
                send("exit")
        print(case,proc.wait(),round(monotonic()-t,1),result,flush=True)
