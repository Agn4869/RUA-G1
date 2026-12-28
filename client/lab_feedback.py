"""Record the existing UI telemetry after arm preview without extra robot traffic."""
from datetime import datetime
from pathlib import Path
import math
import time
import csv


class Feedback:
    def __init__(self):
        self.until = 0
        self.path = None

    def start(self, plan):
        self.until = 0
        if plan["kind"] != "arm":
            return
        self.targets = {12+i:math.degrees(b) for i,(a,b) in enumerate(zip(plan["start"],plan["target"])) if abs(a-b)>1e-7}
        if not self.targets:
            return
        self.start_time = time.monotonic()
        self.until = self.start_time + 60
        self.path = Path(__file__).resolve().parents[1]/"audit"/"feedback"/datetime.now().strftime("%Y%m%d-%H%M%S-%f.csv")
        self.last_tick = None

    def sample(self, state):
        now = time.monotonic()
        if now >= self.until:
            return ""
        b = state.get("body")
        if not b or self.last_tick == b["tick"]:
            return ""
        rows=[]
        for j, goal in self.targets.items():
            actual = math.degrees(b["q"][j])
            rows.append([round(now-self.start_time,3),b["tick"],int(state["arm_enabled"]),int(state["busy"]),
                         int(state["latched"]),j,round(goal,3),round(actual,3),round(actual-goal,3),
                         round(math.degrees(b["dq"][j]),3)])
        try:
            self.path.parent.mkdir(parents=True,exist_ok=True)
            with self.path.open("a",newline="",encoding="utf8") as f:
                writer=csv.writer(f)
                if not f.tell():
                    writer.writerow(["elapsed_s","tick","arm_enabled","busy","latched","joint","preview_deg","actual_deg","actual_minus_preview_deg","speed_deg_s"])
                writer.writerows(rows)
        except OSError:
            self.until=0
            return "反馈文件不可写"
        self.last_tick=b["tick"]
        r=rows[0]
        return f"反馈记录中  ·  {r[5]} 轴实测 {r[7]:.2f}°  ·  预演 {r[6]:.2f}°" if len(rows)==1 else f"反馈记录中  ·  {len(rows)} 轴"
