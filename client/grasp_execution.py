"""Operator-approved grasp stages. Only local simulation can supply nodes."""
import time
import numpy as np
from agent.scene_tool import observe_scene


def revalidate(candidate, scene):
    for k in ("can", "basket"):
        item = scene["targets"].get(k,{})
        if item.get("status") != "candidate" or np.shape(item.get("torso_m")) != (3,):
            raise ValueError("目标不再稳定，取消真实动作")
        delta = np.subtract(item["torso_m"],candidate["targets"][k]["torso_m"])
        if not np.isfinite(delta).all() or np.linalg.norm(delta) > .01:
            raise ValueError("目标已移动，请重新仿真")
    plane = scene.get("plane")
    if plane is None or not np.allclose(plane,candidate["plane"],rtol=0,atol=.015):
        raise ValueError("桌面观测已变化，请重新仿真")


STAGES = ("靠近", "合拢", "试提约 35 mm", "搬运至篮口", "松手并回位")


def assess_arrival(stage,candidate,scene):
    """Check independent RGB and depth evidence. No force or grasp claims."""
    if not scene.get("rgb_available") or scene.get("valid_frames",0)<3:
        return False,"画面不足，正在自动复核"
    targets = scene["targets"]
    boxes = scene.get("rgb_xywh",{})
    basket = targets.get("basket",{}).get("torso_m")
    can = targets.get("can",{}).get("torso_m")
    original = candidate["targets"]
    if stage in (1,2,3,4):
        for name,label in (("can","罐体"),("basket","篮口")):
            item = targets.get(name,{})
            xyz = item.get("torso_m")
            if (item.get("status")!="candidate" or np.shape(xyz)!=(3,)
                    or not np.isfinite(xyz).all()):
                return False,label+"深度不足或位置不稳定，暂停推进"
    if basket is not None and np.linalg.norm(np.subtract(basket,original["basket"]["torso_m"]))>.02:
        return False,"篮口位置变化，暂停推进"
    if stage in (1,2) and can is not None and np.linalg.norm(np.subtract(can,original["can"]["torso_m"]))>.02:
        return False,"罐体偏离规划位置，暂停推进"
    if stage==5:
        if "can" in boxes and "basket" in boxes:
            x,y,w,h = boxes["can"]
            u,v,a,b = boxes["basket"]
            if u<=x+w/2<=u+a and v<=y+h/2<=v+b:
                return True,"罐体投影在篮子范围内，尚不能确认已稳落"
        return False,"未确认入篮，请核对现场画面"
    if stage==0:
        return True,"已撤回，原位置检测到罐体" if can is not None else "已撤回，未确认罐体位置"
    if stage in (3,4) and can[2]-original["can"]["torso_m"][2]<.015:
        return False,"未观察到罐体升高至少 15 mm，暂停推进"
    if stage==4 and np.linalg.norm(np.subtract(can[:2],basket[:2]))>.10:
        return False,"罐体未到篮口附近，暂停松手"
    note = "看到红罐" if "can" in boxes else "罐体遮挡或未确认"
    if stage==1 and can is not None:
        note += "，罐心位置与预演相符"
    if stage>=2:
        note += "，视觉无法确认夹持力"
    return True,note


def execute_grasp(candidate, call, cancelled, wait, expires, started=None, owner=None):
    if cancelled() or time.monotonic() >= expires:
        raise ValueError("预演已过期或已取消")
    scene = observe_scene(lambda: call("frame"))
    revalidate(candidate,scene)
    state = call("state")
    if owner and (not state.get("holding") or not state.get("busy")):
        raise ValueError("保持状态已变化，请重新规划")
    if ((not owner and state.get("busy",True)) or state.get("latched",True) or
            not state.get("arm_enabled") or not state.get("grasp_enabled")):
        raise ValueError("设备未启用抓放、忙碌或已锁停")
    through = candidate.get("through",5)
    if (not state.get("staged_grasp") or not 1<=through<=5 or
            (not state.get("grasp_prefix") and (through<5 or owner)) or
            len(candidate["nodes"]) != (5,6,7,10,16)[through-1] or started is None):
        raise ValueError("需要新版五阶段服务和对应的预演结果")
    action = dict(kind="grasp",initial=candidate["q"],nodes=candidate["nodes"])
    extra = dict(job=owner) if owner else {}
    if through<5:
        action["through"] = through
    preview = call("step",action=action,dry_run=True,**extra)
    plan = preview.get("plan",{})
    ends = plan.get("stage_ends",[])
    route = plan.get("grasp_route",[])
    if (len(ends)!=through or ends!=sorted(set(ends)) or ends[0]<1 or
            ends[-1]*(2 if through<5 else 1)!=len(route) or plan.get("through",5)!=through or
            not preview.get("ticket") or not preview.get("dry_run") or
            not plan.get("limits_verified") or not plan.get("grasp_route") or
            plan.get("topic")!="rt/arm_sdk" or cancelled() or time.monotonic() >= expires):
        raise ValueError("未通过 Orin 复核，未执行")
    job = owner
    try:
        job = call("step",action=action,dry_run=False,ticket=preview["ticket"],**extra)["job"]
        if owner and job!=owner:
            raise ValueError("保持会话已变化")
        started(job)
        if owner:
            return dict(joined=True)  # Original worker owns the heartbeat.
        while not cancelled():
            sent_at = time.monotonic()
            status = call("beat",job=job)
            if status.get("error") or status.get("latched",True):
                raise ValueError(status.get("error") or "真机抓放中止，请检查锁停原因")
            if status["busy"] is False:
                return dict(arm_returned=True, grasp_cycle=through==5, prefix_returned=through<5)
            wait(max(0., sent_at + .04 - time.monotonic()))
        raise ValueError("已取消")
    except BaseException:
        if job and not cancelled():
            call("disconnect",job=job,cause="CLIENT_BEAT_ERROR")
        else:
            call("stop",cause="CLIENT_CANCELLED" if cancelled() else "CLIENT_BEAT_ERROR")
        raise
