"""Snapshot-only local grasp tools. No transport, robot handle or command output."""
from pathlib import Path
import sys
import numpy as np
import mujoco as mj
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

_sim = str(Path(__file__).resolve().parents[1] / "sim")
sys.path.insert(0, _sim)
try:
    import agent_sim as sim
finally:
    sys.path.remove(_sim)


class Snapshot:
    def __init__(self, scene, joints):
        self.q = np.asarray(joints, float)
        if self.q.shape != (29,) or not np.isfinite(self.q).all():
            raise ValueError("缺少本次实测的 29 轴起姿")
        if scene.get("frame") != "torso_link" or not scene.get("plane"):
            raise ValueError("未确认桌面，取消预演")
        for key in ("can", "basket"):
            if scene["targets"].get(key, {}).get("status") != "candidate":
                raise ValueError("需要稳定的罐心和篮口深度，请重新识别")
        can, basket = [np.asarray(scene["targets"][k]["torso_m"]) for k in ("can","basket")]
        plane = np.asarray(scene["plane"])
        n, h = plane[:3], plane[3]
        if not np.isfinite(np.r_[plane,can,basket]).all() or n[2] < .9 or abs(n@can-h-.058) > .015:
            raise ValueError("桌面和罐体高度不一致")
        n = n/np.linalg.norm(n)
        full = mj.MjModel.from_xml_path(str(sim.virtual.XML))
        state = mj.MjData(full)
        state.qpos[-29:] = self.q
        mj.mj_forward(full,state)
        body = state.body("torso_link")
        self.origin = o = body.xpos.copy()
        R = body.xmat.reshape(3,3)
        x = np.array([1.,0,0])-n*n[0]
        x /= np.linalg.norm(x)
        self.B = B = R @ np.column_stack([x,np.cross(n,x),n])
        quat = np.roll(Rotation.from_matrix(B).as_quat(),1)
        def base(p):
            return o + R @ (p+n*(h-n@p))
        def augment(root):
            sim.scene(root)
            world = root.find("worldbody")
            for leg in world.findall("geom"):
                if leg.get("name","").startswith("leg"):
                    world.remove(leg)
            table = world.find("geom[@name='table']")
            # Estimated envelope, not a measured table edge.
            table.set("pos",sim.vec(base(np.array([.55,0,0]))-.10*B[:,2]))
            table.set("quat",sim.vec(quat))
            table.set("size",".36 .75 .10")
        self.m = m = sim.virtual.build(augment,self.q)
        self.center = base(can)+sim.H*B[:,2]
        self.basket_center = base(basket)
        self.start = np.r_[self.q[15:],self.basket_center,quat,self.center,quat]
        self.table = m.geom("table").id
        self.can = m.geom("can_collision").id
        self.arms = {i for i in range(m.ngeom)
                     if m.body(m.geom_bodyid[i]).name.startswith(("left_","right_"))
                     and any(k in m.body(m.geom_bodyid[i]).name for k in ("shoulder","elbow","wrist","rubber","forearm"))
                     and (m.geom_contype[i] or m.geom_conaffinity[i])}
        self.arms.update(i for i in range(m.ngeom) if "_rubber_part" in m.geom(i).name)


def plan_grasp(s, opening=.103, height=.023, shift=0.):
    """Plan a two-palm grasp, basket transfer, release and retreat."""
    ik = sim.IK(s.m)
    # Mirrored palm yaw in the table frame. Large toe-out pulls the wrist
    # housings together when the elbows rotate during the lift.
    yaw = .025
    ik.orient = [s.B @ Rotation.from_euler("z", side*yaw).as_matrix()
                 for side in (1, -1)]
    def mirror(a):
        return np.r_[a,np.array(a)*[1,-1,-1,1,-1,1,-1]]
    nodes = [s.q[15:], mirror([.25,1.31,0,1.40,0,0,0]),
             mirror([-1,1.05,0,.26,0,.6,0]), mirror([-1.1,.45,0,-.3,0,1.15,0])]
    errors = []
    def solve_at(target_center, half, rise=0., above=False, xy_offset=(0., 0.), min_out=-.08):
        goal = target_center + np.array([[xy_offset[0], half+shift+xy_offset[1], height+rise],
                                          [xy_offset[0], -half+shift+xy_offset[1], height+rise]]) @ s.B.T
        if above:
            goal += np.array([[-.03,.03,.16],[.015,-.008,.12]])@s.B.T
        ik.q = nodes[-1].copy() if len(nodes) > 4 else sim.IK(s.m).q
        q, err = ik.solve(goal, 180)
        if err > .005 or q[8] > min_out or q[1] < .08:
            lo_l,hi_l = ik.lo[:7]+.015,ik.hi[:7]-.015
            lo_l[1] = .08
            seed_l = np.array([-.7,.2,-.7,.6,0.,-.1,.8])
            if q[1] < .08:
                def loss_l(x):
                    ik.d.qpos[:14] = np.r_[x,q[7:]]
                    mj.mj_fwdPosition(s.m,ik.d)
                    rot = ik.d.site_xmat[ik.ids[0]].reshape(3,3)
                    return np.r_[ik.d.site_xpos[ik.ids[0]]-goal[0],
                                 .015*(rot-ik.orient[0]).ravel(),.002*(x-seed_l)]
                best_l = min((least_squares(loss_l,np.clip(init,lo_l,hi_l),bounds=(lo_l,hi_l),max_nfev=90)
                              for init in (seed_l,q[:7],nodes[-1][:7])),key=lambda r:r.cost)
                q[:7] = best_l.x
            lo,hi = ik.lo[7:]+.015,ik.hi[7:]-.015
            hi[1] = min_out
            seed = np.array([-.7,-.2,.7,.6,0.,.1,-.8])
            def loss(x):
                ik.d.qpos[:14] = np.r_[q[:7],x]
                mj.mj_fwdPosition(s.m,ik.d)
                rot = ik.d.site_xmat[ik.ids[1]].reshape(3,3)
                return np.r_[ik.d.site_xpos[ik.ids[1]]-goal[1],
                             .015*(rot-ik.orient[1]).ravel(),.002*(x-seed)]
            best = min((least_squares(loss,np.clip(init,lo,hi),bounds=(lo,hi),max_nfev=90)
                        for init in (seed,q[7:],nodes[-1][7:])),key=lambda r:r.cost)
            q[7:] = best.x
        ik.d.qpos[:14] = q
        mj.mj_fwdPosition(s.m,ik.d)
        errors.append(float(np.linalg.norm(ik.d.site_xpos[ik.ids]-goal,axis=1).max()))
        nodes.append(q)

    press = .038  # TCP half-spacing in metres; contact remains physics-driven.
    rim_local_z = float((s.basket_center - s.center) @ s.B[:, 2]) + sim.RIM
    clear_rise = max(.18, rim_local_z + .135)
    can_xy = (s.center - s.origin) @ s.B[:, :2]
    bask_xy = (s.basket_center - s.origin) @ s.B[:, :2]
    target_xy = np.array([min(bask_xy[0] - .09, .425), float(np.clip(bask_xy[1], -.065, .065))])
    drop_xy = target_xy - can_xy

    solve_at(s.center, opening, above=True, min_out=-.08)
    solve_at(s.center, opening, min_out=-.08)
    solve_at(s.center, press, min_out=-.01)
    solve_at(s.center, press, rise=clear_rise, min_out=-.01)
    solve_at(s.center, press, rise=clear_rise, xy_offset=drop_xy * .5, min_out=-.04)
    solve_at(s.center, press, rise=clear_rise, xy_offset=drop_xy, min_out=-.04)
    solve_at(s.center, .082, rise=clear_rise, xy_offset=drop_xy, min_out=-.06)
    solve_at(s.center, .095, rise=clear_rise + .04, xy_offset=(drop_xy[0] - .06, drop_xy[1]), min_out=-.08)
    nodes.append(nodes[3].copy())
    nodes.append(nodes[2].copy())
    nodes.append(nodes[1].copy())
    nodes.append(s.q[15:].copy())
    return nodes,errors


STAGES = ("接近罐体", "双掌合拢", "试提约 35 mm", "搬运到篮口", "松掌", "撤手并检查落点")


def simulate_grasp(s, plan, cancel=lambda: False):
    return next(_simulate(s, plan, cancel, False))


def _simulate(s, plan, cancel, staged, approach_only=False):
    """Sweep approach kinematically, then simulate free can dynamics through closure and lift."""
    nodes,errors = plan
    m = s.m
    d = mj.MjData(m)
    d.qpos[:] = s.start
    mj.mj_forward(m,d)
    frames = [d.qpos.copy()]
    report = dict(verified_stages=0, phase="接近", clearance_mm=None, ik_mm=[round(x*1000,1) for x in errors],
                  palms=[False,False], lift_mm=0., reason="", passed=False)
    index = 0
    def checkpoint():
        nonlocal index
        frames.append(d.qpos.copy())
        data = dict(report, step=index+1, step_ok=True, reason=STAGES[index]+"完成",
                    motion_authorized=False)
        index += 1
        chunk = frames[:]
        frames[:] = [chunk[-1]]
        return data, chunk

    def stop(reason):
        if staged:
            report.update(step=index+1,step_ok=report["passed"],motion_authorized=False)
        report["reason"] = reason
        if report.get("wrist_gap_mm") is not None:
            report["wrist_gap_mm"] = round(report["wrist_gap_mm"], 3)
        frames.append(d.qpos.copy())
        return report,frames
    wrists = [m.geom(side+"_wrist_pitch_link_shell").id for side in ("left","right")]
    outer = [m.geom(side+"_wrist_pitch_link_visual").id for side in ("left","right")]
    report["wrist_gap_mm"] = None
    def wrist_clearance():
        # Also check the convex envelope of the visual STL, which can extend
        # beyond the simplified collision mesh. No collision masks are changed.
        gap = min(mj.mj_geomDistance(m,d,*pair,.5,None) for pair in (wrists,outer))
        prior = report["wrist_gap_mm"]
        if prior is None or gap*1000 < prior:
            report["wrist_gap_mm"] = float(gap*1000)
            report["wrist_phase"] = report["phase"]
        if not np.isfinite(gap) or gap <= 0:
            return "双腕外壳碰撞或间距无效"
        if gap < .003:
            return "双腕间距不足 3 mm"

    def inspect(closing):
        wrist_issue = wrist_clearance()
        if wrist_issue:
            return wrist_issue
        palms = [False,False]
        for c in d.contact:
            a,b = map(int,c.geom)
            if a not in s.arms and b not in s.arms:
                continue
            other = b if a in s.arms else a
            if other == s.table:
                report["clearance_mm"] = 0.
                return "碰到桌面或桌沿"
            if other == s.can:
                hand = a if a in s.arms else b
                name = m.geom(hand).name
                if not closing or "_rubber_part" not in name:
                    return "提前碰罐"
                body = m.geom_bodyid[hand]
                local = (c.pos-d.xpos[body])@d.xmat[body].reshape(3,3)
                if .015 <= local[0] <= .064 and abs(local[2]) < .039:
                    palms[int(name.startswith("right"))] = True
            elif m.body(m.geom_bodyid[other]).name == "basket":
                return "碰到果篮或提手"
            else:
                return "手臂与身体或双手之间发生碰撞"
        report["palms"] = palms

    def measure():
        gap = min(mj.mj_geomDistance(m,d,s.table,g,.5,None) for g in s.arms)
        report["clearance_mm"] = min(report["clearance_mm"] if report["clearance_mm"] is not None else 500., round(gap*1000,2))
        return gap < .020

    for a,b in zip(nodes[:5],nodes[1:6]):
        if cancel():
            yield stop("已取消")
            return
        for i,pose in enumerate(np.linspace(a,b,81)):
            d.qpos[:14] = pose
            mj.mj_forward(m,d)
            issue = inspect(False)
            if issue or measure():
                yield stop(issue or "桌面余量不足 20 mm")
                return
            if i%10 == 0:
                frames.append(d.qpos.copy())
    if approach_only:
        report["step_ok"] = True
        report["motion_authorized"] = False
        yield report, frames
        return
    if errors[1] > .012:
        yield stop("张掌位置不可达")
        return
    def verified(stage):
        report["verified_stages"] = stage
        report["prefix_frames"] = len(frames)
        report["prefix_end"] = d.qpos.tolist()
    verified(1)
    if staged:
        yield checkpoint()
    kp = np.tile([520,520,370,380,110,115,110],2)
    kd = np.tile([25,25,10,13,2.6,3.6,2.8],2)
    limit = m.jnt_actfrcrange[:14,1]
    stages = [
        (5, "合拢", 400, True),
        (6, "抬高越过篮沿", 450, True),
        (7, "移至篮口上方", 300, True),
        (8, "对准篮口", 300, True),
        (9, "松掌投放", 350, True),
        (10, "撤手", 350, False),
        (11, "高抬退臂", 350, False),
        (12, "收臂回位", 350, False),
        (13, "准备姿态", 350, False),
        (14, "回到起姿", 350, False),
    ]
    for j, phase, steps, closing in stages:
        report["phase"] = phase
        stable = 0
        for i in range(steps):
            if i%20 == 0 and cancel():
                yield stop("已取消")
                return
            t = min(1.,i/max(1, steps-100))
            ref = nodes[j]+(nodes[j+1]-nodes[j])*t*t*(3-2*t)
            d.qfrc_applied[:14] = np.clip(kp*(ref-d.qpos[:14])-kd*d.qvel[:14]+d.qfrc_bias[:14],-limit,limit)
            mj.mj_step(m,d)
            issue = inspect(closing)
            if issue or (i%5 == 0 and measure()):
                yield stop(issue or "桌面余量不足 20 mm")
                return
            stable = stable+1 if all(report["palms"]) else 0
            if i%15 == 0:
                frames.append(d.qpos.copy())
            report["lift_mm"] = max(report["lift_mm"], round(float((d.joint("bottle_free").qpos[:3]-s.center)@s.B[:,2]*1000),1))
            if j == 6 and report["lift_mm"] >= 35 and "trial_ref" not in report:
                if all(report["palms"]):
                    report["trial_ref"] = ref.tolist()
                    verified(3)
            if staged and j == 6 and index == 2 and report["lift_mm"] >= 35:
                if not all(report["palms"]):
                    yield stop("试提时掌心接触丢失")
                    return
                yield checkpoint()
        if staged and j == 6 and index == 2:
            yield stop("未达到试提高度")
            return
        if j == 5 and stable < 40:
            yield stop("双掌接触未持续建立")
            return
        if j == 5:
            verified(2)
        if j in (6, 7, 8) and not all(report["palms"]):
            yield stop("搬运中失去双掌接触")
            return
        if j == 6 and report["lift_mm"] < 120:
            yield stop("未能抬高越过篮沿")
            return
        if j == 8 and report["verified_stages"]==3:
            verified(4)
        if j == 9 and any(report["palms"]):
            yield stop("松掌后罐体未脱离")
            return
        if staged and j in (5,8,9):
            yield checkpoint()
    for i in range(250):
        d.qfrc_applied[:14] = np.clip(kp*(nodes[-1]-d.qpos[:14])-kd*d.qvel[:14]+d.qfrc_bias[:14],-limit,limit)
        mj.mj_step(m,d)
        issue = inspect(False)
        if issue or (i%5 == 0 and measure()):
            yield stop(issue or "桌面余量不足 20 mm")
            return
        if i%25 == 0:
            frames.append(d.qpos.copy())
    can = d.joint("bottle_free")
    rel_basket = (can.qpos[:3] - s.basket_center) @ s.B
    if abs(rel_basket[0]) > .14 or abs(rel_basket[1]) > .10 or rel_basket[2] < .01 or rel_basket[2] > .15:
        yield stop("罐体未稳落入篮内")
        return
    if np.linalg.norm(can.qvel) > .15:
        yield stop("罐体在篮内未停稳")
        return
    report["passed"] = True
    if report["verified_stages"]==4:
        verified(5)
    yield stop("仿真完整抓放入篮通过")
    return


def evaluate_grasp(result, params):
    reason = result["reason"]
    if result["passed"] or reason in ("已取消","张掌位置不可达"):
        return None
    new = params.copy()
    if "桌" in reason:
        new["height"] += .008
    elif reason == "提前碰罐":
        new["opening"] += .009
    elif "果篮" in reason or "身体" in reason:
        new["opening"] -= .012
        new["height"] += .004
    else:
        left,right = result["palms"]
        if left != right:
            new["shift"] += -.004 if left else .004
        else:
            new["height"] += .004
        if result.get("clearance_mm") is not None and result["clearance_mm"] < 25:
            new["height"] += .004
    return new


def run_preview(scene, joints, cancel=lambda: False, render=False, transport=None, candidate=None):
    if candidate is not None:
        candidate.clear()
    s = Snapshot(scene,joints)
    trials = []
    params = dict(opening=.103, height=.027, shift=0.)
    decisions = []
    frames = []
    best = 0
    chosen_frames = []
    chosen_trial = None
    for _ in range(3):
        if cancel():
            raise ValueError("预演已取消")
        if transport is not None:
            from .grasp_policy import decide
            try:
                params,reason = decide(transport,scene,trials)
            except ValueError as exc:
                if not trials:
                    raise
                decisions.append(str(exc))
                break
            decisions.append(reason)
            if params is None:
                break
        if cancel():
            raise ValueError("预演已取消")
        plan = plan_grasp(s,**params)
        result,frames = simulate_grasp(s,plan,cancel)
        trial_ref = result.pop("trial_ref",None)
        end = result.pop("prefix_end",None)
        count = result.pop("prefix_frames",0)
        stages = result["verified_stages"]
        if cancel() or result["reason"]=="已取消":
            raise ValueError("预演已取消")
        trials.append(dict(**result,params=params))
        if candidate is not None and stages>best:
            nodes = [v.tolist() for v in plan[0][1:]]
            if stages>=3:
                if trial_ref is None:
                    raise ValueError("缺少试提检查点")
                nodes.insert(6,trial_ref)
            limit = (5,6,7,10,16)[stages-1]
            candidate.update(q=s.q.tolist(),nodes=nodes[:limit],through=stages,
                             targets=scene["targets"],plane=scene["plane"])
            best = stages
            chosen_trial = len(trials)
            chosen_frames = frames[:count]+[np.asarray(end)]
        params = evaluate_grasp(result,params)
        if params is None:
            break
    if cancel():
        raise ValueError("预演已取消")
    if best:
        frames = chosen_frames
    report = dict(through=best, chosen_trial=chosen_trial, trials=trials, policy="模型 API" if transport else "本地策略", decisions=decisions, execute_grasp=f"第 {chosen_trial} 轮 · 前 {best}/5 段可逐段确认" if best else "禁止执行", motion_authorized=False,
                  assumptions="固定躯干，桌沿估计前方 19 cm，篮筐朝向按模型，接近阶段为运动学采样")
    return report, render_frames(s,frames,cancel,report) if render else []


def stage_session(scene,joints,transport=None):
    snapshot = Snapshot(scene,joints)
    params = dict(opening=.103,height=.027,shift=0.)
    if transport is not None:
        from .grasp_policy import decide
        params,reason = decide(transport,scene,[])
        if params is None:
            raise ValueError("模型停止预演：" + reason)
    # Retain the exact MuJoCo state across clicks. Never produce a device ticket.
    plan = plan_grasp(snapshot,**params)
    for result,frames in _simulate(snapshot,plan,lambda:False,True):
        images = render_frames(snapshot,frames,lambda:False,result)
        if not images:
            raise ValueError("无法渲染本阶段")
        yield result,images


def render_frames(s,frames,cancel,report):
    images = []
    if frames and not cancel():
        import cv2
        d = mj.MjData(s.m)
        cam = mj.MjvCamera()
        cam.lookat[:] = s.origin+[.23,0,.05]
        cam.azimuth,cam.elevation,cam.distance = 215,-23,1.77
        opt = mj.MjvOption()
        opt.geomgroup[3:] = 0
        try:
            with mj.Renderer(s.m,360,520) as renderer:
                for pose in frames:
                    if cancel():
                        break
                    d.qpos[:] = pose
                    mj.mj_forward(s.m,d)
                    renderer.update_scene(d,camera=cam,scene_option=opt)
                    images.append(cv2.imencode(".jpg",renderer.render()[:,:,::-1])[1].tobytes())
        except Exception:
            report["render_error"] = "本机渲染不可用"
            images.clear()
    return images
