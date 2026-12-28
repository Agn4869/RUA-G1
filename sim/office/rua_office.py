"""Continuous, guided office simulation. No hardware or networking.

G1 follows prescribed kinematics. A cyan fork and a two-axis probe act on
the free basket and passive hinge through MuJoCo contacts, not Revo2 force
control. No object state is written by the task controller.
"""
import math

import mujoco as mj
import numpy as np

from office_task.arm import ArmIK
from office_task.carton import Carton
from office_task.fixtures import pull_target, task_model
from office_task.walk import Walk


def smooth(x):
    u = max(0., min(1., x))
    return u*u*(3-2*u)


class Office:
    def __init__(self):
        m = self.model = task_model()
        d = self.data = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, m.key("scale_only").id)
        # Initial placement on the accessible long side of the measured table.
        self._table_goal = np.array([2.85, -.96])
        d.qpos[:2] = self._table_goal
        d.qpos[3:7] = 0., 0., 0., 1.
        mj.mj_forward(m, d)
        self.left, self.right = ArmIK(m, "left"), ArmIK(m, "right")
        # Keep the right elbow outside the torso and leave room at the wrist.
        self.right.hi[1] = 0.
        self.right.lo[5], self.right.hi[5] = -1.5, 1.5
        self._robot_nq = m.joint("fridge_door_hinge").qposadr[0]
        self._robot_nv = m.joint("fridge_door_hinge").dofadr[0]
        self._probe = [m.joint(f"axis{i}").dofadr[0] for i in range(2)]
        self._fork = d.qpos[-16:-2].reshape(2,7)
        self._fork_vel = d.qvel[-14:-2].reshape(2,6)
        self._arch = {i for i in range(m.ngeom) if m.geom(i).name.startswith("arch_")}
        self._jaw = {i for i in range(m.ngeom) if m.geom(i).name.startswith("jaw_")}
        self._lip = {m.geom("ball").id, m.geom("fridge_door_lip").id}
        self._rear = {m.geom("ball").id, m.geom("fridge_door_rear").id}
        self._table_pair = {m.geom("bottom").id, m.geom("top").id}
        self._table_load = self._basket_rest = self._door_rest = 0.
        self._push_touch = False
        self._probe_force = 0.
        self._pull_arm = []
        self._look_path = []
        self._look_indices = np.r_[m.joint("waist_yaw_joint").qposadr, self.left.qadr, self.right.qadr]
        self._unwind = False
        self._base = float(d.body("basket").xpos[2])
        self._anchor = d.body("basket").xpos.copy() + [0., 0., .2915]
        self._ready = np.array([2.44, -1.106, 1.18])
        self._lifted = self._anchor + [.09, -.094, .17]
        self._local = self._lifted[:2] - d.qpos[:2]
        self._ready_local = self._ready[:2] - d.qpos[:2]
        self._tool_closed = False
        self._fork[:, :3] = self._ready + np.array([[-.06,0,0],[.06,0,0]])
        self.left.apply(d, self.left.solve(d, self._ready, iterations=80).q)
        self._right_ready = np.array([-.5,-.6,-.3,.35,.45,-.2,.12])
        self.right.apply(d, self._right_ready)
        self._stopped = False
        self._goal = np.array([-2.30, -3.43])
        self._target = "fridge"
        self._load = 0.
        self._force = np.zeros(6)
        self._task = None
        self._phase = "桌旁待命"
        self._message = "运动学引导，青色夹具与探头接触仿真"
        self._success = False
        self._touch_t = -1.
        self._door_touch = False
        self._carry = False
        self._pending = 0.
        self._elapsed = 0.
        self._left_error = self._right_error = None
        self._probe_t = 0.
        self._distance = 0.
        self._last_xy = d.qpos[:2].copy()
        self._box = Carton(m, d)
        self._box_station = np.array([3.84, -2.70])

    def status(self):
        d = self.data
        height = float(d.body("basket").xpos[2] - self._base)
        held = height > .02 and d.time-self._touch_t < .06
        dist = float(np.linalg.norm(d.qpos[:2]-self._goal))
        table_dist = float(np.linalg.norm(d.qpos[:2]-self._table_goal))
        station_dist = float(np.linalg.norm(d.qpos[:2]-self._box_station))
        goal_dist = {"table": table_dist, "fridge": dist, "box": station_dist}[self._target]
        basket = d.body("basket")
        tilt = math.degrees(math.acos(np.clip(basket.xmat[8], -1., 1.)))
        hinge = d.joint("fridge_door_hinge")
        angle = math.degrees(hinge.qpos[0])
        return dict(
            basket_on_table=self._table_load > .1, basket_table_normal_N=self._table_load,
            basket_rest_s=self._basket_rest, basket_stable=self._basket_rest >= .5,
            basket_tilt_deg=tilt, basket_home_error_m=float(np.linalg.norm(basket.xpos[:2]-self._anchor[:2])),
            tool_closed=self._tool_closed, door_push_contact=self._push_touch,
            door_probe_N=self._probe_force, door_speed_deg_s=math.degrees(hinge.qvel[0]),
            door_closed=bool(abs(angle) < 1. and abs(hinge.qvel[0]) < .02),
            door_stable_s=self._door_rest,
            waist_yaw_deg=math.degrees(d.joint("waist_yaw_joint").qpos[0]),
            at_box_station=station_dist < .08, box_station_distance_m=station_dist,
            **self._box.metrics(),
            busy=self._task is not None, phase=self._phase, held=bool(held),
            at_fridge=dist < .08, door_angle=angle,
            success=self._success, message=self._message, basket_height=height,
            basket_z_m=float(d.body("basket").xpos[2]), basket_lift_m=height,
            navigation_target=self._target, at_table=table_dist < .08,
            table_distance_m=float(np.linalg.norm(d.qpos[:2]-d.body("table").xpos[:2])),
            tea_table_distance_m=float(np.linalg.norm(d.qpos[:2]-d.body("tea_table").xpos[:2])),
            distance_to_goal_m=goal_dist,
            travelled_m=self._distance,
            fridge_distance_m=float(np.linalg.norm(d.qpos[:2]-d.body("fridge_cabinet").xpos[:2])),
            basket_distance_m=float(np.linalg.norm(d.qpos[:2]-d.body("basket").xpos[:2])),
            probe_contact=self._door_touch, handle_contact=d.time-self._touch_t < .06,
            guide_normal_N=self._load,
            left_error_m=self._left_error, right_error_m=self._right_error,
            mode="kinematic_g1_contact_fixtures", sim_time_s=float(d.time),
        )

    def start(self, task, target=None, *, recheck=True, follow_door=False):
        if self._stopped or self._task is not None or task not in (
                "lift", "navigate", "open", "carry_box", "place_basket", "close_door"):
            return False
        if task != "navigate" and target is not None:
            return False
        if follow_door and task != "open":
            return False
        s = self.status()
        if task == "carry_box":
            if s["held"] or self._tool_closed:
                self._finish(False, "持篮占用一只手，搬箱需双手空闲，未执行")
                return False
            if self._box.done:
                self._finish(False, "本次纸箱任务已结束，未重复搬运")
                return False
            if not s["at_box_station"]:
                self._finish(False, "请先单独导航至搬箱台并检查头部视野，未移动")
                return False
            if recheck is not True:
                self._finish(False, "搬箱需要伸手前复核，未执行")
                return False
            self._box.stage, self._box.elapsed = "await_view", 0.
        elif task == "lift":
            if (self._tool_closed or s["held"] or not s["at_table"] or s["basket_distance_m"] > .75
                    or s["basket_home_error_m"] > .015 or abs(s["basket_lift_m"]) > .01):
                return False
            self._tool_closed = True
        elif task == "place_basket":
            if not s["at_table"]:
                self._finish(False, "请先回到果篮桌旁，未松开夹具")
                return False
            if not (s["held"] and self._tool_closed and self._carry and self._load > .001):
                self._finish(False, "未确认提梁受夹具支撑，未放篮")
                return False
            if (s["basket_distance_m"] > .75 or
                np.linalg.norm(self._fork[:,:3].mean(axis=0)-self._lifted) > .01):
                self._finish(False, "提梁或夹具不在放置范围内")
                return False
            self._basket_rest = 0.
            self._sway = np.zeros(2)
            self._supported = False
        elif task == "close_door":
            if not s["at_fridge"]:
                self._finish(False, "请先到冰箱前，未关门")
                return False
            rear = self.data.geom("fridge_door_rear").xpos
            if (not 85. < s["door_angle"] < 95. or not self._pull_arm or
                np.linalg.norm(self.data.body("probe").xpos-rear) > .028):
                self._finish(False, "上门未在可推回角度或探头不在门槽内")
                return False
            self._q0 = self.data.qpos[self.right.qadr].copy()
            self._door_touch = self._push_touch = False
            self._door_rest = 0.
            self._initial_angle = s["door_angle"]
        elif task == "navigate":
            if target is None:
                target = "fridge"
            if target not in ("table", "fridge", "box"):
                return False
            if target == "box" and (s["held"] or self._tool_closed):
                self._finish(False, "需双手空闲才可前往搬箱台，未移动")
                return False
            if s["at_box_station" if target == "box" else "at_" + target]:
                return False
            if target == "box" and not (s["at_table"] or s["at_fridge"]):
                self._finish(False, "当前站位无可用的搬箱台路线，未移动")
                return False
            self._carry = s["held"]
            self._target = target
            self._retract = 0.
            corridor = [(3.08, -2.54), (1.65, -3.32), (.7, -3.72), (-.60, -3.72)]
            back_out = False
            if target == "box" and s["at_table"]:
                path = [corridor[0], (*self._box_station, 0.)]
            elif s["at_box_station"] or s["at_box"]:
                back_out = True
                retreat = (3.26, self.data.qpos[1])
                if target == "table":
                    path = [retreat, corridor[0], (*self._table_goal, math.pi)]
                else:
                    path = [retreat, *corridor[1:], (*self._goal, math.radians(190))]
            elif target in ("table", "box"):
                back_out = True
                self._q0 = self.data.qpos[self.right.qadr].copy()
                if not np.allclose(self._q0, self._right_ready):
                    self._retract = 1.6
                angle = math.radians(10)
                retreat = self.data.qpos[:2] + .55*np.array([math.cos(angle), math.sin(angle)])
                destination = (*self._table_goal, math.pi) if target == "table" else (*self._box_station, 0.)
                path = [retreat, *reversed(corridor), destination]
            else:
                path = [*corridor, (*self._goal, math.radians(190))]
            self._walk = Walk(self.model, self.data, path, retreat_first=back_out)
        else:
            if not s["at_fridge"] or s["door_angle"] > 15:
                return False
            self._q0 = self.data.qpos[self.right.qadr].copy()
            self._approach = self.right.solve(self.data, self.data.body("probe").xpos.copy(),
                                              iterations=85, closure=1.).q
            self._door_touch = self._push_touch = False
            self._pull_arm = []
            self._follow_door = bool(follow_door)
            self._initial_angle = s["door_angle"]
        self._unwind = bool(self._look_path) and task in ("navigate", "close_door")
        if self._unwind:
            self._q0 = self._look_path[0][-7:].copy()
            if task == "navigate":
                self._walk.rest[0] = self._look_path[0][0]
        self._task = task
        self._success = False
        self._elapsed = self._pending = 0.
        self._phase = {"lift": "靠近提梁", "navigate": "绕过堆箱", "open": "靠近门槽",
                       "place_basket": "降低果篮", "close_door": "对准上门凹槽",
                       "carry_box": "等待头部视野复核"}[task]
        if task == "navigate" and self._target == "box":
            self._phase = "前往预设搬箱台站位"
        self._message = self._phase
        return True

    def confirm_box_view(self, visible):
        """Accept a fresh decision from the upstream head RGB-D observer."""
        if self._task != "carry_box" or self._box.stage != "await_view":
            return False
        if visible is not True:
            self._box.stage = "denied"
            self._finish(False, "头部视野未确认纸箱，未伸手")
            return False
        self._box.stage = "reach"
        self._phase = self._message = "双掌对准箱壁"
        return True

    def _finish(self, success, message):
        self._task = None
        self._phase = "完成" if success else "未达标"
        self._message = message
        self._success = bool(success)

    def stop(self):
        self._stopped = True
        self._finish(False, "动作已停止，请重置场景后再试")

    def _jaws(self, t):
        if self._task == "place_basket":
            # Follow the swing of the load with the suspension point before
            # lowering. This is simulated tilt feedback, not a visibility test.
            if t < 3.65:
                axis_z = self.data.body("basket").xmat.reshape(3,3)[:2,2]
                self._sway += .02*(-4.*.29*axis_z-2.5*self._sway)
            gap = .015 + .045*smooth((t-4.2)/.8)
            progress = np.array([smooth(t/1.5), smooth(t/1.5), smooth((t-1.7)/2.)])
            xyz = (self._lifted + (self._anchor-self._lifted)*progress
                   + (self._ready-self._anchor)*smooth((t-5.2)/1.8))
            xyz[:2] += self._sway*(1.-smooth((t-2.25)/1.2))
            angle = 0.
        elif self._task == "lift":
            gap = .06 - .045*smooth((t-1.8)/.7)
            up = smooth((t-2.6)/1.5)
            xyz = (self._anchor + (self._ready-self._anchor)*(1-smooth(t/1.8))
                   + (self._lifted-self._anchor)*up)
            angle = 0.
        else:
            gap = .015 if self._tool_closed else .06
            q = self.data.qpos
            angle = 2*math.atan2(q[6], q[3]) - math.pi
            c, s = math.cos(angle), math.sin(angle)
            x, y = self._local if self._tool_closed else self._ready_local
            z = self._lifted[2] if self._tool_closed else self._ready[2]
            xyz = np.r_[q[:2] + [c*x - s*y, s*x + c*y], z]
        axis = np.array([math.cos(angle),math.sin(angle),0.])
        return np.array([xyz-gap*axis, xyz+gap*axis]), np.array([math.cos(angle/2),0.,0.,math.sin(angle/2)])

    def _move(self):
        d, t = self.data, self._elapsed
        done = False
        if self._unwind:
            if t <= 1.5+1e-9:
                self._phase = "转腰回正"
                d.qpos[self._look_indices] = self._look_path[max(0, 75-round(t/.02))]
                if t >= 1.5-1e-9:
                    self._look_path = []
                return self._fork[:,:3].copy(), self._fork[0,3:].copy(), False
            if self._task == "navigate":
                t -= 1.5
        if self._task == "open" and self._follow_door and t > 6.+1e-9:
            # Keep the original camera mount and optics. Rotate the actual
            # torso while keeping the two guided hand targets in place.
            self._phase = "转腰跟看门板"
            if not self._look_path:
                self._look_path.append(d.qpos[self._look_indices].copy())
                self._look_rotations = [d.xmat[a.palm].reshape(3,3).copy() for a in (self.left,self.right)]
            d.joint("waist_yaw_joint").qpos[0] = -math.pi/4*smooth((t-6.)/1.5)
            goals = (self._fork[:,:3].mean(axis=0), d.body("probe").xpos.copy())
            for arm, goal, rotation, curl in zip((self.left,self.right),goals,
                                                  self._look_rotations,(float(self._carry),1.)):
                result = arm.solve(d,goal,rotation=rotation,iterations=15,closure=curl)
                arm.apply(d,result.q,closure=curl)
            self._left_error = self.left.measure(d,goals[0])["error_m"]
            self._right_error = self.right.measure(d,goals[1])["error_m"]
            self._look_path.append(d.qpos[self._look_indices].copy())
            return self._fork[:,:3].copy(), self._fork[0,3:].copy(), t >= 7.5-1e-9
        retracting = self._task == "navigate" and t <= self._retract + 1e-9
        if retracting:
            self._phase = "收回右手"
            mix = smooth(t/self._retract)
            self.right.apply(d, (1-mix)*self._q0 + mix*self._right_ready, closure=1-mix)
            self._right_error = None
        if self._task == "carry_box":
            self._phase, done = self._box.move()
            self._distance += float(np.linalg.norm(d.qpos[:2]-self._last_xy))
            self._last_xy = d.qpos[:2].copy()
            jaws, quat = self._jaws(t)
            # Park the empty basket fixture above the reaching wrist.
            h = self._box.elapsed
            if self._box.stage == "reach":
                park = smooth(h/.45)
            elif self._box.stage == "withdraw":
                park = 1.-smooth((h-1.6)/.65)
            else:
                park = 1.
            jaws[:,2] += .16*park
            return jaws, quat, done
        if self._task == "navigate" and not retracting:
            self._phase = {"table": "绕行至果篮桌", "fridge": "绕过堆箱",
                           "box": "前往预设搬箱台站位"}[self._target]
            done = self._walk.advance()
            self._distance += float(np.linalg.norm(d.qpos[:2]-self._last_xy))
            self._last_xy = d.qpos[:2].copy()
        if self._task in ("lift", "navigate") or self._carry:
            jaws, quat = self._jaws(t)
            target = jaws.mean(axis=0)
            if self._task == "lift":
                self._phase = "抬起果篮" if t >= 2.6 else "夹具合拢" if t >= 1.8 else "靠近提梁"
                closure = smooth((t-1.8)/.7)
                done = t >= 4.7-1e-9
            elif self._task == "place_basket":
                self._phase = ("抑制果篮摆动" if t < 1.7 else "降低果篮" if t < 4.2
                               else "松开夹具" if t < 5.2 else "撤手并检查落稳")
                closure = 1.-smooth((t-4.2)/.8)
                done = t >= 7.6-1e-9
            else:
                closure = float(self._tool_closed)
            rot = np.empty(9)
            mj.mju_quat2Mat(rot, quat)
            result = self.left.solve(d, target, rotation=rot.reshape(3,3)@self.left.rotation,
                                     iterations=15, closure=closure)
            self.left.apply(d, result.q, closure=closure)
            self._left_error = self.left.measure(d, target)["error_m"]
        else:
            jaws, quat = self._fork[:, :3].copy(), self._fork[0, 3:].copy()
        if self._task == "open":
            self._probe_t = max(0., t-1.5)
            self._phase = "探头接触拉门" if t >= 1.5 else "靠近门槽"
            mix = smooth(t/1.5)
            target = d.body("probe").xpos.copy()
            # Let the palm turn with the door after the index reaches the slot.
            q = self._approach if t <= 1.5 else self.right.solve(
                d, target, rotation=d.xmat[self.right.palm].reshape(3,3), iterations=15, closure=1.).q
            self.right.apply(d, (1-mix)*self._q0 + mix*q, closure=mix)
            if t >= 1.5-1e-9:
                self._pull_arm.append(d.qpos[self.right.qadr].copy())
            self._right_error = self.right.measure(d, target)["error_m"]
            done = t >= 6.-1e-9 and not self._follow_door
        elif self._task == "close_door":
            # Retrace the arm only. The freely sliding ball pushes the opposite
            # face of the slot. No recorded hinge trajectory is applied.
            self._probe_t = max(0., min(4.5, 6.-t))
            self._phase = "对准门槽" if t < 1.5 else "推回冰箱上门" if t < 6. else "撤手并复核门角"
            arm = self._pull_arm[min(len(self._pull_arm)-1, round(self._probe_t/.02))]
            reach, withdraw = smooth(t/1.5), smooth((t-6.)/1.5)
            if 1.5 <= t < 6.:
                self.right.apply(d, arm, closure=1.)
                arm = self.right.solve(d, d.body("probe").xpos,
                                       rotation=d.xmat[self.right.palm].reshape(3,3),
                                       iterations=15, closure=1.).q
            q = (1.-reach)*self._q0 + reach*arm
            curl = reach if np.allclose(self._q0, self._right_ready) else 1.
            self.right.apply(d, (1.-withdraw)*q + withdraw*self._right_ready, closure=curl*(1.-withdraw))
            self._right_error = self.right.measure(d, d.body("probe").xpos)["error_m"]
            if t > 6.:
                self._right_error = None
            done = t >= 7.8-1e-9
        return jaws, quat, done

    def _tick(self):
        d, m = self.data, self.model
        if self._task == "place_basket" and self._elapsed >= 4.2-1e-9 and not self._supported:
            if self._table_load <= .1:
                self._stopped = True
                self._finish(False, "桌面未承重，夹具未松开，已停止")
                return
            self._supported = True
        self._elapsed += .02
        pressing = self._task == "carry_box"
        if pressing:
            previous = d.qpos.copy()
        probe_start = self._probe_t
        jaws, quat, done = self._move()
        old = self._fork[:, :3].copy()
        old_q = self._fork[0, 3:].copy()
        if old_q @ quat < 0:
            quat = -quat
        robot = d.qpos[:self._robot_nq].copy()
        if pressing:
            velocity = np.empty(m.nv)
            mj.mj_differentiatePos(m, velocity, .02, previous, d.qpos)
        n = round(.02/m.opt.timestep)
        omega = np.empty(3)
        mj.mju_subQuat(omega, quat, old_q)
        for k in range(n):
            a = (k+1)/n
            if pressing:
                # Interpolate only the guided actor. Supply the pad velocity so
                # the moving palm surfaces can transmit tangential friction.
                pose = previous.copy()
                mj.mj_integratePos(m, pose, velocity, k*m.opt.timestep)
                d.qpos[:self._robot_nq] = pose[:self._robot_nq]
                d.qvel[:self._robot_nv] = velocity[:self._robot_nv]
                # Cancel the prescribed actor's free acceleration only. Neither
                # the carton nor any other office object receives this bias.
                mj.mj_forward(m, d)
                actor = slice(None, self._robot_nv)
                d.qfrc_applied[actor] = (d.qfrc_bias[actor] - d.qfrc_passive[actor]
                                        - d.qfrc_actuator[actor])
            # Command both pose and velocity, so contact friction sees the
            # prescribed tool velocity instead of sliding over a stationary jaw.
            self._fork[:, :3] = old + (k/n)*(jaws-old)
            q = old_q + (k/n)*(quat-old_q)
            self._fork[:, 3:] = q / np.linalg.norm(q)
            self._fork_vel[:,:3] = (jaws-old)/.02
            self._fork_vel[:,3:] = omega/.02
            target = pull_target((1.-a)*probe_start+a*self._probe_t)
            d.qfrc_applied[self._probe] = np.clip(950*(target-d.qpos[-2:])-9*d.qvel[-2:], -5., 5.)
            mj.mj_step(m, d)
            if pressing:
                self._box.observe(m.opt.timestep)
            # Restore only the scripted robot after integration. The hinge, can,
            # probe and basket retain every integrated position and velocity.
            d.qpos[:self._robot_nq] = robot
            d.qvel[:self._robot_nv] = 0.
            self._load = self._table_load = self._probe_force = 0.
            for i, c in enumerate(d.contact):
                g, h = c.geom
                if (g in self._jaw and h in self._arch) or (h in self._jaw and g in self._arch):
                    mj.mj_contactForce(m, d, i, self._force)
                    self._load += float(self._force[0])
                    if self._load > .001:
                        self._touch_t = d.time
                if g in self._table_pair and h in self._table_pair:
                    mj.mj_contactForce(m, d, i, self._force)
                    self._table_load += float(self._force[0])
                if (g in self._lip and h in self._lip) or (g in self._rear and h in self._rear):
                    mj.mj_contactForce(m, d, i, self._force)
                    self._probe_force += float(self._force[0])
                    if self._force[0] > .001:
                        self._door_touch = True
                        if self._task == "close_door" and g in self._rear and h in self._rear:
                            self._push_touch = True
        self._fork[:,:3] = jaws
        self._fork[:,3:] = quat
        if pressing:
            d.qfrc_applied[:self._robot_nv] = 0.
        mj.mj_forward(m, d)
        vel = d.joint("basket_free").qvel
        resting = (self._table_load > .1 and self._load < .001 and
                   abs(d.body("basket").xpos[2]-self._base) < .003 and
                   d.body("basket").xmat[8] > .996 and
                   np.linalg.norm(vel[:3]) < .01 and np.linalg.norm(vel[3:]) < .05)
        self._basket_rest = self._basket_rest+.02 if resting else 0.
        door = d.joint("fridge_door_hinge")
        closed = abs(door.qpos[0]) < math.radians(1.) and abs(door.qvel[0]) < .02
        self._door_rest = self._door_rest+.02 if closed and self._probe_force < .001 else 0.
        if not pressing:
            self._box.observe(.02)
        if not np.all(np.isfinite(d.qpos)):
            self._finish(False, "仿真状态无效")
        elif done:
            s = self.status()
            if self._task == "carry_box":
                self._finish(*self._box.finish())
            elif self._task == "place_basket":
                self._carry = self._tool_closed = False
                ok = (not s["held"] and not s["handle_contact"] and s["basket_on_table"]
                      and s["basket_stable"] and s["basket_home_error_m"] < .015)
                self._finish(ok, "已撤手，果篮在木桌上落稳" if ok else "未确认果篮在原位落稳")
            elif self._task == "close_door":
                ok = (self._push_touch and s["door_closed"] and s["door_stable_s"] >= .5
                      and self._initial_angle-s["door_angle"] > 80. and (not self._carry or s["held"]))
                self._finish(ok, "探头退出后冰箱上门已合拢" if ok else "未确认上门合拢或持篮状态")
            elif self._task == "lift":
                self._carry = s["held"]
                self._finish(self._carry, "夹具支撑果篮离桌" if self._carry else "未检测到提梁受支撑")
            elif self._task == "navigate":
                arrived = s["at_box_station" if self._target == "box" else "at_" + self._target]
                ok = arrived and (not self._carry or s["held"])
                reached = {"table": "已回到果篮桌旁", "fridge": "已绕行到冰箱前",
                           "box": "已到预设搬箱台站位，尚未确认视野"}[self._target]
                self._finish(ok, reached if ok else "到达或持篮条件未满足")
            else:
                ok = self._door_touch and s["door_angle"] > max(70., self._initial_angle+5.)
                self._finish(ok, "探头接触开门" if ok else "未确认开门")

    def step(self, dt):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt must be finite and nonnegative")
        self._pending += dt
        while self._task and self._pending >= .02-1e-10:
            if self._task == "carry_box" and self._box.stage == "await_view":
                self._pending = 0.
                break
            self._pending -= .02
            self._tick()
        return self.status()

    def close(self):
        self.stop()
