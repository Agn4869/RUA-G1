"""Bimanual grasp policy. Backend provides time, observations and IK."""
import numpy as np

H = 0.0575
PAD = 0.013
YAW = 0.045
RIM = 0.132
TABLE = 0.082
DT = 0.002
SIDES = ("left", "right")


def palms(center, half):
    a = np.tile(center, (2, 1))
    a[:, 1] += [half, -half]
    return a


STAGES = [
    "站立准备",
    "对准罐体",
    "双掌下探",
    "双侧夹持",
    "试提检查",
    "越过篮沿",
    "对准落点",
    "松手投放",
    "撤手确认",
    "完成",
    "未完成",
]


class BimanualPolicy:
    def move(self, phase, goal, minimum):
        self.phase = phase
        self.events.append((phase, round(self.now, 3)))
        self.start_time = self.now
        self.source = self.pose.copy()
        self.goal = np.array(goal, dtype=float)
        self.duration = max(
            minimum, 1.55 * np.linalg.norm(self.goal[:3] - self.source[:3]) / 0.32
        )
        self.joint_path.append(self.ref.copy())

    def finish(self, msg, ok=False):
        self.reason = msg
        self.phase = 9 if ok else 10
        self.events.append((self.phase, round(self.now, 3)))

    def decide(self):
        can, box = self.can, self.basket
        stage = self.phase
        if stage == 0:
            self.move(1, [*can[:2], self.clear - 0.056, 0.073], 0.72)
        elif stage == 1:
            self.move(2, [*can[:2], can[2] + 0.023, 0.073], 0.82)
        elif stage == 2:
            self.move(3, [*can[:2], can[2] + 0.023, self.press], 0.50)
        elif stage == 3:
            if self.grip_time < 0.05:
                if self.now - self.start_time > self.duration + 0.35:
                    self.finish("双掌接触未建立")
                return
            self.grasped = True
            self.move(
                4,
                [self.pose[0] + 0.028, self.pose[1] * 0.7, self.clear, self.press],
                0.92,
            )
        elif stage == 4:
            if can[2] - H < box[2] + RIM + 0.02 or not all(self.palm):
                self.finish("试提失败，未越过篮沿")
                return
            self.lifted = True
            # Use the near part of the usable opening for far lateral placements.
            self.drop = box[:2].copy()
            self.drop[0] -= 0.088
            self.drop[1] = np.clip(self.drop[1], -0.102, 0.102)
            self.move(
                5, [*(self.pose[:2] + self.drop - can[:2]), self.clear, self.press], 1.2
            )
        elif stage == 5:
            correction = self.drop - can[:2]
            if np.linalg.norm(correction) > 0.035:
                self.finish("搬运中滑移过大")
                return
            self.move(
                6,
                [*(self.pose[:2] + correction), box[2] + RIM + H + 0.048, self.press],
                0.56,
            )
        elif stage == 6:
            if np.max(abs(can[:2] - self.drop)) > 0.015:
                self.finish("落点偏出篮口")
                return
            self.move(
                7, [self.pose[0] - 0.012, self.pose[1], self.pose[2], 0.081], 0.47
            )
        elif stage == 7:
            if any(self.touch):
                self.finish("罐体尚未脱手")
                return
            self.released = True
            self.move(
                8,
                [self.pose[0] - 0.02, self.pose[1] * 0.7, self.clear + 0.003, 0.10],
                0.7,
            )
        elif stage == 8:
            if self.stable >= 0.4 and self.lifted and self.released:
                self.finish("双掌已松开，罐体在篮底稳定", True)
            elif self.now - self.start_time > self.duration + 1.2:
                self.finish("未能在篮内稳定落下")

    def plan(self):
        if (
            self.phase in (1, 2)
            and np.linalg.norm(self.can[:2] - self.goal[:2]) > 0.009
        ):
            self.replans += 1
            if self.replans > 3:
                self.finish("目标持续移动")
                return
            self.move(1, [*self.can[:2], self.clear, 0.073], 0.55)
        u = min(1.0, (self.now - self.start_time + 0.01) / self.duration)
        self.pose = self.source + (self.goal - self.source) * (u * u * (3 - 2 * u))
        if self.phase == 0:
            t = min(self.breaks[-1], self.now + 0.01)
            j = min(
                len(self.breaks) - 2, np.searchsorted(self.breaks, t, side="right") - 1
            )
            f = (t - self.breaks[j]) / (self.breaks[j + 1] - self.breaks[j])
            ref = self.approach[j] + (
                self.approach[j + 1] - self.approach[j]
            ) * f * f * (3 - 2 * f)
            err = 0.0
        else:
            ref, err = self.ik.solve(palms(self.pose[:3], self.pose[3]))
        if err > 0.0035:
            self.finish("该位置超出双臂可达范围")
            return
        self.ref = ref
        return ref, u
