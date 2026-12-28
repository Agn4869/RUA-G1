"""Ordered physical evidence for one Gala Office carry_box attempt.

Feed Office.status() at simulation cadence, not just at UI refresh. Never use
task success, phase labels or a plan as physical evidence. The project still
has to check the absolute XY destination, which status() does not expose.
"""
import math
from numbers import Real


def _number(value):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError('missing or invalid measurement')
    return float(value)


def _pair(value):
    left, right = value
    return _number(left), _number(right)


class BoxEvidence:
    """One instance per attempt. update() emits each achieved step at most once."""
    _NEXT = ('到达箱边', '双掌承重抬升', '双掌搬移', '撤手放稳')

    def __init__(self):
        self._time = -1.
        self._notes = []
        self._lift = self._carried = self._support = self._rest = 0.
        self._settled = False
        self._overtilt = False

    @property
    def complete(self):
        return len(self._notes) == 4 and self._settled and not self._overtilt

    @property
    def peak_lift_cm(self):
        return round(self._lift*100,1)

    @property
    def summary(self):
        items = list(self._notes)
        if len(items) >= 2:
            items[1] = f'双掌抬升最高 {self._lift*100:.1f} 厘米'
        if len(items) >= 3:
            items[2] = f'连续承重最长 {self._support:.1f} 秒，搬移 {self._carried*100:.1f} 厘米'
        if self.complete:
            items[3] = f'撤手后静置 {self._rest:.1f} 秒'
        if self._overtilt:
            items.append('箱体倾斜超过 15°，未通过验收')
        elif not self.complete:
            if len(items) == 4:
                items[-1] = '当前未确认放稳'
            else:
                items.append('未确认' + self._NEXT[len(items)])
        return '；'.join(items)

    def update(self, st):
        """Missing, non-finite and out-of-order readings cannot advance a step."""
        try:
            now = _number(st['sim_time_s'])
            if now < 0 or now <= self._time:
                return ''
            self._time = now
            self._settled = False
            tilt = _number(st['box_tilt_deg'])
            peak = _number(st['box_peak_tilt_deg'])
            if max(tilt, peak) > 15:
                self._overtilt = True
            # Contact statistics precede the final mj_forward of each sample.
            # A rising current tilt can be slightly above the previous peak.
            if self._overtilt or min(tilt, peak) < 0:
                return ''
            if st['box_extra_contact'] is not False:
                return ''
            phase = len(self._notes)
            height = _number(st['box_lift_m'])
            travel = _number(st['box_travel_m'])
            if travel < 0:
                return ''
            if phase == 0:
                distance = _number(st['box_distance_m'])
                if not (st['at_box'] is True and 0 < distance < .52 and
                        st['box_on_table'] is True and abs(height) < .002):
                    return ''
                note = f'已到箱边，距箱心 {distance*100:.1f} 厘米'
            else:
                normals = _pair(st['box_palm_normal_N'])
                upward = _pair(st['box_palm_up_N'])
                support = _number(st['box_support_s'])
                carried = _number(st['box_carried_m'])
                if min(support, carried, *normals) < 0:
                    return ''
                if phase < 3 or st['box_gripped'] is True:
                    # Require the current contacts, not just historical maxima.
                    if not (st['box_gripped'] is True and st['box_on_table'] is False and
                            min(normals) > .01 and min(upward) > .01 and height > .025):
                        return ''
                    self._lift = max(self._lift, height)
                    self._support = max(self._support, support)
                    self._carried = max(self._carried, min(travel, carried))
                    if phase >= 3:
                        return ''
                    if phase == 1:
                        if height < .05 or support < .25:
                            return ''
                        note = f'双掌承重，箱底离桌 {height*100:.1f} 厘米'
                    else:
                        if support < 1 or min(travel, carried) < .35:
                            return ''
                        note = f'双掌搬移 {self._carried*100:.1f} 厘米'
                else:
                    rest = _number(st['box_rest_s'])
                    if not (st['box_stable'] is True and st['box_on_table'] is True and
                            st['box_gripped'] is False and max(normals) < .01 and
                            max(map(abs, upward)) < .01 and abs(height) < .002 and
                            tilt < 5 and rest >= .5 and min(travel, carried) >= .35 and
                            support >= 1):
                        return ''
                    self._settled = True
                    self._rest = rest
                    if phase == 4:
                        return ''
                    note = f'双掌撤开，纸箱已在桌面静置 {rest:.1f} 秒'
        except (KeyError, TypeError, ValueError, OverflowError):
            return ''
        self._notes.append(note)
        return note
