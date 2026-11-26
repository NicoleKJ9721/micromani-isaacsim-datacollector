"""Cruise at the square-task speed limit with cosine velocity ramps at either end."""
import math
from typing import NamedTuple

import numpy as np

from micromani_motion import JointMotion


class SquareLoadedTurn(NamedTuple):
    additional_close_um: float = 0.
    angular_deg_s: float = .5
    tip_mm_s: float = .8

    @classmethod
    def from_replay(cls, replay, pocket):
        fields = (replay or {}).get('loaded_turn_by_pocket', {}).get(pocket, {})
        profile = cls(**fields)
        if (not all(math.isfinite(v) for v in profile) or profile.additional_close_um < 0.
                or min(profile.angular_deg_s,profile.tip_mm_s) <= 0.):
            raise ValueError(f'invalid loaded-turn profile for {pocket}')
        return profile

    def jaw_target(self, command):
        target = command.copy()
        target[6] -= self.additional_close_um * 1e-6
        return target

    def duration(self, angle_deg, tip_distance_mm):
        return 1.875 * max(angle_deg / self.angular_deg_s, tip_distance_mm / self.tip_mm_s)


class SquareStroke:
    def __init__(self, joint_delta, cruise_time_s):
        delta = np.abs(np.asarray(joint_delta,dtype=float))
        # Time to traverse the segment at the prescribed peak task speed, before ramping.
        cruise_time = max(cruise_time_s,float(np.max(delta / JointMotion.velocity)),1e-6)
        accel_time_squared = float(np.max(delta / JointMotion.acceleration)) * math.pi / 2
        ramp = max(.3,accel_time_squared / cruise_time)
        if ramp > cruise_time:
            ramp = max(.3,math.sqrt(accel_time_squared))
        self.ramp = ramp
        self.cruise = max(0.,cruise_time-ramp)
        self.peak = 1/(self.ramp + self.cruise)
        self.duration = 2*self.ramp + self.cruise

    def fraction(self, time_s):
        if time_s < self.ramp:
            return self.peak/2 * (time_s-self.ramp/math.pi*math.sin(math.pi*time_s/self.ramp))
        if time_s <= self.ramp+self.cruise:
            return self.peak * (time_s-self.ramp/2)
        remaining = self.duration-time_s
        return 1-self.peak/2 * (remaining-self.ramp/math.pi*math.sin(math.pi*remaining/self.ramp))


class InsertionMonitor:
    """Detect force and lack of axial progress on a commanded square insertion."""
    def __init__(self, stamp, height_mm):
        self.stamp = stamp
        self.height_mm = height_mm
        self.contact_since = None

    def contact(self, stamp, force_n):
        if force_n >= .5:
            return 'force_limit'
        # Require the measured rise to persist for a complete acquisition frame.
        if force_n < .05:
            self.contact_since = None
        elif self.contact_since is None:
            self.contact_since = stamp
        elif stamp-self.contact_since >= 1/30:
            return 'contact_rise'
        return None

    def observe(self, stamp, height_mm, force_n):
        contact = self.contact(stamp, force_n)
        if contact:
            return contact
        if stamp-self.stamp >= 1.:
            stalled = self.height_mm-height_mm < .001 and height_mm > .06
            self.stamp, self.height_mm = stamp,height_mm
            if stalled:
                return 'stalled'
        return None
