"""执行链误差注入：指令（参考轨迹）→ 加误差 → 物理驱动。不依赖 Isaac，可离线测试。

记录的 observation.state 用注入前的指令值，与实机一致（实机状态是控制卡的指令计数）；
注入后的实际关节位置只作为来源记录中的真值，不给网络输入。
"""
from __future__ import annotations

import json
import math
import random
from collections import deque
from pathlib import Path

from micromani_lerobot_schema import CONTROL_ORDER, JOINT_LIMITS

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'sim_error_injection.json'
LINEAR = (0, 1, 2, 7, 8, 9)
ROTARY = (3, 4, 5, 10, 11, 12)
GRIPPER = (6, 13)


def load_config(path=None):
    cfg = json.loads(Path(path or DEFAULT_CONFIG).read_text(encoding='utf-8'))
    return {k: v for k, v in cfg.items() if not k.startswith('_')}


class ErrorInjector:
    def __init__(self, cfg, seed):
        self.cfg = cfg
        self.enabled = bool(cfg.get('enabled'))
        self.seed = int(seed)
        rng = self.rng = random.Random(self.seed)
        self.bias = [0.] * 14
        self.backlash = [0.] * 14
        self.rotary = [0.] * 14
        self._rotary_at_start = self.rotary.copy()
        self._rotary_applied = self.rotary.copy()
        if self.enabled:
            for i in LINEAR:
                lo, hi = cfg['linear_bias_um']
                self.bias[i] = rng.choice((-1., 1.)) * rng.uniform(lo, hi) * 1e-6
                lo, hi = cfg['linear_backlash_um']
                self.backlash[i] = rng.uniform(lo, hi) * 1e-6
        self.latency_frames = int(cfg.get('action_latency_frames', 0)) if self.enabled else 0
        step = float(cfg.get('gripper_gap_quantization_mm', 0.)) if self.enabled else 0.
        self.gap_step_mm = step
        self._backlash_out = [None] * 14
        self._target = None
        self._offset = [0.] * 14

    def sampled(self):
        """本 episode 实际使用的参数，写入 session.json 以便追溯。"""
        return {'enabled': self.enabled, 'seed': self.seed,
                'linear_bias_um': [round(self.bias[i] * 1e6, 4) for i in LINEAR],
                'linear_backlash_um': [round(self.backlash[i] * 1e6, 4) for i in LINEAR],
                'rotary_repeatability_mdeg': self.cfg.get('rotary_repeatability_mdeg', 0.) if self.enabled else 0.,
                'action_latency_frames': self.latency_frames, 'gripper_gap_step_mm': self.gap_step_mm,
                'grasp_pose_offset_applied': False, 'axis_order': 'model CONTROL_ORDER'}

    def on_target(self, target):
        """新目标下发时，目标变化的转轴重新抽一次重复定位误差。"""
        self._rotary_at_start = self._rotary_applied.copy()
        if self.enabled and self._target is not None:
            r = math.radians(float(self.cfg.get('rotary_repeatability_mdeg', 0.)) / 1000)
            for i in ROTARY:
                if abs(target[i] - self._target[i]) > 1e-12:
                    self.rotary[i] = self.rng.uniform(-r, r)
        self._target = list(target)

    def physical(self, reference, target_fraction=1.):
        """把指令参考值变成驱动实际执行的目标；夹爪不加误差。"""
        if not self.enabled:
            return list(reference)
        out = list(reference)
        for i in LINEAR:
            x = reference[i] + self.bias[i]
            half = self.backlash[i] / 2
            y = self._backlash_out[i]
            # 间隙算子：输出只有在指令越过 ±半间隙时才跟着动。
            y = x if y is None else min(max(y, x - half), x + half)
            self._backlash_out[i] = y
            out[i] = y
        for i in ROTARY:
            start = self._rotary_at_start[i]
            offset = start + (self.rotary[i] - start) * target_fraction
            self._rotary_applied[i] = offset
            out[i] = reference[i] + offset
        for i, name in enumerate(CONTROL_ORDER):
            lo, hi = JOINT_LIMITS[name]
            out[i] = min(hi, max(lo, out[i]))
        self._offset = [o - r for o, r in zip(out, reference)]
        return out

    def command_frame(self, measured):
        """把实测关节位置折回指令坐标（减去当前注入量），供运动规划判断到位与急停保持。
        否则规划器会把注入的偏差当成跟踪误差，一直处于 settling 并拒绝新指令。"""
        return [m - o for m, o in zip(measured, self._offset)]

    def quantize_gripper(self, state):
        """按实机夹爪 255 档读数精度量化记录的夹口（模型侧单指位移 m，夹口 = 2000 × 位移 mm）。"""
        if self.gap_step_mm <= 0:
            return list(state)
        out = list(state)
        for i in GRIPPER:
            out[i] = round(out[i] * 2000 / self.gap_step_mm) * self.gap_step_mm / 2000
        return out


class DelayLine:
    """固定帧数的指令延迟；0 帧时立即放行。"""
    def __init__(self, frames):
        if frames < 0:
            raise ValueError('latency must be nonnegative')
        self.frames = int(frames)
        self.queue = deque()

    def push(self, frame, item):
        self.queue.append((frame + self.frames, item))

    def due(self, frame):
        out = []
        while self.queue and self.queue[0][0] <= frame:
            out.append(self.queue.popleft()[1])
        return out

    def clear(self):
        self.queue.clear()
