"""First-order wrist signal conditioning in simulation time, before video-rate sampling."""
import math

from micromani_sim_contract import finite_vector


class WristLowpass:
    def __init__(self, cutoff_hz):
        if not math.isfinite(cutoff_hz) or cutoff_hz <= 0:
            raise ValueError("expected a positive cutoff frequency")
        self.cutoff_hz = cutoff_hz
        self.values = None

    def update(self, sample, dt):
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("expected a positive physics timestep")
        sample = finite_vector(sample, 12)
        if self.values is None:
            self.values = sample
        else:
            alpha = -math.expm1(-2 * math.pi * self.cutoff_hz * dt)
            self.values = [prev + alpha * (now - prev) for prev, now in zip(self.values, sample)]
        return self.values
