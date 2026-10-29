"""Physical restart bounds, separate from a governor's target-rate policy.

No default acceleration bound is invented. A finite engineering/validated bound
must cover the actuator, vehicle, operating conditions and response interval.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RestartEnvelope:
    stopped_speed_mps: float = 0.1
    dt_s: float = 0.05
    response_s: float = 0.9500000052154064
    deceleration_mps2: float = 1.497566177392398
    margin_m: float = 6.0
    physical_acceleration_bound_mps2: float | None = None

    def __post_init__(self):
        for name in ("stopped_speed_mps", "dt_s", "response_s", "deceleration_mps2", "margin_m"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError("Finite positive envelope parameters required")
        a = self.physical_acceleration_bound_mps2
        if a is not None and (isinstance(a, bool) or not math.isfinite(a) or a < 0):
            raise ValueError("Finite nonnegative physical acceleration bound required")

    def movement(self, interval_s):
        if not math.isfinite(interval_s) or interval_s < 0:
            raise ValueError("Finite nonnegative interval required")
        a = self.physical_acceleration_bound_mps2
        if a is None:
            return None
        return self.stopped_speed_mps * interval_s + 0.5 * a * interval_s**2

    @property
    def required_clearance_m(self):
        a = self.physical_acceleration_bound_mps2
        if a is None:
            return None
        end_speed = self.stopped_speed_mps + a * self.response_s
        return (
            self.margin_m
            + self.movement(self.response_s)
            + end_speed**2 / (2 * self.deceleration_mps2)
        )

    def permits(self, positively_cleared_prefix_m):
        needed = self.required_clearance_m
        return bool(
            needed is not None
            and positively_cleared_prefix_m is not None
            and math.isfinite(positively_cleared_prefix_m)
            and positively_cleared_prefix_m >= needed
        )
