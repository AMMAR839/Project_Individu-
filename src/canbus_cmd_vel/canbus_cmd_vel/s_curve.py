"""Rate-bounded S response for DAC codes; no ROS or physical-speed claims."""

import math


class SCurveRamp:
    """Slew a driver, then pass it through two identical first-order filters.

    The two filters make output slope and curvature continuous when the
    driver starts/stops slewing. Updates solve the constant/ramp-input ODE
    exactly, so repeated identical demands never restart a trajectory.
    A constant target cannot overshoot; all states stay in their input hull.
    """

    def __init__(self, position, rate, time_constant):
        self.rate, self.tau = rate, time_constant
        self.reset(position)

    def reset(self, position):
        """Discard all stored motion when the independent safety gate closes."""
        self.driver = self.first = self.output = float(position)

    def _advance(self, velocity, seconds):
        old_driver, old_first, old_output = self.driver, self.first, self.output
        decay = math.exp(-seconds / self.tau)
        end = old_driver + velocity * seconds
        offset = old_first - old_driver + velocity * self.tau
        self.first = end - velocity * self.tau + offset * decay
        self.output = end - 2 * velocity * self.tau + (
            old_output - old_driver + 2 * velocity * self.tau +
            offset * seconds / self.tau) * decay
        self.driver = end

    def step(self, target, seconds, *, rate=None):
        """Follow the latest target without exceeding the driver slew rate."""
        if seconds <= 0:
            return self.output
        rate = self.rate if rate is None else rate
        delta = target - self.driver
        travel = min(seconds, abs(delta) / rate)
        if travel:
            self._advance(math.copysign(rate, delta), travel)
        if seconds > travel:
            self.driver = float(target)
            self._advance(0., seconds - travel)
        # Sub-count tails are unobservable on the 12-bit DAC. Finish only
        # when every stored state is within a quarter-count of the target.
        if max(abs(value - target) for value in
               (self.driver, self.first, self.output)) < .25:
            self.reset(target)
        return self.output
