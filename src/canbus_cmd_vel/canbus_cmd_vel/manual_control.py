"""Bounded manual control and firmware-v1 feedback, independent of ROS."""

from collections import deque
from dataclasses import dataclass
import math

from .s_curve import SCurveRamp

COMMAND_ID = 0x0CF11E00
STATUS_ID = 0x18F11000
NEUTRAL = 0x07FF


def describe_can_error(identifier, data):
    """Decode Linux include/uapi/linux/can/error.h; never suppress a bus fault."""
    classes = ((0x01, 'TX_TIMEOUT'), (0x02, 'LOST_ARBITRATION'),
               (0x04, 'CONTROLLER'), (0x08, 'PROTOCOL'), (0x10, 'TRANSCEIVER'),
               (0x20, 'NO_ACK'), (0x40, 'BUS_OFF'), (0x80, 'BUS_ERROR'),
               (0x100, 'RESTARTED'), (0x200, 'ERROR_COUNTERS'))
    labels = [label for mask, label in classes if identifier & mask]
    if identifier & 0x04 and len(data) > 1:
        controller = ((0x01, 'RX_OVERFLOW'), (0x02, 'TX_OVERFLOW'),
                      (0x04, 'RX_WARNING'), (0x08, 'TX_WARNING'),
                      (0x10, 'RX_PASSIVE'), (0x20, 'TX_PASSIVE'), (0x40, 'ACTIVE'))
        labels.extend(label for mask, label in controller if data[1] & mask)
    counters = ('; counter_bytes TX=%d RX=%d' % (data[6], data[7])) if len(data) == 8 else ''
    return ('CAN error frame: ' + ', '.join(labels or ['UNKNOWN']) + counters +
            '; id=0x%08X data=%s' % (identifier, bytes(data).hex()))


def encode(a=NEUTRAL, b=NEUTRAL):
    """Encode both twelve-bit channels, little endian."""
    if not (0 <= a <= 0x0FFF and 0 <= b <= 0x0FFF):
        raise ValueError('DAC code outside twelve-bit range')
    return a.to_bytes(2, 'little') + b.to_bytes(2, 'little') + bytes(4)


@dataclass(frozen=True)
class Config:
    """Initial endpoints are observations, not calibrated wheel speeds."""

    enable_motion: bool = False
    enable_steering: bool = True
    experimental_limits: bool = False
    full_range_dac_test: bool = False
    extended_joystick_limits: bool = False
    forward_start: int = 0x0980
    forward_limit: int = 0x0980
    reverse_start: int = 0x0600
    reverse_limit: int = 0x0600
    left_start: int = 0x0A00
    left_limit: int = 0x0A00
    right_start: int = 0x0600
    right_limit: int = 0x0600
    input_full_scale: float = 0.5
    turn_full_scale: float = 0.5
    command_timeout: float = 0.3
    reply_timeout: float = 0.35
    slew_codes_per_second: float = 1024.0
    soft_stop_seconds: float = 0.0
    automatic_direction_change: bool = False
    neutral_dwell_seconds: float = 0.2
    allow_diagonal: bool = False
    continuous_steering: bool = False
    continuous_drive: bool = False
    ramp_profile: str = 'linear'
    ramp_time_constant: float = 0.06
    startup_slew_codes_per_second: float = 0.0

    def __post_init__(self):
        if not isinstance(self.experimental_limits, bool):
            raise ValueError('experimental_limits must be boolean')
        if not isinstance(self.full_range_dac_test, bool):
            raise ValueError('full_range_dac_test must be boolean')
        if not isinstance(self.extended_joystick_limits, bool):
            raise ValueError('extended_joystick_limits must be boolean')
        if self.extended_joystick_limits:
            if self.full_range_dac_test or self.experimental_limits:
                raise ValueError('Choose one manual limits profile')
            if not (self.allow_diagonal and self.continuous_steering and self.continuous_drive):
                raise ValueError('Extended joystick limits require continuous joystick axes')
        if self.full_range_dac_test and (self.allow_diagonal or self.continuous_steering):
            raise ValueError('Full-range DAC test requires separate single-axis stages')
        # First experimental envelope: at most 64 counts beyond the observed
        # endpoint. This is a software test bound, not an electrical safety rating.
        extra = 0x0040 if self.experimental_limits else 0
        if self.extended_joystick_limits:
            # Use the measured steering steps from 17 Nov and the full B range.
            # These are request bounds, not calibrated speed or safety ratings.
            forward_max, reverse_min = 0x0FFF, 0x0000
            left_max, right_min = 0x0C00, 0x0400
        else:
            forward_max = 0x0FFF if self.full_range_dac_test else 0x0B80 + extra
            reverse_min = 0 if self.full_range_dac_test else 0x0480 - extra
            left_max = 0x0FFF if self.full_range_dac_test else 0x0B00 + extra
            right_min = 0 if self.full_range_dac_test else 0x0500 - extra
        if not (0x0980 <= self.forward_start <= self.forward_limit <= forward_max):
            raise ValueError('Forward endpoints outside selected test envelope')
        if not (reverse_min <= self.reverse_limit <= self.reverse_start <= 0x0600):
            raise ValueError('Reverse endpoints outside selected test envelope')
        if not (0x0A00 <= self.left_start <= self.left_limit <= left_max):
            raise ValueError('Left endpoints outside selected test envelope')
        if not (right_min <= self.right_limit <= self.right_start <= 0x0600):
            raise ValueError('Right endpoints outside selected test envelope')
        if not math.isfinite(self.input_full_scale) or self.input_full_scale <= 0:
            raise ValueError('input_full_scale must be positive and finite')
        if not math.isfinite(self.turn_full_scale) or self.turn_full_scale <= 0:
            raise ValueError('turn_full_scale must be positive and finite')
        if not (0.1 <= self.command_timeout <= 0.4):
            raise ValueError('command_timeout must be 0.1..0.4 seconds')
        if not (0.1 <= self.reply_timeout <= 0.4):
            raise ValueError('reply_timeout must be 0.1..0.4 seconds')
        # Faster response is opt-in for continuous joystick drive; other
        # profiles retain their existing validation bound and defaults.
        slew_limit = 4096 if self.continuous_drive is True else 2048
        if not (128 <= self.slew_codes_per_second <= slew_limit):
            raise ValueError('slew must be 128..%d DAC codes/second' % slew_limit)
        if not math.isfinite(self.soft_stop_seconds) or not 0 <= self.soft_stop_seconds <= 1.0:
            raise ValueError('soft_stop_seconds must be 0..1 seconds')
        if not isinstance(self.automatic_direction_change, bool):
            raise ValueError('automatic_direction_change must be boolean')
        if self.automatic_direction_change and not self.soft_stop_seconds:
            raise ValueError('Automatic direction change requires a bounded soft stop')
        if not math.isfinite(self.neutral_dwell_seconds) or not .1 <= self.neutral_dwell_seconds <= .5:
            raise ValueError('neutral_dwell_seconds must be 0.1..0.5 seconds')
        if not isinstance(self.allow_diagonal, bool):
            raise ValueError('allow_diagonal must be boolean')
        if self.allow_diagonal and not self.automatic_direction_change:
            raise ValueError('Diagonal control requires automatic_direction_change')
        if not isinstance(self.continuous_steering, bool):
            raise ValueError('continuous_steering must be boolean')
        if self.continuous_steering and not self.allow_diagonal:
            raise ValueError('Continuous steering requires diagonal control')
        if not isinstance(self.continuous_drive, bool):
            raise ValueError('continuous_drive must be boolean')
        if self.continuous_drive and not self.continuous_steering:
            raise ValueError('Continuous drive requires continuous steering')
        if self.ramp_profile not in ('linear', 's_curve'):
            raise ValueError('ramp_profile must be linear or s_curve')
        if not math.isfinite(self.ramp_time_constant) or not .02 <= self.ramp_time_constant <= .2:
            raise ValueError('ramp_time_constant must be 0.02..0.2 seconds')
        if self.startup_slew_codes_per_second != 0.0 and not (
                self.extended_joystick_limits and self.ramp_profile == 's_curve'
                and self.slew_codes_per_second <= self.startup_slew_codes_per_second <= slew_limit):
            raise ValueError('Startup slew requires the S-curve joystick profile and a bounded rate')


class ManualControl:
    """Require fresh input, neutral confirmation and valid recent readbacks."""

    def __init__(self, config, now):
        self.config = config
        self.first_send_at = None
        self.last_input = None
        self.last_tick = now
        self.last_match = None
        self.neutral_ack = False
        self.armed = False
        self.fault = None
        self.input = 0.0
        self.angular = 0.0
        self.output_a = float(NEUTRAL)
        self.output_b = float(NEUTRAL)
        self.direction = 0
        self.axis = None
        self.pending = deque(maxlen=64)
        self.neutral_since = now
        self.stopping_since = None
        self.stop_origin = (float(NEUTRAL), float(NEUTRAL))
        self.transition_neutral_since = None
        self.vector_reversal = False
        self.startup_axis = None
        self.ramps = tuple(SCurveRamp(NEUTRAL, config.slew_codes_per_second,
                                     config.ramp_time_constant) for _ in range(2))

    def reset_ramps(self):
        """Never carry hidden smoothing state across a safety stop/re-arm."""
        self.startup_axis = None
        for ramp in self.ramps:
            ramp.reset(NEUTRAL)

    def ramp_outputs(self, targets, dt):
        """Both channels follow current targets on the same timer."""
        if self.config.ramp_profile == 's_curve':
            self.output_a, self.output_b = (
                ramp.step(target, dt) for ramp, target in zip(self.ramps, targets))
        else:
            step = self.config.slew_codes_per_second * dt
            self.output_a, self.output_b = (
                old + max(-step, min(step, target - old))
                for old, target in zip((self.output_a, self.output_b), targets))

    def stop_progress(self, now, dt):
        """Comfort stop only; the independent hard stop bypasses this path."""
        self.startup_axis = None
        if self.config.ramp_profile == 's_curve':
            self.ramp_outputs((NEUTRAL, NEUTRAL), dt)
            # Wait for internal states as well, preventing residual motion
            # after neutral readback permits a new direction.
            return all(r.output == NEUTRAL and r.first == NEUTRAL and
                       r.driver == NEUTRAL for r in self.ramps)
        ratio = min(1., max(0., (now - self.stopping_since) /
                            self.config.soft_stop_seconds))
        self.output_a, self.output_b = (
            origin + ratio * (NEUTRAL - origin) for origin in self.stop_origin)
        return ratio >= 1.

    def stop_immediately(self, now):
        """Bypass comfort ramp for disable, stale input, shutdown and faults."""
        self.input = self.angular = 0.0
        self.output_a = self.output_b = float(NEUTRAL)
        self.direction, self.axis = 0, None
        self.armed = self.neutral_ack = False
        self.neutral_since = now
        self.stopping_since = None
        self.transition_neutral_since = None
        self.last_input = None
        self.vector_reversal = False
        self.reset_ramps()

    def fail(self, reason):
        """Latch host faults; only a node restart clears them."""
        if self.fault is None:
            self.fault = reason
        self.armed = False
        self.neutral_ack = False
        self.input = 0.0
        self.angular = 0.0
        self.output_a = float(NEUTRAL)
        self.output_b = float(NEUTRAL)
        self.direction = 0
        self.axis = None
        self.neutral_since = self.last_tick
        self.stopping_since = None
        self.transition_neutral_since = None
        self.vector_reversal = False
        self.reset_ramps()

    def command(self, linear, unsupported, now, angular=0.0):
        """Accept bounded axes; explicit zero re-arms after expiry."""
        if not all(math.isfinite(x) for x in (linear, angular, *unsupported)):
            self.fail('Non-finite Twist input')
            return
        linear = 0.0 if abs(linear) <= 1e-9 else linear
        angular = 0.0 if abs(angular) <= 1e-9 else angular
        self.last_input = now
        mixed = abs(linear) > 1e-9 and abs(angular) > 1e-9
        disabled_turn = abs(angular) > 1e-9 and not self.config.enable_steering
        if (any(abs(x) > 1e-9 for x in unsupported) or
                (mixed and not self.config.allow_diagonal) or disabled_turn):
            self.stop_immediately(now)
            return
        if self.config.allow_diagonal:
            self.command_vector(linear, angular, now)
            return
        if self.stopping_since is not None:
            # Only the opt-in joystick mode keeps the latest *fresh* demand.
            # Disable/fault/stale-input paths erase it via stop_immediately/fail.
            if self.config.automatic_direction_change:
                self.input, self.angular = linear, angular
            else:
                self.input = self.angular = 0.0
            return
        self.input = linear
        self.angular = angular
        if self.transition_neutral_since is not None:
            return  # Keep requesting neutral until the dwell and readback pass.
        requested_axis = 'steering' if angular else 'speed'
        requested_direction = 1 if (angular or linear) > 0 else -1
        if (self.config.automatic_direction_change and self.direction
                and (linear or angular) and self.armed and self.neutral_ack
                and (requested_axis != self.axis or requested_direction != self.direction)):
            self.stopping_since = now
            self.stop_origin = (self.output_a, self.output_b)
            return
        if abs(linear) <= 1e-9 and abs(angular) <= 1e-9:
            if (self.config.soft_stop_seconds and self.direction and self.armed
                    and self.neutral_ack and self.fault is None):
                self.stopping_since = now
                self.stop_origin = (self.output_a, self.output_b)
                return
            self.input = 0.0
            self.angular = 0.0
            if self.direction:
                self.neutral_ack = False
                self.neutral_since = now
            self.output_a = float(NEUTRAL)
            self.output_b = float(NEUTRAL)
            self.reset_ramps()
            self.direction = 0
            self.axis = None
            self.armed = self.fault is None

    def command_vector(self, linear, angular, now):
        """Follow current targets; continuous axes cross center without a dwell."""
        linear = max(-1., min(1., linear / self.config.input_full_scale))
        angular = max(-1., min(1., angular / self.config.turn_full_scale))
        budget = max(1., abs(linear) + abs(angular))
        self.input = linear / budget * self.config.input_full_scale
        self.angular = angular / budget * self.config.turn_full_scale
        if self.transition_neutral_since is not None:
            return  # The latest demand waits for fresh neutral feedback.
        actual_a, actual_b = round(self.output_a) - NEUTRAL, round(self.output_b) - NEUTRAL
        steering_reversing = actual_a * self.angular < 0
        speed_reversing = actual_b * self.input < 0
        reversing = ((speed_reversing and not self.config.continuous_drive) or
                     (steering_reversing and not self.config.continuous_steering))
        centered = self.input == 0 and self.angular == 0
        moving = actual_a != 0 or actual_b != 0
        if reversing and moving and self.armed and self.neutral_ack:
            self.vector_reversal = True
        if self.vector_reversal or centered:
            if moving and self.armed and self.neutral_ack and self.fault is None:
                if self.stopping_since is None:
                    self.stopping_since = now
                    self.stop_origin = (self.output_a, self.output_b)
                return
            if centered and self.stopping_since is None:
                self.armed = self.fault is None
            return
        # Passing briefly through center must not queue an unnecessary stop.
        # A guarded reversal cannot cancel its stop, even if demand changes.
        # Continuous axes follow the latest targets instead of queuing a
        # stop/readback/dwell sequence. Initial arming and fault gates still apply.
        self.stopping_since = None

    def tick_vector(self, now, dt):
        """Slew both DACs with the selected reversal policy."""
        if self.transition_neutral_since is not None:
            if (not self.neutral_ack or
                    now - self.transition_neutral_since < self.config.neutral_dwell_seconds):
                return encode()
            self.transition_neutral_since = None
            self.vector_reversal = False
        if not self.neutral_ack:
            return encode()
        if self.stopping_since is not None:
            if self.stop_progress(now, dt):
                self.output_a = self.output_b = float(NEUTRAL)
                self.stopping_since = None
                self.neutral_since = now
                self.neutral_ack = False
                self.direction, self.axis = 0, None
                if self.vector_reversal:
                    self.transition_neutral_since = now
            return encode(a=round(self.output_a), b=round(self.output_b))
        targets = self.target_a(), self.target_b()
        if self.config.startup_slew_codes_per_second and self.advance_startup(targets, dt):
            return encode(a=round(self.output_a), b=round(self.output_b))
        self.ramp_outputs(targets, dt)
        return encode(a=round(self.output_a), b=round(self.output_b))

    def advance_startup(self, targets, dt):
        """Slew faster up to the start code for one axis from confirmed neutral."""
        a, b = targets
        c = self.config
        axis = None
        if a == NEUTRAL and b != NEUTRAL:
            axis = (1, c.forward_start if b > NEUTRAL else c.reverse_start)
        elif b == NEUTRAL and a != NEUTRAL:
            axis = (0, c.left_start if a > NEUTRAL else c.right_start)
        if all(r.output == r.first == r.driver == NEUTRAL for r in self.ramps):
            self.startup_axis = axis
        if axis is None or axis != self.startup_axis:
            self.startup_axis = None
            return False

        index, start = axis
        ramp = self.ramps[index]
        rate = c.startup_slew_codes_per_second
        seconds = min(dt, abs(start - ramp.driver) / rate)
        ramp.step(start, seconds, rate=rate)
        if ramp.driver == start or seconds < dt:
            self.startup_axis = None
            ramp.step(targets[index], dt - seconds)
        self.output_a, self.output_b = (r.output for r in self.ramps)
        return True

    def sent(self, payload, now):
        """Track only successful sends, for readback matching."""
        if self.first_send_at is None:
            self.first_send_at = now
        self.pending.append((now, payload[:4]))

    def feedback(self, data, now):
        """Validate v1 registers and fault bytes; timeout FF is not an ACK."""
        if len(data) != 8 or data[7] != 1:
            self.fail('Reply is not firmware diagnosis v1')
            return False
        a = int.from_bytes(data[:2], 'little')
        b = int.from_bytes(data[2:4], 'little')
        if a > 0x0FFF or b > 0x0FFF or data[5] or data[6]:
            self.fail('DAC transaction/readback error')
            return False
        if data[4] == 0xFF:
            return False
        if data[4] != 0:
            self.fail('Firmware DAC fault/latch: 0x%02X' % data[4])
            return False
        matches = [stamp for stamp, expected in self.pending
                   if 0 <= now - stamp <= self.config.reply_timeout and
                   data[:4] == expected]
        if not matches:
            return False
        # A delayed frame must not give an old command another timeout window.
        self.last_match = max(matches)
        if a == NEUTRAL and b == NEUTRAL and max(matches) >= self.neutral_since:
            self.neutral_ack = True
        return True

    def target_b(self):
        """Map normalized demand into bounded provisional endpoints."""
        amount = min(1.0, abs(self.input) / self.config.input_full_scale)
        if self.input > 0:
            lo, hi = self.config.forward_start, self.config.forward_limit
        elif self.input < 0:
            lo, hi = self.config.reverse_start, self.config.reverse_limit
        else:
            return NEUTRAL
        return round(lo + amount * (hi - lo))

    def tick(self, now):
        """Choose bounded outputs; optional comfort stop never delays a fault stop."""
        dt = max(0.0, min(now - self.last_tick, 0.1))
        self.last_tick = now
        # ROS startup can delay the first tick. The reply is due only once
        # a frame has actually been sent.
        reference = self.last_match if self.last_match is not None else self.first_send_at
        if reference is not None and now - reference > self.config.reply_timeout:
            self.fail('No matching healthy CAN readback within timeout')
        if (self.last_input is None or
                now - self.last_input > self.config.command_timeout):
            self.stop_immediately(now)
        if self.fault or not self.config.enable_motion or not self.armed:
            self.stopping_since = None
            self.transition_neutral_since = None
            self.output_a = float(NEUTRAL)
            self.output_b = float(NEUTRAL)
            self.direction = 0
            self.axis = None
            self.vector_reversal = False
            self.reset_ramps()
            return encode()
        if self.config.allow_diagonal:
            return self.tick_vector(now, dt)
        if self.transition_neutral_since is not None:
            if (not self.neutral_ack or
                    now - self.transition_neutral_since < self.config.neutral_dwell_seconds):
                return encode()
            self.transition_neutral_since = None
        if not self.neutral_ack:
            return encode()
        if self.stopping_since is not None:
            if self.stop_progress(now, dt):
                if self.config.automatic_direction_change:
                    self.output_a = self.output_b = float(NEUTRAL)
                    self.direction, self.axis = 0, None
                    self.stopping_since = None
                    self.transition_neutral_since = self.neutral_since = now
                    self.neutral_ack = False
                else:
                    self.stop_immediately(now)
            return encode(a=round(self.output_a), b=round(self.output_b))
        if self.input == 0 and self.angular == 0:
            self.output_a = self.output_b = float(NEUTRAL)
            self.reset_ramps()
            self.direction, self.axis = 0, None
            return encode()
        axis = 'steering' if self.angular else 'speed'
        demand = self.angular if self.angular else self.input
        direction = 1 if demand > 0 else -1
        if self.direction and (direction != self.direction or axis != self.axis):
            self.armed = False
            self.neutral_ack = False
            self.neutral_since = now
            self.output_a = float(NEUTRAL)
            self.output_b = float(NEUTRAL)
            self.reset_ramps()
            self.direction = 0
            self.axis = None
            return encode()
        self.direction = direction
        self.axis = axis
        self.ramp_outputs((self.target_a(), self.target_b()), dt)
        return encode(a=round(self.output_a), b=round(self.output_b))

    def target_a(self):
        """Map positive angular.z to observed left, negative to right."""
        amount = min(1.0, abs(self.angular) / self.config.turn_full_scale)
        if self.angular > 0:
            lo, hi = self.config.left_start, self.config.left_limit
        elif self.angular < 0:
            lo, hi = self.config.right_start, self.config.right_limit
        else:
            return NEUTRAL
        return round(lo + amount * (hi - lo))


class KeyDemand:
    """Expire key events independently of ROS message repetition."""

    def __init__(self, timeout=0.25):
        self.timeout = timeout
        self.last_key = None
        self.demand = 0.0
        self.angular_demand = 0.0

    def press(self, key, now):
        """Map cardinal keys; other keys explicitly request neutral."""
        self.last_key = now
        self.demand = {'i': 0.5, ',': -0.5}.get(key, 0.0)
        self.angular_demand = {'j': 0.5, 'l': -0.5}.get(key, 0.0)

    def value(self, now):
        """Never keep an old key alive by publishing fresh ROS messages."""
        return self.axes(now)[0]

    def axes(self, now):
        """Return both demands; expiry stops movement and steering together."""
        if self.last_key is None or now - self.last_key >= self.timeout:
            return (0.0, 0.0)
        return (self.demand, self.angular_demand)
