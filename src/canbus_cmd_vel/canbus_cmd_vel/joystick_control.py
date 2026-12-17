"""Joystick decoding and operator enable interlock, without ROS or CAN."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class JoystickConfig:
    linear_axis: int = 1
    angular_axis: int = 0
    linear_sign: float = 1.0
    angular_sign: float = 1.0
    enable_button: int = 4
    stop_button: int = 1
    deadzone: float = 0.12
    freshness: float = 0.2
    full_scale: float = 0.5
    flexible_directions: bool = False
    axis_hysteresis: float = 0.15
    allow_diagonal: bool = False

    def __post_init__(self):
        if min(self.linear_axis, self.angular_axis, self.enable_button) < 0:
            raise ValueError('Axes and enable button must be nonnegative')
        if self.linear_axis == self.angular_axis:
            raise ValueError('Use distinct linear and angular axes')
        if self.stop_button < -1 or self.stop_button == self.enable_button:
            raise ValueError('STOP must be distinct from enable; -1 disables joystick STOP')
        if self.linear_sign not in (-1., 1.) or self.angular_sign not in (-1., 1.):
            raise ValueError('Axis signs must be -1 or +1')
        if not 0 <= self.deadzone <= 0.3 or not 0.1 <= self.freshness <= 0.3:
            raise ValueError('Invalid deadzone/freshness')
        if not math.isfinite(self.full_scale) or not 0 < self.full_scale <= 1:
            raise ValueError('full_scale must be 0..1')
        if not isinstance(self.flexible_directions, bool):
            raise ValueError('flexible_directions must be boolean')
        if not math.isfinite(self.axis_hysteresis) or not 0 <= self.axis_hysteresis <= .5:
            raise ValueError('axis_hysteresis must be 0..0.5')
        if not isinstance(self.allow_diagonal, bool):
            raise ValueError('allow_diagonal must be boolean')
        if self.allow_diagonal and not self.flexible_directions:
            raise ValueError('Diagonal input requires flexible_directions')


class JoystickDemand:
    """Require released enable at center, then held enable at center before moving."""

    def __init__(self, config):
        self.config = config
        self.last_received = None
        self.released_center = self.armed = False
        self.axis = None
        self.direction = 0
        self.output = (0., 0., False)
        self.reason = 'Menunggu joystick; lepaskan LB dan pusatkan stik'

    def invalidate(self, reason):
        self.released_center = self.armed = False
        self.axis = None
        self.direction = 0
        self.output = (0., 0., False)
        self.reason = reason

    def normalize(self, value):
        magnitude = max(0., (min(1., abs(value)) - self.config.deadzone) /
                        (1. - self.config.deadzone))
        return math.copysign(magnitude, value)

    def update(self, axes, buttons, now):
        c = self.config
        if (len(axes) <= max(c.linear_axis, c.angular_axis) or
                len(buttons) <= max(c.enable_button, c.stop_button) or
                any(not math.isfinite(v) or abs(v) > 1.05 for v in axes) or
                any(v not in (0, 1) for v in buttons)):
            self.invalidate('Joystick tidak valid atau pemetaan sumbu/tombol tidak cocok')
            return
        self.last_received = now
        linear = self.normalize(axes[c.linear_axis] * c.linear_sign)
        angular = self.normalize(axes[c.angular_axis] * c.angular_sign)
        centered = linear == 0 and angular == 0
        pressed = bool(buttons[c.enable_button])
        if c.stop_button >= 0 and buttons[c.stop_button]:
            self.invalidate('STOP joystick; lepas LB dan pusatkan stik untuk mengaktifkan lagi')
            return
        if not pressed:
            self.invalidate('LB dilepas; perintah netral segera')
            self.released_center = centered
            return
        if not self.armed:
            if not self.released_center or not centered:
                self.output = (0., 0., False)
                self.reason = 'Pusatkan stik dengan LB dilepas, lalu tahan LB saat masih di tengah'
                return
            self.armed = True
        if centered:
            self.axis, self.direction = None, 0
            self.output = (0., 0., True)
            self.reason = 'Stik tengah; target berhenti bertahap'
            return
        if c.allow_diagonal:
            # Share one demand budget between translation and rotation. A corner
            # must not request two full-scale motions at once.
            budget = max(1., abs(linear) + abs(angular))
            self.output = (linear / budget * c.full_scale,
                           angular / budget * c.full_scale, True)
            self.axis, self.direction = 'combined', 0
            self.reason = 'Dua sumbu; maju/mundur dan belok dapat digabung'
            return
        if self.axis is None:
            self.axis = 'linear' if abs(linear) >= abs(angular) else 'angular'
        elif c.flexible_directions:
            # A clear change of the dominant axis may request another direction.
            # The CAN bridge performs the ramp/neutral/readback handover.
            current = abs(linear) if self.axis == 'linear' else abs(angular)
            other = abs(angular) if self.axis == 'linear' else abs(linear)
            if other > current + c.axis_hysteresis:
                self.axis = 'angular' if self.axis == 'linear' else 'linear'
        value = linear if self.axis == 'linear' else angular
        sign = 1 if value > 0 else -1 if value < 0 else 0
        if not c.flexible_directions and self.direction and sign and sign != self.direction:
            self.output = (0., 0., True)
            self.reason = 'Kembali ke tengah dahulu sebelum mengganti arah'
            return
        if sign:
            self.direction = sign
        demand = value * c.full_scale
        self.output = ((demand, 0., True) if self.axis == 'linear' else (0., demand, True))
        self.reason = 'Sumbu ' + self.axis + '; kemiringan mengatur permintaan HEX'

    def read(self, now):
        if self.last_received is None or not 0 <= now - self.last_received <= self.config.freshness:
            self.invalidate('Data joystick terputus/usang; netral segera; aktifkan ulang dari tengah')
        return self.output
