"""Select a single normalized demand source; no ROS, CAN or Nav2 side effects."""
from dataclasses import dataclass
import math

from .joystick_control import JoystickConfig, JoystickDemand


@dataclass(frozen=True)
class ModeConfig:
    auto_button: int = 3       # Y, verify raw /joy on the actual controller.
    manual_button: int = 2     # X.
    allow_autonomy: bool = False
    auto_timeout: float = .2
    readiness_timeout: float = .3
    handover_seconds: float = .1

    def __post_init__(self):
        if (any(type(x) is not int or x < 0 for x in
                (self.auto_button, self.manual_button)) or
                self.auto_button == self.manual_button):
            raise ValueError('Mode buttons must be distinct nonnegative indices')
        if not isinstance(self.allow_autonomy, bool):
            raise ValueError('allow_autonomy must be boolean')
        if not .1 <= self.auto_timeout <= .3 or not .1 <= self.readiness_timeout <= .4:
            raise ValueError('Invalid autonomous input/readiness timeout')
        if not .1 <= self.handover_seconds <= .3:
            raise ValueError('Invalid zero-demand handover interval')


@dataclass(frozen=True)
class Selection:
    linear: float
    angular: float
    enabled: bool
    mode: str
    reason: str


class ModeControl:
    """Y requests auto without LB; X/analog override it; B/lost Joy stop both."""

    def __init__(self, joystick=None, config=None):
        self.manual = JoystickDemand(joystick or JoystickConfig())
        self.config = config or ModeConfig()
        c, j = self.config, self.manual.config
        if {c.auto_button, c.manual_button} & {j.enable_button, j.stop_button}:
            raise ValueError('Mode buttons must differ from enable and STOP')
        self.mode = 'MANUAL'
        self.reason = 'Manual; menunggu joystick'
        self.buttons = None
        self.last_joy = None
        self.entered_auto = None
        self.zero_since = None
        self.auto_received = None
        self.auto_demand = (0., 0.)
        self.auto_paused = False
        self.ready_received = None
        self.ready = False
        self.cancel_generation = 0

    @property
    def auto_requested(self):
        return self.mode != 'MANUAL'

    def to_manual(self, reason, reset=False):
        if self.auto_requested:
            self.cancel_generation += 1
            self.ready, self.ready_received = False, None
        self.mode, self.reason = 'MANUAL', reason
        self.entered_auto = self.zero_since = self.auto_received = None
        self.auto_demand = (0., 0.)
        self.auto_paused = False
        if reset:
            self.manual.invalidate(reason)

    def invalidate_joy(self, reason):
        self.to_manual(reason, reset=True)
        self.last_joy = self.buttons = None

    def invalidate_auto(self, reason):
        self.ready = False
        self.auto_received = self.zero_since = None
        if self.mode == 'AUTO':
            self.to_manual(reason, reset=True)

    def update_joy(self, axes, buttons, now):
        c, j = self.config, self.manual.config
        required = max(c.auto_button, c.manual_button, j.enable_button, j.stop_button)
        if (len(axes) <= max(j.linear_axis, j.angular_axis) or len(buttons) <= required or
                any(not math.isfinite(x) or abs(x) > 1.05 for x in axes) or
                any(x not in (0, 1) for x in buttons)):
            self.invalidate_joy('Data/pemetaan joystick tidak valid; berhenti')
            return
        previous, self.buttons = self.buttons, tuple(buttons)
        self.last_joy = now
        self.manual.update(axes, buttons, now)
        if j.stop_button >= 0 and buttons[j.stop_button]:
            self.to_manual('STOP B; otonom dibatalkan', reset=True)
            return
        centered = all(abs(axes[i]) <= j.deadzone for i in (j.linear_axis, j.angular_axis))
        # Level-triggered overrides take priority even if Y is pressed together.
        if buttons[c.manual_button] or not centered:
            if self.auto_requested:
                self.to_manual('X/analog mengambil alih ke manual')
            return
        # A button already held at connection/reconnection never starts autonomy.
        rising_auto = previous is not None and buttons[c.auto_button] and not previous[c.auto_button]
        if rising_auto and not self.auto_requested:
            self.mode, self.reason = 'AUTO_WAIT', 'Permintaan otonom; menunggu backend siap'
            self.entered_auto = now
            self.zero_since = self.auto_received = None
            self.auto_demand = (0., 0.)

    def update_ready(self, value, now):
        self.ready, self.ready_received = bool(value), now
        if not self.ready and self.mode == 'AUTO':
            self.to_manual('Backend otonom tidak siap; berhenti', reset=True)

    def update_auto(self, linear, angular, now):
        """Accept only normalized, calibrated upstream demands, not raw Nav2 SI."""
        if (not all(math.isfinite(x) for x in (linear, angular)) or
                abs(linear) + abs(angular) > self.manual.config.full_scale + 1e-9):
            self.invalidate_auto('Permintaan otonom invalid/di luar anggaran')
            return False
        self.auto_demand, self.auto_received = (linear, angular), now
        return True

    @staticmethod
    def fresh(received, now, timeout):
        return received is not None and 0 <= now - received <= timeout

    def read(self, now):
        j, c = self.manual.config, self.config
        if not self.fresh(self.last_joy, now, j.freshness):
            self.invalidate_joy('Joystick terputus/usang; berhenti dan aktifkan ulang')
        if self.mode == 'MANUAL':
            linear, angular, enabled = self.manual.read(now)
            return Selection(linear, angular, enabled, self.mode, self.reason)
        healthy = c.allow_autonomy and self.ready and self.fresh(
            self.ready_received, now, c.readiness_timeout)
        fresh_command = self.fresh(self.auto_received, now, c.auto_timeout)
        after_request = fresh_command and self.auto_received > self.entered_auto
        if self.mode == 'AUTO_WAIT':
            # Old commands cannot start a new session. Emit zero while the
            # existing bridge obtains its own neutral readback and arms.
            if not healthy or not after_request:
                self.zero_since = None
                reason = ('Otonom belum diizinkan; backend/kalibrasi belum dipasang'
                          if not c.allow_autonomy else 'Menunggu backend sehat dan perintah baru')
                return Selection(0., 0., False, self.mode, reason)
            if self.zero_since is None:
                self.zero_since = now
            if now - self.zero_since < c.handover_seconds:
                return Selection(0., 0., True, self.mode, 'Menyiapkan izin gerak dengan perintah nol')
            self.mode, self.reason = 'AUTO', 'Otonom aktif; LB tidak perlu ditahan'
        if not healthy or not after_request:
            self.to_manual('Data/backend otonom usang; berhenti dan aktifkan ulang', reset=True)
            return Selection(0., 0., False, self.mode, self.reason)
        # A safety-filtered AUTO zero must disable the bridge's comfort ramp.
        # Returning to movement requires the same neutral handover as AUTO entry.
        if self.auto_demand == (0., 0.):
            self.auto_paused = True
            self.zero_since = None
            return Selection(0., 0., False, self.mode, 'AUTO menahan gerak pada netral')
        if self.auto_paused:
            if self.zero_since is None:
                self.zero_since = now
            if now - self.zero_since < c.handover_seconds:
                return Selection(0., 0., True, self.mode, 'AUTO menunggu readback netral sebelum lanjut')
            self.auto_paused = False
        return Selection(*self.auto_demand, True, self.mode, self.reason)
