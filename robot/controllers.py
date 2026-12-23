"""Feedback controllers that turn a distance error into a wheel speed.

Every controller takes the measured distance (cm) and returns a speed from
-100 (full reverse) to 100 (full forward). A positive error means the target
is farther than the setpoint, so the robot drives forward to close the gap.
"""
from dataclasses import dataclass, field

MAX_SPEED = 100.0


def clamp(value, low=-MAX_SPEED, high=MAX_SPEED):
    """Limit value to the range [low, high]."""
    return max(low, min(high, value))


@dataclass
class BangBang:
    """All-or-nothing control: full speed toward the setpoint at all times."""
    setpoint: float = 20.0
    speed: float = 60.0

    def update(self, distance, dt):
        error = distance - self.setpoint
        if error > 0:
            return self.speed
        if error < 0:
            return -self.speed
        return 0.0


@dataclass
class DeadBand:
    """Bang-bang control with a tolerance zone where the robot stays still.

    The zone stops the constant back-and-forth that bang-bang control causes
    near the setpoint, at the cost of resting anywhere inside the band.
    """
    setpoint: float = 20.0
    band: float = 3.0
    speed: float = 60.0

    def update(self, distance, dt):
        error = distance - self.setpoint
        if error > self.band:
            return self.speed
        if error < -self.band:
            return -self.speed
        return 0.0

    def in_band(self, distance):
        """True when the robot is close enough to the setpoint to stop."""
        return abs(distance - self.setpoint) <= self.band


@dataclass
class PD:
    """Proportional-derivative control.

    The proportional term pushes harder the farther the robot is from the
    setpoint. The derivative term reacts to how fast the error is changing
    and brakes the robot as it closes in, which reduces overshoot.
    """
    setpoint: float = 20.0
    kp: float = 2.5
    kd: float = 0.6
    min_speed: float = 0.0   # smallest speed that actually turns the wheels
    tolerance: float = 0.5   # errors smaller than this count as "arrived" (cm)
    _last_error: float = field(default=None, init=False, repr=False)

    def update(self, distance, dt):
        error = distance - self.setpoint
        if self._last_error is None or dt <= 0:
            derivative = 0.0
        else:
            derivative = (error - self._last_error) / dt
        self._last_error = error

        output = self.kp * error + self.kd * derivative
        if abs(error) < self.tolerance:
            return 0.0
        if 0 < abs(output) < self.min_speed:
            output = self.min_speed if output > 0 else -self.min_speed
        return clamp(output)

    def reset(self):
        """Forget the previous error, for example after the target was lost."""
        self._last_error = None


def make_controller(mode, setpoint):
    """Build a controller by name: 'bangbang', 'deadband' or 'pd'."""
    controllers = {"bangbang": BangBang, "deadband": DeadBand, "pd": PD}
    if mode not in controllers:
        raise ValueError(f"unknown mode {mode!r}, choose from {sorted(controllers)}")
    return controllers[mode](setpoint=setpoint)
