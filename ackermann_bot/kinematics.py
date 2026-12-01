"""Pure-Python Ackermann kinematics (no ROS imports → unit-testable anywhere).

Conventions (REP-103): x forward, y left, z up, positive yaw = counter-clockwise (left turn).
The "virtual" steering angle `delta` is the bicycle-model angle of an imaginary wheel at the
centre of the front axle. Real left/right wheel angles follow the Ackermann condition.
"""
import math


def clamp(value, low, high):
    return max(low, min(high, value))


def twist_to_ackermann(v, w, wheelbase, track, max_steer):
    """cmd_vel (v [m/s], w [rad/s]) → (delta [rad], v_rear_left, v_rear_right [m/s]).

    An Ackermann car cannot turn on the spot, so for |v|≈0 steering is held at 0
    unless w is requested, in which case wheels are pre-steered but not driven.
    The rear axle uses an electronic differential so each rear wheel follows its own arc.
    """
    if abs(v) < 1e-4:
        delta = 0.0 if abs(w) < 1e-4 else math.copysign(max_steer, w)
        return delta, 0.0, 0.0
    delta = clamp(math.atan(wheelbase * w / v), -max_steer, max_steer)
    k = track * math.tan(delta) / (2.0 * wheelbase)   # = (track/2) / R
    return delta, v * (1.0 - k), v * (1.0 + k)


def front_wheel_angles(delta, wheelbase, track):
    """Virtual angle → (left, right) real wheel angles that satisfy the Ackermann condition."""
    if abs(delta) < 1e-6:
        return 0.0, 0.0
    radius = wheelbase / math.tan(delta)              # signed turning radius of axle centre
    left = math.atan(wheelbase / (radius - track / 2.0))
    right = math.atan(wheelbase / (radius + track / 2.0))
    return left, right


def front_wheel_speeds(v, delta, wheelbase, track):
    """Linear speed of each front wheel (used only to animate the passive front wheels)."""
    if abs(delta) < 1e-6:
        return v, v
    radius = wheelbase / math.tan(delta)
    w = v / radius
    left = w * math.hypot(radius - track / 2.0, wheelbase)
    right = w * math.hypot(radius + track / 2.0, wheelbase)
    sign = 1.0 if v >= 0 else -1.0
    return math.copysign(abs(left), sign), math.copysign(abs(right), sign)


def rear_to_body(v_left, v_right, delta, wheelbase, track, use_steer_for_yaw=True):
    """Measured rear wheel speeds → (v, w) of base_link (rear axle centre).

    Yaw rate from the steering angle (bicycle model) is far less noisy than from the
    small rear-wheel speed difference, so it is used by default.
    """
    v = 0.5 * (v_left + v_right)
    if use_steer_for_yaw:
        w = v * math.tan(delta) / wheelbase
    else:
        w = (v_right - v_left) / track
    return v, w


def integrate_pose(x, y, yaw, v, w, dt):
    """Exact arc integration (falls back to midpoint for straight lines)."""
    if abs(w) < 1e-6:
        x += v * dt * math.cos(yaw + 0.5 * w * dt)
        y += v * dt * math.sin(yaw + 0.5 * w * dt)
    else:
        r = v / w
        x += r * (math.sin(yaw + w * dt) - math.sin(yaw))
        y -= r * (math.cos(yaw + w * dt) - math.cos(yaw))
    yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
    return x, y, yaw


def steer_to_pulse_us(delta, center_us, us_per_rad, invert=False, min_us=500, max_us=2500):
    """Virtual steering angle → servo pulse width.  Calibrate center_us and us_per_rad
    on your linkage (see README §Calibration) – the servo horn → wheel ratio is not 1:1."""
    if invert:
        delta = -delta
    return clamp(center_us + us_per_rad * delta, min_us, max_us)


def yaw_to_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def euler_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def quaternion_to_euler(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(clamp(2 * (w * y - z * x), -1.0, 1.0))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class PI:
    """Velocity PI(D) controller with feed-forward and anti-windup, output in [-1, 1]."""

    def __init__(self, kp, ki, kd=0.0, kff=1.0, i_limit=0.5):
        self.kp, self.ki, self.kd, self.kff, self.i_limit = kp, ki, kd, kff, i_limit
        self.integral = 0.0
        self.prev_err = 0.0

    def reset(self):
        self.integral = 0.0
        self.prev_err = 0.0

    def update(self, target_norm, measured_norm, dt):
        """Both arguments normalised by max wheel speed (so gains are unit-free)."""
        err = target_norm - measured_norm
        self.integral = clamp(self.integral + err * dt, -self.i_limit, self.i_limit)
        deriv = (err - self.prev_err) / dt if dt > 0 else 0.0
        self.prev_err = err
        out = self.kff * target_norm + self.kp * err + self.ki * self.integral + self.kd * deriv
        return clamp(out, -1.0, 1.0)
