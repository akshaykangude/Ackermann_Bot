import math

from ackermann_bot import kinematics as K

L, T, MS = 0.17, 0.165, 0.45


def test_straight():
    d, vl, vr = K.twist_to_ackermann(0.3, 0.0, L, T, MS)
    assert d == 0 and vl == vr == 0.3


def test_left_turn_right_wheel_faster():
    d, vl, vr = K.twist_to_ackermann(0.2, 0.5, L, T, MS)
    assert d > 0 and vr > vl
    v, w = K.rear_to_body(vl, vr, d, L, T)
    assert math.isclose(v, 0.2, rel_tol=1e-9) and math.isclose(w, 0.5, rel_tol=1e-6)
    v2, w2 = K.rear_to_body(vl, vr, d, L, T, use_steer_for_yaw=False)
    assert math.isclose(w2, 0.5, rel_tol=1e-6)


def test_steer_clamped():
    d, _, _ = K.twist_to_ackermann(0.1, 5.0, L, T, MS)
    assert math.isclose(d, MS)


def test_ackermann_condition():
    left, right = K.front_wheel_angles(0.3, L, T)
    assert left > 0.3 > right > 0                       # inner wheel steers more
    # cot(outer) - cot(inner) = track / wheelbase
    assert math.isclose(1 / math.tan(right) - 1 / math.tan(left), T / L, rel_tol=1e-9)
    l2, r2 = K.front_wheel_angles(-0.3, L, T)
    assert math.isclose(l2, -right) and math.isclose(r2, -left)


def test_circle_closes():
    x = y = yaw = 0.0
    v, w = 0.2, 0.5
    for _ in range(int(2 * math.pi / w / 0.01)):
        x, y, yaw = K.integrate_pose(x, y, yaw, v, w, 0.01)
    assert abs(x) < 0.01 and abs(y) < 0.01


def test_servo_pulse():
    assert K.steer_to_pulse_us(0, 1500, 637) == 1500
    assert K.steer_to_pulse_us(10, 1500, 637, max_us=2100) == 2100
    assert K.steer_to_pulse_us(0.2, 1500, 637, invert=True) < 1500


def test_quaternion_roundtrip():
    q = K.euler_to_quaternion(0.1, -0.2, 1.3)
    r, p, y = K.quaternion_to_euler(*q)
    assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in ((r, 0.1), (p, -0.2), (y, 1.3)))


def test_pi_feedforward():
    pid = K.PI(0.8, 4.0)
    assert math.isclose(pid.update(0.5, 0.5, 0.02), 0.5)
    assert pid.update(1.0, 0.0, 0.02) == 1.0   # saturates
