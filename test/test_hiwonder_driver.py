"""Hiwonder I²C driver logic against a fake SMBus (no hardware needed)."""
import struct
import sys
import types


class FakeBus:
    def __init__(self, _bus):
        self.writes = []
        self.regs = {60: list(struct.pack('<iiii', 100, -5, 3960, 7)), 0: [0xA4, 0x2E]}  # 11.94 V

    def write_i2c_block_data(self, addr, reg, data):
        assert addr == 0x34
        self.writes.append((reg, list(data)))

    def read_i2c_block_data(self, addr, reg, n):
        return self.regs[reg][:n]


sys.modules['smbus2'] = types.SimpleNamespace(SMBus=FakeBus)
from ackermann_bot import hardware as H  # noqa: E402


def test_init_sets_motor_type_and_polarity():
    d = H.HiwonderI2CMotorDriver(motor_type=3, encoder_polarity=0)
    regs = [w[0] for w in d.bus.writes]
    assert regs[:2] == [20, 21] and d.bus.writes[0][1] == [3]


def test_encoder_and_battery():
    d = H.HiwonderI2CMotorDriver()
    assert d.counts() == [100, -5, 3960, 7]
    left = H.HiwonderChannelEncoder(d, 3)          # M3
    right = H.HiwonderChannelEncoder(d, 1, invert=True)
    assert left.read() == 3960 and right.read() == -100
    assert abs(d.voltage() - 11.94) < 1e-6


def test_speed_command_both_channels_one_frame():
    d = H.HiwonderI2CMotorDriver()
    ml = H.HiwonderChannelMotor(d, 3, 'speed', False, 68.0)
    mr = H.HiwonderChannelMotor(d, 1, 'speed', True, 68.0)
    ml.set(0.5)
    mr.set(0.5)
    reg, data = d.bus.writes[-1]
    assert reg == 51
    signed = [b - 256 if b > 127 else b for b in data]
    assert signed == [-34, 0, 34, 0]                 # M1 reversed, M3 forward (Hiwonder sample)


def test_pwm_mode_clamped():
    d = H.HiwonderI2CMotorDriver()
    m = H.HiwonderChannelMotor(d, 2, 'pwm')
    m.set(5.0)
    reg, data = d.bus.writes[-1]
    assert reg == 31 and data[1] == 100
