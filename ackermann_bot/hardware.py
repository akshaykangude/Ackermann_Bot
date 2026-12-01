"""Raspberry Pi 5 hardware layer: motor driver, quadrature encoders, steering servo, INA219.

Uses `lgpio` (works on Pi 5 / RP1, unlike RPi.GPIO and pigpio).
Install on the Pi:  sudo apt install python3-lgpio python3-smbus2
"""
import glob
import os
import threading
import time

try:
    import lgpio  # noqa: F401
except ImportError:  # allows import on a dev PC / in mock mode
    lgpio = None


# ───────────────────────────── GPIO chip ─────────────────────────────
def open_rp1_chip(preferred=-1):
    """Open the gpiochip that drives the 40-pin header.
    Pi 5 = RP1 ('pinctrl-rp1'); it is gpiochip4 on older kernels and gpiochip0 on newer ones."""
    if lgpio is None:
        raise RuntimeError('python3-lgpio is not installed (sudo apt install python3-lgpio)')
    if preferred >= 0:
        return lgpio.gpiochip_open(preferred)
    for chip in (0, 4, 1, 2, 3, 5, 10, 11, 12, 13):
        try:
            h = lgpio.gpiochip_open(chip)
        except Exception:
            continue
        try:
            info = lgpio.gpio_get_chip_info(h)
            label = str(info[3]) if len(info) > 3 else ''
            if 'rp1' in label.lower():
                return h
        except Exception:
            pass
        lgpio.gpiochip_close(h)
    return lgpio.gpiochip_open(0)


# ───────────────────────────── Encoders ─────────────────────────────
# Gray-code transition table for full x4 decoding: index = (prev_state << 2) | new_state
_QDEC = [0, +1, -1, 0,
         -1, 0, 0, +1,
         +1, 0, 0, -1,
         0, -1, +1, 0]


class QuadratureEncoder:
    """x4 decoder driven by lgpio edge alerts.  lgpio queues every edge together with the
    level at that instant, so counts stay correct even if Python is momentarily busy."""

    def __init__(self, h, pin_a, pin_b, invert=False):
        self.h, self.pin_a, self.pin_b = h, pin_a, pin_b
        self.sign = -1 if invert else 1
        self._lock = threading.Lock()
        self.count = 0
        self.errors = 0
        for p in (pin_a, pin_b):
            lgpio.gpio_claim_alert(h, p, lgpio.BOTH_EDGES, lgpio.SET_PULL_UP)
        self.a = lgpio.gpio_read(h, pin_a)
        self.b = lgpio.gpio_read(h, pin_b)
        self._cb_a = lgpio.callback(h, pin_a, lgpio.BOTH_EDGES, self._on_edge)
        self._cb_b = lgpio.callback(h, pin_b, lgpio.BOTH_EDGES, self._on_edge)

    def _on_edge(self, _chip, gpio, level, _tick):
        if level > 1:          # watchdog timeout event – ignore
            return
        prev = (self.a << 1) | self.b
        if gpio == self.pin_a:
            self.a = level
        else:
            self.b = level
        new = (self.a << 1) | self.b
        step = _QDEC[(prev << 2) | new]
        with self._lock:
            if step == 0 and prev != new:
                self.errors += 1   # skipped a state (shouldn't happen; check wiring/noise)
            self.count += step

    def read(self):
        with self._lock:
            return self.sign * self.count

    def close(self):
        for cb in (self._cb_a, self._cb_b):
            try:
                cb.cancel()
            except Exception:
                pass


# ───────────────────────────── Motor driver ─────────────────────────────
class MotorChannel:
    """One motor channel.

    driver_type 'ab'      : Cytron MDD3A / DRV8833 style – PWM on IN_A for forward, IN_B for reverse.
    driver_type 'pwm_dir' : Cytron MDD10A / BTS7960-with-logic style – PWM pin + DIR pin.
    """

    def __init__(self, h, pin1, pin2, driver_type='ab', freq=1000, invert=False):
        self.h, self.pin1, self.pin2 = h, pin1, pin2
        self.driver_type, self.freq = driver_type, freq
        self.sign = -1.0 if invert else 1.0
        for p in (pin1, pin2):
            lgpio.gpio_claim_output(h, p, 0)
        self.duty = 0.0

    def set(self, duty):
        """duty in [-1, 1]."""
        duty = max(-1.0, min(1.0, duty * self.sign))
        self.duty = duty
        pct = abs(duty) * 100.0
        if self.driver_type == 'pwm_dir':
            lgpio.gpio_write(self.h, self.pin2, 1 if duty >= 0 else 0)
            lgpio.tx_pwm(self.h, self.pin1, self.freq, pct)
        else:  # 'ab'
            if duty >= 0:
                lgpio.tx_pwm(self.h, self.pin2, self.freq, 0)
                lgpio.tx_pwm(self.h, self.pin1, self.freq, pct)
            else:
                lgpio.tx_pwm(self.h, self.pin1, self.freq, 0)
                lgpio.tx_pwm(self.h, self.pin2, self.freq, pct)

    def stop(self):
        try:
            lgpio.tx_pwm(self.h, self.pin1, self.freq, 0)
            if self.driver_type == 'ab':
                lgpio.tx_pwm(self.h, self.pin2, self.freq, 0)
            lgpio.gpio_write(self.h, self.pin1, 0)
            lgpio.gpio_write(self.h, self.pin2, 0)
        except Exception:
            pass


# ───────────────────────────── Steering servo ─────────────────────────────
class HardwarePWMServo:
    """Jitter-free servo pulses from the Pi 5 hardware PWM (sysfs).
    Needs in /boot/firmware/config.txt:  dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4  (GPIO12 = PWM0 ch 0)."""

    PERIOD_NS = 20_000_000  # 50 Hz

    def __init__(self, chip=-1, channel=0):
        self.base = self._find(chip, channel)
        if not os.path.exists(self.base):
            with open(os.path.dirname(self.base) + '/export', 'w') as f:
                f.write(str(channel))
            for _ in range(50):           # wait for udev to create the node
                if os.access(self.base + '/period', os.W_OK):
                    break
                time.sleep(0.02)
        self._w('enable', 0)
        self._w('period', self.PERIOD_NS)
        self._w('duty_cycle', 1_500_000)
        self._w('enable', 1)

    @staticmethod
    def _find(chip, channel):
        chips = sorted(glob.glob('/sys/class/pwm/pwmchip*'))
        if chip >= 0:
            return f'/sys/class/pwm/pwmchip{chip}/pwm{channel}'
        for c in chips:  # RP1 PWM0 exposes 4 channels
            try:
                with open(c + '/npwm') as f:
                    if int(f.read()) >= 4:
                        return f'{c}/pwm{channel}'
            except Exception:
                pass
        if not chips:
            raise RuntimeError('no /sys/class/pwm/pwmchip* – add dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4')
        return f'{chips[0]}/pwm{channel}'

    def _w(self, name, value):
        with open(f'{self.base}/{name}', 'w') as f:
            f.write(str(int(value)))

    def set_pulse_us(self, us):
        self._w('duty_cycle', int(us * 1000))

    def close(self):
        try:
            self._w('enable', 0)
        except Exception:
            pass


class LgpioServo:
    """Fallback: software-timed servo pulses via lgpio (small jitter, works without overlay)."""

    def __init__(self, h, pin):
        self.h, self.pin = h, pin
        lgpio.gpio_claim_output(h, pin, 0)
        self.set_pulse_us(1500)

    def set_pulse_us(self, us):
        lgpio.tx_servo(self.h, self.pin, int(us), 50)

    def close(self):
        try:
            lgpio.tx_servo(self.h, self.pin, 0)
        except Exception:
            pass


# ───────────────────────────── INA219 battery monitor (optional) ─────────────────────────────
class INA219:
    """Minimal INA219 reader (bus voltage + current).  0.1 Ω shunt, 32 V / 2 A range by default."""

    def __init__(self, bus=1, address=0x40, shunt_ohm=0.1):
        from smbus2 import SMBus
        self.bus = SMBus(bus)
        self.addr, self.shunt = address, shunt_ohm
        self._write(0x00, 0x399F)  # 32 V, ±320 mV shunt, 12-bit, continuous

    def _write(self, reg, val):
        self.bus.write_i2c_block_data(self.addr, reg, [(val >> 8) & 0xFF, val & 0xFF])

    def _read(self, reg):
        hi, lo = self.bus.read_i2c_block_data(self.addr, reg, 2)
        return (hi << 8) | lo

    def voltage(self):
        return (self._read(0x02) >> 3) * 0.004

    def current(self):
        raw = self._read(0x01)
        if raw > 32767:
            raw -= 65536
        return raw * 10e-6 / self.shunt   # shunt LSB = 10 µV


# ───────────────────────────── Hiwonder 4-channel I²C encoder motor driver ─────────────────────────────
class HiwonderI2CMotorDriver:
    """Hiwonder 4-Channel Encoder Motor Driver (I²C 0x34) – motors AND encoders on one board.

    Register map (from Hiwonder's Ackermann-chassis sample code):
      0   ADC_BAT                 uint16 LE, battery voltage in mV
      20  MOTOR_TYPE              0 none · 1 TT · 2 N20 · 3 JGB37-520
      21  MOTOR_ENCODER_POLARITY  0 / 1   (flip only if the speed loop runs away)
      31  MOTOR_FIXED_PWM         4 × int8, open loop  −100…100
      51  MOTOR_FIXED_SPEED       4 × int8, closed loop, encoder pulses per 10 ms
      60  MOTOR_ENCODER_TOTAL     4 × int32 LE, accumulated pulses
    Pi wiring: 5V→pin 2/4, GND→pin 6, SDA→pin 3 (GPIO2), SCL→pin 5 (GPIO3).
    """

    ADDR = 0x34
    REG_BAT, REG_TYPE, REG_POL, REG_PWM, REG_SPEED, REG_ENC = 0, 20, 21, 31, 51, 60

    def __init__(self, bus=1, address=0x34, motor_type=3, encoder_polarity=0):
        from smbus2 import SMBus
        self.bus = SMBus(bus)
        self.addr = address
        self._lock = threading.Lock()
        self.cmd = [0, 0, 0, 0]
        self._counts = [0, 0, 0, 0]
        self._counts_t = 0.0
        self.errors = 0
        self._write(self.REG_TYPE, [int(motor_type)])
        time.sleep(0.01)
        self._write(self.REG_POL, [int(encoder_polarity)])
        time.sleep(0.01)
        self.stop_all()

    # low level with retries – a single bad I²C transfer must never kill the drive loop
    def _write(self, reg, data):
        for attempt in range(3):
            try:
                with self._lock:
                    self.bus.write_i2c_block_data(self.addr, reg, list(data))
                return True
            except OSError:
                self.errors += 1
                time.sleep(0.002 * (attempt + 1))
        return False

    def _read(self, reg, n):
        for attempt in range(3):
            try:
                with self._lock:
                    return bytes(self.bus.read_i2c_block_data(self.addr, reg, n))
            except OSError:
                self.errors += 1
                time.sleep(0.002 * (attempt + 1))
        return None

    @staticmethod
    def _i8(v):
        v = int(round(max(-127, min(127, v))))
        return v & 0xFF

    def set_pwm(self, values):
        """values: 4 floats −100…100 (M1..M4)."""
        self._write(self.REG_PWM, [self._i8(max(-100, min(100, v))) for v in values])

    def set_speed(self, values):
        """values: 4 floats, encoder pulses per 10 ms (M1..M4)."""
        self._write(self.REG_SPEED, [self._i8(v) for v in values])

    def stop_all(self):
        self.set_speed([0, 0, 0, 0])
        self.set_pwm([0, 0, 0, 0])

    def counts(self, max_age=0.004):
        """All 4 encoder totals (cached for a few ms so two channels share one transfer)."""
        now = time.monotonic()
        if now - self._counts_t > max_age:
            raw = self._read(self.REG_ENC, 16)
            if raw is not None and len(raw) == 16:
                import struct
                self._counts = list(struct.unpack('<iiii', raw))
                self._counts_t = now
        return self._counts

    def voltage(self):
        raw = self._read(self.REG_BAT, 2)
        return (raw[0] | (raw[1] << 8)) / 1000.0 if raw else float('nan')

    def current(self):          # board has no current sensor
        return 0.0


class HiwonderChannelEncoder:
    """Adapter: one channel of the Hiwonder board with the same .read()/.close() API as
    QuadratureEncoder, so base_driver's loop works unchanged."""

    def __init__(self, drv, channel, invert=False):
        self.drv, self.idx = drv, channel - 1
        self.sign = -1 if invert else 1

    def read(self):
        return self.sign * self.drv.counts()[self.idx]

    def close(self):
        pass


class HiwonderChannelMotor:
    """Adapter: one channel with MotorChannel's .set(duty)/.stop() API.

    control='speed' : duty ∈[−1,1] is interpreted as speed fraction of max_speed and sent to the
                      board's own closed-loop speed PID (pulses / 10 ms)  ← recommended
    control='pwm'   : duty is sent as open-loop PWM (base_driver's PI then closes the loop)
    """

    def __init__(self, drv, channel, control='speed', invert=False, pulses_per_10ms_at_max=68.0):
        self.drv, self.idx, self.control = drv, channel - 1, control
        self.sign = -1.0 if invert else 1.0
        self.scale = pulses_per_10ms_at_max
        self.duty = 0.0

    def set(self, duty):
        duty = max(-1.0, min(1.0, duty)) * self.sign
        self.duty = duty
        self.drv.cmd[self.idx] = duty * (self.scale if self.control == 'speed' else 100.0)
        # both channels share one 4-byte write; the second channel's call flushes it
        if self.control == 'speed':
            self.drv.set_speed(self.drv.cmd)
        else:
            self.drv.set_pwm(self.drv.cmd)

    def stop(self):
        self.drv.cmd[self.idx] = 0
        self.drv.stop_all()
