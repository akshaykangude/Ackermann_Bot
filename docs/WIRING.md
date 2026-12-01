# Wiring — Hiwonder I²C encoder motor driver + Raspberry Pi 5  (default setup)

Open `wiring.html` / `wiring.png` for the colour diagram. This follows Hiwonder's own Ackermann
wiring (their Arduino diagram) with the Raspberry Pi 5 in place of the Arduino.

| From | To | Notes |
|---|---|---|
| 11.1 V battery + → 5 A fuse → switch | Driver **power terminal +** and buck 5.1 V IN + | motors run from this |
| 11.1 V battery − | Driver power −, buck IN − | |
| Buck 5.1 V / 5 A OUT | Pi 5 **USB-C** | via USB-C pigtail |
| Driver **5V** | Pi **pin 2** (5V) | driver logic power (same as Arduino 5V in Hiwonder's picture) |
| Driver **SDA** | Pi **pin 3** (GPIO2 SDA) | blue |
| Driver **SCL** | Pi **pin 5** (GPIO3 SCL) | orange |
| Driver **GND** | Pi **pin 6** (GND) | black |
| Left motor 6-pin cable | Driver **M3** | motor + encoder in one cable |
| Right motor 6-pin cable | Driver **M1** | motor + encoder in one cable |
| Servo signal (white/orange) | Pi **pin 32** (GPIO12, HW PWM0) | |
| Servo V+ (red) | **7.4 V** servo battery + (2S) or a 12→7.4 V 5 A buck | never the Pi 5 V |
| Servo GND (black) + 7.4 V battery − | Pi **pin 34** (GND) | grounds must be common |
| IMU TX / RX / VCC / GND | Pi pin 10 / pin 8 / pin 1 (3V3) / pin 9 | TX↔RX crossed |
| RPLidar C1 USB adapter | any Pi USB port | `/dev/rplidar` |
| Pi Camera | CAM/DISP 0 | Pi 5 needs 22→15-pin cable for v1/v2/v3 |

Check it before driving:
```bash
i2cdetect -y 1                 # must show "34" (the driver)
ros2 launch ackermann_bot robot.launch.py camera:=false
# log line: "Hiwonder I²C driver @0x34, left=M3 right=M1, control=speed, … battery 11.9 V"
```
If the I²C header order on your board differs (silkscreen may read 5V/GND/SDA/SCL), follow the silkscreen.
If your left motor is on another port, change `left_channel` / `right_channel` in `config/base_driver.yaml`.

---

# Alternative: direct GPIO motor driver (Cytron MDD3A)  — `motor_backend: gpio`

Diagram: `wiring_alt_gpio_mdd3a.html`.

Pin numbers below are **BCM GPIO (physical header pin)**.

## Parts you still need

| Part | Why | Example |
|---|---|---|
| Dual DC motor driver | Pi GPIO can't drive 12 V / 3.2 A stall motors | **Cytron MDD3A** (4–16 V, 3 A cont./5 A peak, 3.3 V logic). Alt: MDD10A (`driver_type: pwm_dir`) |
| Buck 12 V → 5.1 V, **5 A** | Pi 5 needs 5 V/5 A (Pi + LiDAR + camera) | XL4015 5 A module + USB-C pigtail, or a 5 V/5 A UBEC |
| Buck 12 V → 7.4 V, 5 A | LD-1501MG servo runs 6–8.4 V, stalls at ~3 A | XL4015 / UBEC set to 7.4 V (6.5 V is gentler) |
| 5 A blade fuse + switch | protects the LiPo and wiring | inline fuse holder + rocker switch |
| 1000 µF / 16 V capacitor | absorbs servo current spikes | across the 7.4 V rail at the servo |
| *(optional)* INA219 | battery voltage/current on the dashboard | I²C 0x40, shunt in the +12 V line |

**Battery:** 3S LiPo (11.1 V nom., 12.6 V full) 2200–5000 mAh, or a 3S 18650 pack with BMS. Motors are rated 12 V.

## Power

```
3S LiPo + ──[5 A fuse]──[switch]──┬──► MDD3A VB+
                                  ├──► Buck 5.1 V  ──► Pi 5 USB-C (5 V)
                                  └──► Buck 7.4 V  ──► Servo red (V+)
3S LiPo − ────────────────────────┴──► MDD3A VB− · Buck GNDs · Servo brown · Pi GND   ← ONE common ground
```

* Set both bucks with a multimeter **before** connecting anything.
* A plain 5 V buck can't do USB-PD, so the Pi limits USB ports to 600 mA. `scripts/pi_setup.sh` adds `usb_max_current_enable=1` (only do this with a real 5 A supply).
* Never power the servo from the Pi's 5 V pins — it will brown-out and reboot the Pi.

## Raspberry Pi 5 GPIO map

| Function | BCM | Physical pin | Connects to |
|---|---|---|---|
| Servo signal (HW PWM0 ch0) | GPIO12 | 32 | LD-1501MG orange |
| Left motor A | GPIO17 | 11 | MDD3A **M1A** |
| Left motor B | GPIO27 | 13 | MDD3A **M1B** |
| Right motor A | GPIO22 | 15 | MDD3A **M2A** |
| Right motor B | GPIO23 | 16 | MDD3A **M2B** |
| Logic GND | GND | 14 | MDD3A GND |
| Left encoder A | GPIO24 | 18 | left motor encoder A |
| Left encoder B | GPIO25 | 22 | left motor encoder B |
| Right encoder A | GPIO6 | 31 | right motor encoder A |
| Right encoder B | GPIO16 | 36 | right motor encoder B |
| Encoder supply | 3V3 | 17 | both encoder VCC (**3.3 V – keeps A/B outputs Pi-safe**) |
| Encoder GND | GND | 20 | both encoder GND |
| IMU RX ← Pi TX | GPIO14 | 8 | IMU **RX** |
| IMU TX → Pi RX | GPIO15 | 10 | IMU **TX** |
| IMU power | 3V3 / GND | 1 / 6 | IMU VCC / GND |
| I²C SDA (INA219 / MPU6050) | GPIO2 | 3 | SDA |
| I²C SCL | GPIO3 | 5 | SCL |

* **RPLidar C1** → its USB adapter board → any Pi USB port (shows up as `/dev/rplidar` after the udev rule).
* **Pi Camera** → CAM/DISP 0. The Pi 5 uses the narrow 22-pin connector — Camera v1/v2/v3 need a 22→15-pin cable.
* **IMU over USB instead?** If your Hiwonder IMU has a USB-TTL board, plug it into USB and launch with `imu_port:=/dev/imu imu_baud:=115200`.

## Motor connector (PH2.0-6P on each motor)

Hiwonder's JGB37-520 encoder motors are typically **M+ · GND · A · B · VCC · M−**, but colours and order vary by batch — **read the silkscreen on the small encoder PCB** and verify with a multimeter:

| Motor pin | Left motor goes to | Right motor goes to |
|---|---|---|
| M+ | MDD3A M1A out | MDD3A M2A out |
| M− | MDD3A M1B out | MDD3A M2B out |
| VCC | Pi 3V3 (pin 17) | Pi 3V3 (pin 17) |
| GND | Pi GND (pin 20) | Pi GND (pin 20) |
| A | GPIO24 (pin 18) | GPIO6 (pin 31) |
| B | GPIO25 (pin 22) | GPIO16 (pin 36) |

Don't power the encoders from 5 V: their outputs would then swing to 5 V and damage the Pi's 3.3 V GPIO.

## Direction check (do this with wheels off the ground)

```bash
ros2 launch ackermann_bot robot.launch.py camera:=false
ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"
ros2 topic echo /base/debug     # [v_target, v_meas, steer, duty_l, duty_r, v_left, v_right]
```
* A wheel spins backwards → flip `left_motor_invert` / `right_motor_invert` in `config/base_driver.yaml`.
* Wheel spins forwards but its speed reads negative → flip `left_enc_invert` / `right_enc_invert`.
* `angular.z: 0.5` must steer **left** → otherwise set `servo_invert: true`.
