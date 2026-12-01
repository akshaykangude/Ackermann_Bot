#!/usr/bin/env python3
"""Builds docs/Ackermann_Bot_User_Manual.pdf   (pip install reportlab)."""
import os
from datetime import date

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import cm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (BaseDocTemplate, Frame, Image, KeepTogether, NextPageTemplate,
                                PageBreak, PageTemplate, Paragraph, Preformatted, Spacer, Table,
                                TableStyle)
from reportlab.platypus.tableofcontents import TableOfContents

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'Ackermann_Bot_User_Manual.pdf')
IMG = os.path.join(HERE, 'img')

# ── fonts (DejaVu has →, ², °, µ …) ──
FD = '/usr/share/fonts/truetype/dejavu/'
try:
    pdfmetrics.registerFont(TTFont('Sans', FD + 'DejaVuSans.ttf'))
    pdfmetrics.registerFont(TTFont('Sans-Bold', FD + 'DejaVuSans-Bold.ttf'))
    pdfmetrics.registerFont(TTFont('Mono', FD + 'DejaVuSansMono.ttf'))
    pdfmetrics.registerFont(TTFont('Mono-Bold', FD + 'DejaVuSansMono-Bold.ttf'))
    from reportlab.lib.fonts import addMapping
    addMapping('Sans', 0, 0, 'Sans')
    addMapping('Sans', 1, 0, 'Sans-Bold')
    SANS, BOLD, MONO = 'Sans', 'Sans-Bold', 'Mono'
except Exception:
    SANS, BOLD, MONO = 'Helvetica', 'Helvetica-Bold', 'Courier'

INK = colors.HexColor('#16202b')
DIM = colors.HexColor('#5b6b7d')
ACC = colors.HexColor('#ff6b1a')
RULE = colors.HexColor('#d9dee5')
CODEBG = colors.HexColor('#0f1620')
CODEFG = colors.HexColor('#e3e9f0')
TIPBG = colors.HexColor('#fff4ec')
WARNBG = colors.HexColor('#ffecee')

ST = {
    'body': ParagraphStyle('body', fontName=SANS, fontSize=9.6, leading=14, textColor=INK, spaceAfter=5),
    'h1': ParagraphStyle('h1', fontName=BOLD, fontSize=19, leading=24, textColor=INK, spaceBefore=4, spaceAfter=10),
    'h2': ParagraphStyle('h2', fontName=BOLD, fontSize=12.5, leading=17, textColor=INK, spaceBefore=10, spaceAfter=5),
    'small': ParagraphStyle('small', fontName=SANS, fontSize=8, leading=11, textColor=DIM),
    'cell': ParagraphStyle('cell', fontName=SANS, fontSize=8.4, leading=11, textColor=INK),
    'cellb': ParagraphStyle('cellb', fontName=BOLD, fontSize=8.4, leading=11, textColor=colors.white),
    'cellm': ParagraphStyle('cellm', fontName=MONO, fontSize=7.8, leading=10.5, textColor=INK),
    'code': ParagraphStyle('code', fontName=MONO, fontSize=7.9, leading=10.6, textColor=CODEFG),
    'bullet': ParagraphStyle('bullet', fontName=SANS, fontSize=9.6, leading=14, textColor=INK,
                             leftIndent=14, bulletIndent=3, spaceAfter=2),
    'toc1': ParagraphStyle('toc1', fontName=SANS, fontSize=10.5, leading=17, textColor=INK, leftIndent=6),
}


class Doc(BaseDocTemplate):
    def __init__(self, path):
        super().__init__(path, pagesize=A4, leftMargin=2 * cm, rightMargin=2 * cm, topMargin=2.2 * cm,
                         bottomMargin=2 * cm, title='Ackermann Bot – User Manual',
                         author='Akshay Kangude', subject='ROS 2 Ackermann robot on Raspberry Pi 5')
        fr = Frame(self.leftMargin, self.bottomMargin, self.width, self.height, id='f')
        self.addPageTemplates([PageTemplate('cover', [fr], onPage=cover_page),
                               PageTemplate('body', [fr], onPage=body_page)])
        self.chap = 0

    def afterFlowable(self, f):
        if isinstance(f, Paragraph) and f.style.name == 'h1':
            self.notify('TOCEntry', (0, f.getPlainText(), self.page))


def cover_page(c, d):
    w, h = A4
    c.saveState()
    c.setFillColor(colors.HexColor('#0b0f14'))
    c.rect(0, 0, w, h, fill=1, stroke=0)
    c.setFillColor(ACC)
    c.rect(0, h - 1.2 * cm, w, 1.2 * cm, fill=1, stroke=0)
    c.setFillColor(colors.white)
    c.setFont(BOLD, 34)
    c.drawString(2 * cm, h - 6 * cm, 'ACKERMANN BOT')
    c.setFont(SANS, 15)
    c.setFillColor(colors.HexColor('#c9d4e0'))
    c.drawString(2 * cm, h - 7.1 * cm, 'User Manual — wiring, setup, mapping & navigation')
    c.setFont(MONO, 10)
    c.setFillColor(ACC)
    c.drawString(2 * cm, h - 8.2 * cm,
                 'Raspberry Pi 5 · ROS 2 Jazzy · Hiwonder I²C motor driver · SLAM Toolbox · Nav2')
    img = os.path.join(IMG, 'control_center.png')
    if os.path.exists(img):
        iw = w - 4 * cm
        c.drawImage(img, 2 * cm, 6.2 * cm, iw, iw * 1000 / 1680, preserveAspectRatio=True, mask='auto')
    c.setFont(SANS, 9)
    c.setFillColor(colors.HexColor('#6f7f92'))
    c.drawString(2 * cm, 3.2 * cm, 'Package: ackermann_bot  v1.1')
    c.drawString(2 * cm, 2.7 * cm, f'Prepared for: Akshay Kangude   ·   {date.today():%d %B %Y}')
    c.restoreState()


def body_page(c, d):
    w, h = A4
    c.saveState()
    c.setStrokeColor(RULE)
    c.setLineWidth(0.6)
    c.line(2 * cm, h - 1.5 * cm, w - 2 * cm, h - 1.5 * cm)
    c.setFont(BOLD, 8)
    c.setFillColor(ACC)
    c.drawString(2 * cm, h - 1.3 * cm, 'ACKERMANN BOT')
    c.setFont(SANS, 8)
    c.setFillColor(DIM)
    c.drawRightString(w - 2 * cm, h - 1.3 * cm, 'User Manual')
    c.line(2 * cm, 1.4 * cm, w - 2 * cm, 1.4 * cm)
    c.drawRightString(w - 2 * cm, 1.0 * cm, f'{d.page}')
    c.restoreState()


# ── flowable helpers ──
story = []
P = lambda t, s='body': story.append(Paragraph(t, ST[s]))  # noqa: E731


def H1(t):
    story.append(PageBreak())
    story.append(Paragraph(t, ST['h1']))


def H2(t):
    story.append(Paragraph(t, ST['h2']))


def bullets(items):
    for it in items:
        story.append(Paragraph(it, ST['bullet'], bulletText='•'))


def code(text):
    pre = Preformatted(text.strip('\n'), ST['code'])
    t = Table([[pre]], colWidths=[17 * cm])
    t.setStyle(TableStyle([('BACKGROUND', (0, 0), (-1, -1), CODEBG),
                           ('LEFTPADDING', (0, 0), (-1, -1), 8), ('RIGHTPADDING', (0, 0), (-1, -1), 8),
                           ('TOPPADDING', (0, 0), (-1, -1), 6), ('BOTTOMPADDING', (0, 0), (-1, -1), 6)]))
    story.append(t)
    story.append(Spacer(1, 6))


def box(text, kind='tip'):
    label = {'tip': 'TIP', 'warn': 'WARNING', 'note': 'NOTE'}[kind]
    bg = {'tip': TIPBG, 'warn': WARNBG, 'note': colors.HexColor('#eef5ff')}[kind]
    col = {'tip': ACC, 'warn': colors.HexColor('#d6283c'), 'note': colors.HexColor('#2f6fd6')}[kind]
    t = Table([[Paragraph(f'<font name="{BOLD}" color="{col.hexval()}">{label}</font>&nbsp;&nbsp;{text}',
                          ST['body'])]], colWidths=[17 * cm])
    t.setStyle(TableStyle([('BACKGROUND', (0, 0), (-1, -1), bg), ('LINEBEFORE', (0, 0), (0, -1), 3, col),
                           ('LEFTPADDING', (0, 0), (-1, -1), 9), ('TOPPADDING', (0, 0), (-1, -1), 5),
                           ('BOTTOMPADDING', (0, 0), (-1, -1), 3)]))
    story.append(t)
    story.append(Spacer(1, 6))


def table(rows, widths, mono_cols=()):
    data = [[Paragraph(str(c), ST['cellb']) for c in rows[0]]]
    for r in rows[1:]:
        data.append([Paragraph(str(c), ST['cellm' if i in mono_cols else 'cell']) for i, c in enumerate(r)])
    t = Table(data, colWidths=[w * cm for w in widths], repeatRows=1)
    t.setStyle(TableStyle([('BACKGROUND', (0, 0), (-1, 0), INK),
                           ('ROWBACKGROUNDS', (0, 1), (-1, -1), [colors.white, colors.HexColor('#f5f7fa')]),
                           ('GRID', (0, 0), (-1, -1), 0.4, RULE), ('VALIGN', (0, 0), (-1, -1), 'TOP'),
                           ('TOPPADDING', (0, 0), (-1, -1), 4), ('BOTTOMPADDING', (0, 0), (-1, -1), 4)]))
    story.append(t)
    story.append(Spacer(1, 8))


def img(name, width_cm, caption=None):
    path = os.path.join(IMG, name) if not os.path.isabs(name) else name
    if not os.path.exists(path):
        path = os.path.join(HERE, name)
    if not os.path.exists(path):
        return
    from reportlab.lib.utils import ImageReader
    iw, ih = ImageReader(path).getSize()
    w = width_cm * cm
    items = [Image(path, w, w * ih / iw)]
    if caption:
        items.append(Paragraph(caption, ST['small']))
    story.append(KeepTogether(items + [Spacer(1, 8)]))


# ═════════════════════════════════ CONTENT ═════════════════════════════════
story.append(NextPageTemplate('body'))
story.append(PageBreak())
story.append(Paragraph('Contents', ST['h1']))
toc = TableOfContents()
toc.levelStyles = [ST['toc1']]
story.append(toc)

# 1 ─────────────
H1('1. Overview')
P('This manual takes you from a box of parts to a robot that maps a room with <b>SLAM Toolbox</b> and '
  'drives itself with <b>Nav2</b>. Everything is in one ROS 2 package, <font name="Mono">ackermann_bot</font>, '
  'that runs on a Raspberry Pi 5 (the robot) and on your laptop (simulation, RViz and the Control Center app).')
table([['Part', 'Role in the system'],
       ['Hiwonder Ackermann metal chassis', 'front Ackermann steering linkage, rear electronic differential'],
       ['2 × JGB37-520 12 V encoder motors (1:90)', 'rear drive wheels with AB encoders (3960 counts / wheel rev)'],
       ['Hiwonder 4-ch I²C encoder motor driver', 'powers both motors, counts encoders, runs a speed PID; talks I²C (0x34)'],
       ['LD-1501MG servo', 'front steering, PWM 500–2500 µs from the Pi (GPIO12)'],
       ['Raspberry Pi 5 (16 GB)', 'runs ROS 2 Jazzy, all drivers, SLAM and Nav2'],
       ['RPLidar C1', '360° LiDAR, 12 m, ~10 Hz → /scan'],
       ['Hiwonder IMU', 'orientation and yaw-rate → /imu (fused with wheel odometry)'],
       ['Pi Camera', 'video → /camera/image_raw'],
       ['11.1 V + 7.4 V batteries', 'motors/Pi  ·  steering servo']], [6.2, 10.8])
H2('Software at a glance')
table([['Program', 'What it does'],
       ['base_driver', 'cmd_vel → steering angle + rear wheel speeds; encoders → /odom, /joint_states, /battery_state'],
       ['wit_imu', 'IMU serial (WitMotion) or MPU6050 I²C → /imu'],
       ['sllidar_node · camera_node', 'LiDAR and camera drivers'],
       ['ekf_node (robot_localization)', 'fuses wheel odometry with the IMU → odom→base_footprint'],
       ['slam_toolbox', 'builds the map (/map) or localises in a saved one → map→odom'],
       ['Nav2', 'Smac Hybrid-A* planner + Regulated Pure Pursuit for car-like motion'],
       ['control_center (desktop app)', 'live map, LiDAR, camera, IMU, steering, telemetry, teleop, one-click launch, save map'],
       ['dashboard (web)', 'the same live data in any browser: http://&lt;pi-ip&gt;:8080'],
       ['Gazebo + RViz', 'simulate and visualise the same robot model (URDF)']],
      [5.2, 11.8], mono_cols=(0,))

# 2 ─────────────
H1('2. Parts list')
table([['Item', 'Qty', 'Notes'],
       ['Hiwonder Ackermann chassis (motors + LD-1501MG)', '1', 'already have'],
       ['Hiwonder 4-channel encoder motor driver (I²C)', '1', 'already have'],
       ['Raspberry Pi 5 16 GB + active cooler + 64 GB+ microSD (or NVMe)', '1', 'Ubuntu 24.04 64-bit'],
       ['RPLidar C1 + its USB adapter', '1', 'already have'],
       ['Hiwonder IMU', '1', 'already have'],
       ['Pi Camera + Pi 5 camera cable (22→15 pin)', '1', 'Pi 5 uses the narrow connector'],
       ['11.1 V 3S battery (e.g. Hiwonder 6000 mAh)', '1', 'motors + Pi'],
       ['7.4 V 2S battery (servo) — or a 12→7.4 V 5 A buck', '1', 'servo stalls at ~3 A'],
       ['Buck converter 12 V → 5.1 V, 5 A + USB-C pigtail', '1', 'Pi 5 needs 5 V / 5 A'],
       ['5 A inline blade fuse + rocker switch', '1', 'protects battery and wiring'],
       ['1000 µF / 16 V capacitor', '1', 'across servo supply, close to the servo'],
       ['Female–female jumper wires, XT60 / DC connectors', '—', '']], [9.6, 1.2, 6.2])
box('Charge Li-ion/LiPo packs only with a balance charger and never leave them charging unattended.', 'warn')

# 3 ─────────────
H1('3. Wiring')
P('The layout follows Hiwonder\'s own Ackermann wiring — the Raspberry Pi simply takes the place of the '
  'Arduino. The motor driver does all the motor and encoder work; the Pi only talks to it over I²C and '
  'generates the steering servo pulse.')
img('hiwonder_reference.png', 15.5, 'Hiwonder reference wiring (Arduino version) – motors on M1 and M3, '
    'I²C SCL/SDA/GND/5V to the controller, 11.1 V to the driver, servo on its own supply.')
img(os.path.join(HERE, 'wiring.png'), 17, 'Figure 3-1 – Raspberry Pi 5 wiring used by this package.')
H2('3.1 Connection table')
table([['From', 'To', 'Notes'],
       ['11.1 V +  → 5 A fuse → switch', 'Driver power terminal +  and  buck 5.1 V IN +', 'motor power'],
       ['11.1 V −', 'Driver power −,  buck IN −', ''],
       ['Buck 5.1 V OUT', 'Pi 5 USB-C', 'via USB-C pigtail'],
       ['Driver 5V', 'Pi pin 2 (5V)', 'driver logic supply'],
       ['Driver SDA', 'Pi pin 3 (GPIO2 SDA)', 'blue in Hiwonder diagram'],
       ['Driver SCL', 'Pi pin 5 (GPIO3 SCL)', 'orange'],
       ['Driver GND', 'Pi pin 6 (GND)', 'black'],
       ['Left motor cable', 'Driver M3', 'motor + encoder, 6-pin'],
       ['Right motor cable', 'Driver M1', 'motor + encoder, 6-pin'],
       ['Servo signal (white/orange)', 'Pi pin 32 (GPIO12 HW-PWM)', ''],
       ['Servo V+ (red)', '7.4 V battery +', 'never the Pi 5 V'],
       ['Servo GND (black) + 7.4 V battery −', 'Pi pin 34 (GND)', 'common ground'],
       ['IMU TX / RX', 'Pi pin 10 (RXD) / pin 8 (TXD)', 'crossed'],
       ['IMU VCC / GND', 'Pi pin 1 (3V3) / pin 9 (GND)', ''],
       ['RPLidar C1', 'Pi USB port', '/dev/rplidar'],
       ['Pi Camera', 'CAM/DISP 0', '22-pin FPC']], [5.4, 6.4, 5.2])
box('All grounds must be joined: 11.1 V −, 7.4 V −, driver GND and the Pi GND. A floating servo ground gives '
    'a twitching, unpredictable steering servo.', 'warn')
box('Read the silkscreen on the driver\'s I²C header — on some boards the order is 5V / GND / SDA / SCL. '
    'Swapping 5V and GND can destroy the board.', 'warn')
P('The original direct-GPIO wiring (Cytron MDD3A + GPIO encoders) is kept as an alternative in '
  '<font name="Mono">docs/wiring_alt_gpio_mdd3a.html</font> — select it with '
  '<font name="Mono">motor_backend: gpio</font>.')

# 4 ─────────────
H1('4. Raspberry Pi 5 setup')
H2('4.1 Operating system')
bullets(['Flash <b>Ubuntu Server 24.04 LTS (64-bit)</b> for Raspberry Pi with Raspberry Pi Imager. '
         'Set hostname (e.g. <font name="Mono">ackbot</font>), user, Wi-Fi and enable SSH in the Imager settings.',
         'Boot, then <font name="Mono">ssh akshay@ackbot.local</font> and run <font name="Mono">sudo apt update &amp;&amp; sudo apt full-upgrade -y</font>.'])
H2('4.2 Install ROS 2 Jazzy')
code('''
sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \\
     -o /usr/share/keyrings/ros-archive-keyring.gpg
KEY=/usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=$KEY] \\
http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep
sudo rosdep init && rosdep update
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && source ~/.bashrc
''')
H2('4.3 Install the package')
code('''
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
unzip ~/ackermann_bot.zip              # copy the zip to the Pi first (scp)
cd ackermann_bot && bash scripts/pi_setup.sh
sudo reboot
''')
P('<font name="Mono">pi_setup.sh</font> installs drivers and ROS packages (lgpio, smbus2, SLAM Toolbox, Nav2, '
  'robot_localization, camera_ros, PyQt5), clones the RPLidar driver, enables I²C, the UART (IMU) and hardware PWM '
  'on GPIO12, adds udev rules (<font name="Mono">/dev/rplidar</font>), adds you to the '
  '<font name="Mono">gpio, i2c, dialout, video</font> groups and builds the workspace.')
H2('4.4 Network between Pi and laptop')
code('''
# on BOTH machines (same Wi-Fi), e.g. in ~/.bashrc
export ROS_DOMAIN_ID=23
export ROS_LOCALHOST_ONLY=0
''')
box('If topics are not visible across machines, disable "client isolation" on the router or connect both to a '
    'phone hotspot; multicast must pass between them.', 'tip')

# 5 ─────────────
H1('5. Laptop setup')
P('Use Ubuntu 24.04 + ROS 2 Jazzy (desktop) on the laptop for Gazebo Harmonic, RViz and the Control Center. '
  'On Ubuntu 22.04 / Humble everything except Gazebo works as-is.')
code('''
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \\
     ros-jazzy-joint-state-publisher-gui ros-jazzy-slam-toolbox ros-jazzy-navigation2 \\
     ros-jazzy-robot-localization ros-jazzy-teleop-twist-keyboard python3-pyqt5 python3-opencv
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src && unzip ~/Downloads/ackermann_bot.zip
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
''')
H2('Try it without hardware')
code('''
ros2 run ackermann_bot control_center --demo      # app + built-in simulator, no ROS needed
ros2 launch ackermann_bot display.launch.py           # RViz + animated model + web dashboard
ros2 launch ackermann_bot sim.launch.py demo:=true    # Gazebo arena + RViz + dashboard
''')

# 6 ─────────────
H1('6. First power-on and checks')
box('Put the robot on a box so the wheels are <b>off the ground</b> for all checks in this chapter.', 'warn')
H2('6.1 Is the driver on the I²C bus?')
code('''
i2cdetect -y 1
#      0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f
# 30: -- -- -- -- 34 -- -- -- -- -- -- -- -- -- -- --      <- 0x34 = motor driver
''')
P('No <font name="Mono">34</font>? Check SDA/SCL are not swapped, GND is connected, the driver\'s 5V comes from Pi pin 2, '
  'and that I²C is enabled (<font name="Mono">ls /dev/i2c-1</font>).')
H2('6.2 Start the robot')
code('''
ros2 launch ackermann_bot robot.launch.py
# expect in the log:
#   Hiwonder I²C driver @0x34, left=M3 right=M1, control=speed, ... battery 11.9 V
''')
H2('6.3 Direction checks')
code('''
# forward
ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"
# forward + left turn
ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}, angular: {z: 0.4}}"
# watch: [v_target, v_meas, steer, duty_l, duty_r, v_left, v_right]
ros2 topic echo /base/debug
''')
table([['Symptom', 'Fix in config/base_driver.yaml'],
       ['A wheel turns backwards', 'flip left_motor_invert / right_motor_invert'],
       ['Wheel turns forwards but v_left / v_right is negative', 'flip left_enc_invert / right_enc_invert'],
       ['Left and right wheels swapped', 'swap left_channel and right_channel (or the cables M1/M3)'],
       ['angular.z &gt; 0 steers RIGHT', 'servo_invert: true'],
       ['Wheels run away to full speed', 'encoder_polarity: 1 (board PID sign), or i2c_control: pwm'],
       ['Steering twitches', 'servo ground not common / supply too weak / add 1000 µF capacitor']],
      [7.5, 9.5], mono_cols=(1,))
P('Rebuild is not needed for YAML changes when you used <font name="Mono">--symlink-install</font>; just restart the launch.')

# 7 ─────────────
H1('7. Calibration')
table([['Step', 'How', 'Parameter'],
       ['1. Geometry', 'Measure wheel diameter, wheelbase (front↔rear axle) and track (left↔right wheel). '
        'URDF, odometry, Gazebo, SLAM footprint all read this file.', 'config/geometry.yaml'],
       ['2. Steering centre', 'Wheels off ground, robot stopped: adjust until the front wheels point straight. '
        '<font name="Mono">ros2 param set /base_driver servo_center_us 1520</font>', 'servo_center_us'],
       ['3. Steering gain', 'Drive <font name="Mono">v=0.15, ω=0.3</font> (R = 0.5 m) on the floor, measure the real '
        'circle radius R<sub>real</sub>. New value = old × R<sub>real</sub> / 0.5.', 'servo_us_per_rad'],
       ['4. Distance', 'Push or drive exactly 1.00 m. New value = old × (odom reading / 1.00).', 'encoder_cpr'],
       ['5. Speed', 'Board PID (default) needs nothing. With i2c_control: pwm tune kp/ki while watching /base/debug.',
        'kp, ki'],
       ['6. LiDAR direction', 'Put a box in front of the robot – in RViz it must appear in front. If it appears behind, '
        'set lidar_yaw: 0.0.', 'geometry.yaml lidar_yaw']], [3.1, 10.0, 3.9], mono_cols=(2,))
box('Make parameter changes permanent by editing the YAML files — <font name="Mono">ros2 param set</font> only lasts until restart.', 'tip')

# 8 ─────────────
H1('8. Driving the robot')
bullets(['<b>Control Center app</b> (recommended): W/S = forward/back, A/D = steer, Space = E-STOP, F = follow robot; '
         'or the on-screen pad. Speed and steering limits are sliders.',
         '<b>Web dashboard</b>: open <font name="Mono">http://&lt;pi-ip&gt;:8080</font> on a phone – joystick + E-STOP.',
         '<b>Terminal</b>: <font name="Mono">ros2 run teleop_twist_keyboard teleop_twist_keyboard</font>.'])
P('An Ackermann car cannot turn on the spot. With speed = 0 and a steering key pressed the driver only turns the '
  'front wheels. Minimum turning radius ≈ wheelbase / tan(max_steer) ≈ 0.35 m.')
box('The software E-STOP sends zero velocity and cancels Nav2 goals, but it is not a safety device. '
    'Keep the hardware power switch within reach.', 'warn')

# 9 ─────────────
H1('9. Mapping with SLAM Toolbox')
P('SLAM Toolbox takes /scan and the odometry TF and produces an occupancy-grid map (/map) plus the '
  'map→odom transform. Our config (<font name="Mono">config/slam_mapping.yaml</font>) is tuned for the RPLidar C1 '
  'and for a car that cannot spin in place (scans are added every 15 cm or 0.15 rad).')
H2('9.1 Make a map — with the app')
bullets(['Open the <b>MAPPING &amp; NAV</b> tab. Press <b>Robot (real)</b> (or <b>Gazebo sim</b>; that also ticks '
         '"use simulation time").',
         'Press <b>SLAM mapping</b>. The grey map appears in the MAP panel within seconds.',
         'Drive slowly (≈ 0.15 m/s, slider at 40 %) around the room. Close loops: come back past your starting point.',
         'Type a name in SAVE MAP (e.g. <font name="Mono">~/maps/living_room</font>) and press <b>save map</b>. '
         'This writes <font name="Mono">.pgm/.yaml</font> (Nav2 map format) and <font name="Mono">.posegraph/.data</font> (SLAM Toolbox).'])
img('tab_mapping.png', 17, 'Figure 9-1 – Mapping &amp; Nav tab: launch buttons, save map, localization map.')
H2('9.2 Make a map — terminal')
code('''
# terminal 1 (Pi)       ros2 launch ackermann_bot robot.launch.py
# terminal 2 (Pi)       ros2 launch ackermann_bot slam.launch.py
# terminal 3 (laptop)   ros2 launch ackermann_bot monitor.launch.py config:=mapping
#                       ros2 run ackermann_bot control_center
# save:
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/living_room
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \\
     "{filename: '/home/$USER/maps/living_room'}"
''')
H2('9.3 Good-map tips')
bullets(['Drive slowly and steadily; avoid sudden steering at full speed.',
         'Start facing a feature-rich wall, not an empty corridor.',
         'Glass and mirrors are invisible/ghosts to LiDAR – cover them or accept gaps.',
         'If the map smears, check odometry first (Chapter 7, step 4) and that the LiDAR yaw is correct.',
         'Large rooms: keep the IMU + EKF on (default) – it stabilises heading.'])
H2('9.4 Localization in a saved map')
code('''
ros2 launch ackermann_bot slam.launch.py mode:=localization map:=~/maps/living_room
''')
P('In the app: set the LOCALIZATION MAP path, press <b>SLAM localization</b>. If the robot appears in the wrong place, '
  '<b>Shift + right-drag</b> on the map at its real position/heading to send an initial pose.')

# 10 ─────────────
H1('10. Autonomous navigation (Nav2)')
P('<font name="Mono">config/nav2_params.yaml</font> uses the <b>Smac Hybrid-A*</b> planner in Reeds-Shepp mode '
  '(plans forward and reverse manoeuvres respecting a 0.40 m minimum turning radius) and the '
  '<b>Regulated Pure Pursuit</b> controller with rotate-in-place disabled.')
code('''
ros2 launch ackermann_bot robot.launch.py
ros2 launch ackermann_bot slam.launch.py mode:=localization map:=~/maps/living_room
ros2 launch ackermann_bot nav.launch.py
''')
bullets(['In the app: press <b>Nav2</b>, then <b>right-click and drag</b> on the map – click = goal position, '
         'drag direction = goal heading. The planned path is drawn in cyan.',
         'In RViz: use the <b>2D Goal Pose</b> tool.',
         'Space / E-STOP cancels the goal.'])
box('If the robot hesitates near walls, lower inflation_radius in nav2_params.yaml; if it cuts corners, raise it. '
    'If plans fail in tight spaces, the room may simply be too narrow for a 0.4 m turning radius.', 'tip')

# 11 ─────────────
H1('11. The Control Center app')
img('control_center.png', 17, 'Figure 11-1 – Control Center (demo mode shown).')
table([['Panel', 'Shows'],
       ['MAP · SLAM · LIDAR', 'occupancy grid (/map), live LiDAR points, robot footprint with steered wheels, driven '
        'trail, Nav2 plan, goal. Drag = pan, wheel = zoom, right-drag = goal, Shift+right-drag = initial pose.'],
       ['PI CAMERA', 'live image (/camera/image_raw or /compressed) with fps'],
       ['ACKERMANN · STEERING', 'virtual steer angle δ, turning radius, individual wheel angles, ICR construction, '
        'animated wheel treads'],
       ['IMU · ATTITUDE', 'artificial horizon (roll/pitch), heading tape (yaw), yaw-rate'],
       ['DRIVE', 'speed gauge (target vs measured), motor duty, wheel rpm, battery voltage'],
       ['TELEMETRY', '30 s chart: target/measured speed, yaw-rate from odometry vs IMU'],
       ['Header chips', 'live rate (Hz) of odom, joints, scan, imu, map, camera, tf, battery – red = not received'],
       ['DRIVE tab', 'teleop pad, speed/steer limits, follow-robot, fit map, clear trail, robot info'],
       ['MAPPING &amp; NAV tab', 'start/stop robot, Gazebo, mock, SLAM mapping/localization, Nav2, RViz; save map'],
       ['TOPICS tab', 'every topic in the system; select one to echo it live (any sensor you add later)'],
       ['LOG tab', 'output of everything started from the app, map-save results']], [4.2, 12.8])
table([['Key', 'Action'], ['W / ↑', 'forward'], ['S / ↓', 'reverse'], ['A / ←, D / →', 'steer left / right'],
       ['Space', 'E-STOP toggle'], ['F', 'follow robot on/off']], [4.2, 12.8], mono_cols=(0,))
code('''
ros2 run ackermann_bot control_center          # live ROS 2
ros2 run ackermann_bot control_center --demo   # simulator inside the app
''')
P('Run the app on the laptop (best) or on the Pi with a monitor. It uses only PyQt5 + numpy, no extra plotting libraries.')
img('web_dashboard.png', 16, 'Figure 11-2 – Web dashboard (http://&lt;pi-ip&gt;:8080), handy on a phone.')

# 12 ─────────────
H1('12. Simulation (Gazebo Harmonic)')
code('''
ros2 launch ackermann_bot sim.launch.py               # arena, RViz, dashboard
ros2 launch ackermann_bot slam.launch.py use_sim_time:=true
ros2 launch ackermann_bot nav.launch.py use_sim_time:=true
ros2 run ackermann_bot control_center
''')
P('The simulated robot has the same URDF, LiDAR (500 samples, 12 m), IMU and camera as the real one, so maps, '
  'Nav2 tuning and the app behave the same. Use <font name="Mono">demo:=true pattern:=figure8|slalom|square|reverse_park</font> '
  'for automatic driving.')

# 13 ─────────────
H1('13. Reference')
H2('13.1 Launch files')
table([['Launch', 'Arguments', 'Purpose'],
       ['robot.launch.py', 'ekf camera imu_protocol imu_port imu_baud lidar_port', 'real robot (Pi)'],
       ['slam.launch.py', 'mode:=mapping|localization  map  use_sim_time', 'SLAM Toolbox'],
       ['nav.launch.py', 'use_sim_time', 'Nav2 stack'],
       ['sim.launch.py', 'demo pattern rviz x y yaw', 'Gazebo simulation'],
       ['display.launch.py', 'gui demo pattern rviz', 'mock robot, no hardware'],
       ['monitor.launch.py', 'config:=ackermann|mapping', 'RViz on the laptop']], [3.8, 7.6, 5.6], mono_cols=(0, 1))
H2('13.2 Topics')
table([['Topic', 'Type', 'Publisher'],
       ['/cmd_vel', 'geometry_msgs/Twist', 'app, dashboard, teleop, Nav2'],
       ['/odom', 'nav_msgs/Odometry', 'base_driver (wheels)'],
       ['/odometry/filtered', 'nav_msgs/Odometry', 'EKF'],
       ['/joint_states', 'sensor_msgs/JointState', 'base_driver – animated wheels/steering'],
       ['/scan', 'sensor_msgs/LaserScan', 'RPLidar C1'],
       ['/imu, /imu/rpy', 'sensor_msgs/Imu', 'wit_imu'],
       ['/camera/image_raw[/compressed]', 'sensor_msgs/Image', 'camera_ros'],
       ['/map', 'nav_msgs/OccupancyGrid', 'slam_toolbox'],
       ['/plan', 'nav_msgs/Path', 'Nav2 planner'],
       ['/battery_state', 'sensor_msgs/BatteryState', 'base_driver (driver ADC)'],
       ['/base/debug', 'std_msgs/Float32MultiArray', '[v_target, v_meas, steer, duty_l, duty_r, v_l, v_r]']],
      [5.2, 5.0, 6.8], mono_cols=(0, 1))
H2('13.3 Key parameters (config/base_driver.yaml)')
table([['Parameter', 'Default', 'Meaning'],
       ['motor_backend', 'i2c_hiwonder', 'i2c_hiwonder | gpio'],
       ['i2c_address', '0x34', 'driver address'],
       ['left_channel / right_channel', '3 / 1', 'motor ports M1..M4'],
       ['i2c_control', 'speed', 'board speed PID (speed) or open-loop PWM + node PI (pwm)'],
       ['motor_type', '3', 'JGB37-520'],
       ['encoder_cpr', '3960', 'counts per wheel revolution (11 × 4 × 90)'],
       ['servo_center_us / servo_us_per_rad', '1500 / 637', 'steering calibration'],
       ['max_accel / max_steer_rate', '0.8 / 3.0', 'command ramps (m/s², rad/s)'],
       ['cmd_timeout', '0.5 s', 'stops if no /cmd_vel']], [5.6, 2.8, 8.6], mono_cols=(0, 1))

# 14 ─────────────
H1('14. Troubleshooting')
table([['Problem', 'Cause / fix'],
       ['i2cdetect shows nothing', 'SDA/SCL swapped, missing GND, I²C disabled (dtparam=i2c_arm=on), bad jumper'],
       ['OSError: [Errno 121] Remote I/O error', 'driver not powered or wrong address; long/loose I²C wires'],
       ['Motors don\'t move but encoders count', 'driver power terminal not connected to 11.1 V / switch off / fuse'],
       ['Robot drives in circles', 'one motor/encoder inverted (Chapter 6.3), or channels swapped'],
       ['Servo jitters or Pi reboots when steering', 'servo powered from the Pi – use the 7.4 V supply; add 1000 µF'],
       ['"hardware PWM unavailable" warning', 'reboot after pi_setup.sh; check dtoverlay=pwm-2chan line in /boot/firmware/config.txt '
        '(falls back to software PWM automatically)'],
       ['No /scan', 'ls -l /dev/rplidar; user in dialout group; try lidar_port:=/dev/ttyUSB0'],
       ['No /imu data', 'TX/RX crossed? baud: try imu_baud:=115200; serial console disabled (cmdline.txt)'],
       ['No camera', 'cable orientation (contacts toward the board), Pi 5 22-pin cable; rpicam-hello --list-cameras'],
       ['Map smeared / doubled walls', 'odometry calibration, lidar_yaw wrong, driving too fast while turning'],
       ['Laptop can\'t see Pi topics', 'same ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY=0, router client isolation off'],
       ['Nav2: "failed to create plan"', 'goal in unknown/occupied space, or too tight for the turning radius'],
       ['App says ROS 2 not available', 'source /opt/ros/jazzy/setup.bash and ~/ros2_ws/install/setup.bash first']],
      [6.0, 11.0])
H2('Safety')
bullets(['Test new code with the wheels off the ground.',
         'Keep the hardware power switch reachable; the app E-STOP is software only.',
         'Disconnect the batteries before changing any wiring.',
         'Store Li-ion packs at storage voltage in a fire-safe bag.'])


def build():
    doc = Doc(OUT)
    doc.multiBuild(story)
    print('wrote', OUT)


if __name__ == '__main__':
    build()
