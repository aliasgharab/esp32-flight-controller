"""ESP32-WROVER flight controller schematic, drawn with schemdraw.

    pip install schemdraw
    python schematic.py          # writes flight_controller.svg (+ .png if cairosvg is installed)

Pin numbers come from main/*.h; keep them in sync when a #define changes.
Wires between blocks are joined by net name tags (same name = same wire).
"""
import schemdraw
import schemdraw.elements as elm

STUB = 0.75  # pin-to-tag wire length


def tag(d, anchor, name, direction):
    """Short wire out of `anchor`, ending in a net tag pointing `direction`."""
    d.add(getattr(elm.Line().at(anchor), direction)(STUB))
    d.add(getattr(elm.Tag(width=max(1.5, 0.22 * len(name) + 0.5)).label(name, fontsize=10), direction)())


def net_in(d, xy, name):
    """Vertical entry point for a net: open dot labelled with the net name."""
    d.add(elm.Dot(open=True).at(xy).label(name, 'top', fontsize=10))


def gnd(d, anchor, direction='down'):
    d.add(getattr(elm.Line().at(anchor), direction)(STUB))
    d.add(elm.Ground())


def pins(side, *names):
    # schemdraw stacks side pins bottom-up; reverse so they read top-down as listed
    return [elm.IcPin(name=n, side=side, anchorname=a) for n, a in reversed(names)]


with schemdraw.Drawing(file='flight_controller.svg', show=False) as d:
    d.config(fontsize=11, unit=2.5)

    # ---------------- ESP32-WROVER ----------------
    esp = d.add(elm.Ic(
        pins=pins('L', ('3V3', 'V33'), ('5V', 'V5'), ('GND', 'GND'),
                  ('IO32 ADC1_4', 'IO32'), ('IO33 ADC1_5', 'IO33'), ('IO25', 'IO25'), ('IO21', 'IO21'))
        + pins('R', ('IO23 SDA', 'IO23'), ('IO22 SCL', 'IO22'), ('IO14', 'IO14'), ('IO12*', 'IO12'),
               ('IO15', 'IO15'), ('IO26 PWM', 'IO26'), ('IO27', 'IO27'), ('IO13', 'IO13')),
        size=(9, 10), pinspacing=1.1, edgepadW=0.6).right().at((0, 0))
        .label('ESP32-WROVER\nDevKit', 'center', fontsize=13))
    tag(d, esp.V33, '+3V3', 'left')
    tag(d, esp.V5, '+5V', 'left')
    gnd(d, esp.GND, 'left')
    for a, net in [('IO32', 'VRX'), ('IO33', 'VRY'), ('IO25', 'MODE_SW'), ('IO21', 'ARM_SW')]:
        tag(d, getattr(esp, a), net, 'left')
    for a, net in [('IO23', 'SDA'), ('IO22', 'SCL'), ('IO14', 'LED_ARM'), ('IO12', 'LED_MODE'),
                   ('IO15', 'BUZZ'), ('IO26', 'M_EN'), ('IO27', 'M_IN1'), ('IO13', 'M_IN2')]:
        tag(d, getattr(esp, a), net, 'right')
    d.add(elm.Label().at((esp.center[0], esp.center[1] - 6.6))
          .label('* IO12 is a strapping pin: the LED to GND keeps it low at boot', fontsize=9))

    # ---------------- I2C bus: MPU-6050 + SSD1306 ----------------
    x0, y0 = 17, 3
    imu = d.add(elm.Ic(pins=pins('L', ('VCC', 'VCC'), ('GND', 'GND'), ('SCL', 'SCL'), ('SDA', 'SDA'),
                                 ('AD0', 'AD0'), ('INT', 'INT')),
                       size=(4.5, 6.5), pinspacing=1).right().at((x0, y0))
              .label('MPU-6050\nGY-521\n@0x68', 'center', fontsize=11))
    tag(d, imu.VCC, '+3V3', 'left')
    gnd(d, imu.GND, 'left')
    tag(d, imu.SCL, 'SCL', 'left')
    tag(d, imu.SDA, 'SDA', 'left')
    gnd(d, imu.AD0, 'left')
    d.add(elm.Line().left(STUB).at(imu.INT))
    d.add(elm.Label().label('n/c', loc='left', fontsize=9))

    oled = d.add(elm.Ic(pins=pins('L', ('VCC', 'VCC'), ('GND', 'GND'), ('SCL', 'SCL'), ('SDA', 'SDA')),
                        size=(4.5, 4.5), pinspacing=1).right().at((x0 + 9, y0 + 1))
               .label('SSD1306\nOLED 128x64\n@0x3C', 'center', fontsize=11))
    tag(d, oled.VCC, '+3V3', 'left')
    gnd(d, oled.GND, 'left')
    tag(d, oled.SCL, 'SCL', 'left')
    tag(d, oled.SDA, 'SDA', 'left')
    d.add(elm.Label().at((x0 + 4.5, y0 + 7.4))
          .label('Shared I2C bus, 400 kHz (ESP32 internal pull-ups; add 4.7k to 3V3 if flaky)', fontsize=9))

    # ---------------- L293D + motor ----------------
    lx, ly = 15, -11
    drv = d.add(elm.Ic(
        pins=pins('L', ('1 EN1,2', 'EN'), ('2 IN1', 'IN1'), ('7 IN2', 'IN2'),
                  ('16 VCC1', 'VCC1'), ('8 VCC2', 'VCC2'), ('4,5,12,13 GND', 'GND'))
        + pins('R', ('3 OUT1', 'OUT1'), ('6 OUT2', 'OUT2')),
        size=(7, 7), pinspacing=1.1).right().at((lx, ly))
        .label('L293D', 'center', fontsize=13))
    tag(d, drv.EN, 'M_EN', 'left')
    tag(d, drv.IN1, 'M_IN1', 'left')
    tag(d, drv.IN2, 'M_IN2', 'left')
    tag(d, drv.VCC1, '+5V', 'left')
    tag(d, drv.VCC2, '+5V', 'left')
    gnd(d, drv.GND, 'left')
    tag(d, drv.OUT1, 'MOT_A', 'right')
    tag(d, drv.OUT2, 'MOT_B', 'right')
    mx, my = drv.OUT1[0] + 5, drv.OUT1[1] + 1
    net_in(d, (mx, my), 'MOT_A')
    d.add(elm.Motor().down().at((mx, my)).label('M\nDC brushed', loc='bottom', ofst=0.4))
    d.add(elm.Dot(open=True).label('MOT_B', 'bottom', fontsize=10))
    # 10k pull-down: EN floats while the ESP32 resets (e.g. watchdog), which could spin the motor
    net_in(d, (lx - 8, ly - 8.6), 'M_EN')
    d.add(elm.Resistor().down().at((lx - 8, ly - 8.6)).label('10 k\npull-down', loc='bottom'))
    d.add(elm.Ground())
    # 100 nF decoupling on the driver supply
    net_in(d, (lx - 4, ly - 8.6), '+5V')
    d.add(elm.Capacitor().down().at((lx - 4, ly - 8.6)).label('100 nF\ndecoupling', loc='bottom'))
    d.add(elm.Ground())
    d.add(elm.Label().at((lx + 4, ly - 12))
          .label('VCC2 can move to a separate motor supply (4.5-36 V); keep grounds common', fontsize=9))

    # ---------------- Status LEDs + buzzer ----------------
    sx, sy = -2, -12
    for i, (net, colour, txt) in enumerate([('LED_ARM', 'red', 'ARM'), ('LED_MODE', 'green', 'MODE')]):
        x = sx + i * 4
        net_in(d, (x, sy), net)
        d.add(elm.Resistor().down().at((x, sy)).label('220 Ω', loc='bottom'))
        d.add(elm.LED().down().label(f'{txt}\n{colour}', loc='bottom', ofst=0.2))
        d.add(elm.Ground())
    bx = sx + 8
    net_in(d, (bx, sy), 'BUZZ')
    d.add(elm.Line().down(1.25).at((bx, sy)))
    d.add(elm.Speaker().down().label('Active\nbuzzer', loc='bottom', ofst=0.3))
    d.add(elm.Ground())

    # ---------------- Joystick + arm button ----------------
    jx, jy = -14, -11
    joy = d.add(elm.Ic(pins=pins('R', ('+5V*', 'VCC'), ('GND', 'GND'), ('VRx', 'VRX'), ('VRy', 'VRY'), ('SW', 'SW')),
                       size=(4, 5.5), pinspacing=1).right().at((jx, jy))
              .label('Joystick\nmodule', 'center', fontsize=11))
    tag(d, joy.VCC, '+3V3', 'right')
    gnd(d, joy.GND, 'right')
    tag(d, joy.VRX, 'VRX', 'right')
    tag(d, joy.VRY, 'VRY', 'right')
    tag(d, joy.SW, 'MODE_SW', 'right')
    d.add(elm.Label().at((jx + 1.5, jy - 1.3))
          .label('* power from 3V3, not 5V:\nADC max is ~3.1 V', fontsize=9))
    ax, ay = jx + 2, jy - 4.5
    net_in(d, (ax, ay), 'ARM_SW')
    d.add(elm.Button().down().at((ax, ay)).label('ARM', loc='bottom'))
    d.add(elm.Ground())
    d.add(elm.Label().at((ax + 3.6, ay - 0.6))
          .label('Switches are active-low;\ninternal pull-ups on IO21/IO25', fontsize=9))

try:
    import cairosvg
    cairosvg.svg2png(url='flight_controller.svg', write_to='flight_controller.png', scale=2.0,
                     background_color='white')
except ImportError:
    pass
