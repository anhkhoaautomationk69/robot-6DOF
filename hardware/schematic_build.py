import schemdraw, schemdraw.elements as elm
schemdraw.config(fontsize=11, lw=1.2)
TAGW = 2.7
def tag(d, pt, net, side, w=TAGW):
    ln = elm.Line().at(pt).length(0.5)
    ln = ln.right() if side == 'right' else ln.left()
    d += ln
    t = elm.Tag(width=w, height=0.5).at(ln.end).label(net, fontsize=8.5)
    d += (t.right() if side == 'right' else t.left())
def ic(d, at, title, left, right, w=4.2, sub=None, fill='#f4f6fb', tagw=TAGW):
    left, right = left[::-1], right[::-1]          # list top -> bottom
    pins = [elm.IcPin(name=n, side='left', anchorname=f'L{i}') for i, (n, _) in enumerate(left)] + \
           [elm.IcPin(name=n, side='right', anchorname=f'R{i}') for i, (n, _) in enumerate(right)]
    n = max(len(left), len(right), 1)
    u = elm.Ic(pins=pins, size=(w, 0.6 * (n + 1)), pinspacing=0.6, leadlen=0.4, fill=fill,
               plblsize=8.5).right().at(at).anchor('center').label(title, 'top', fontsize=10.5)
    if sub: u = u.label(sub, 'bottom', fontsize=8.5)
    d += u
    for i, (_, net) in enumerate(left):
        if net: tag(d, getattr(u, f'L{i}'), net, 'left', tagw)
    for i, (_, net) in enumerate(right):
        if net: tag(d, getattr(u, f'R{i}'), net, 'right', tagw)
    return u
def lamp(d, at, net, name):
    d += elm.Tag(width=TAGW, height=0.5).at(at).left().label(net, fontsize=8.5)
    ln = elm.Line().at(at).down().length(0.8)
    d += ln
    l = elm.Lamp().at(ln.end).down()
    d += l
    d += elm.Label().at((at[0] + 0.9, at[1] - 2.0)).label(name, fontsize=9, halign='left')
    d += elm.Ground().at(l.end)

with schemdraw.Drawing(file='schematic.svg', show=False) as d:
    # ---------------- U1 MCU
    ic(d, (0, 0), 'U1  DevEBox STM32F407VGT6 (LQFP100, HSE 8 MHz, 168 MHz)',
       [('5V', '+5V'), ('GND', 'GND'), ('3V3', '+3V3'), ('PA11  USB_DM', 'USB_DM'), ('PA12  USB_DP', 'USB_DP'),
        ('PA13  SWDIO', 'SWDIO'), ('PA14  SWCLK', 'SWCLK'), ('PC6  GPIO_OUT', 'RUN_RELAY')],
       [('PB6  TIM4_CH1', 'SERVO_J1'), ('PB7  TIM4_CH2', 'SERVO_J2'), ('PB8  TIM4_CH3', 'SERVO_J3'),
        ('PB9  TIM4_CH4', 'SERVO_J4'), ('PA2  TIM2_CH3', 'SERVO_J5'), ('PA3  TIM2_CH4', 'SERVO_GRIP'),
        ('PA5  SPI1_SCK', 'SPI1_SCK'), ('PA6  SPI1_MISO', 'SPI1_MISO'), ('PA7  SPI1_MOSI', 'SPI1_MOSI'),
        ('PC0  GPIO_OUT', 'TFT_CS'), ('PC1  GPIO_OUT', 'TOUCH_CS'), ('PC2  GPIO_OUT', 'SD_CS'),
        ('PC3  GPIO_OUT', 'TFT_DC'), ('PC4  GPIO_OUT', 'TFT_RST'), ('PC5  GPIO_IN', 'TOUCH_IRQ')],
       w=6.2, sub='PWM servo: TIM2/TIM4, 100 Hz, 400-2600 us | TIM6: ngắt 10 ms | USB CDC: ros_link')
    # ---------------- servos
    names = [('J1', 'xoay đế'), ('J2', 'vai'), ('J3', 'khuỷu'), ('J4', 'xoay cổ tay'), ('J5', 'gập cổ tay'), ('GRIP', 'kẹp')]
    for k, (j, nm) in enumerate(names):
        ic(d, (14.5, 8.6 - 3.45 * k), f'M{k + 1}  MG996R – {j} {nm}',
           [('S (cam)', f'SERVO_{j}'), ('+ (đỏ)', '+5V'), ('− (nâu)', 'GND')], [], w=2.6)
    # ---------------- TFT module
    ic(d, (26.5, 0), 'U4  Module TFT 2.8" 240x320 ST7789V + cảm ứng XPT2046 + khe microSD',
       [('VCC', 'VCC_TFT'), ('GND', 'GND'), ('CS', 'TFT_CS'), ('RESET', 'TFT_RST'), ('DC', 'TFT_DC'),
        ('SDI (MOSI)', 'SPI1_MOSI'), ('SCK', 'SPI1_SCK'), ('LED', 'VCC_TFT'), ('SDO (MISO)', 'SPI1_MISO'),
        ('T_CLK', 'SPI1_SCK'), ('T_CS', 'TOUCH_CS'), ('T_DIN', 'SPI1_MOSI'), ('T_DO', 'SPI1_MISO'),
        ('T_IRQ', 'TOUCH_IRQ'), ('SD_CS', 'SD_CS'), ('SD_MOSI', 'SPI1_MOSI'), ('SD_MISO', 'SPI1_MISO'),
        ('SD_SCK', 'SPI1_SCK')], [], w=3.2,
       sub='SPI1 dùng chung (TFT 21 MHz + DMA2, cảm ứng ~1.3 MHz, SD 10.5 MHz); đèn nền LED nối thẳng VCC')
    # ---------------- power
    ic(d, (-17, 8.6), 'J1  Nguồn vào 24 VDC', [], [('+', '+24V'), ('−', 'GND')], w=2.2)
    ic(d, (-17, 5.2), 'U2  Buck 24 V → 5 V', [('IN+', '+24V'), ('IN−', 'GND')], [('OUT+', '+5V'), ('OUT−', 'GND')],
       w=2.6, sub='cấp 6 servo + board STM32 (cọc 2 chân)')
    ic(d, (-17, 1.2), 'U3  LM2596HV 24 V → 5 V', [('IN+', '+24V'), ('IN−', 'GND')], [('OUT+', '+5V_PI'), ('OUT−', 'GND')],
       w=2.6, sub='nguồn riêng cho Raspberry Pi')
    # ---------------- USB / Pi / SWD
    ic(d, (-17, -3.2), 'P1  Raspberry Pi 4 Model B', [],
       [('USB-A  D−', 'USB_DM'), ('USB-A  D+', 'USB_DP'), ('USB-A  GND', 'GND'), ('5V (GPIO 2/4)', '+5V_PI'),
        ('GND (GPIO 6)', 'GND')], w=3.2, sub='cáp USB tới cổng USB của DevEBox | camera V2 ở cổng CSI')
    ic(d, (-17, -8.0), 'J2  SWD (ST-Link)', [], [('SWDIO', 'SWDIO'), ('SWCLK', 'SWCLK'), ('GND', 'GND'), ('3V3', '+3V3')], w=2.4)
    # ---------------- relay + lamps
    ic(d, (-4.5, -12.4), 'U5  Module MOSFET', [('SIG', 'RUN_RELAY'), ('GND', 'GND')],
       [('VIN+', '+24V'), ('VIN−', 'GND'), ('OUT+', 'K1_COIL+'), ('OUT−', 'K1_COIL−')], w=2.4)
    ic(d, (9.5, -12.4), 'K1  Relay MY2N-J 24 VDC', [('Cuộn +', 'K1_COIL+'), ('Cuộn −', 'K1_COIL−')],
       [('COM', '+24V'), ('NC', 'LAMP_GREEN'), ('NO', 'LAMP_RED')], w=2.4,
       sub='PC6 = 0: relay nhả → NC → đèn XANH | PC6 = 1: hút → NO → đèn ĐỎ')
    lamp(d, (19.0, -12.0), 'LAMP_GREEN', 'H1  đèn XANH\n(robot dừng)')
    lamp(d, (25.5, -12.0), 'LAMP_RED', 'H2  đèn ĐỎ\n(robot chạy)')
    # ---------------- title + notes
    d += elm.Label().at((-20.5, 13.2)).label(
        'MG996R 5-axis robot arm – sơ đồ đấu nối bộ điều khiển (dựng từ Robot_Controller.ioc + firmware)',
        fontsize=14, halign='left')
    d += elm.Label().at((-20.5, 12.3)).label(
        'Nối bằng nhãn lưới (net label): các chân cùng tên là một dây. GND chung toàn hệ.  Bản 2026-12-22',
        fontsize=10, halign='left')
    d += elm.Label().at((-20.5, -17.4)).label(
        'Ghi chú: (1) VCC_TFT = 3V3 hoặc 5V theo module TFT (module có LDO), kiểm lại trên robot.  '
        '(2) Điện áp đèn H1/H2 vẽ theo nguồn 24 V của relay, đổi theo loại đèn đang dùng.  '
        '(3) Module MOSFET đóng ngắt phía âm cuộn relay; nên có diode dập (thường có sẵn trên module).',
        fontsize=9, halign='left')
print('ok')
