# Phần cứng – sơ đồ khối và sơ đồ chân

> Schematic này được dựng lại từ cấu hình CubeMX của firmware (`Robot_Controller.ioc`, có trong thư mục này) và các ghi chú
> đấu nối trong code (`servo.h`, `spi1_bus.h`, `st7789.h`, `xpt2046.h`, `fault.h`). Board điều khiển là **DevEBox STM32F407VGT6**.

## Schematic

![Schematic](schematic.png)

- File: `schematic.pdf` (vector, dùng để in hoặc đưa vào báo cáo), `schematic.svg`, `schematic.png`.
- Các dây được nối bằng **nhãn lưới (net label)**: các chân mang cùng một nhãn là cùng một dây. GND nối chung toàn hệ.
- Muốn vẽ lại sau khi sửa: `pip install schemdraw cairosvg`, rồi `python schematic_build.py`. Script ghi ra `schematic.svg`.
- Có hai chỗ cần kiểm lại trên robot thật: VCC của module TFT (3V3 hay 5V, vì module có LDO) và điện áp đèn H1/H2.

## Sơ đồ khối

```mermaid
flowchart LR
    subgraph PC[Laptop Windows + WSL2]
        RVIZ[RViz / MoveIt client<br/>pick & place, selftest]
    end
    subgraph PI[Raspberry Pi 4]
        MG[MoveIt 2 move_group]
        RC[ros2_control<br/>driver mg996r_arm_hardware]
        CAM[Camera V2<br/>chế độ bám tay]
    end
    subgraph MCU[DevEBox STM32F407VGT6 - 168 MHz]
        FW[Firmware: FK / IK / Jacobian / CLIK-DLS<br/>quỹ đạo quintic, MoveL, spline<br/>giao thức ros_link]
    end
    RVIZ -- Ethernet / Wi-Fi, DDS --> MG
    MG --> RC
    RC -- USB CDC ros_link 50 Hz --> FW
    CAM --> PI
    FW -- PWM 100 Hz x6 --> SV[6 x MG996R<br/>J1..J5 + kẹp]
    FW -- SPI1 21 Mbit/s --> TFT[TFT 2.8 in ST7789V 240x320<br/>cảm ứng XPT2046 + thẻ SD]
    FW -- PC6 --> MOS[Module MOSFET] --> RL[Relay MY2N-J 24 VDC] --> LAMP[Đèn xanh / đỏ]
    P24[Nguồn 24 VDC] --> BUCK[Buck 24 V -> 5 V] --> SV
    BUCK --> MCU
    P24 --> RL
    P24 --> PIPWR[Nguồn 5 V riêng cho Pi] --> PI
```

## Sơ đồ chân STM32F407VGT6 (LQFP100)

| Chân | Chức năng | Nhãn / nối tới |
|---|---|---|
| PB6 | TIM4_CH1 PWM | Servo **J1** – xoay đế |
| PB7 | TIM4_CH2 PWM | Servo **J2** – vai |
| PB8 | TIM4_CH3 PWM | Servo **J3** – khuỷu (lắp ngược chiều DH, `dir = -1`) |
| PB9 | TIM4_CH4 PWM | Servo **J4** – xoay cổ tay |
| PA2 | TIM2_CH3 PWM | Servo **J5** – gập cổ tay |
| PA3 | TIM2_CH4 PWM | Servo **kẹp** (nhãn `SERVO_J6`) |
| PA5 / PA6 / PA7 | SPI1 SCK / MISO / MOSI | Bus chung TFT, cảm ứng, thẻ SD |
| PC0 | GPIO out | `TFT_CS` |
| PC1 | GPIO out | `TOUCH_CS` (XPT2046) |
| PC2 | GPIO out | `SD_CS` (khe thẻ trên module TFT) |
| PC3 | GPIO out | `TFT_DC` |
| PC4 | GPIO out | `TFT_RST` |
| PC5 | GPIO in | `TOUCH_IRQ` |
| PC6 | GPIO out | `RUN_RELAY`: MOSFET kích relay đèn báo (xanh = dừng, đỏ = đang chạy) |
| PA11 / PA12 | USB OTG FS DM / DP | USB CDC tới Raspberry Pi (giao thức `ros_link`) |
| PA13 / PA14 | SWDIO / SWCLK | Nạp / debug ST-Link |

**Timer:** TIM2, TIM4 phát xung servo. CubeMX đặt PSC 83 / ARR 19999 (50 Hz, 1 µs); khi khởi động, `servo_init()` đặt lại thành bước 0.5 µs và khung **100 Hz**. TIM6 (PSC 8399, ARR 99) tạo ngắt **10 ms**, gọi `traj_tick()`.
**Xung servo:** 400–2600 µs mỗi kênh, 636.62 µs/rad cho khớp, 11.11 µs/độ cho kẹp. Hiệu chuẩn `us_home` lưu trong Flash (chế độ hiệu chuẩn trên TFT).
**Thứ tự dây servo:** S (cam) · + (đỏ) · − (nâu). Nguồn servo 5 V lấy thẳng từ buck, GND chung với STM32.
