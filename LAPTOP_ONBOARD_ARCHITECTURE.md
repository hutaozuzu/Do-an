# Kiến Trúc Onboard Laptop RTX 3050 + STM32F407 (Không Dùng Raspberry Pi 4)

> [!NOTE]
> Tài liệu này cập nhật kiến trúc [FGO_OPTIMIZED_ARCHITECTURE.md](./FGO_OPTIMIZED_ARCHITECTURE.md) theo cấu hình **đặt Laptop RTX 3050 trực tiếp lên xe Ackermann K2022** (bỏ Raspberry Pi 4 trung gian và bỏ liên kết Wi-Fi 5GHz), sử dụng LiDAR thực tế **LDROBOT LD06 / LD19 / STL-27L** (`230400` baud) và vi điều khiển **STM32F407 Discovery** nối trực tiếp qua USB vào Laptop.

---

## 1. Những Thay Đổi Khi Bỏ Raspberry Pi 4 & Kê Laptop Trực Tiếp Lên Xe

1. **Loại bỏ hoàn toàn điểm nghẽn Wi-Fi (`CycloneDDS`, rớt gói, nén JPEG):**
   - Toàn bộ các node ROS 2 (Driver LiDAR, Cầu nối STM32, Deskewing, GTSAM FGO SLAM, Nav2 Smac Hybrid-A* + MPPI Ackermann, Wavefront Frontier) chạy cục bộ trên **Laptop RTX 3050 (ROS 2 Jazzy)** qua bộ nhớ dùng chung / loopback DDS với độ trễ dưới `1 ms`.
2. **Chung một đồng hồ `CLOCK_MONOTONIC` cho mọi cảm biến:**
   - LiDAR (`LD06/LD19/STL-27L`) và STM32F407 (`3 Encoder + IMU`) đều cắm cáp USB thẳng vào Laptop $\rightarrow$ `scan_deskew_node` nội suy tư thế từng tia laser theo thời gian thực không bị lệch pha đồng hồ giữa 2 máy.
3. **Thay đổi driver LiDAR theo phần cứng thực tế:**
   - Driver C++ [ldlidar_driver_node.cpp](./ros2_ws/src/ackermann_fgo_bringup/src/ldlidar_driver_node.cpp) đọc trực tiếp giao thức `0x54 0x2C` (`47 bytes`, `230400` baud, kiểm tra **CRC-8**), tích hợp bộ lọc nhiễu **ROR/Speckle + Edge Shadow + Min-Intensity** và tính đúng `time_increment` giữa từng tia để phục vụ Motion Deskewing.
4. **Hợp nhất hệ thống thành 2 tầng gọn, tin cậy:**
   - **Tầng 1 — STM32F407 Discovery (Hard Real-Time 100 Hz):** Đếm 3 encoder bằng Hardware Timer (`TIM1`, `TIM2`, `TIM3`), xuất PWM 20 kHz (`TIM4`) + `DIR+/DIR-` lái 3 cầu H `HI216`, PID 100 Hz (`TIM8`), ZUPT, Slew-Rate Limiter, Watchdog `200 ms`, giao tiếp nhị phân CRC-8 qua `USB CDC (CN5)` hoặc `USART2 921600 baud`.
   - **Tầng 2 — Laptop RTX 3050 (ROS 2 Jazzy):** Tiền xử lý & Deskew + FGO SLAM (`GTSAM iSAM2` $1600 \times 1600$ ô / $80 \times 80\text{ m}$ kèm `KinematicSlipFactor` & `AckermannNhcFactor`) + Nav2 (`SmacPlannerHybrid` Reeds-Shepp + `MPPIController` Ackermann $R_{\min}=1.40\text{ m}$) + `WavefrontFrontierNode`.

---

## 2. Sơ Đồ Kiến Trúc 2 Tầng Trên Xe Ackermann K2022

```mermaid
flowchart LR
    subgraph BASE_HW ["KHUNG XE K2022 (KẾ THỪA)"]
        PWR["Ắc quy / Nguồn công suất"]
        DRV["3x Cầu H HI216<br/>(Lái trước, Sau Trái, Sau Phải)"]
        M_STR["Động cơ Lái + ENC_0<br/>(L=0.65m, ±25°)"]
        M_RL["Động cơ Sau Trái + ENC_1"]
        M_RR["Động cơ Sau Phải + ENC_2"]
        PWR ==> DRV ==> M_STR & M_RL & M_RR
    end

    subgraph L1_STM ["TẦNG 1: STM32F407 DISCOVERY (100 Hz REAL-TIME)"]
        IMU["(Tùy chọn) BNO085 / BNO086<br/>USART3 (PD8/PD9, UART-RVC)"]
        STM["STM32F407VGT6<br/>- Hardware Encoder: TIM1, TIM2, TIM3<br/>- TIM8 100Hz: Ackermann Kinematics + ZUPT + 3x PID<br/>- TIM4 20kHz: PWM + DIR+/DIR- [-4200, +4200]<br/>- Watchdog 200ms: mất lệnh -> PWM = 0"]
        M_STR & M_RL & M_RR -->|"Pha A/B (74HC14D)"| STM
        STM -->|"PWM + DIR+/DIR-"| DRV
        IMU -->|"100 Hz"| STM
    end

    subgraph L2_LAPTOP ["TẦNG 2: LAPTOP RTX 3050 TRÊN XE (ROS 2 JAZZY)"]
        LIDAR["LDROBOT LD06 / LD19 / STL-27L<br/>(/dev/ttyUSB0 @ 230400 baud)"]
        DRV_NODE["ldlidar_driver_node<br/>(CRC-8 + ROR/Speckle + Shadow Filter)"]
        BRIDGE["stm32_serial_bridge_node<br/>(USB CDC/UART + Dynamic Yaw Blending<br/>+ Heartbeat 50Hz / Watchdog 200ms)"]
        DESKEW["scan_deskew_node<br/>(Per-Ray Motion Deskewing<br/>-> /scan_deskewed)"]
        FGO["fgo_slam_node (GTSAM iSAM2)<br/>- Multi-Res CSM + Degeneracy Check<br/>- KinematicSlipFactor (X_k-1, X_k, S_k)<br/>- AckermannNhcFactor (v_y=0) + Huber(1.345)<br/>- Map 1600x1600 (80x80m, 0.05m)"]
        NAV["Nav2 Ackermann + Frontier<br/>- SmacPlannerHybrid (REEDS_SHEPP, R_min=1.40m)<br/>- MPPIController (motion_model: Ackermann)<br/>- WavefrontFrontierNode (/navigate_to_pose)"]

        LIDAR -->|"USB-UART"| DRV_NODE --> DESKEW
        STM <-->|"USB CDC CN5 / USART2 921600"| BRIDGE
        BRIDGE -->|"/odom + /imu/data"| DESKEW
        DESKEW & BRIDGE --> FGO
        FGO -->|"/map + TF map->odom"| NAV
        NAV -->|"/cmd_vel (30 Hz)"| BRIDGE
    end
```

---

## 3. Bảng Đấu Nối Phần Cứng STM32F407 Discovery (Khớp `MainBoard_03_2023.pdf`)

| Chức năng | Chân STM32F407 | Ngoại vi / Timer | Mạch ngoài trên K2022 |
| :--- | :--- | :--- | :--- |
| **Encoder 0 (Lái trước)** | `PE9` / `PE11` | `TIM1_CH1` / `TIM1_CH2` | Cổng `Front-Motor` qua `74HC14D` |
| **Encoder 1 (Sau trái)** | `PB4` / `PB5` | `TIM3_CH1` / `TIM3_CH2` | Cổng `Left-Motor` qua `74HC14D` |
| **Encoder 2 (Sau phải)** | `PA5` / `PB3` | `TIM2_CH1` / `TIM2_CH2` | Cổng `Right-Motor` qua `74HC14D` |
| **PWM1 + DIR (Lái trước)** | `PD12` (`PC7` / `PD11`) | `TIM4_CH1` + GPIO (`DIR+` / `DIR-`) | Cầu H `HI216` cơ cấu lái |
| **PWM2 + DIR (Sau trái)** | `PD13` (`PA4` / `PA6`) | `TIM4_CH2` + GPIO (`DIR+` / `DIR-`) | Cầu H `HI216` bánh sau trái |
| **PWM3 + DIR (Sau phải)** | `PD14` (`PC0` / `PC1`) | `TIM4_CH3` + GPIO (`DIR+` / `DIR-`) | Cầu H `HI216` bánh sau phải |
| **Link Laptop (USB CDC)** | Micro-USB `CN5` | `USB_OTG_FS` | Cáp Micro-USB nối thẳng Laptop (`/dev/ttyACM0`) |
| **Link Laptop (UART2)** | `PA2` (`TX`) / `PA3` (`RX`) | `USART2` @ `921600` | Qua mạch USB-UART gắn Laptop |
| **IMU `BNO085/BNO086`** | `PD8` (`TX`) / `PD9` (`RX`) | `USART3` @ `115200` | Chế độ UART-RVC |

> [!IMPORTANT]
> Trước khi mở khóa chạy vòng kín động cơ (`enable_motors:=true`), cần kiểm tra và cập nhật đúng số xung encoder thực tế (`WHEEL_COUNTS_PER_REV`, `STEER_COUNTS_PER_RAD`, `WHEEL_DIAMETER_M`, `REAR_TRACK_M`) và dấu chiều quay (`ENC_*_SIGN`, `MOTOR_*_SIGN`) trong [robot_config.h](./firmware/stm32f407_ackermann/include/robot_config.h).

---

## 4. Cấu Trúc Mã Nguồn Đã Triển Khai

- `firmware/stm32f407_ackermann/` — Firmware STM32F407 Discovery (PlatformIO + STM32Cube HAL):
  - [robot_config.h](./firmware/stm32f407_ackermann/include/robot_config.h)
  - [serial_protocol.h](./firmware/stm32f407_ackermann/include/serial_protocol.h)
  - [main.cpp](./firmware/stm32f407_ackermann/src/main.cpp)
- `ros2_ws/src/ackermann_fgo_bringup/` — Driver LD06/LD19, cầu nối STM32F407, Per-Ray Motion Deskewing, Standalone Laser Odom & URDF K2022.
- `ros2_ws/src/ackermann_fgo_slam/` — Backend FGO SLAM (`GTSAM iSAM2`) với Multi-Res CSM, Degeneracy Check, `KinematicSlipFactor`, `AckermannNhcFactor` và Occupancy Grid `1600x1600`.
- `ros2_ws/src/ackermann_fgo_nav/` — Cấu hình Nav2 Ackermann (`SmacPlannerHybrid` + `MPPIController`), `WavefrontFrontierNode` và các file launch.
