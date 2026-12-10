# Đồ Án Xe Tự Hành Ackermann (STM32F407 `STR_PCB` + Onboard Laptop FGO SLAM)

Firmware cấp thấp **STM32F407** (khớp bo mạch `STR_PCB` `f4_v2`) và hệ thống phần mềm **ROS 2 Jazzy** cho xe tự hành Ackermann sử dụng **Factor Graph Optimization (`GTSAM iSAM2`)** chạy trực tiếp trên Laptop với LiDAR **LDROBOT LD06 / LD19 / STL-27L**.

## Tài Liệu Kiến Trúc

- **[LAPTOP_ONBOARD_ARCHITECTURE.md](./LAPTOP_ONBOARD_ARCHITECTURE.md)**: Kiến trúc 2 tầng trên xe (**STM32F407** ↔ USB-UART ↔ **Laptop** + **LD06/LD19**).
- **[FGO_OPTIMIZED_ARCHITECTURE.md](./FGO_OPTIMIZED_ARCHITECTURE.md)**: Thiết kế kiến trúc Factor Graph Optimization (`GTSAM iSAM2`).

## Build & Chạy Nhanh

### 1. Build Firmware STM32F407 (PlatformIO)
```bash
cd firmware/stm32f407_ackermann
pio run -e encoder_test           # Test 3 encoder TIM2/TIM3/TIM4 (motor khóa LOW)
pio run -e steer_calib_test       # Test lái an toàn TIM1_CH1 (<=18% PWM, biên mềm +/-23 deg)
pio run -e disco_f407vg_uart2     # Firmware chạy chính qua J_USART2 (PA2/PA3)
pio run -e disco_f407vg_usb_cdc   # Firmware chạy chính qua Micro-USB CN5
```

### 2. Build ROS 2 Workspace (Jazzy)
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
```

### 3. Các chế độ chạy
```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash

# Chế độ A: Test SLAM ngay chỉ với Laptop + LiDAR LD06/LD19 (không cần nối STM32)
ros2 launch ackermann_fgo_nav slam_laptop_only.launch.py

# Chế độ A2: Test cả FGO SLAM + Nav2 Ackermann (SmacHybrid/MPPI) + Frontier không cần STM32
ros2 launch ackermann_fgo_nav robot_autonomous_nav.launch.py odom_mode:=laser enable_exploration:=false

# Chế độ B: Chạy SLAM trên xe thật (Laptop + LD06/LD19 + STM32F407)
ros2 launch ackermann_fgo_nav robot_slam.launch.py stm32_port:=/dev/ttyACM0

# Chế độ C: Chạy tự hành hoàn chỉnh (FGO SLAM + Nav2 Smac Hybrid-A*/MPPI Ackermann + Frontier)
ros2 launch ackermann_fgo_nav robot_autonomous_nav.launch.py stm32_port:=/dev/ttyACM0
```
