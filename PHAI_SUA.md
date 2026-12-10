# Phải sửa

Báo cáo rà soát mã nguồn nhánh `linux` (STM32F407 Firmware + ROS 2 Jazzy Bringup / FGO SLAM / Nav2 Ackermann + Wavefront Frontier).

> **Tải giả định:** 1 robot Ackermann K2022 chạy tốc độ ~2 km/h (`0.56 m/s`), LiDAR `10 Hz`, IMU/Odometry `100 Hz`, bản đồ `1600×1600` ô (`80×80 m`, độ phân giải `0.05 m`).

---

## Mức độ ưu tiên cao (Must fix)

### 1. Dữ liệu IMU bị treo hoặc ngắt kết nối vẫn được dùng mãi làm kẹt SLAM
- **Vị trí:**
  - `ros2_ws/src/ackermann_fgo_slam/src/fgo_slam_node.cpp` (`L494-L496`, `L543`, `L556`, `L593`, `L708`)
  - `ros2_ws/src/ackermann_fgo_slam/include/ackermann_fgo_slam/fgo_core.hpp` (`L118-L124`)
- **Mô tả:** Khi có `/scan_deskewed`, `FgoSlamNode::scanCallback` gọi `interpolateOdomPose(imu_buffer_, scan_t, ...)` để lấy vận tốc góc và gia tốc IMU khớp với thời điểm tia quét.
- **Vấn đề:** Trong `fgo_core.hpp`, nếu `target_stamp_sec >= buf.back().stamp_sec`, hàm `interpolateOdomPose` luôn gán `buf.back()` và trả về `true` mà không kiểm tra độ lệch thời gian. Nếu IMU ADIS16488 bị rút cáp, mất nguồn hoặc treo giữa chừng, `imu_buffer_` vẫn giữ mẫu cuối cùng nên `have_imu` luôn là `true` mãi với giá trị cũ. Khi đó:
  - `computeSlipAdaptiveCovariance` so sánh `odom_omega` hiện tại với `imu_omega` đóng băng, gây phình sai hiệp phương sai trượt bánh.
  - `cur_omega` lấy theo `imu_omega` cũ; nếu IMU treo đúng lúc xe đang cua (`|imu_omega| > max_raycast_omega_ = 0.85`), SLAM sẽ ngừng match và ngừng raycast cập nhật bản đồ hoàn toàn.
- **Cách sửa:** Ngay sau dòng `have_imu = interpolateOdomPose(imu_buffer_, ...)` trong `fgo_slam_node.cpp`, kiểm tra độ tươi của dữ liệu IMU:
  ```cpp
  have_imu = have_imu && std::abs(scan_t - imu_buffer_.back().stamp_sec) <= 0.25;
  ```
- **Hậu quả nếu bỏ qua:** Mất IMU giữa lúc chạy sẽ làm sai lệch ước lượng trượt bánh hoặc đóng băng cập nhật `/map`.

---

### 2. Bộ đếm timeout của Wavefront Frontier bị bỏ qua khi tạm thời không có cụm frontier hợp lệ
- **Vị trí:**
  - `ros2_ws/src/ackermann_fgo_nav/src/wavefront_frontier_node.cpp` (`L442-L468`)
- **Mô tả:** `WavefrontFrontierNode::explorationTick()` tìm cụm frontier tốt nhất để gửi goal `/navigate_to_pose` cho Nav2, đồng thời kiểm tra xem goal hiện tại có bị kẹt quá `progress_timeout_sec_` (`15.0 s`) mà xe không di chuyển quá `0.15 m` hay không.
- **Vấn đề:** Hàm kiểm tra `if (best == nullptr) { ... return; }` ở `L442-L447` **trước** khối `if (has_active_goal_)` ở `L449-L468`. Nếu `has_active_goal_` đang là `true` (xe đang đi tới một goal bị kẹt) nhưng ở tick tiếp theo mọi frontier còn lại đều bị blacklist hoặc nằm quá gần (`< 0.70 m`) khiến `best == nullptr`, hàm sẽ `return` sớm tại `L446`. Do đó nhánh kiểm tra `progress_timeout_sec_` không bao giờ chạy và `has_active_goal_` bị kẹt `true` nếu Nav2 không trả về `result_callback`.
- **Cách sửa:** Đưa khối `if (has_active_goal_) { ... return; }` lên **trước** khối `if (best == nullptr)` (sau `publishFrontierMarkers`).
- **Hậu quả nếu bỏ qua:** Robot có thể đứng yên vô thời hạn ở trạng thái chờ goal mà không tự hủy goal kẹt hoặc chuyển sang frontier khác.

---

## Nên sửa (Should fix)

### 3. Vẽ lại toàn bộ bản đồ `80×80 m` và publish `OccupancyGrid` quá dày trên luồng SLAM
- **Vị trí:**
  - `ros2_ws/src/ackermann_fgo_slam/src/fgo_slam_node.cpp` (`L697-L714`, `L320-L361`)
- **Mô tả:** Sau mỗi lần cập nhật `iSAM2`, `scanCallback` kiểm tra độ dịch chuyển lớn nhất `max_shift` của tất cả keyframe; nếu `loop_closed || max_shift > 0.04` thì gọi `rebuildFullOccupancyGrid()`, và luôn gọi `publishMapAndVisuals(stamp)` ở mọi keyframe.
- **Vấn đề:**
  - Ngưỡng `max_shift > 0.04` (`4 cm`) dễ bị kích hoạt trong các lần relinearization thông thường của iSAM2, buộc `rebuildFullOccupancyGrid()` xóa lưới và raycast lại toàn bộ keyframe từ `0` đến `k` ngay trên callback thread của `/scan_deskewed`.
  - `publishMapAndVisuals()` chuyển đổi và publish cả `OccupancyGrid` (tối đa `1600×1600` ô) ở mọi keyframe. Trên quãng đường dài (hàng trăm đến hàng nghìn keyframe), độ trễ `O(K)` dễ làm trễ chu kỳ LiDAR 10 Hz.
- **Cách sửa:**
  - Chỉ gọi `rebuildFullOccupancyGrid()` khi `loop_closed || max_shift > 0.12`.
  - Giới hạn tần suất publish `map_pub_` trong `publishMapAndVisuals()` (ví dụ tối đa `1–2 Hz`) thay vì publish ở mỗi keyframe.
- **Hậu quả nếu bỏ qua:** Khi bản đồ mở rộng, thời gian xử lý mỗi keyframe tăng tuyến tính theo số keyframe và có thể gây rớt scan.

---

### 4. Thiếu unit test cho cầu nối serial STM32 và giao thức nhị phân
- **Vị trí:**
  - `ros2_ws/src/ackermann_fgo_bringup/include/ackermann_fgo_bringup/serial_protocol.hpp`
  - `ros2_ws/src/ackermann_fgo_bringup/src/stm32_serial_bridge_node.cpp` (`L222-L259`)
  - `ros2_ws/src/ackermann_fgo_slam/test/test_ackermann_fgo.cpp`
- **Mô tả:** Bộ test hiện tại trong `test_ackermann_fgo.cpp` đã kiểm tra tốt `scan_deskew`, factor GTSAM, CSM và parser `adis16488`.
- **Vấn đề:** Chưa có unit test nào cho đóng/mở gói `CommandPacket`/`TelemetryPacket` với `computeCrc8` và logic trộn yaw động (`omega_fused`) + tích phân odometry Ackermann trong `stm32_serial_bridge_node.cpp`.
- **Cách sửa:** Bổ sung gtest kiểm tra round-trip `CommandPacket`/`TelemetryPacket` (bao gồm phát hiện sai CRC) và công thức tính `omega_fused` khi có/không có `TEL_FLAG_IMU_VALID`.
- **Hậu quả nếu bỏ qua:** Lỗi lệch kích thước struct, alignment hoặc sai dấu/hệ số trộn yaw chỉ phát hiện được khi chạy trên phần cứng thật.

---

### 5. Lặp lại các hàm tiện ích `normalizeAngle` và `Pose2D` ở 5 file khác nhau
- **Vị trí:**
  - `normalizeAngle`: `stm32_serial_bridge_node.cpp:L36`, `scan_deskew.hpp:L13`, `laser_odom_node.cpp:L25`, `fgo_core.hpp:L16`, `wavefront_frontier_node.cpp:L28`
  - `Pose2D` / `composePose` / `betweenPose`: `laser_odom_node.cpp:L31-L57`, `fgo_core.hpp:L22-L48`
- **Mô tả:** Các phép chuẩn hóa góc `[-pi, pi]` và biến đổi `Pose2D` đang được định nghĩa lặp lại giống hệt nhau ở nhiều node.
- **Cách sửa:** Gom `normalizeAngle`, `Pose2D`, `composePose`, `betweenPose` vào một header dùng chung trong `ackermann_fgo_bringup` (vì `ackermann_fgo_slam` đã phụ thuộc gói này) và include lại ở các node.
- **Hậu quả nếu bỏ qua:** Dư thừa khoảng ~50 dòng code và dễ lệch logic khi cập nhật sau này.

---

## Có thể cải thiện thêm (Nice to have)

### 6. Chặn giá trị `loop_min_keyframe_gap <= 0` khi đọc tham số
- **Vị trí:**
  - `ros2_ws/src/ackermann_fgo_slam/src/fgo_slam_node.cpp` (`L98`, `L615-L619`)
- **Vấn đề:** Nếu cấu hình `loop_min_keyframe_gap: 0` trong YAML, vòng lặp `j <= new_id - 0` sẽ truy cập `keyframes_[new_id]` trước khi `kf_new` được đẩy vào `keyframes_` ở `L695` (out-of-bounds). Giá trị mặc định hiện là `35` nên chưa bị lỗi.
- **Cách sửa:** Kẹp `loop_min_keyframe_gap_ = std::max(1, ...);` ngay khi khai báo tham số.

---

## Trạng thái kiểm tra
- **Đã hoàn tất & kiểm chứng trên Linux (ROS 2 Jazzy + GTSAM 4.2 + PlatformIO):**
  - Đã xử lý toàn bộ 6/6 mục (bao gồm sửa lỗi hồi quy nội suy IMU khi `scan_t < imu_buffer_.back().stamp_sec` ở mục 1).
  - `colcon build` cả 3 gói (`ackermann_fgo_bringup`, `ackermann_fgo_slam`, `ackermann_fgo_nav`): `exit 0`.
  - `ctest` / `test_ackermann_fgo`: **14/14 GTest PASSED**.
  - `pio run` (`firmware/stm32f407_ackermann` — `disco_f407vg_usb_cdc`): **SUCCESS** (`RAM 4.5%`, `Flash 4.0%`).
  - Đã kiểm tra trực tiếp cảm biến IMU ADIS16488 trên phần cứng thật (`460800` baud, `/imu/data` ~`513 Hz`, `‖a‖ ≈ 9.81 m/s²`).
