# legged_control_gui

Package GUI độc lập dùng để thay thế:

- Terminal nhập gait bằng `legged_gait_command`.
- Terminal gửi vận tốc bằng `ros2 topic pub /cmd_vel`.

Package này chỉ cung cấp giao diện nhập lệnh và lớp bảo vệ lệnh. Nó không chứa
và không thay đổi thuật toán MPC, `HierarchicalWbc`, state estimation hoặc
`ros2_control`.

## 1. Kiến trúc

```text
PyQt GUI
   ├── gait name ─────> CommandBridge ──> /legged_robot_mpc_mode_schedule
   ├── velocity ──────> CommandBridge ──> /cmd_vel
   └── stop/heartbeat ─> CommandBridge ──> zero Twist + stance khi cần

/legged_robot/mpc_observation ──────────> trạng thái kết nối trên GUI
```

`CommandBridge` là node C++ nằm trong chính package này. Node sử dụng bộ đọc
file `.info` của OCS2 để đọc đúng `gait.info`, do đó GUI Python không phải viết
lại parser hoặc hard-code mode number.

Quy tắc dependency:

```text
legged_control_gui -> legged_controllers/OCS2 messages
legged_controllers -X-> legged_control_gui
legged_wbc         -X-> legged_control_gui
legged_interface   -X-> legged_control_gui
```

## 2. Cấu trúc package cần hoàn thành

```text
legged_control_gui/
├── CMakeLists.txt
├── package.xml
├── README.md
├── src/
│   └── CommandBridge.cpp
├── legged_control_gui/
│   ├── __init__.py
│   ├── main.py
│   └── ControlWindow.py
├── scripts/
│   └── legged_control_gui
└── launch/
    └── control_gui.launch.py
```

Không tạo package message riêng ở phiên bản đầu tiên.

## 3. Topic contract

### Topic nội bộ của GUI

| Topic | Message | Chức năng |
|---|---|---|
| `/legged_control_gui/gait_command` | `std_msgs/msg/String` | Tên gait người dùng yêu cầu |
| `/legged_control_gui/velocity_command` | `geometry_msgs/msg/Twist` | Vận tốc và heartbeat từ GUI |
| `/legged_control_gui/stop` | `std_msgs/msg/Bool` | Khóa hoặc mở điều khiển chuyển động |
| `/legged_control_gui/status` | `std_msgs/msg/String` | Trạng thái do bridge trả về |
| `/legged_control_gui/available_gaits` | `std_msgs/msg/String` | Danh sách gait đã đọc từ file |

### Topic hiện có của hệ thống

| Topic | Message | Chức năng |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Đầu ra vận tốc đến target publisher |
| `/legged_robot_mpc_mode_schedule` | `ocs2_ros2_msgs/msg/ModeSchedule` | Lịch gait gửi tới `GaitReceiver` |
| `/legged_robot/mpc_observation` | `ocs2_ros2_msgs/msg/MpcObservation` | Theo dõi MPC/controller còn hoạt động |

GUI chỉ gửi tên gait, ví dụ `trot`. `CommandBridge` chịu trách nhiệm đổi tên
gait thành `ModeSchedule`.

## 4. Giai đoạn 1: chuẩn bị package

- [ ] Tạo các thư mục `src`, `legged_control_gui`, `scripts`, `launch`.
- [ ] Tạo `legged_control_gui/__init__.py`.
- [ ] Kiểm tra PyQt:

```bash
python3 -c "import PyQt5; print('PyQt5 OK')"
```

- [ ] Bổ sung dependency trong `package.xml`:

```text
ament_cmake
ament_cmake_python
ament_index_cpp
geometry_msgs
std_msgs
rclcpp
rclpy
ocs2_legged_robot
ocs2_legged_robot_ros
ocs2_ros2_msgs
python3-pyqt5
```

- [ ] Trong `CMakeLists.txt`, tìm các package cần thiết.
- [ ] Dùng `ament_python_install_package(legged_control_gui)` để cài Python module.
- [ ] Build `CommandBridge.cpp` thành executable `command_bridge`.
- [ ] Cài script GUI vào `lib/${PROJECT_NAME}`.
- [ ] Cài thư mục `launch` vào `share/${PROJECT_NAME}`.

## 5. Giai đoạn 2: viết `CommandBridge.cpp`

### 5.1 Parameters

Node cần khai báo:

| Parameter | Mặc định | Ý nghĩa |
|---|---:|---|
| `robot_type` | `a1` | Profile model hiện đang chạy |
| `gait_file` | tự suy ra | Đường dẫn `gait.info` |
| `command_timeout` | `0.25` | Thời gian mất heartbeat trước khi dừng |
| `publish_rate` | `20.0` | Tần số publish `/cmd_vel` |
| `max_linear_x` | `0.3` | Giới hạn ban đầu theo trục X |
| `max_linear_y` | `0.2` | Giới hạn ban đầu theo trục Y |
| `max_angular_z` | `0.2` | Giới hạn yaw ban đầu |

Đường dẫn mặc định:

```text
<share của legged_controllers>/config/<robot_type>/gait.info
```

Lấy package share bằng:

```cpp
ament_index_cpp::get_package_share_directory("legged_controllers")
```

### 5.2 Đọc gait

- [ ] Đọc trường `list` bằng `ocs2::loadData::loadStdVector()`.
- [ ] Với mỗi tên gait, gọi
  `ocs2::legged_robot::loadModeSequenceTemplate()`.
- [ ] Lưu kết quả vào map `gait name -> ModeSequenceTemplate`.
- [ ] Publish danh sách gait để GUI tự tạo các nút.
- [ ] Từ chối tên gait không tồn tại và publish lỗi lên topic status.

Khi nhận gait hợp lệ, dùng:

```cpp
ocs2::legged_robot::createModeSequenceTemplateMsg(gaitTemplate)
```

rồi publish lên `/legged_robot_mpc_mode_schedule`.

Không hard-code các mode number như `6`, `9`, `15`.

### 5.3 Watchdog vận tốc

Bridge lưu lệnh và thời điểm heartbeat cuối cùng. Timer chạy theo
`publish_rate`:

```text
stop == false và tuổi lệnh <= command_timeout
    -> clamp và publish lệnh hiện tại lên /cmd_vel
ngược lại
    -> publish Twist bằng 0
```

- [ ] Chỉ cho phép `linear.x`, `linear.y`, `angular.z`.
- [ ] Đặt các thành phần Twist khác bằng 0.
- [ ] Kiểm tra NaN/Inf trước khi publish.
- [ ] Clamp lệnh theo parameter của bridge.
- [ ] Khi mất GUI, tự động publish zero Twist.

### 5.4 Stop và Enable

Khi nhận `/legged_control_gui/stop = true`:

1. Khóa output chuyển động.
2. Xóa lệnh vận tốc đã lưu.
3. Publish zero Twist ngay lập tức.
4. Gửi gait `stance`.
5. Không tự phục hồi lệnh cũ.

Khi nhận `false`, chỉ mở khóa. Robot vẫn đứng yên cho tới khi nhận heartbeat
vận tốc mới.

## 6. Giai đoạn 3: viết GUI PyQt

Giao diện tối thiểu:

```text
Robot: A1
Connection: MPC online/offline
Requested gait: stance

[stance] [standing_trot] [trot] [static_walk]

Linear X   [- slider -]  0.00 m/s
Linear Y   [- slider -]  0.00 m/s
Angular Z  [- slider -]  0.00 rad/s

[ENABLE MOTION]              [STOP]
```

### `main.py`

- [ ] Gọi `rclpy.init()`.
- [ ] Tạo ROS node của GUI.
- [ ] Chạy ROS executor trong thread phụ.
- [ ] Chạy `QApplication` trong main thread.
- [ ] Khi đóng GUI, gửi Stop rồi `rclpy.shutdown()`.

### `ControlWindow.py`

- [ ] Tạo nút gait từ `/legged_control_gui/available_gaits`.
- [ ] Publish tên gait lên topic nội bộ.
- [ ] Dùng slider và ô nhập số cho ba vận tốc.
- [ ] Hiển thị đơn vị `m/s` và `rad/s`.
- [ ] Có nút đưa từng trục về 0.
- [ ] Có nút đưa tất cả vận tốc về 0.
- [ ] Nút Stop phải lớn, dễ nhìn và luôn khả dụng.
- [ ] Disable điều khiển vận tốc khi Stop đang bật.
- [ ] Hiển thị gait cuối cùng đã yêu cầu là `requested gait`, không khẳng định
      đó là gait đã được MPC thực thi.

GUI phải publish `velocity_command` đều đặn ở 20 Hz, kể cả khi slider không
thay đổi. Đây là heartbeat cho watchdog.

ROS callback không được sửa Qt widget trực tiếp. Callback phát Qt signal; Qt
main thread nhận signal rồi cập nhật widget.

Giới hạn thử nghiệm ban đầu:

```text
linear.x  = [-0.3, 0.3] m/s
linear.y  = [-0.2, 0.2] m/s
angular.z = [-0.2, 0.2] rad/s
```

Không cho GUI vượt giới hạn bridge dù người dùng nhập trực tiếp vào ô số.

## 7. Giai đoạn 4: executable và launch

File `scripts/legged_control_gui` chỉ gọi hàm `main()`:

```python
#!/usr/bin/env python3
from legged_control_gui.main import main

if __name__ == "__main__":
    main()
```

Nhớ cấp quyền:

```bash
chmod +x scripts/legged_control_gui
```

`control_gui.launch.py` cần:

- [ ] Launch executable `command_bridge`.
- [ ] Launch executable Python `legged_control_gui`.
- [ ] Có argument `robot_type`, mặc định `a1`.
- [ ] Truyền cùng `robot_type` cho bridge và GUI.
- [ ] Nếu GUI chết, bridge tiếp tục tồn tại đủ lâu để watchdog gửi zero Twist.

## 8. Giai đoạn 5: tắt gait keyboard cũ

File cần chỉnh:

```text
legged_controllers/launch/load_controller.launch.py
```

- [ ] Thêm launch argument `start_gait_keyboard`, mặc định `true` để không phá
      cách chạy cũ.
- [ ] Đặt `IfCondition(start_gait_keyboard)` cho node
      `legged_gait_command`.
- [ ] Truyền argument này qua các launch mô phỏng A1 và ANYmal.
- [ ] Khi chạy GUI, đặt `start_gait_keyboard:=false`.

Không tắt `legged_target_trajectories_publisher`, vì node đó vẫn nhận
`/cmd_vel` và chuyển thành target trajectory cho MPC.

## 9. Build

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh

colcon build \
  --packages-select legged_control_gui legged_controllers \
  --executor sequential \
  --symlink-install \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_COMPILER_LAUNCHER=ccache

source install/setup.bash
```

## 10. Cách chạy dự kiến

Terminal 1, chạy mô phỏng:

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
source install/setup.bash

ros2 launch legged_unitree_description empty_world.launch.py \
  robot_type:=a1 \
  cheater:=true \
  start_gait_keyboard:=false
```

Terminal 2, chạy GUI:

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
source install/setup.bash

ros2 launch legged_control_gui control_gui.launch.py \
  robot_type:=a1
```

Với ANYmal:

```bash
ros2 launch legged_control_gui control_gui.launch.py \
  robot_type:=anymal_c
```

GUI thay thế terminal gait keyboard và terminal `/cmd_vel`. Terminal mô phỏng
vẫn được giữ riêng để quan sát log controller, MPC và WBC.

## 11. Kiểm thử bắt buộc

### Kiểm tra kết nối

```bash
ros2 topic info /cmd_vel --verbose
ros2 topic info /legged_robot_mpc_mode_schedule --verbose
ros2 topic hz /legged_robot/mpc_observation
```

### Checklist chức năng

- [ ] GUI hiển thị đúng danh sách gait của A1.
- [ ] Chọn `stance` và `standing_trot` hoạt động.
- [ ] Chọn tên gait sai không làm bridge crash.
- [ ] Slider publish đúng dấu và đúng giới hạn.
- [ ] Nhấn Stop làm `/cmd_vel` về 0 và gait về `stance`.
- [ ] Đóng GUI khi robot đang đi làm `/cmd_vel` về 0 trong tối đa 0.25 giây.
- [ ] Kill process GUI cũng kích hoạt watchdog.
- [ ] Mở lại GUI không tự khôi phục lệnh vận tốc cũ.
- [ ] Không có hai node gait keyboard và GUI cùng gửi gait.
- [ ] A1 chạy ổn định trước khi thử ANYmal.
- [ ] Thử `standing_trot` trước, sau đó mới thử `trot`.
- [ ] Theo dõi log, không được có `QP infeasible`, `MPC HAS CRASHED` hoặc
      `SafetyChecker`.

## 12. Các bước phát triển sau MVP

Chỉ thực hiện sau khi checklist trên đạt:

- Hiển thị trạng thái lifecycle của controller.
- Hiển thị odometry, vận tốc thực và contact state.
- Hiển thị cảnh báo MPC/WBC.
- Hỗ trợ joystick ảo bằng chuột hoặc bàn phím.
- Lưu giới hạn riêng cho từng robot profile.
- Thêm xác nhận gait thực tế từ MPC thay vì chỉ hiển thị gait đã yêu cầu.
- Tạo desktop launcher để không cần mở terminal GUI.

## 13. Lưu ý an toàn

Nút Stop trong GUI chỉ là **software command stop**, không phải emergency stop
đạt chuẩn an toàn. Khi chạy phần cứng thật vẫn phải có emergency stop vật lý
độc lập, có khả năng cắt enable hoặc nguồn actuator mà không phụ thuộc ROS,
GUI, mạng hoặc máy tính điều khiển.
