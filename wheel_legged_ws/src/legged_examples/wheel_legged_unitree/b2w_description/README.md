# Unitree B2-W trên Gazebo Fortress

Gói `b2w_description` cung cấp URDF, mesh, mô phỏng cảm biến và các world thử nghiệm. Launch mô phỏng dùng URDF trong `urdf/`. Các Xacro Unitree trong `xacro/` được lưu để đối chiếu.

## Build và chạy

Nạp ROS 2 Humble và overlay của workspace. Có thể build riêng gói mô tả mà không cần build các controller.

```bash
cd ~/nnk_ws/wheel_legged_quad_ros2_ws/wheel_legged_ws
source ./source_env.sh
colcon build --base-paths src/legged_examples/wheel_legged_unitree \
  --packages-select b2w_description
source ./source_env.sh
ros2 launch b2w_description gazebo.launch.py
```

Dùng `gui:=false` để tắt cửa sổ Gazebo trong phiên desktop. Trên máy không có X server, `gui:=false headless_rendering:=true` yêu cầu EGL và OpenGL phù hợp với Ogre 2. Có thể đổi world qua `world:=/đường/dẫn/world`.

## Dữ liệu ROS 2

| Topic | Dữ liệu |
|---|---|
| `/imu/data` | IMU `sensor_msgs/Imu`, 200 Hz theo thời gian mô phỏng, frame `imu_link` |
| `/joint_states` | Vị trí và vận tốc của 16 khớp, gồm bốn encoder bánh. Ghép theo `name`. |
| `/scan` | `LaserScan` với 720 mẫu ngang |
| `/pointcloud` | `PointCloud2` 720 × 16, 10 Hz theo thời gian mô phỏng, frame `lidar_scan` |
| `/ground_truth/state` | Pose và twist mô phỏng |
| `/b2w/{FR,FL,RR,RL}/contacts` | Tiếp xúc mô phỏng theo từng bánh |

Đặt Fixed Frame của RViz thành `base_link` rồi thêm `PointCloud2` với topic `/pointcloud`. World mặc định có một vật chuẩn trước robot để quan sát LiDAR. LiDAR dùng cấu hình 360° × 30°, tầm 0,15–40 m.

Launch này chạy mô hình thụ động để kiểm tra cảm biến. Giá trị `effort` trên `/joint_states` có thể bằng 0. Cần nối controller mô phỏng để có dữ liệu mômen truyền động phục vụ bộ quan sát lực. Tham số trong `config/b2w.yaml` và `config/b2w/locomotion.yaml` là cấu hình tham khảo từ workspace trước.
