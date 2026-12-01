# Wheel Legged Robot Framework

Workspace ROS 2 Humble để nghiên cứu và triển khai locomotion cho wheeled-quadruped dựa trên ba tài liệu trong `docs`:

- **P10:** *Keep Rollin' – Whole-Body Motion Control and Planning for Wheeled Quadrupedal Robots*.
- **P8:** *Rolling in the Deep – Hybrid Locomotion for Wheeled-Legged Robots using Online Trajectory Optimization*.
- **SE25:** *Proprioceptive-Based Multimode State Estimation for Wheeled–Quadruped Robot*.

Tài liệu tích hợp chính: `docs/wheeled_quadruped_three_paper_implementation_blueprint.html`.
Tài liệu bổ sung về giao diện WBC/impedance: `docs/wbc_output_and_impedance_design.md`, đối chiếu thêm bài ETH 2016 *Perception-less Terrain Adaptation through Whole Body Control and Hierarchical Optimization* (`docs/eth-50106-01.pdf`). Bài này là nguồn tham khảo bổ sung, không thay P10 trong mô hình bánh lăn.
Contract Ethernet Jetson ↔ STM32 và tính toán 500 Hz: `docs/jetson_stm32_ethernet_500hz.md`. Mọi phép tính điều khiển/impedance nếu dùng đều thuộc Jetson; STM32 không cộng impedance.

Build và chạy ROS 2 Humble trong môi trường Conda riêng từ thư mục
`wheel_legged_ws/`:

```bash
conda env create -f environment.yml
source source_env.sh
colcon build --symlink-install --cmake-args -DWQL_WARNINGS_AS_ERRORS=ON
source install/setup.bash
colcon test
colcon test-result --verbose
ros2 launch legged_controllers core.launch.py
```

## 1. Phạm vi hiện tại

Project gồm các **C++ core library** và adapter **ROS 2 Humble** tách theo package:

- tiện ích toán học dùng chung nằm trong `legged_common`;
- robot model/contact contract nằm trong `legged_interface`, estimator nằm trong `legged_estimation`;
- adapter ROS 2 nhận `JointState`, `Imu`, `Odometry`, xác suất tiếp xúc và xuất wheel kinematics;
- core algorithm chưa phụ thuộc trực tiếp robot/URDF cụ thể; model B2W được giữ ở package description riêng;
- chưa giao tiếp trực tiếp với actuator thật;
- không hard-code thông số phần cứng chưa biết;
- cho phép dùng model, ma trận và dữ liệu synthetic để kiểm tra tính đúng đắn toán học và sự liên kết giữa các module.

**Tích hợp B2W hiện tại:** `legged_controllers` dùng `PinocchioRobotModel` đọc URDF B2W. Gazebo Classic cấp IMU, odometry, trạng thái/effort áp dụng cho 16 khớp và contact ground truth; adapter B2W tạo endpoint từ tâm bánh Pinocchio. Các test toán học và đối chiếu FK với link pose Gazebo đã đạt. Bộ giữ khớp PD chưa giữ base đứng yên hoàn toàn, bánh còn dùng bán kính xấp xỉ 0.11 m, và effort là lệnh áp dụng chứ không phải đo torque độc lập. Chưa xác nhận đầy đủ residual động lực học với lực tiếp xúc đo trong Gazebo. Core vẫn tách khỏi parser URDF, simulator, sensor driver và actuator interface. Giai đoạn 5 đã có nhánh ước lượng riêng, phần xác nhận lực vật lý còn mở.

### Chạy và đổi gait cho B2W trong Gazebo

Bộ lập kế hoạch trong `legged_interface` giải một QP cho từng bánh, rồi giải QP cho CoM theo đa giác đỡ tính từ các bánh đang lăn. HQP trong `legged_wbc` nhận quỹ đạo vị trí, vận tốc, gia tốc và lịch tiếp xúc. Tầng ràng buộc giữ động lực học thân nổi, lăn không trượt, ma sát, lực pháp tuyến và giới hạn mômen. WBC giữ lực tiếp xúc bánh swing bằng 0 qua cách chọn biến lực.

| Thành phần trong project robot chân | Phần tương ứng cho B2W |
|---|---|
| `legged_interface/LeggedInterface` | `legged_interface/src/WheelLeggedInterface.cpp` điều phối bốn Wheel TO và Base TO. |
| `cost/` | `legged_interface/src/cost/` tạo các số hạng bình phương tối thiểu. Wheel TO ghép cost gia tốc, vận tốc lăn, vị trí touchdown và độ cao nhấc. Base TO ghép cost gia tốc, vận tốc và dịch chuyển CoM. |
| `constraint/` | `legged_interface/src/constraint/` tạo đa giác đỡ, bất đẳng thức ZMP và các giới hạn quỹ đạo. Spline lăn chỉ có thành phần dọc hướng bánh. Hai đoạn swing nối liên tục vị trí, vận tốc và gia tốc. |
| `initialization/` và reference manager | `legged_interface/src/initialization/GaitSchedule.cpp` tạo lịch chống hoặc swing. Mỗi lần lập kế hoạch khởi tạo từ Pinocchio và trạng thái Gazebo. `legged_controllers/src/gait/HybridLocomotion.cpp` xác nhận touchdown từ topic contact trước khi đưa bánh trở lại tập chống. |
| Solver | `legged_interface/optimization/` định nghĩa QP. `legged_wbc/src/QPSolver.cpp` dùng qpOASES cho cả planner lẫn các tầng HQP. |
| WBC | `legged_wbc/src/constraint/` tạo ràng buộc cứng. `legged_wbc/src/cost/` tạo task bám CoM, tư thế, bánh và lực. |

Quỹ đạo lăn thẳng dùng vận tốc bậc hai dọc hướng bánh và tích phân để lấy vị trí tiếp xúc hình học. Với gait có pha dừng, Wheel TO chọn độ dịch chuyển dọc theo từng bánh bằng QP. Với `drive`, planner nối các đoạn lăn theo vận tốc của đoạn trước. Vận tốc giữ nguyên giữa các lần lập kế hoạch khi lệnh giữ nguyên. Trong pha swing, hai spline quintic dùng điểm nhấc, touchdown trên mặt phẳng và đỉnh swing. Base TO dùng mô hình ZMP phẳng $z_{xy}=c_{xy}-h\ddot c_{xy}/g$ và dựng lại đa giác đỡ từ các tiếp xúc dự kiến ở mỗi mẫu. [Paper 8, phương trình (3) và mục III–IV](docs/8.pdf)

Với `trot`, Wheel TO chiếu thế chân danh định về phía lệnh vận tốc và hiệu chỉnh theo vận tốc CoM trước khi giải quỹ đạo swing. Cost touchdown ưu tiên bước theo dấu của lệnh, kể cả khi bánh lúc nhấc đã nằm trước thế chân danh định. Điều kiện đổi cặp xét độ cao, độ nghiêng và chuyển động CoM so với đường nối hai bánh chống kế tiếp. Sau một lần đổi trực tiếp, robot phục hồi bằng bốn bánh, đưa CoM về giữa vùng chống và về độ cao danh định. Bài Gazebo đo dịch chuyển theo phương ngang của từng bánh trong những mẫu bánh đã rời đất. [Paper 8, phương trình (10) và mục III-C5](docs/8.pdf)

Các ràng buộc chung với source robot chân gồm động lực học thân nổi, giới hạn mômen, nón ma sát và lực bằng 0 ở chân swing. Với B2W, điều kiện đứng yên của chân điểm được thay bằng điều kiện gia tốc của điểm vật liệu bánh. Dữ liệu tiếp xúc hình học của các bánh chống cập nhật đa giác đỡ. Vị trí touchdown thay đổi theo kích thước và không gian làm việc của bánh. [Paper 10, phương trình (3) và mục III–IV](docs/10.pdf) · [ETH16](docs/eth-50106-01.pdf)

#### Công thức và kiểm tra cost, constraint

Source robot chân dùng OCS2 với giao diện `StateInputConstraint`. Chẳng hạn, nón ma sát tròn có giá trị, Jacobian và Hessian theo lực, cùng điều kiện kích hoạt theo gait. B2W dùng QP lồi với nón đa diện nội tiếp. Một khi frame tiếp xúc được tính từ hình học Pinocchio, các mặt nón là affine theo lực. Jacobian là ma trận các mặt nón và Hessian của từng mặt bằng 0.

| Mô-đun B2W | Điều kiện được đưa vào bộ giải |
|---|---|
| `constraint/FrictionCone.cpp` | Đổi lực về frame bánh, kiểm tra frame trực chuẩn, giữ lực tiếp tuyến trong nón Coulomb và lực pháp tuyến không âm. Centroidal MPC và HQP dùng chung quy ước. |
| `constraint/WholeBodyConstraints.cpp` | Động lực học thân nổi, gia tốc lăn và giới hạn mômen. Bánh swing không có biến lực, nên nghiệm luôn xuất lực nền bằng 0 cho bánh đó. |
| `constraint/JointMotionConstraint.cpp` | Bất đẳng thức vận tốc và góc dự đoán ở giữa và cuối cửa sổ 25 ms. Pinocchio đọc góc, tốc độ và mômen từ URDF. Bánh quay liên tục chỉ có giới hạn tốc độ và mômen. |
| `cost/TrajectoryCost.cpp` | Residual affine $r=Ax+b-y^*$ với trọng số đường chéo $W$. Cost $J=\tfrac12 r^TWr$, gradient $A^TWr$ và Hessian $A^TWA$ dùng cùng quy ước với ma trận qpOASES. |
| `config/b2w/locomotion.yaml` | Trọng số vận tốc và gia tốc lăn, quãng lăn, touchdown, độ cao swing, gia tốc/vận tốc và dịch chuyển CoM. |

`test_physical_constraints.cpp` đối chiếu Jacobian ma sát, gradient và Hessian của cost bằng sai phân hữu hạn, rồi kiểm tra ràng buộc góc/tốc độ cho khớp có giới hạn và bánh quay liên tục. Giới hạn quỹ đạo swing hiện dùng hộp cục bộ tính từ điểm nhấc. Tránh tự va chạm theo hình học link và ràng buộc tiếp xúc phi tuyến đầy đủ của OCS2 còn nằm trong roadmap.

#### Chuyển gait từ robot chân sang B2W

`ContactSequence.cpp` lưu đủ 12 lịch tham chiếu trong `config/anymal_c/gait.info` của project robot chân và ánh xạ `RF/LF/RH/LH` sang `FR/FL/RR/RL`. `GaitSchedule.cpp` đặt thời gian chạy riêng cho B2W. Khi có hai bánh chống, planner có thể dùng đoạn nối hai điểm tiếp xúc và bề rộng hữu hiệu của lốp để dự báo đỡ tải. Với các lần đổi cặp nhanh, `CentroidalMpc.cpp` tối ưu lực hai bánh theo dự báo CoM và gia tốc góc, rồi HQP bám gia tốc với động lực học Pinocchio. Mỗi bánh chạm đất được đưa lại vào tập biến lực sau xác nhận riêng. [Rolling in the Deep](https://arxiv.org/abs/1909.07193) · [Whole-Body MPC for Wheeled-Legged Robots](https://arxiv.org/abs/2010.06322) · [Centroidal MPC trên MIT Cheetah 3](https://dspace.mit.edu/entities/publication/96d12c0a-997a-4e3f-a3e8-75a9c8072231)

Trong bài toán lực, pha không tiếp xúc có đúng (f_i=0) cho mọi bánh, (ddot c=-ghat z) và không có mômen từ mặt đất. CTest kiểm tra mô hình này với lịch touchdown của `flying_trot` và kiểm tra tất cả 12 lịch về việc chỉ phân bổ lực tại bánh chống. Kết quả mô hình lực là bước kiểm tra trước khi ghép điều khiển nhấc toàn thân và tiếp đất trong Gazebo.

Các gait có thể chọn khi launch hoặc trong khi node đang chạy.

| Gait | Lịch tiếp xúc |
|---|---|
| `drive` | Lăn với bốn bánh chống liên tục. |
| `crawl` | Dồn tải và nhấc lần lượt FR → RL → FL → RR. Ba bánh chống có reference vị trí cố định trong mỗi bước. |
| `hybrid_crawl` | Lăn, dồn tải rồi bước theo cùng thứ tự. Trong pha swing, ba bánh chống có quỹ đạo lăn theo hướng dọc bánh. |
| `stance` | Giữ tư thế với cả bốn bánh và bỏ qua lệnh vận tốc. |
| `static_walk` | Lịch đi bộ tĩnh của source mẫu với thứ tự chu kỳ FR → RL → FL → RR, dùng triển khai crawl B2W. |
| `pawup` | Nhấc FL, giữ tại đỉnh 2 s rồi đặt xuống. Kích bằng một đợt lệnh vận tốc và nhả lệnh trước khi lặp. |
| `standing_trot` | Nhấc FR+RL rồi FL+RR, có pha chống cả bốn bánh giữa hai cặp. |
| `hybrid_trot` | Nhấc từng cặp chéo theo cùng thứ tự. Hai bánh chống lăn trong pha bước. |
| `paper8_walk` | Wheel TO và Base TO trên chân trời qua nhiều pha. Ba bánh chống tiếp tục lăn trong lúc bánh thứ tư swing. |
| `paper8_trot` | Cùng planner Paper 8 với lịch đổi hai cặp chéo và ZMP trong dải đỡ của hai lốp. |
| `trot` | Đổi cặp chéo trực tiếp với centroidal MPC. Tự thêm pha chống bốn bánh để lấy lại cân bằng sau các lần đổi cặp. Đã chạy đạt theo chiều tiến. |
| `standing_pace` | Thu hẹp thế đứng, hạ CoM, sau đó bước luân phiên hai bánh cùng bên. Dùng MPC để bắt lại cân bằng khi chạm đất. |

```bash
source source_env.sh
ros2 launch legged_gazebo b2w_pipeline.launch.py wbc:=true hybrid:=true gait:=drive gui:=true
```

Trong terminal thứ hai, chạy teleop từ `wheel_legged_ws/`.

```bash
source source_env.sh
ros2 run legged_controllers b2w_teleop
```

Giữ `w` để tiến, `s` để lùi, `a`/`d` để quay trái/phải tại chỗ và `j`/`l` để bước ngang trái/phải. Dùng `q`/`e` để tiến theo cung trái/phải, `z`/`c` để lùi đồng thời quay phải/trái. Nhấn `Space` hoặc `x` để phát lệnh 0 và `Ctrl+C` để thoát. Teleop gửi lệnh 20 Hz khi đang điều khiển. Terminal nhận phím lặp khi giữ phím và teleop gửi lệnh 0 sau 0,65 s kể từ phím di chuyển cuối cùng. Có thể đổi lệnh mặc định lúc chạy bằng `--ros-args -p speed:=0.5 -p side:=0.025 -p turn:=0.25`.

Teleop và bộ điều khiển kết nối qua `/cmd_vel` với kiểu `geometry_msgs/msg/Twist`. `linear.x` là vận tốc dọc tính bằng m/s và `angular.z` là vận tốc yaw tính bằng rad/s. Khi yaw bằng 0, `linear.y` yêu cầu bước ngang với `drive`, `crawl`, `hybrid_crawl` hoặc `static_walk`. Độ lớn của lệnh ngang điều chỉnh độ dài bước. Khi lệnh ngang kết thúc, planner đặt bánh đang swing xuống rồi quay lại gait đã chọn. Dừng nguồn phát lệnh khác khi dùng bàn phím vì controller dùng lệnh mới nhất nhận từ `/cmd_vel` hoặc `/b2w/wbc_reference`.

| Lệnh | `linear.x` (m/s) | `angular.z` (rad/s) |
|---|---:|---:|
| Tiến | +0,075 | 0 |
| Lùi | −0,070 | 0 |
| Quay tại chỗ sang trái | 0 | +0,24 |
| Quay tại chỗ sang phải | 0 | −0,24 |
| Tiến theo cung trái | +0,075 | +0,20 |
| Tiến theo cung phải | +0,075 | −0,20 |
| Lùi đồng thời quay phải | −0,065 | −0,20 |
| Giữ tư thế | 0 | 0 |

`drive` dùng tối đa 0,50 m/s và 0,25 rad/s. Mốc yaw bằng 1,25 lần giới hạn 0,20 rad/s của GUI A1 theo launch mặc định trong source robot chân. Thời gian ramp tối thiểu 0,65 s, tăng theo chênh lệch tốc độ để giới hạn gia tốc. Các gait có bước dùng giới hạn dọc 0,09 m/s khi lăn và 0,045 m/s khi lăn đồng thời bước. Giới hạn yaw là 0,30 rad/s ở pha lăn và 0,18 rad/s ở pha bước có đủ ba bánh chống. Gait nhấc theo cặp dùng 0,14 rad/s ở pha bốn bánh chống. `hybrid_trot` dùng tối đa 0,12 rad/s và 0,045 m/s trong pha vừa lăn vừa quay. `trot` giới hạn lệnh mục tiêu bước tiến ở 0,075 m/s, bước lùi ở 0,045 m/s và lăn tối đa 0,032 m/s trong pha đổi hướng bốn bánh. Các giới hạn này áp dụng cho quỹ đạo trong Gazebo.

Dừng publisher hoặc gửi lệnh 0 để dừng. Lệnh quá 200 ms tự hết hạn. Với bốn bánh chống, planner hãm theo spline từ 0,38 s ở tốc độ thấp đến khoảng 0,88 s ở 0,50 m/s. Trong pha swing, robot đặt bánh xuống rồi giữ tư thế. Khi cần khóa di chuyển trong lúc nguồn khác vẫn phát lệnh, dùng `motion_enabled`. HQP tiếp tục phát torque để giữ cân bằng.

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
ros2 param set /b2w_ground_truth_wbc motion_enabled false
ros2 param set /b2w_ground_truth_wbc motion_enabled true
ros2 param set /b2w_ground_truth_wbc gait hybrid_trot
```

Sau khi mở khóa, node chỉ dùng lệnh vận tốc nhận mới. Yêu cầu đổi gait đang swing được áp dụng sau touchdown. Theo dõi chuyển động thực ở `/odom`. `/b2w/wbc_output` có tốc độ và heading tham chiếu, mode hãm, lịch chống, lực và mômen.

B2W dùng trục bánh cố định. Planner tạo cung thân từ twist và tính quỹ đạo từng bánh theo (v_i=v_{CoM}+\omega\times r_i). QP CoM dùng đa giác đỡ thay đổi theo cung. HQP giữ gia tốc tiếp xúc dọc hướng lăn và theo pháp tuyến. Khi đang quay, thành phần ngang được đưa vào task tracking để mô tả chuyển động trượt ngang có kiểm soát. `hybrid_crawl` có thể vừa đổi hướng vừa nhấc một bánh. Các gait nhấc theo cặp áp dụng lệnh yaw trong pha bốn bánh chống rồi thực hiện bước ở heading mới. `stance` giữ tư thế và `pawup` giữ quy trình nhấc một chân.

Khi launch `drive` hoặc `hybrid_crawl` với `hybrid:=true`, mô hình Gazebo dùng hệ số ma sát ngang lốp 0,30 theo trục bánh, phù hợp bài quay liên tục. Các gait nhấc theo cặp dùng mặc định của mô hình B2W ở lần launch. Giá trị này do `tire_lateral_friction` chọn lúc spawn. `trot` và `standing_pace` đã mất ổn định ở giá trị 0,30 trong bài đối chiếu. [Gazebo Classic, thông số ma sát](https://classic.gazebosim.org/tutorials?cat=physics&tut=physics_params)

#### Planner Paper 8 với ground truth

`paper8_walk` và `paper8_trot` dùng tọa độ khớp và odometry Gazebo với Pinocchio. Mặt phẳng địa hình được fit từ các điểm tiếp xúc gần đây trên `/b2w/terrain_contact_points`. Góc roll và pitch tham chiếu bám theo pháp tuyến địa hình.

- `Paper8WheelTrajectory.cpp` giải một QP riêng cho mỗi bánh. Trong pha chống, vận tốc dọc lăn có dạng bậc hai trong frame quay theo yaw và được tích phân để lấy vị trí. Hai đoạn quintic của pha swing nối liên tục vị trí, vận tốc và gia tốc tại đỉnh. Tại nhấc và chạm đất, planner nối vị trí và vận tốc với đoạn lăn. Cost giữ dáng, bám vận tốc, kế thừa quỹ đạo trước, mục tiêu touchdown và độ cao swing. [Paper 8, phương trình (3)–(14)](docs/8.pdf)
- `Paper8BaseTrajectory.cpp` giải SQP cho CoM và roll, pitch, yaw. Các spline giữ đạo hàm liên tục qua ranh giới. ZMP được tính từ wrench quán tính–trọng lực, lấy mẫu trên hull của các bánh chống tại từng thời điểm. Mômen động lượng góc dùng quán tính quanh CoM từ Pinocchio ở mỗi lần lập kế hoạch. Với hai bánh chống, mô hình B2W dùng dải đỡ hẹp theo bề rộng hữu hiệu của lốp. [Paper 8, phương trình (15)](docs/8.pdf)
- Bộ lập kế hoạch giữ nghiệm đã kiểm tra khi lần giải lại giữa pha gặp lỗi. HQP dùng ba tầng như project robot chân. Tầng một giữ động lực học thân nổi, ràng buộc lăn, nón ma sát và giới hạn mômen. Tầng hai bám CoM, tư thế và bánh. Tầng ba tinh chỉnh lực. Bánh swing đồng tốc quay với vận tốc ngang ở pha tiếp đất. Trong các gait này, HQP giữ ràng buộc lăn cả khi có lệnh yaw. [Paper 8, mục V-A](docs/8.pdf) · [Paper 10](docs/10.pdf)

Planner có thể giảm vận tốc yaw hoặc chọn tập bánh swing khác khi giới hạn tầm với làm chân trời theo lịch ban đầu mất nghiệm. Kiểm chứng trên B2W tập trung vào nền phẳng và dốc đều, với các pha có ít nhất hai bánh chống.

Trong bài đi cung 10 s trên nền phẳng, `paper8_walk` hoàn thành năm bước và quay khoảng 68°, trong đó khoảng 31° xảy ra khi bánh swing đang rời đất. `paper8_trot` hoàn thành bốn bước cặp chéo và quay khoảng 64°, với khoảng 25° trong pha swing. Các bài đối chiếu góc quay thực của bánh chống từ `/joint_states`. Trên dốc 3°, hai lần lặp `paper8_walk` hoàn thành năm bước, đi 0,55–0,62 m và dừng trên bốn bánh. CTest đạt 115/115.

```bash
source source_env.sh
ros2 launch legged_gazebo b2w_pipeline.launch.py wbc:=true hybrid:=true gait:=paper8_walk gui:=true
```

```bash
source source_env.sh
ros2 run legged_controllers b2w_teleop --ros-args -p speed:=0.065 -p turn:=0.14
```

Dùng `q/e` để vừa tiến, quay và bước. Bài kiểm tra dưới đây đối chiếu vị trí bánh, góc quay thực từ `/joint_states`, yaw từ `/odom` và trạng thái HQP. Chọn `gait:=paper8_trot` khi launch và `--gait paper8_trot` khi chạy test để kiểm tra cặp chéo.

```bash
/usr/bin/python3 src/legged_gazebo/test/check_b2w_cmd_vel.py --gait paper8_walk --case arc
```

Đối với bài dốc 3°, thêm `world:="$PWD/src/legged_gazebo/test/b2w_paper8_slope.world"` vào lệnh launch và chạy test với `--case forward`.

Bài test tự gửi lệnh, kiểm tra chuyển động từ Gazebo và trả mã lỗi nếu sai điều kiện. Dừng lệnh publish thủ công trước khi chạy bài test.

```bash
/usr/bin/python3 src/legged_gazebo/test/check_b2w_hybrid.py --check-switch-during-swing
/usr/bin/python3 src/legged_gazebo/test/check_b2w_hybrid.py --gait crawl --switch --command-seconds 12.8
/usr/bin/python3 src/legged_gazebo/test/check_b2w_hybrid.py --gait drive --switch --command-seconds 5.5
/usr/bin/python3 src/legged_gazebo/test/check_b2w_gaits.py hybrid_trot
# Launch gait:=trot để đo dịch chuyển theo phương ngang của từng bánh swing
/usr/bin/python3 src/legged_gazebo/test/check_b2w_gaits.py trot --speed 0.075
# Launch gait:=drive để kiểm tra lệnh Twist, timeout và khóa di chuyển
/usr/bin/python3 src/legged_gazebo/test/check_b2w_cmd_vel.py --gait drive --check-lock
/usr/bin/python3 src/legged_gazebo/test/check_b2w_cmd_vel.py --gait drive --fast
/usr/bin/python3 src/legged_gazebo/test/check_b2w_cmd_vel.py --gait drive --side
# Launch gait:=hybrid_crawl để kiểm tra quay đồng thời bước
/usr/bin/python3 src/legged_gazebo/test/check_b2w_cmd_vel.py --gait hybrid_crawl
```

Nên reset Gazebo hoặc chạy phiên mới cho mỗi phép đo để xuất phát từ cùng tư thế. Dùng `--speed -0.075` trong bài `hybrid_crawl` để kiểm tra chiều lùi.

**Kiểm chứng lệnh /cmd_vel.** Với lệnh tiến 0,50 m/s trong 18 s, Gazebo đo trung vị 0,501 m/s sau khi tăng tốc và quãng đường 8,85 m trong thời gian giữ lệnh. Quay tại chỗ với lệnh 0,25 rad/s cho trung vị khoảng 0,24 rad/s và xoay 237–241° trong đoạn giữ lệnh 18 s. Khi bước ngang trong 10 s, robot dịch 11,8–14,7 cm và hoàn thành sáu bước mỗi hướng. Bài khóa duy trì torque cân bằng khi nguồn vẫn publish, rồi chỉ bắt đầu di chuyển sau một lệnh mới. Trong các bài trước, `hybrid_crawl` chạy cung khoảng **0,30 m**, quay **48°** và hoàn tất **3 bước**, trong đó khoảng **17° yaw** xảy ra khi bánh swing đã mất tiếp xúc. Hai lượt `hybrid_trot` quay khoảng **23°** và hoàn tất hai bước cặp. `trot` tiến **0,16 m**, đổi heading **21°** và hoàn tất ba bước cặp.

**Kết quả Gazebo trên nền phẳng.** Với lệnh ±0,075 m/s, `hybrid_crawl` hoàn thành bốn bước theo mỗi chiều. CoM tiến 0,753 m và lùi 0,572 m trong toàn bài thử, gồm cả các pha lăn bốn bánh. Bánh swing nhấc 5,1–5,2 cm. Trong khi bánh swing mất tiếp xúc, từng bánh chống lăn 3,5–5,6 cm ở chiều tiến và 2,3–4,2 cm ở chiều lùi, đối chiếu thêm góc quay từ `/joint_states`. Bài `crawl` hoàn thành chu kỳ bốn chân, bài `drive` đi 0,450 m và bài đổi gait giữa swing chỉ chuyển sau touchdown. Residual lớn nhất của các ràng buộc được kiểm tra dưới $6\times 10^{-12}$. Hồi quy WBC ở mốc đó đạt 690/690 mẫu hợp lệ.

Lượt kiểm tra sau khi kích hoạt giới hạn khớp từ URDF đạt **100/100 CTest**. Trong Gazebo, `hybrid_trot` đổi hai cặp chéo và tiến khoảng **0,39 m**. Cả hai bánh chống của từng bước tiến trong khi hai bánh còn lại mất tiếp xúc. `standing_pace` hoàn thành **bốn lần bước cặp cùng bên** sau bốn bước đặt lại thế đứng, rồi trở về chống cả bốn bánh. `stance`, `static_walk`, `pawup`, `standing_trot` và hồi quy `hybrid_crawl` cũng đạt điều kiện của bài test.

Với quỹ đạo hồi phục sau touchdown, `trot` tiến hoàn thành mười bước cặp chéo trong 18 s, gồm năm lần đổi cặp trực tiếp. Mỗi bánh dịch 2,7–4,7 cm khi mất tiếp xúc trong lượt này, trung vị 3,4 cm. `trot` lùi hoàn thành sáu bước cặp chéo trong 12 s, trong đó bánh dịch 1,8–4,1 cm. Các ca này giữ trạng thái điều khiển hợp lệ và trở về chống bốn bánh. CTest đạt **112/112**.

**Phạm vi kiểm chứng.** Gazebo nền ngang dùng ground truth và mô hình bánh lốp tròn. qpOASES giải các QP quỹ đạo và lực. OCS2 là backend dự kiến cho MPC phi tuyến. Các gait `dynamic_walk`, `amble` và `lindyhop` cần giữ quỹ đạo một bánh đang swing qua nhiều lần đổi tập chống. `flying_trot`, `pace` và `skipping` còn cần điều khiển xung lực nhấc toàn thân, xác nhận mất tiếp xúc cả bốn bánh và bắt lại contact khi rơi. Những lịch này hiện có kiểm tra mô hình lực theo lịch gốc và hàm tính cửa sổ swing liên tục qua hai pha đổi tập chống. Địa hình dốc/gồ ghề, tránh va chạm và tích hợp estimator vẫn nằm trong roadmap.

Khi `hybrid:=true`, launch mặc định dùng collision lốp hình trụ theo bán kính/offset của WBC, giữ mesh hiển thị và quán tính B2W. Chọn `circular_tire_collision:=false` để đối chiếu collision mesh xuất xưởng. Với mesh, bài thử đã quan sát bước thành công nhưng bánh chống chưa tiến ổn định trong pha swing.

## 2. Kiến trúc tổng thể

```text
Raw/Synthetic Sensors
        |
        v
SE25 Estimation
  OWCM + PSM + NCDM + Kalman Filter
        |
        v
StateAdapter -> generalized q, u
        |
        v
P10 Robot Model + Terrain/Contact Frames
        |
        +--------------------+
        |                    |
        v                    v
P8 Wheel TO x4        Model data for WBC
        |
        v
Moving Support Polygon
        |
        v
P8/P10 Base TO + ZMP
        |
        v
P10 Hierarchical WBC
  decision [udot, lambda]
        |
        +---------------------> udot_joint_cmd (phần joint của udot)
        v
Inverse Dynamics -> tau_wbc_cmd

P8 Wheel/Base trajectories + contact mode + RobotModel
        |
        v
JointReferenceGenerator -> q_joint_ref, dq_joint_ref

Hai luồng được ghép thành ControlOutput C++ thuần;
Jetson quyết định tau_final, STM32/transport là adapter tương lai.
```

Phân chia nguồn:

- **P10:** generalized coordinates, rigid-body dynamics, terrain/contact frames, rolling constraint, hierarchical WBC và torque generation.
- **P8:** Wheel TO, AIR/CONTACT splines, moving support polygon, Base TO, ZMP với moving contacts và planner concurrency.
- **SE25:** PSM, OWCM, NCDM, cấu trúc KF 24 trạng thái và contact-dependent covariance.
- **ETH16 (bổ sung):** đối chiếu WBC tối ưu $x_d=(\dot u_d^{\mathsf T},\tau_d^{\mathsf T})^{\mathsf T}$ (Eq. 14), lực tiếp xúc khôi phục bằng QR (Eq. 7), cùng các giới hạn khớp/torque; không sao chép stationary point-contact constraint Eq. (3)/(16) sang bánh lăn.

Thiết kế cuối là một kiến trúc tích hợp, không phải implementation nguyên bản của riêng paper nào.

## 3. Nguyên tắc bắt buộc

1. Không trộn `planned_contact` và `estimated_contact`.
2. Không thay nonholonomic rolling constraint của P10 bằng PSM.
3. Không gọi ma trận tự suy ra hoặc synthetic là ma trận chính xác của paper.
4. Thông số chưa biết phải nằm trong configuration hoặc test fixture có tên rõ ràng.
5. Giữ frame trong tên biến, ví dụ `p_WB`, `omega_B`, `R_WB`.
6. Mọi state và trajectory runtime phải có timestamp.
7. Mọi Jacobian giải tích phải được kiểm tra bằng finite difference.
8. Sau mỗi lần solve phải kiểm tra equality, inequality và dynamics residual.
9. Input invalid, singular hoặc không hữu hạn phải tạo status/error rõ ràng, không để NaN lan truyền.
10. Mỗi module phải có test đi cùng trước khi tích hợp sang module sau.
11. Không gọi `tau_wbc_cmd` là torque feedforward thuần: task tracking của WBC đã chứa phản hồi vị trí/vận tốc. Không cộng impedance feedback lần hai mà chưa phân vai điều khiển và kiểm tra giới hạn torque cuối cùng.
12. `udot_joint_cmd` từ WBC không tự định nghĩa `q_joint_ref`/`dq_joint_ref`; reference phải được tạo từ trajectory và contact mode, với kiểm tra nhất quán kinematics/rolling.

## 4. Quy trình phát triển từng bước

Với mỗi giai đoạn:

1. Xác định công thức, frame, dimension và API.
2. Viết test trước hoặc cùng lúc với implementation.
3. Viết implementation tối thiểu để test pass.
4. Chạy toàn bộ test cũ để chống regression.
5. Kiểm tra warning, NaN/Inf và solver residual.
6. Chỉ chuyển giai đoạn khi điều kiện hoàn thành đã đạt.

Điều kiện chung để một bước được xem là hoàn thành:

- build không warning;
- nominal tests pass;
- invalid-input và singular-case tests pass;
- không có NaN/Inf ngoài error result có chủ đích;
- không hard-code thông số robot;
- placeholder được đánh dấu `synthetic`, `example`, `derived` hoặc `configurable`;
- frame và dimension được kiểm tra rõ ràng.

## 5. Cấu trúc thư mục

```text
wheel_legged_robot_framework-main/
├── ocs2_humble_ws/
│   └── src/ocs2/                     # OCS2 đã port cho ROS 2 Humble
└── wheel_legged_ws/
    ├── docs/
    ├── environment.yml
    ├── source_env.sh
    └── src/
        ├── legged_common/            # types, frames, parameters, validation
        ├── legged_controllers/       # ROS nodes và lớp điều phối runtime
        ├── legged_estimation/        # OWCM, terrain và state estimation
        ├── legged_examples/          # Unitree B2-W description và robot-specific examples
        ├── legged_gazebo/            # simulation integration boundary
        ├── legged_hw/                # hardware integration boundary
        ├── legged_interface/         # robot model, contact constraints, ROS 2 messages
        ├── legged_wbc/               # whole-body QP/control
        └── qpoases_catkin/           # qpOASES ament wrapper, pin theo commit
```

## 6. Kế hoạch triển khai

Số giai đoạn là mã tham chiếu cho thiết kế và test. Xem [mục 9](#9-thứ-tự-làm-việc-hiện-tại) để biết thứ tự thực hiện hiện tại.

### Giai đoạn 0 — Build và test infrastructure

**Trạng thái: HOÀN THÀNH — 2026-09-22**

Infrastructure hiện dùng:

- CMake portable 4.4.3 trong `.tools/` và không commit vào source;
- MinGW GCC 12.1.0;
- Eigen 3.4.1 qua `FetchContent` khi máy chưa cài Eigen;
- GoogleTest 1.17.0 qua `FetchContent` khi máy chưa cài GoogleTest;
- strict warnings và tùy chọn warnings-as-errors;
- sanitizer capability check: tự vô hiệu hóa kèm cảnh báo nếu toolchain không có `libasan/libubsan`.

Smoke test `BuildInfrastructureTest.EigenAndGoogleTestAreAvailable` đã build và pass với warnings-as-errors bật.

**File chính**

- `CMakeLists.txt`
- `cmake/CompilerWarnings.cmake`
- `cmake/Sanitizers.cmake`

**Công việc**

- Chọn C++17 hoặc C++20 và giữ cố định.
- Thêm Eigen.
- Thêm GoogleTest hoặc Catch2.
- Bật warning nghiêm ngặt.
- Thêm tùy chọn AddressSanitizer và UndefinedBehaviorSanitizer khi compiler hỗ trợ.
- Tạo smoke test tối thiểu.

**Hoàn thành khi**

```powershell
.\.tools\cmake-4.4.3-windows-x86_64\bin\cmake.exe `
    -S . `
    -B build `
    -G "MinGW Makefiles" `
    -DCMAKE_CXX_COMPILER=C:/msys64/mingw64/bin/g++.exe

.\.tools\cmake-4.4.3-windows-x86_64\bin\cmake.exe --build build

.\.tools\cmake-4.4.3-windows-x86_64\bin\ctest.exe `
    --test-dir build `
    --output-on-failure
```

đều chạy thành công.

---

### Giai đoạn 1 — Convention, kiểu dữ liệu và validation

**File**

- `common/Frames.hpp`
- `common/Types.hpp`
- `common/MathUtils.hpp`
- `common/Parameters.hpp`
- `common/Validation.hpp`

**Test**

- `tests/test_frames.cpp`
- `tests/test_math_utils.cpp`
- `tests/test_parameters.cpp`

**Công việc**

- Chuẩn hóa quy ước `R_AB`: biến vector biểu diễn trong B sang A.
- Định nghĩa `Pose`, `Plane`, `RawSensors`, `EstimatedState`, `StateSnapshot` và `GeneralizedState`.
- Định nghĩa timestamp và trajectory timestamp.
- Viết kiểm tra vector/matrix hữu hạn.
- Viết normalize an toàn và skew-symmetric matrix.
- Viết helper kiểm tra symmetry và positive semidefinite.
- Validate variance, radius, threshold và dimension.

Chưa cần triển khai `AtomicSnapshot` cho tới khi data contract ổn định.

---

### Giai đoạn 2 — RobotModel contract và synthetic model

**File**

- `legged_interface/include/legged_interface/RobotModel.hpp`
- `legged_interface/include/legged_interface/RobotModelData.hpp`
- `legged_interface/include/legged_interface/SyntheticRobotModel.hpp`
- `legged_interface/src/RobotModel.cpp`
- `legged_interface/src/SyntheticRobotModel.cpp`

**Test**

- `legged_estimation/test/test_robot_model_contract.cpp`

**Công việc**

- `RobotModel` là interface độc lập với URDF/backend.
- `RobotModelData` chứa `M`, `h`, COM state, contact Jacobians, `Jdot*u` hoặc `Jdot`, wheel axes và selection matrices.
- `SyntheticRobotModel` dùng ma trận deterministic có dimension và tính chất toán học hợp lệ.

**Hoàn thành khi**

- `M` symmetric positive definite;
- dimension nhất quán;
- invalid state bị từ chối;
- mọi lần gọi cùng input cho cùng output.

**Trạng thái: hoàn thành.** `RobotModel` là contract độc lập backend và trả status khi input/model data không hợp lệ. Fixture `SyntheticRobotModel` dùng 16 khớp (4 khớp/chân) với tham số ví dụ, **không phải** động lực học đã hiệu chuẩn cho robot thật. Test kiểm tra SPD, selection matrices, COM/point kinematics, hai wheel frame phân biệt wheel spin, tính xác định và finite-difference của Jacobian/`Jdot*u` trên cả bốn chân. Chạy `colcon build` và `colcon test` từ thư mục `wheel_legged_ws/` trước Giai đoạn 3.

---

### Giai đoạn 3 — Terrain plane và contact frame

**File**

- `legged_interface/include/legged_interface/TerrainPlane.hpp`
- `legged_interface/include/legged_interface/constraint/ContactFrames.hpp`
- `legged_interface/src/TerrainPlane.cpp`
- `legged_interface/src/constraint/ContactFrames.cpp`
- `legged_estimation/include/legged_estimation/TerrainEstimator.hpp`
- `legged_estimation/src/TerrainEstimator.cpp`

**Test**

- `legged_estimation/test/test_terrain_plane.cpp`
- `legged_interface/test/test_contact_frames.cpp`

**Công việc**

- Plane fit bằng eigenvector ứng với eigenvalue nhỏ nhất.
- Ép terrain normal hướng về world-up.
- Gọi $a_W$ là trục bánh và $n_W$ là pháp tuyến địa hình trong world frame. Tính rolling direction và contact frame:

```math
\begin{aligned}
c_x &= \operatorname{normalize}(a_W\times n_W),\\
c_z &= n_W,\\
c_y &= \operatorname{normalize}(c_z\times c_x).
\end{aligned}
```

- Kiểm tra frame orthonormal.
- Phát hiện wheel axis gần song song terrain normal.
- Chỉ nhận history point đủ contact reliability.

**Test bắt buộc**

- mặt phẳng ngang;
- mặt phẳng nghiêng;
- dữ liệu được tịnh tiến;
- thiếu điểm;
- points suy biến/rank-deficient;
- normal orientation;
- orthonormal contact frame.

**Trạng thái: hoàn thành, đã tích hợp ở Giai đoạn 4.5.** `TerrainPlane` fit plane từ endpoint OWCM trong world frame, kiểm tra rank/độ phẳng và định hướng normal theo world-up. Fit trực tiếp từ $E$ là lựa chọn tích hợp SE25/P10 của project, không phải toàn bộ quy trình dịch chuyển terrain plane của P10. `TerrainEstimator` giữ history có giới hạn, lọc contact probability và chỉ fit quan sát còn mới tại timestamp yêu cầu; mặc định 50 ms là giá trị synthetic cần hiệu chuẩn. Endpoint $E$ được chuyển sang world frame mà không cần terrain; nếu cần frame tại $E$, `makeContactFrameAtPoint` dựng các trục theo terrain mà không cộng radius. Frame P10 đặt tại tiếp xúc đĩa lý tưởng $G$. Jacobian $C^0/C$ được tạo từ $G$ và wheel kinematics ở Giai đoạn 4.5.

---

### Giai đoạn 4 — Offset Wheel Contact Model

**File**

- `legged_estimation/include/legged_estimation/OffsetWheelContactModel.hpp`
- `legged_estimation/src/OffsetWheelContactModel.cpp`

**Test**

- `legged_estimation/test/test_owcm.cpp`

**Thứ tự**

1. Định nghĩa geometry parameters.
2. Viết position theo SE25 Eq. (11).
3. Tự đạo hàm Jacobian từ position.
4. Không copy mù SE25 Eq. (15), vì bản in có dấu hiệu bất nhất.
5. So analytic Jacobian với finite difference.

```math
\frac{p(q+\varepsilon\Delta q)-p(q)}{\varepsilon}
\approx J(q)\,\Delta q
```

Ở đây $\Delta q$ là hướng nhiễu kiểm thử. Test cho cả bốn chân và nhiều cấu hình deterministic.

**Trạng thái: hoàn thành, đã tích hợp ở Giai đoạn 4.5.** OWCM tính endpoint $E$ theo SE25 Eq. (11), tự đạo hàm Jacobian từ vị trí và trả vận tốc $J_E\dot q$ không chứa wheel spin. Test kiểm tra bốn chân, nhiều cấu hình, dấu trái/phải, finite difference và đổi body/world. Endpoint là ứng viên tiếp xúc; logic xác nhận tiếp xúc được bổ sung ở Giai đoạn 4.5.

---

### Giai đoạn 4.5 — Thống nhất OWCM, RobotModel và contact kinematics

**Không tạo source/test file mới.** Các thay đổi nằm trong `legged_common/Parameters.hpp`, robot model/contact của `legged_interface`, và OWCM/terrain estimator của `legged_estimation`. Test dùng lại `test_robot_model_contract.cpp`, `test_owcm.cpp`, `test_terrain_plane.cpp`, `test_contact_frames.cpp`, `test_parameters.cpp`.

**Hai mô hình tiếp xúc, một tâm bánh.** `WheelModelParameters` gồm tham số OWCM và vị trí bốn hip; `SyntheticRobotModel::exampleParameters()` cấp bộ số ví dụ. `RobotModelData::wheel_center` là tâm trục bánh thật $F$, đã tính độ lệch ngang $b$ từ đầu calf. SE25 dùng endpoint $E$ cho estimation; P10 dùng tiếp xúc đĩa lý tưởng $G$ cho $C^0/C$. Hai wheel frame leg-fixed $W^0$ và wheel-fixed $W$ cung cấp Jacobian góc cùng $\dot J_\omega u$. Mỗi chân có thứ tự khớp hip, thigh, calf, wheel spin; spin dương quanh trục $y$ của bánh ở cả bốn chân. $M,h$ vẫn là dữ liệu synthetic, chưa phải động lực học robot thật.

Từ SE25 Eq. (11), đặt $\xi=+1$ bên phải, $\xi=-1$ bên trái và:

```math
\begin{aligned}
A &= l_2\cos q_2+l_3\cos(q_2+q_3),\\
B &= l_2\sin q_2+l_3\sin(q_2+q_3).
\end{aligned}
```

Với $R_x$ là phép quay hip, SE25 Eq. (11) được tách mà không cộng $b$ hai lần:

```math
\begin{aligned}
F_B &= \mathrm{hip}_B+R_x(q_{\mathrm{hip}})
\begin{bmatrix}B\\l_1+\xi b\\A\end{bmatrix},\\
E_B &= F_B+R_x(q_{\mathrm{hip}})
\begin{bmatrix}0\\0\\-d\end{bmatrix}-r_f e_{z,B}.
\end{aligned}
```

Với $a_y$ là trục bánh và $n$ là terrain normal trong world frame, tiếp xúc đĩa lý tưởng bán kính $r_0$ được tính độc lập với $E$:

```math
\begin{aligned}
\hat r &= \frac{-n+(n^\mathsf{T}a_y)a_y}
{\|-n+(n^\mathsf{T}a_y)a_y\|},\\
p_G &= p_F+r_0\hat r,\qquad p_{C^0}=p_C=p_G,\\
r_W &= p_G-p_F,\\
J_{C,k} &= J_F-[r_W]_\times J_{\omega,k},\\
\dot J_{C,k}u &= \dot J_Fu+(\dot J_{\omega,k}u)\times r_W\\
&\quad+\omega_k\times(\omega_k\times r_W).
\end{aligned}
```

Ở đây $[r_W]_\times v=r_W\times v$; chỉ số $k$ chọn frame $W^0$ hoặc $W$ tương ứng với $C^0$ hoặc $C$. $C^0$ là điểm được giữ cố định trong frame leg-fixed khi lấy đạo hàm; $C$ được giữ cố định trong frame wheel-fixed. Hai contact pose cùng vị trí và cùng trục terrain-aligned tại mỗi lần tính, nhưng $J_{C^0}$ không có cột wheel spin còn $J_C$ có. $J_E$ theo SE25 Eq. (11) không có spin và nhìn chung khác cả hai. Không lưu danh tính điểm vật liệu qua các chu kỳ; mỗi lần tính dùng state và terrain hiện tại. Công thức $J_C,\dot J_Cu$ suy ra từ rigid-body kinematics, không được in nguyên trong paper.

Terrain normal $n$ của P10 vẫn xác định trục tiếp tuyến $c_x=\operatorname{normalize}(a_y\times n)$, $c_z=n$. `makeContactFrame` tạo frame P10 tại $G$ và chỉ cộng bán kính đĩa một lần. `WheelContactKinematics` trả vị trí, vận tốc và $J_E$ riêng với $C^0/C$; nó từ chối `RobotModelData` nếu được tính từ state khác. `confirmed_contact` cần detector đáng tin cậy **và** $|n^{\mathsf T}(G-p_0)|\leq d_{\max}$, với $d_{\max}$ là `maximum_plane_distance_m` (mặc định ví dụ 0.01 m). `TerrainEstimator::estimate(now)` chỉ dùng endpoint $E$ có timestamp mới hơn ngưỡng tuổi mặc định ví dụ 50 ms.

**Kiểm chứng:** FK tâm bánh gồm đúng một độ lệch $b$, Jacobian góc/tịnh tiến và $\dot Ju$ so với finite difference cho bốn chân; test đóng băng điểm vật liệu trong $W^0/W$, cột wheel spin, tách $E/G$ trên terrain nghiêng, plane fit từ bốn endpoint, gate tiếp xúc, terrain quá hạn và input sai.

**Ranh giới cho các giai đoạn sau:** Giai đoạn 5 phải chọn Jacobian lực nhất quán với mô hình SE25 và kiểm thử riêng, không mặc định dùng $J_C$ của WBC. WBC dùng $J_{C^0}$ cho tracking và $J_C$ cho support/rolling của đĩa lý tưởng. P10 Eq. (3)/(9) giả định bánh tròn lý tưởng; trước Giai đoạn 15 phải kiểm chứng sai khác $E-G$ và vế gia tốc lăn khi dùng mô hình đĩa xấp xỉ bánh dày thực tế.

Plane distance của $G$ và contact reliability là gate cho WBC; $E$ vẫn là endpoint estimator và không tự chứng minh là tiếp điểm vật lý trên mọi địa hình nghiêng. Mặt phẳng được truyền trực tiếp vào contact assembly phải được caller ghép đúng timestamp; khi dùng `TerrainEstimator::estimate(now)`, các quan sát cũ bị loại trước khi fit.

**Lưu ý tích hợp:** terrain fit từ $E$ nhưng `confirmed_contact` kiểm tra $G$. Nếu hai mô hình lệch nhiều trên bánh dày hoặc terrain nghiêng, một tiếp xúc thật có thể bị từ chối. Với fixture $d=0.02$ m, $r_f=0.08$ m, $r_0=0.10$ m trên mặt phẳng ngang và hip nghiêng 0.8 rad, khoảng cách giữa $E$ và $G$ theo pháp tuyến xấp xỉ 0.024 m, vượt ngưỡng synthetic 0.01 m. Trước WBC, cần đo $E-G$ trên miền cấu hình dự kiến và chọn ngưỡng/chiến lược contact phù hợp; không coi 0.01 m synthetic là giá trị đã hiệu chuẩn.

**Mốc tích hợp mô phỏng trước Giai đoạn 5:** khi có URDF robot, tạo workspace/adapter ROS2 riêng, chọn simulator và backend động lực, kiểm tra thứ tự 16 khớp và các frame, rồi đối chiếu FK/Jacobian/$M,h$ của `RobotModel` với mô phỏng. Ghi rõ nguồn và timestamp của joint position/velocity/effort, IMU, contact ground truth. Có thể tiếp tục test Giai đoạn 5 bằng dữ liệu synthetic trong lúc chuẩn bị mô phỏng; không coi test synthetic là xác nhận lực thực.

---

### Giai đoạn 5 — Contact force reconstruction và NCDM

**Trạng thái:** core và adapter ROS 2 đã triển khai. Đã đối chiếu lực đứng từng bánh và kiểm tra NCDM trên world phẳng B2W. Chuyển tiếp còn có mẫu sai, và mô hình lực bánh dày dùng world-up trong cấu hình này.

**File**

- `legged_estimation/MomentumObserver.hpp/.cpp`
- `legged_estimation/ContactForceEstimator.hpp/.cpp`
- `legged_estimation/NormalizedContactDetector.hpp/.cpp`

**Test**

- `src/legged_estimation/test/test_stage5.cpp`
- `src/legged_gazebo/test/check_stage5_b2w.py`
- `src/legged_gazebo/test/check_stage5_known_wrench.py`

**Công việc**

- `MomentumObserver` định nghĩa interface. `GeneralizedMomentumObserver` tích phân phần động lực đã biết theo từng khoảng lấy mẫu và lọc residual momentum. Test tái dựng lực dùng external generalized torque synthetic $\hat\tau_d\in\mathbb R^{22}$. `RawSensors.tau_motor_est` là mômen động cơ, không phải $\hat\tau_d$. Observer dùng dữ liệu mô phỏng chỉ được xem là đã kiểm chứng khi có model động lực, mômen phản hồi và ground truth độc lập.
- Đọc SE25 Eq. (16) theo kích thước đã in: $S_{act}\in\mathbb R^{16\times22}$, $J_{c_i}\in\mathbb R^{3\times22}$, $A_i=S_{act}J_{c_i}^{\mathsf T}\in\mathbb R^{16\times3}$, $b_i=S_{act}\hat\tau_d\in\mathbb R^{16}$, $\hat f_i=A_i^{\dagger}b_i\in\mathbb R^3$. Ký hiệu $^{-1}$ trong paper không phải nghịch đảo thường hợp lệ; giả nghịch đảo là cách diễn giải nhất quán kích thước, không thể khẳng định ý tác giả.
- `S_actuated=[0_{16\times6}\ I_{16}]` trong thứ tự $u=[v_{WB},\omega_B,\dot q_{joint}]$ hiện tại; lấy từ `RobotModelData.S_actuated` và kiểm tra mapping tên/thứ tự khớp từ URDF. Với $J_E$ của OWCM, chỉ ba hàng hip/thigh/calf của chân $i$ cung cấp thông tin; wheel-spin và các chân khác có hàng zero. Giải hệ trên ba hàng này là phép rút gọn tương đương khi mô hình và hạng phù hợp. Không tự ý dùng $J_C$ của P10 thay $J_E$.
- Kiểm tra rank/conditioning của các hàng có thông tin; residual của riêng chân $i$ cũng chỉ tính trên các hàng đó. Residual của toàn bộ 16 hàng có thể chứa mômen ngoại lực các chân khác và không được dùng để bác bỏ $\hat f_i$. Kết quả trả force, rank/reliability và residual đúng phạm vi.
- NCDM tính $\mu_i=\sqrt{\hat f_x^2+\hat f_y^2}/|\hat f_z|$ trong world frame rồi tính contact probability theo SE25 Eq. (18). Lực pháp tuyến gần zero hoặc sai dấu phải được xử lý như measurement không đáng tin; threshold hysteresis là parameter.
- Trong mô phỏng, dùng joint/IMU/effort feedback làm input; force/contact ground truth chỉ dùng để đánh giá sai số, không cấp vào NCDM. URDF cần inertia và collision phù hợp, còn friction/contact và actuator model cần được cấu hình trong simulator. So sánh $E$ của OWCM với tiếp điểm vật lý và $G$ của P10 trên miền chuyển động dự kiến.

**Test bắt buộc**

- normal force đủ lớn;
- normal force gần zero;
- tangential force lớn;
- rank-deficient system;
- contact và non-contact;
- hysteresis không chatter;
- lực tái dựng trên bốn chân đồng thời, không bác bỏ chân $i$ vì residual của chân khác;
- permutation sai thứ tự khớp/selector bị phát hiện; Jacobian $E$ và moment vector dùng cùng timestamp;
- trong mô phỏng: so sánh lực/contact ước lượng với ground truth độc lập ở các pha stance, swing và chuyển tiếp.

Khi `|fz|` gần zero, measurement phải invalid hoặc contact probability thấp; không được để trường hợp zero force tạo contact probability cao.

**Kết quả Gazebo phẳng**

- Lấy effort tức thời ở 100 Hz gây sai lệch lớn. Mô hình lốp riêng khi vẫn dùng effort tức thời cho sai số trung vị khoảng 120 N, so với khoảng 117 N của mô hình ban đầu.
- Tích phân mômen PD đã giới hạn ở từng bước vật lý rồi dùng effort trung bình theo khoảng đưa sai số về 2.45 N khi đứng ổn định và 4.21 N trong các mẫu còn chạm nền thuộc lượt thả robot. Các giá trị là trung vị sai số tuyệt đối của thành phần đứng. Stance ổn định khớp 1.180/1.188 mẫu. NCDM loại đúng 64/80 mẫu trên không khỏi support.
- Bài thử lực độc lập áp 120 N và mômen tương ứng lên bánh FR khi robot ở trên không. FR trả 121.91 N, các bánh còn lại dưới 0.25 N theo trị tuyệt đối của trung vị lực đứng.
- Bài thử gập riêng FR có 17 mẫu Gazebo xác nhận FR mất tiếp xúc cùng lúc ba bánh kia còn chạm nền. NCDM nhận đúng toàn bộ cấu hình support ở 13 mẫu. Bài thử xác nhận khoảng chuyển tiếp ngắn vì tư thế không ổn định khi giữ FR ở vị trí gập.

**Cấu hình B2W**

Plugin simulator xuất `/b2w/observer_joint_states` với cùng vị trí và vận tốc tại cuối khoảng lấy mẫu, còn `effort` chứa mômen trung bình của khoảng vừa qua. `/joint_states` tiếp tục xuất effort tức thời. Observer tích phân phần mômen trung bình theo đúng khoảng này và khởi tạo lại nếu thời gian vượt 15 ms. B2W dùng gain 55 s⁻¹ và gate tải đứng 35 N.

Lực B2W dùng điểm trên dải lốp và Jacobian điểm vật liệu, giải bốn hàng mômen hip/thigh/calf/wheel cho mỗi bánh. Bán kính và offset dọc trục lấy từ mesh collision. Offset là trung điểm của dải vertex có bán kính cách cực đại dưới 2 mm sau khi áp transform Collada. `use_b2w_tread_forces: false` chọn lại mô hình $J_E$ theo SE25. Cấu hình world-up hiện dành cho mặt phẳng ngang. Nhánh NCDM nhận base odometry Gazebo, nên các bài thử này đánh giá estimator lực với base state đã biết.

### Chạy kiểm tra B2W

Topic `/b2w/wheel_contact_estimates` xuất lực world, độ tin cậy, trạng thái sau hysteresis và cờ hợp lệ. Nhánh này dùng joint effort PD, joint/IMU và base odometry Gazebo. Nhãn bumper dành cho đối chiếu. Cấu hình B2W tích hợp lấy support cho terrain từ NCDM nếu cờ contact hợp lệ và bánh ở stance sau hysteresis. Cờ `terrain_support` trên `/wheel_kinematics` cho biết bánh nào đủ điều kiện vào phép fit tại timestamp đó. Fit chỉ dùng điểm của snapshot hiện tại, cần ít nhất ba bánh và giới hạn nghiêng xấp xỉ 5° ở cấu hình nền phẳng. Nếu không fit được, `terrain_is_estimated` là false và adapter dùng mặt phẳng mặc định nếu cấu hình cho phép. Nếu joint input ngừng trên 100 ms, adapter phát kết quả invalid và xóa trạng thái cũ. Khi reset simulation, plugin phục hồi tư thế đứng ban đầu và xóa effort tích lũy.

Ở hai terminal, source `source_env.sh` trong `wheel_legged_ws` và đặt cùng một `ROS_DOMAIN_ID` dành riêng cho bài thử. Trong terminal thứ nhất chạy:

```bash
ros2 launch legged_gazebo b2w_pipeline.launch.py gui:=false
```

Sau khi robot đã spawn, chạy ở terminal thứ hai:

```bash
/usr/bin/python3 src/legged_gazebo/test/check_stage5_b2w.py
# Dùng phiên Gazebo mới cho mỗi kịch bản bên dưới.
/usr/bin/python3 src/legged_gazebo/test/check_stage5_known_wrench.py
/usr/bin/python3 src/legged_gazebo/test/check_stage5_b2w.py --single-leg
```

Script dành cho world mặc định có bước ODE 1 ms. Nó nâng robot 0.25 m qua service mô phỏng, rồi để rơi tự do để đo mất tiếp xúc và chạm lại. Lực tham chiếu được quy về trung bình cửa sổ bumper, sau đó đổi từ frame link sang world bằng pose bánh mới nhất. `/link_states` không có timestamp nên sai số lực ở chuyển tiếp chỉ mang tính chẩn đoán. Trong pha swing, mẫu có lực hợp lệ nhưng bị gate tải thấp được tính là đã loại khỏi support, đồng thời được báo riêng.

### Kiểm tra tích hợp Giai đoạn 1–5

Dùng một phiên Gazebo mới cho mỗi kịch bản. Sau khi chạy pipeline như trên, chạy từng lệnh từ `wheel_legged_ws`:

```bash
/usr/bin/python3 src/legged_gazebo/test/check_stages_1_to_5.py stand_roll
/usr/bin/python3 src/legged_gazebo/test/check_stages_1_to_5.py single_leg
/usr/bin/python3 src/legged_gazebo/test/check_stages_1_to_5.py recovery
```

Adapter B2W đệm joint/effort, IMU và odom rồi nội suy trạng thái base về timestamp joint. Chỉ nội suy giữa hai mẫu trong cửa sổ tối đa 20 ms. Timer xử lý 200 Hz để phục vụ các mẫu joint khoảng 100 Hz. Hàng đợi không đổi đơn vị effort trung bình theo khoảng vật lý.

NCDM phân biệt lực chưa xác định (`contact_valid=false`) với mẫu lực hợp lệ báo hết tải. Bánh chưa xác định không đi vào phép fit terrain. Khi thiếu hỗ trợ, mặt phẳng đã fit gần nhất có thể giữ tối đa 60 ms và được đánh dấu bằng `terrain_is_retained` cùng `terrain_age_s`. Một mẫu giữ lại có `terrain_is_estimated=false`. Timeout và reset hủy mặt phẳng giữ lại.

Kết quả trước khi đồng bộ và tinh chỉnh tham số trên Gazebo Classic nền phẳng:

- Đứng và lăn 0,169 m. Góc nghiêng terrain lớn nhất lần lượt khoảng 0,038° và 0,088°. NCDM khớp contact Gazebo 768/776 mẫu bánh khi đứng và 1.128/1.160 mẫu khi lăn.
- Gập riêng FR. Trong 32 snapshot Gazebo ghi nhận FR ở trên không và cả ba bánh còn lại chạm nền, terrain loại FR ở 30 snapshot. Đủ ba bánh đúng để fit ở 17 snapshot. Độ trễ ghi được cho các chuyển tiếp ổn định là 0 và 20 ms lúc rời nền, 0 ms lúc chạm lại, với độ phân giải khoảng 10 ms. Góc nghiêng lớn nhất của các mặt phẳng được chấp nhận trong lượt này khoảng 2,94°.
- Pause và reset. Kết quả cũ chuyển invalid khi quá hạn, observer warm up từ dữ liệu mới. Terrain fit lại 91 lần trong khoảng 1 s sau resume và 270 lần trong 282 snapshot của mốc thời gian mới sau reset.
- Cả 43 test toán học và hồi quy của `legged_estimation` và `legged_interface` đạt. Bài thử chuyển tiếp vẫn có snapshot thiếu support hợp lệ. Consumer cần kiểm tra `terrain_is_estimated` trước khi dùng mặt phẳng fit. Phạm vi tích hợp này là nền phẳng với base odometry Gazebo.

### Hiệu chỉnh B2W trên nền phẳng

Đã so sánh tám cấu hình gain observer và ngưỡng tải NCDM. Sai số lực là trung vị sai số tuyệt đối của thành phần đứng khi cả bốn bánh báo chạm trong lượt thử FR. Cột bánh chịu tải chỉ đếm ba bánh còn lại trong pha FR swing với lực tham chiếu Gazebo từ 35 N trở lên. Các sự kiện được ghép gần nhất, với độ phân giải khoảng 10 ms.

| Gain (s⁻¹) | Tải vào/ra stance (N) | Sai số lực (N) | FR đúng khi swing | Bánh chịu tải được giữ | Fit đủ ba bánh | Trễ rời nền lớn nhất ghi được (ms) |
|---:|---:|---:|---:|---:|---:|---:|
| 40 | 35/35 | 3.28 | 66/70 | 77/77 | 18/31 | 40 |
| 55 | 35/35 | 2.52 | 72/73 | 77/77 | 19/30 | 10 |
| 75 | 35/35 | 3.24 | 73/73 | 80/80 | 19/31 | 0 |
| 95 | 35/35 | 3.07 | 72/72 | 85/85 | 17/34 | 0 |
| 55 | 30/25 | 2.54 | 68/70 | 77/78 | 18/31 | 20 |
| 75 | 30/25 | 3.93 | 70/71 | 83/84 | 18/34 | 10 |
| 75 | 40/35 | 3.54 | 68/69 | 72/73 | 15/29 | 10 |
| 95 | 30/25 | 3.66 | 71/72 | 80/81 | 19/31 | 10 |

Chọn **75 s⁻¹, 35/35 N** cho cấu hình nền phẳng. 55 s⁻¹ có sai số lực thấp hơn trong lượt sweep. 75 s⁻¹ cho phản hồi rời nền nhanh hơn ở lượt đó, giữ được số snapshot fit đủ ba bánh tương đương và đạt mọi mẫu swing FR. Hai ngưỡng xác suất NCDM giữ 0.45/0.35. Dùng đối số `config:=/đường/dẫn/tham_số.yaml` của `b2w_pipeline.launch.py` để lặp lại các cấu hình.


Kết quả xác minh với bộ tham số đã chọn:

- Đứng ổn định: sai số lực đứng trung vị 2.62 N, toàn bộ 1.184/1.184 mẫu bánh khớp contact Gazebo. Test áp 120 N vào riêng FR trả 121.59 N; trị tuyệt đối trung vị ở ba bánh còn lại dưới 0.05 N.
- Đứng/lăn: 796/796 và 1.180/1.180 mẫu bánh khớp contact Gazebo; độ nghiêng lớn nhất khi lăn 0.083°. Robot lăn 0.171 m.
- Gập riêng FR: giữ đúng 82/83 mẫu bánh khác có lực đứng tham chiếu từ 35 N trở lên. NCDM nhận đúng 71/73 mẫu FR trên không, và terrain loại FR ở 32/33 snapshot có ba bánh kia vẫn báo chạm. Chỉ 17/33 snapshot có đủ ba bánh được xác nhận để fit mới. Trong 15 mẫu bánh chạm nhưng bị loại, 14 mẫu có lực tham chiếu dưới 35 N. Terrain dùng lại mặt phẳng tối đa 50 ms trong lượt đo này, trong giới hạn cấu hình 60 ms.
- Pause/reset: hai lượt xác minh đều xóa dữ liệu chờ và mặt phẳng giữ lại, warm up observer từ mẫu mới. Sau resume có 96 và 97 lần fit terrain mới; sau reset có 291/297 và 287/295 snapshot fit được.
- 44/44 test toán học và hồi quy đạt. Kết quả hiệu chỉnh áp dụng cho B2W Gazebo nền phẳng; chưa có dữ liệu đủ để hiệu chỉnh ngưỡng xác suất theo dốc hoặc trượt mạnh.

---

### Giai đoạn 6 — Probabilistic Slip Model

**Trạng thái:** lõi PSM và adapter ROS 2 B2W đã triển khai. Adapter xuất raw và corrected riêng để kiểm chứng trước khi dùng làm quan sát cho KF.

**File**

- `estimation/ProbabilisticSlipModel.hpp/.cpp`

**Test**

- `src/legged_estimation/test/test_psm.cpp`
- `src/legged_gazebo/test/check_stage6_b2w.py`
- `src/legged_gazebo/test/check_stages_1_to_5.py --with-psm`

**Công việc**

- Tách raw estimate, corrected estimate và reliability.
- Phân biệt variance với standard deviation.
- Guard mọi denominator có thể gần zero.

**Test bắt buộc**

- chạy thẳng;
- quay vi sai;
- đứng yên;
- `omega_est` gần zero;
- invalid virtual track width;
- một hoặc nhiều bánh mất contact;
- sign convention;
- `epsilon` gần 1;
- không tạo NaN/Inf.

Nếu thay phép chia cố định hai bánh mỗi phía bằng contact-count normalization, phải đánh dấu đó là integration extension chứ không phải công thức nguyên bản của paper.

**Giao diện B2W**

- `/b2w/wheel_slip_observation` xuất quan sát trong `base_link` tại timestamp joint/effort. Tọa độ ngang lấy từ điểm E của OWCM và support lấy từ NCDM của cùng snapshot, theo FR, FL, RR, RL.
- `/b2w/psm_reference` nhận `geometry_msgs/msg/TwistStamped` có `header.frame_id=base_link`. PSM dùng thành phần `twist.angular.z` và chọn mẫu mới nhất tại hoặc trước timestamp joint. Mẫu quá 100 ms, reset và timeout không làm phát hiệu chỉnh từ lệnh cũ. Lệnh yaw gần zero hoặc ngược dấu yaw thô vô hiệu hóa hiệu chỉnh.
- Với quy ước x tiến, y trái, z lên, adapter giải từ `v_i = v_x - yaw_rate*y_i`; bên phải nhanh hơn cho yaw dương. Hai bên cần ít nhất một bánh support. Trường `fixed_pair_yaw_rad_s` dùng phép chia cố định của SE25 để đối chiếu với trung bình theo số bánh đang support.
- Tham số thử của SE25 dùng variance 0.2. `raw_valid` và `corrected_valid` biểu diễn khả năng tính quan sát. Khi một cờ false, các trường số mặc định không phải dữ liệu quan sát. Gazebo odom làm tham chiếu đánh giá PSM. Nhánh NCDM vẫn hoạt động với base state Gazebo như Giai đoạn 5.

**Chạy lại kiểm tra**

Trong hai terminal, source `source_env.sh` và dùng cùng ROS domain dành riêng cho thử nghiệm. Khởi chạy một phiên mới cho mỗi kịch bản.

```bash
ros2 launch legged_gazebo b2w_pipeline.launch.py gui:=false
# Terminal thứ hai, từ wheel_legged_ws.
/usr/bin/python3 src/legged_gazebo/test/check_stage6_b2w.py
/usr/bin/python3 src/legged_gazebo/test/check_stages_1_to_5.py single_leg --with-psm
/usr/bin/python3 src/legged_gazebo/test/check_stages_1_to_5.py stand_roll --with-psm
/usr/bin/python3 src/legged_gazebo/test/check_stages_1_to_5.py recovery --with-psm
```

Bài thử ma sát thấp có fixture riêng:

```bash
ros2 launch legged_gazebo b2w_pipeline.launch.py gui:=false \
  world:="$PWD/src/legged_gazebo/test/b2w_low_friction.world"
# Terminal thứ hai.
/usr/bin/python3 src/legged_gazebo/test/check_stage6_b2w.py --low-friction
```

**Kết quả PSM trong Gazebo**

77/77 test tự động đạt, gồm 9 test PSM. Trên Gazebo, ép lệnh yaw về 0 trong pha chạy thẳng giữ quan sát raw và bỏ qua hiệu chỉnh. PSM cũng bỏ hiệu chỉnh khi lệnh yaw hết hạn. Các lượt quay bên dưới so sánh sai số tuyệt đối trung bình trên cùng một tập mẫu có cả hai quan sát.

| Nền / chuyển động | Mẫu ghép raw-corrected | MAE tiến raw → corrected (m/s) | MAE yaw raw → corrected (rad/s) |
|---|---:|---:|---:|
| Mặc định, quay trái | 162 | 0.014 → 0.248 | 0.152 → 0.378 |
| Mặc định, lùi và quay phải | 164 | 0.012 → 0.130 | 0.169 → 0.399 |
| Ma sát thấp, quay trái | 165 | 0.037 → 0.049 | 0.405 → 0.441 |
| Ma sát thấp, lùi và quay phải | 166 | 0.078 → 0.090 | 0.508 → 0.551 |

Giữ raw làm quan sát đối chiếu chính. Hệ số SE25 làm sai số tăng trong bốn lượt quay này, nhất là khi encoder đã báo yaw cao hơn chuyển động thực. `raw_valid=true` xác nhận đủ dữ liệu và hình học để tính; yaw encoder vẫn sai đáng kể khi bánh trượt. Khi tích hợp KF, cần chọn mức tin cậy phù hợp với dữ liệu thay vì dùng raw yaw để thay gyro.

Đứng và lăn chậm có 490 snapshot PSM/NCDM/terrain khớp timestamp và support. Khi gập FR có 420 snapshot khớp, gồm 49 snapshot thiếu support một bên được báo raw/corrected invalid. Trên 69 mẫu có support một phần và hai mô hình đều hợp lệ, MAE yaw là 0.150 rad/s với trung bình các bánh đang support và 0.128 rad/s với phép chia cố định. Đây là một quỹ đạo gập chân cụ thể. Giữ cả hai kết quả để đánh giá tiếp theo kịch bản thay vì xem một chính sách gộp bánh tốt hơn trong mọi trường hợp.

Bài pause/reset xác nhận PSM chuyển invalid khi mất input, tự phục hồi cùng NCDM và terrain, và bỏ lệnh yaw cũ. Hồi quy Giai đoạn 5 đạt 1.180/1.180 mẫu stance, sai số tuyệt đối trung vị lực đứng 3.16 N. Tải độc lập 120 N vào FR cho ước lượng 121.50 N, cả ba bánh còn lại dưới 0.05 N theo trị tuyệt đối của trung vị.


### Độ tin cậy và hiệu suất PSM trước Giai đoạn 7

`forward_weight` là trọng số kinh nghiệm trong [0,1] cho quan sát `raw_forward_m_s`. Công thức chia tỷ lệ bánh support cho 1 cộng tổng bình phương của hai sai lệch đã chuẩn hóa: chênh yaw bánh–gyro và sai lệch tốc độ lớn nhất giữa bánh support với mô hình lăn phẳng vừa fit. Trọng số bằng 0 nếu raw hoặc gyro không hợp lệ. Giá trị này giữ nguyên vận tốc raw và chưa hiệu chuẩn thành xác suất hay covariance KF.

Dùng hai lượt tăng tốc/phanh để thử 30 tổ hợp thang sai lệch, yêu cầu ≥90% mẫu chạy thẳng nền bám có trọng số ≥0.5 và trọng số trung bình theo kịch bản ≥0.55. Lưu thang yaw **0.12 rad/s** và tốc độ **0.10 m/s**. Tách các lượt xác minh với biên độ lệnh khác trên nền mặc định, nền ma sát thấp và nền gồm hai vùng ma sát. Bài thử dùng ground truth để chấm sai số, còn trọng số runtime dùng gyro/encoder và support NCDM.

Ở bài thăm dò trượt đối xứng khi chạy thẳng nền trơn, so sánh thêm biến thiên tốc độ bánh với tích phân gia tốc IMU trong cửa sổ 100 ms. Trên lượt đánh giá offline, với thang sai lệch 0.05 m/s, sai số tuyệt đối có trọng số giảm từ 0.092 xuống 0.087 m/s nhưng tỷ lệ mẫu có trọng số ≥0.5 giảm từ 92% xuống 68%. Giữ phép so sánh này làm chẩn đoán trong script. Trượt thẳng ổn định vẫn chưa quan sát được đầy đủ từ gyro và tính nhất quán giữa bánh.

Kiểm tra thêm trường hợp gập FR khi đứng, lăn, quay. MAE yaw của trung bình bánh đang support so với phép chia cố định lần lượt là 0.083/0.073, 0.098/0.054 và 0.266/0.161 rad/s trên 71, 72 và 68 mẫu ghép được. Phép chia cố định tốt hơn ở các lượt gập này, nhưng có thể sinh yaw giả khi mất một bánh phía trái hoặc phải. Giữ hai giá trị để đối chiếu và dùng gyro cho yaw.

Để chạy lại benchmark, dùng `check_stage6_b2w.py --transients --holdout --trace /tmp/psm_trace.json`. Với world thay đổi độ bám, launch bằng `world:="$PWD/src/legged_gazebo/test/b2w_split_friction.world"` và thêm `--low-friction` khi chạy script. Hai bài gập khi lăn/quay dùng `check_stages_1_to_5.py single_leg_roll --with-psm` và `single_leg_turn --with-psm`.

Kết quả lượt xác minh cấu hình đã lưu. MAE có trọng số là trung bình sai số của các quan sát raw theo trọng số, chưa đo cải thiện của KF.

| Bài thử | MAE raw → MAE có trọng số (m/s) | Tỷ lệ mẫu có trọng số ≥0.5 |
|---|---:|---:|
| Nền mặc định, chạy thẳng | 0.025 → 0.021 | 91% |
| Nền mặc định, quay trái | 0.027 → 0.017 | 48% |
| Nền trơn, lùi và quay phải | 0.064 → 0.033 | 49% |
| Nền trơn, chạy thẳng | 0.092 → 0.092 | 93% |

Mỗi lượt xác minh mặc định và nền trơn ghép được toàn bộ mẫu joint quan sát trong các đoạn đo, lần lượt **815/815** và **813/813**. Chi phí xây observation PSM p95 tối đa khoảng **5.6 µs**, callback core đến PSM p95 tối đa khoảng **3.7 ms**, và chênh thời điểm nhận cùng timestamp từ joint đến PSM tại subscriber cục bộ p95 tối đa khoảng **18.5 ms**. Giá trị cuối bao gồm chờ đồng bộ và ROS. Node core dùng khoảng **28–29% của một lõi** trong các lượt benchmark có đo CPU. Tắt phép chia cố định giảm median thời gian riêng của PSM khoảng 0.04–0.54 µs tùy pha, chưa cho thấy cải thiện p95 nhất quán. Giữ đối chứng bật, cho phép chỉnh qua `psm.compare_fixed_pair`.

78/78 test tự động đạt. Bài tích hợp pause/reset tiếp tục xóa đầu ra cũ và phục hồi PSM, NCDM và terrain.

---

### Giai đoạn 7 — Kalman filter và model 24 trạng thái

**Lịch triển khai:** sau khi có bài chạy WBC ổn định với ground truth. Dùng log của các bài đó để đối chiếu KF. PSM cung cấp quan sát vận tốc tiến thô và `forward_weight` như tín hiệu độ tin cậy. Covariance KF cần được xác nhận riêng trên dữ liệu. Giữ gyro làm nguồn vận tốc góc.

**File**

- `estimation/KalmanModel.hpp`
- `estimation/StateKalmanFilter.hpp/.cpp`
- `estimation/IMUProcessor.hpp/.cpp`

**Test**

- `tests/test_kf_dimensions.cpp`
- `tests/test_kf_prediction.cpp`
- `tests/test_kf_correction.cpp`

**Công việc**

- `StateKalmanFilter` chỉ chứa thuật toán KF tổng quát.
- `KalmanModel` chứa `A`, `B`, `C`, `Q`, `R` có thể cấu hình.
- Ban đầu sử dụng ma trận example deterministic.
- Dùng Joseph covariance update.

**Test bắt buộc**

- state dimension 24;
- observation dimension 31;
- Kalman gain dimension `24 x 31`;
- prediction có kết quả biết trước;
- correction có kết quả biết trước;
- covariance symmetric và PSD;
- singular innovation covariance;
- dimension input sai;
- static IMU và gravity convention.

Không tuyên bố các ma trận tự xây dựng là ma trận chính xác của SE25.

---

### Giai đoạn 8 — StateAdapter và estimator pipeline

**Lịch triển khai:** ban đầu chạy estimator song song với WBC đang dùng ground truth. Xuất cùng quy ước frame, thứ tự khớp và timestamp để so sánh đầu vào WBC từ hai nguồn. Chuyển nguồn theo từng nhóm sau khi đạt các tiêu chí ở mục 9.

**File**

- `estimation/StateAdapter.hpp/.cpp`
- `runtime/EstimatorPipeline.hpp/.cpp`

**Test**

- `tests/test_state_adapter.cpp`
- `tests/test_estimator_pipeline.cpp`

**Mục tiêu**

```text
KF translation
+ IMU orientation/angular velocity
+ joint state
+ NCDM contact
-> StateSnapshot
```

Đầu ra canonical:

```math
q=\begin{bmatrix}p_{WB}\\q_{WB}\\q_{\mathrm{joint}}\end{bmatrix},\qquad
u=\begin{bmatrix}v_{WB}\\\omega_B\\\dot q_{\mathrm{joint}}\end{bmatrix}.
```

Kiểm tra timestamp, frame và dimension trước khi publish snapshot.

---

### Giai đoạn 9 — Gait và contact reconciliation

Đã nối lịch chống một bánh swing và hai bánh swing với xác nhận touchdown riêng từng bánh. Các lịch đổi tiếp xúc chồng lấn và gait có pha bay có kiểm tra mô hình lực.

**File**

- `gait/GaitPattern.hpp`
- `gait/GaitScheduler.hpp/.cpp`
- `gait/ContactEvents.hpp`
- `gait/ContactReconciler.hpp/.cpp`

**Test**

- `tests/test_gait_scheduler.cpp`
- `tests/test_contact_reconciler.cpp`

**Test bắt buộc**

- driving với mọi chân contact;
- CONTACT–AIR–AIR–CONTACT;
- periodic schedule;
- early touchdown;
- late touchdown;
- planned contact và estimated contact là hai dữ liệu riêng biệt.

---

### Giai đoạn 10 — Spline toán học

Đã triển khai quintic swing C2 và spline lăn theo hướng bánh cố định. Tích phân khi yaw khác 0 vẫn thuộc phần phát triển tiếp theo.

**File**

- `wheel_planner/SplineSegment.hpp`
- `wheel_planner/AirSplineBasis.hpp/.cpp`
- `wheel_planner/ContactSplineBasis.hpp/.cpp`
- `wheel_planner/WheelTrajectory.hpp`
- `base_planner/BaseSplineBasis.hpp/.cpp`

**Test**

- `tests/test_air_spline.cpp`
- `tests/test_contact_spline.cpp`

**AIR spline**

- quintic position;
- analytic velocity;
- analytic acceleration;
- C2 AIR–AIR continuity.

**CONTACT spline**

- chỉ rolling-direction velocity khác zero trong local wheel frame;
- lateral và vertical velocity bằng zero;
- special case $\omega_{\mathrm{ref}}=0$;
- nonzero yaw được kiểm tra với numerical integration.

---

### Giai đoạn 11 — Optimization contracts

Đã triển khai contract QP, adapter qpOASES và solver phân cấp. Base TO Paper 8 dùng cùng contract QP cho từng bước tuyến tính hóa ZMP trong SQP.

**File**

- `legged_interface/include/legged_interface/optimization/QPProblem.hpp`
- `legged_wbc/include/legged_wbc/QPSolver.hpp`
- `legged_interface/src/trajectory/Paper8BaseTrajectory.cpp`
- `legged_wbc/include/legged_wbc/HierarchicalQPSolver.hpp`
- `legged_wbc/src/QPSolver.cpp`
- `legged_wbc/src/HierarchicalQP.cpp`

**Test**

- `legged_wbc/test/test_optimization_wbc.cpp`

**QP contract đề xuất**

```cpp
struct QPProblem {
    Matrix Q;
    Vector c;
    Matrix Aeq;
    Vector beq;
    Matrix Aineq;
    Vector bineq;
};
```

Các test dùng bài toán nhỏ có nghiệm biết trước để kiểm chứng adapter qpOASES. WBC nhận solver qua giao diện `QPSolver`.

**Test bắt buộc**

- dimension validation;
- Hessian symmetry;
- least-squares sang QP;
- equality residual;
- inequality residual;
- infeasible status;
- solver không được báo thành công giả.

---

### Giai đoạn 12 — Single-wheel TO và four-wheel planner

Đã giải bốn QP từ trạng thái B2W thật trong mô phỏng. Nhánh Paper 8 giải các đoạn lăn và swing trong một chân trời chung và dùng mặt phẳng fit từ các điểm tiếp xúc Gazebo để chọn touchdown.

Paper 8 fit mặt phẳng cục bộ từ các điểm tiếp xúc gần nhất. Hai gait Paper 8 của B2W dùng vị trí tiếp xúc từ Gazebo để fit mặt phẳng và chọn touchdown theo hai tọa độ trên mặt phẳng. OWCM/NCDM là nguồn dữ liệu khi chuyển sang nhánh estimator.

**Mở rộng về sau:** nếu cần thấy bậc, hố hoặc vùng đặt bánh trước khi tiếp xúc, thêm nhánh point cloud → bản đồ độ cao → chọn vùng touchdown.

**File**

- `legged_interface/src/trajectory/Paper8WheelTrajectory.cpp`
- `legged_interface/src/trajectory/Paper8Locomotion.cpp`

**Test**

- `legged_wbc/test/test_paper8_trajectory.cpp`

**Thứ tự triển khai**

1. Segment layout và variable offsets.
2. Acceleration cost.
3. Previous-solution cost.
4. Contact reference velocity cost.
5. Default position cost.
6. Foothold target.
7. Swing-height target.
8. Initial constraints.
9. Junction constraints.
10. Kinematic cuboid.
11. Hessian regularization.
12. Solve và kiểm tra residual.

Chỉ mở rộng thành bốn wheel planner độc lập sau khi single-wheel QP pass đầy đủ.

---

### Giai đoạn 13 — Support polygon và ZMP

Đã triển khai convex hull cho ba hoặc bốn bánh chống, đoạn đỡ cho hai bánh chống và centroidal MPC khi đổi cặp trực tiếp.

**File**

- `base_planner/SupportPolygon.hpp/.cpp`
- `base_planner/ZMPModel.hpp/.cpp`

**Test**

- `tests/test_support_polygon.cpp`
- `tests/test_zmp.cpp`

**Test bắt buộc**

- convex hull;
- vertex order;
- halfspace sign;
- known inside/outside point;
- inclined terrain;
- `n^T f_gi` gần zero;
- một contact;
- hai contact;
- collinear contacts;
- full-flight/no contact.

Trường hợp suy biến phải trả status rõ ràng, không tự tạo support polygon giả.

---

### Giai đoạn 14 — Base TO và SQP

Hai gait Paper 8 dùng SQP cho sáu tọa độ thân trên các pha có tiếp xúc. Base TO tối ưu các vị trí nút và giữ đạo hàm nối theo quỹ đạo danh định. Các gait cũ dùng Base TO riêng.

**File**

- `legged_interface/include/legged_interface/trajectory/Paper8BaseTrajectory.hpp`
- `legged_interface/src/trajectory/Paper8BaseTrajectory.cpp`

**Test**

- `legged_wbc/test/test_paper8_trajectory.cpp`

**Công việc ban đầu**

- dùng synthetic support polygon;
- quintic COM/base trajectory;
- initial state;
- junction continuity;
- smoothness;
- reference tracking;
- sampled ZMP inequalities;
- warm start;
- SQP iteration status.

Giai đoạn này ưu tiên tính đúng đắn; chưa đặt yêu cầu real-time.

---

### Giai đoạn 15 — WBC task primitives

**Trạng thái:** đã triển khai ràng buộc bắt buộc theo P10: động lực học floating base, torque, ma sát và lăn.

**File và test**

- `legged_wbc/include/legged_wbc/WholeBodyController.hpp`
- `legged_wbc/src/WholeBodyController.cpp`
- `legged_wbc/test/test_optimization_wbc.cpp`

Sử dụng `SyntheticRobotModel` để kiểm tra:

- floating-base dynamics residual;
- torque inequalities;
- friction pyramid;
- rolling acceleration constraint;
- contact dimension thay đổi.

---

### Giai đoạn 16 — HQP, tracking tasks và torque

**Mốc WBC đầu tiên trên B2W:** kiểm tra thứ tự ưu tiên HQP, rồi chạy WBC trong Gazebo bằng pose và twist base ground truth, trạng thái 16 khớp, lịch tiếp xúc và reference đặt trước. Các bài thử lần lượt là đứng giữ tư thế, dịch COM nhẹ và lăn chậm. Ghi residual động lực học và rolling, mức sử dụng torque và ma sát, cùng sai số tracking.

**Code và test**

- `legged_wbc/src/HierarchicalQP.cpp` triển khai cascade theo không gian null của các task ưu tiên cao đã đạt. Tham khảo cấu trúc `HoQp` trong `~/nnk_ws/quad_ros2_ws` và ETH16. Các giới hạn vật lý P10 được giữ ở dạng ràng buộc bắt buộc trong toàn bộ cascade.
- `legged_wbc/src/WholeBodyController.cpp` lắp các task tracking COM/thân, bánh swing, tracking dọc hướng lăn của bánh support và chi phí lực tiếp xúc. Bài thử B2W thêm task posture có trọng số nhỏ ở cấp tracking.
- `legged_controllers/src/B2WGroundTruthWbc.cpp` nối WBC với Gazebo P3D và trạng thái khớp. Kịch bản đầu dùng mặt phẳng ngang đã biết, bốn bánh theo lịch support đặt trước và tham số lốp B2W đã đo. Contact Gazebo chỉ xác nhận điều kiện vào/ra của chế độ thử và tiếp tục xuất riêng với lịch support.
- `legged_wbc/test/test_optimization_wbc.cpp` kiểm tra HQP, Eq. (3) của P10 trên bánh quay, residual động lực và số chiều đổi khi contact set thay đổi.
- `legged_gazebo/test/check_b2w_wbc.py` kiểm tra WBC đã áp torque lên Gazebo khi đứng, dịch COM, lăn và dừng, sau đó kiểm tra watchdog.

Không thay strict priority bằng một weighted sum duy nhất. Test phải chứng minh task priority thấp không phá residual tối ưu của priority cao.

Torque được kiểm tra theo:

```math
\tau=M_j\dot u+h_j-J_{S,j}^{\mathsf T}\lambda.
```

**Hợp đồng output mở rộng:** WBC P10 vẫn tối ưu $\xi=(\dot u^{\mathsf T},\lambda^{\mathsf T})^{\mathsf T}$ (P10 Section IV), sau solve xuất `udot_cmd`, `lambda_cmd`, `udot_joint_cmd` và `tau_wbc_cmd` theo P10 Eq. (13), với $\dot u_{\mathrm{joint,cmd}}=S\dot u_{\mathrm{cmd}}$. `udot_joint_cmd` chỉ là phần gia tốc joint của nghiệm WBC, không phải đạo hàm bậc hai của một joint trajectory đã được thiết lập. `tau_wbc_cmd` là desired actuator torque của WBC; không mặc định đặt tên `tau_ff`.

Bài ETH16 dùng $x_d=(\dot u_d^{\mathsf T},\tau_d^{\mathsf T})^{\mathsf T}$ ở Eq. (14), khôi phục contact force qua Eq. (7); P10 giữ contact force là biến tối ưu và khôi phục torque. Đây là khác biệt về parametrization của inverse dynamics, **không phải** P10 thiếu output gia tốc. Giữ P10 Eq. (9) cho rolling; không thay bằng ETH16 Eq. (16) vì đó là ràng buộc chân điểm đứng yên. Các inequality về dự báo joint/limb limits của ETH16 Eq. (25)–(28), (34)–(35) chỉ là hướng mở rộng sau khi WBC P10 cơ bản có test.

Test thêm: thứ tự/chiều của các phần tử trong `udot_joint_cmd`; `tau_wbc_cmd` thỏa actuated-row dynamics; priority-1 torque/friction/rolling constraints còn đúng sau khi xuất output; contact-set thay đổi không để lại giá trị cũ.

**Chạy thử**

Trong hai terminal, source `source_env.sh` từ `wheel_legged_ws` và đặt cùng ROS domain dành riêng cho thử nghiệm.

```bash
# Terminal thứ nhất
ros2 launch legged_gazebo b2w_pipeline.launch.py wbc:=true gui:=true

# Terminal thứ hai, từ wheel_legged_ws
/usr/bin/python3 src/legged_gazebo/test/check_b2w_wbc.py
```

Quan sát `/b2w/wbc_output` để xem nghiệm gia tốc, lực, torque, reference COM và residual. `/b2w/wbc_torque` mang lệnh tới plugin. Plugin áp lệnh torque khi đúng thứ tự khớp, còn mới và trong giới hạn. Quá 50 ms theo thời gian mô phỏng, nó trở về bộ giữ tư thế PD. Bật hoặc dừng xuất lệnh qua tham số `controller_enabled` của `/b2w_ground_truth_wbc`. Mốc này dùng nền phẳng và reference đặt trước. Các mode swing và flight được kiểm tra ở lõi, còn bài điều khiển Gazebo dùng bốn bánh support.

**Kết quả xác minh:** 85/85 test tự động đạt, gồm 7 test mới của QP/HQP/WBC. Trong lượt Gazebo cuối, cả 695/695 nghiệm WBC khi đứng, dịch COM, lăn và dừng đều hợp lệ. COM dịch ngang khoảng 2,72 cm và lăn tiến khoảng 19,25 cm. Sai số COM lớn nhất là 0,94 mm khi đứng và khoảng 18 mm khi lăn/dừng. 692/692 mẫu effort ghép được khớp một lệnh WBC mới trong thời hạn áp dụng. Residual động lực và lăn của nghiệm nhỏ hơn `1e-10`, mômen tuyệt đối lớn nhất khoảng 102,35 N·m và mỗi khớp đều nằm trong giới hạn của nó. Thời gian giải trung vị khoảng 0,34 ms. Thử ngừng xuất torque rồi bật lại xác nhận watchdog và phục hồi torque. Hồi quy đứng/lăn với WBC tắt cũng đạt, với 496 snapshot PSM/NCDM/terrain ghép đúng. Các residual này kiểm tra tính nhất quán của mô hình và nghiệm solver.

---

### Giai đoạn 17 — Ghép pipeline C++ thuần

Đã ghép đường điều khiển torque từ planner qua HQP đến Gazebo. Contract C++ thuần cho joint reference và adapter phần cứng vẫn nằm trong roadmap.

**File**

- `common/AtomicSnapshot.hpp`
- `runtime/PlannerPipeline.hpp/.cpp`
- `runtime/ControllerPipeline.hpp/.cpp`
- `runtime/LocomotionCore.hpp/.cpp`
- `runtime/JointReferenceGenerator.hpp/.cpp` (bổ sung trước khi ghép output điều khiển)
- `runtime/ControlOutput.hpp` (contract dữ liệu; không có CAN/ROS2)

**Test**

- `tests/test_planner_pipeline.cpp`
- `tests/test_controller_pipeline.cpp`
- `tests/test_end_to_end_synthetic.cpp`
- `tests/test_joint_reference_generator.cpp`
- `tests/test_control_output.cpp`

**Luồng synthetic cuối**

```text
Synthetic sensors
-> estimator
-> StateSnapshot
-> gait scheduler
-> wheel planner
-> base planner
-> WBC
-> ControlOutput {q_joint_ref, dq_joint_ref, udot_joint_cmd, tau_wbc_cmd}
```

`JointReferenceGenerator` dùng Base/Wheel trajectories, contact mode và RobotModel để tạo `q_joint_ref`, `dq_joint_ref` nhất quán bằng IK/differential IK hoặc nghiệm trajectory tương đương. Với bánh đang lăn, wheel-speed reference phải thỏa rolling/no-slip; không áp dụng IK chân đứng yên cho wheel contact. Nếu cần `ddq_joint_ref`, suy ra nhất quán từ trajectory/kinematics và phân biệt nó với `udot_joint_cmd` đã có feedback từ WBC. Không tích phân mù `udot_joint_cmd` qua nhiều chu kỳ để tạo reference vị trí/vận tốc.

Tại giai đoạn này chỉ đóng gói dữ liệu và test synthetic; STM32, Ethernet và CAN adapter nằm ngoài core. Mọi phép tính joint impedance nếu được bổ sung sau này phải đặt trong tầng điều khiển Jetson/C++ và kiểm tra không chồng feedback WBC; STM32 không thực hiện impedance. Contract Ethernet 500 Hz nằm ở `docs/jetson_stm32_ethernet_500hz.md`: mỗi board nhận `dq_ref`, `tau_final` cho 4 motor và trả feedback `q_meas`, `dq_meas`, torque/current, health. Torque cuối phải được kiểm tra giới hạn; không mặc định WBC torque là feedforward thuần.

**Test failure path**

- stale trajectory;
- solver failure;
- invalid estimator state;
- terrain chưa sẵn sàng;
- không có contact;
- planned/estimated contact mismatch;
- deterministic replay.

---

### Giai đoạn 18 — Robustness và chuẩn bị adapter tương lai

Sau khi end-to-end synthetic test pass:

- chạy sanitizers;
- kiểm tra allocation trong control path;
- thêm timeout/fallback cho solver;
- kiểm tra timestamp và horizon;
- benchmark estimator, planner và WBC;
- đóng băng public C++ API;
- đánh giá và hoàn thiện adapter cho robot model, solver và ROS2 dựa trên kết quả mô phỏng.

Adapter ROS2/URDF và mô phỏng có thể được phát triển từ trước Giai đoạn 5 để cấp dữ liệu thật về mặt động lực học; Giai đoạn 18 vẫn đóng băng API và kiểm tra toàn hệ. Không đưa dependency ROS2 vào C++ core.

## 7. Những điểm chưa biết và cách xử lý

| Thành phần | Cách xử lý hiện tại |
|---|---|
| Robot geometry/inertia | Interface + deterministic synthetic fixture |
| URDF backend | Sẽ chọn khi có URDF robot; inject qua `RobotModel`, kiểm tra FK/Jacobian/$M,h$ so với simulator |
| KF `A,B,C,Q,R` đầy đủ | Example/derived matrices có kiểm tra dimension |
| Wheel/Base weights | Configurable example values trong test |
| Momentum observer chi tiết | Interface + synthetic external torque trước; triển khai và đối chiếu với ground truth khi URDF/simulator/effort feedback sẵn sàng |
| QP/SQP/HQP production solver | Solver interface + test solver nhỏ |
| Torque limits/friction | Configurable synthetic parameters |
| IK/reference generator và phân vai WBC–joint impedance trên Jetson | Contract + deterministic synthetic tests; gains và ownership feedback chưa chốt; STM32 không tính impedance |
| ROS2/messages | Adapter/workspace riêng cho mô phỏng được đưa lên trước Giai đoạn 5; core không phụ thuộc ROS2 |

## 8. Các bất nhất của nguồn phải nhớ

- SE25 OWCM Eq. (15) có khả năng sai đạo hàm; luôn finite-difference test.
- SE25 NCDM Eq. (16) in nghịch đảo thường cho ma trận $16\times3$; cách diễn giải nhất quán kích thước là giả nghịch đảo, cần rank-aware solve và residual trên các hàng khớp liên quan của từng chân.
- SE25 Kalman gain phải có dimension `24 x 31` với observation 31 chiều.
- Các contact-height observation phải được hiểu là bốn scalar để tổng dimension bằng 31.
- SE25 Eq. (28) in identity dimension không nhất quán; dùng Joseph form với identity `24 x 24`.
- Hướng của `R_sb` cần được xác nhận bằng static-IMU/gravity tests.
- PSM có singularity khi yaw estimate gần zero và cần explicit fallback/status.
- `fz` gần zero trong NCDM không được phép tạo false contact.
- Full-flight, một contact hoặc hai contact làm support polygon suy biến và cần policy riêng.
- PSM xử lý observation slip; nó không thay rolling constraint vật lý trong WBC.

## 9. Thứ tự làm việc hiện tại

Giai đoạn 0–6 đã có nền tảng và các kết quả kiểm thử B2W trong phạm vi ghi ở từng mục. Lộ trình tiếp theo ưu tiên kiểm chứng WBC khi trạng thái robot đã biết.

| Thứ tự thực hiện | Giai đoạn | Mốc kiểm chứng |
|---|---|---|
| 1. WBC với ground truth | **11 → 15 → 16** | Định nghĩa contract QP/HQP, kiểm tra task và priority, rồi chạy B2W đứng, dịch COM và lăn chậm bằng reference đặt trước. Các bài này chưa cần MPC hoặc Wheel TO. |
| 2. State estimator song song | **7 → 8** | Sau khi có các lượt WBC ổn định, chạy estimator trên encoder, IMU, NCDM và PSM. WBC vẫn chạy với ground truth trong lượt đối chiếu. Đo sai số, độ trễ và độ trôi. |
| 3. Planner theo P8 | **9 → 10 → 12 → 13 → 14** | Hoàn thành gait/contact events và spline trước Wheel TO. Giải QP một bánh trước khi mở rộng lên bốn bánh. Dùng quỹ đạo bánh cho support polygon/ZMP và Base TO. Nhánh planner có thể kiểm chứng độc lập sau mốc WBC, dùng contract QP từ Giai đoạn 11. |
| 4. Ghép hệ thống | **17 → 18** | Ghép planner, reference generator, WBC và estimator. Chạy lại các bài chuẩn khi đổi nguồn và kiểm tra độ ổn định, độ trễ, timeout và hành vi khi lỗi. |

### Kiểm chứng khi đổi nguồn trạng thái

- Với base ground truth Gazebo, kiểm tra frame của pose/twist trước khi chuyển sang convention của `RobotModel`. Encoder cấp trạng thái theo tên và thứ tự 16 khớp.
- Truyền riêng `planned_contact` từ lịch gait/reference và trạng thái tiếp xúc quan sát. Contact Gazebo có thể cấp tiếp xúc quan sát trong mốc WBC đầu tiên. Dùng lực contact Gazebo để đối chiếu nghiệm lực WBC.
- Khi chạy estimator song song, ghép kết quả theo timestamp trên cùng bài chạy và cùng reference. Sau khi kiểm chứng IMU, thay orientation và vận tốc góc trước. Sau đó thay vị trí và vận tốc base bằng KF. Nếu WBC đang nhận contact Gazebo, kiểm tra chuyển sang NCDM ở lượt riêng.
- Giữ lựa chọn nguồn trạng thái để chạy A/B trong mô phỏng. Đối chiếu tracking, torque, độ ổn định, độ trễ và phản ứng khi mất dữ liệu trước mỗi lần chuyển nguồn.

**Mốc Giai đoạn 11, 15 và 16 đã có WBC B2W với ground truth trên nền phẳng.** Bước kế tiếp theo lộ trình là Giai đoạn 7–8, chạy estimator song song trên các bài WBC chuẩn trước khi chuyển nguồn trạng thái.
