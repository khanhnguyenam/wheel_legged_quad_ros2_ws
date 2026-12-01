# WBC output và joint reference — phương án tích hợp

Tài liệu bổ sung cho [blueprint ba paper](wheeled_quadruped_three_paper_implementation_blueprint.html) và [kế hoạch C++](../README.md). Hiện tại chỉ thiết kế và kiểm thử **C++ core** bằng robot/model synthetic. Chưa triển khai ROS2, STM32, CAN hoặc chọn robot cụ thể.

**Quyết định mới:** mọi phép tính điều khiển/impedance nếu dùng đều ở Jetson; STM32 không tính impedance. Layout Ethernet và tần số 500 Hz được chốt ở [giao tiếp Jetson ↔ STM32](jetson_stm32_ethernet_500hz.md). Các phần dưới mô tả thuật toán và dữ liệu nội bộ Jetson, không phải payload truyền xuống STM32.

## 1. Đối chiếu hai formulation WBC

Nguồn bổ sung: [Bellicoso et al., *Perception-less Terrain Adaptation through Whole Body Control and Hierarchical Optimization* (2016)](eth-50106-01.pdf), ký hiệu **ETH16**. Nguồn WBC chính: [Bjelonic et al., *Keep Rollin’* (2019)](10.pdf), ký hiệu **P10**.

| Nội dung | ETH16 | P10 |
|---|---|---|
| Động lực học | \(M(q)\dot u+h(q,u)=S^T\tau+J_S^T\lambda\), Eq. (2) | Cùng dạng, Eq. (2) |
| Biến tối ưu WBC | \(x_d=[\dot u_d^T,\tau_d^T]^T\), Eq. (14) | \(\xi=[\dot u^T,\lambda^T]^T\), Section IV |
| Biến suy ra sau solve | \(\lambda\) qua phép chiếu QR, Eq. (4)–(7) | \(\tau_d=M_j\dot u^*+h_j-J_{S,j}^T\lambda^*\), Eq. (13) |
| Contact | Chân điểm đứng yên, Eq. (3), (16) | Bánh lăn nonholonomic, Eq. (3), (9) |

Trong cả hai bài, \(u=[v_{base},\omega_{base},\dot q_j]\) theo Eq. (1), vì vậy **gia tốc khớp đã nằm trong \(\dot u\)**. ETH16 tối ưu torque trực tiếp và khôi phục lực tiếp xúc; P10 tối ưu lực tiếp xúc trực tiếp và tính torque sau solve. Nếu cùng một contact model và cùng các ràng buộc động lực học, hai cách chỉ là hai parametrization của bài toán inverse dynamics; chúng không bảo đảm cho cùng nghiệm khi priority/cost/regularization khác nhau.

ETH16 Eq. (7) dựa trên giả thiết \(J_S^T\) đủ hạng cột. Quan trọng hơn, Eq. (3)/(16) áp đặt contact chân đứng yên. **Không chuyển nguyên các phương trình này vào robot bánh lăn.** P10 đã có ràng buộc gia tốc tại contact lăn, Eq. (9), và contact frame riêng.

## 2. Quyết định cho project

Giữ WBC P10 với biến \(\xi=[\dot u,\lambda]\) và toàn bộ rolling/friction/torque constraints. Từ một nghiệm HQP hợp lệ, xuất:

```text
udot_cmd         = udot_star                      # nu; gồm base + joints
udot_joint_cmd   = S * udot_star                  # n_actuated; hoặc joint block khi mọi joint được actuate
lambda_cmd       = lambda_star                    # chỉ active contacts, kèm contact indexing
tau_wbc_cmd      = M_j*udot_star + h_j - J_Sj^T*lambda_star
```

Tên `udot_joint_cmd` nhấn mạnh đây là **gia tốc điều khiển do WBC giải**, không mặc nhiên là đạo hàm của một `q_joint_ref` đã được lập kế hoạch. `tau_wbc_cmd` là torque lệnh do WBC tạo ra, **không mặc nhiên là torque feedforward thuần**: task tracking P10 Eq. (10)/(12) đã có \(K_p\), \(K_d\); ETH16 Eq. (17)–(19) cũng vậy.

Kết quả này đạt yêu cầu có cả gia tốc khớp và torque mà **không thay đổi HQP formulation**. ETH16 là tham khảo để hiểu phép khử biến và, về sau, cân nhắc giới hạn dự báo joint/limb (Eq. (25)–(28), (34)–(35)). Một nhánh nghiên cứu tùy chọn là tối ưu \([\dot u,\lambda,\tau]\) với full dynamics equality, nhưng vẫn phải giữ P10 rolling constraint; không đưa vào kế hoạch mặc định khi chưa có lý do và test tương ứng.

## 3. Nguồn của `q_joint_ref` và `dq_joint_ref`

Hai bài WBC **không trả về cặp joint position/velocity reference** chỉ nhờ giải HQP. \(\dot u^*\) tại một thời điểm không xác định duy nhất một quỹ đạo \(q_j^{ref}(t)\), \(\dot q_j^{ref}(t)\). Không tích phân liên tục `udot_joint_cmd` để tạo reference chính: gia tốc WBC có phản hồi sai số, nhiễu mô hình và có thể nhảy khi contact set đổi.

Tạo `JointReferenceGenerator` riêng trong C++ core:

1. Lấy Base TO trajectory, Wheel TO trajectory (vị trí/vận tốc và nếu có gia tốc), contact mode và RobotModel.
2. Giải IK có kiểm tra tính khả thi cho các khớp chân theo base pose và mục tiêu của **leg-fixed wheel/contact frame** \(C^0\); giữ continuity với nghiệm chu kỳ trước.
3. Giải differential IK/Jacobian cho `dq_joint_ref` theo base twist và vận tốc mục tiêu; kiểm tra residual \(J\dot q\) ở đúng frame.
4. Với wheel đang contact, đặt wheel-speed reference phù hợp rolling/no-slip và hình học bánh; với wheel ở swing, có policy tốc độ/quay riêng. Không áp ràng buộc chân điểm đứng yên cho wheel contact.
5. Nếu cần `ddq_joint_ref`, suy ra nhất quán từ cùng trajectory/kinematics và kiểm tra residual gia tốc. **Phân biệt** `ddq_joint_ref` với `udot_joint_cmd` từ WBC.

Joint bánh quay liên tục có thể cần `dq_wheel_ref` mà không cần vòng position impedance cứng. Nếu một giao thức buộc phải có `q_wheel_ref`, phải định nghĩa rõ đó là góc liên tục (unwrapped) tích phân từ rolling trajectory, cùng validity/control-mode mask; không dùng góc modulo \(2\pi\) như một setpoint vị trí đứng yên.

IK có thể không có nghiệm duy nhất hoặc không khả thi ở một số contact configuration. Module phải trả status và policy fallback; không tự đặt giá trị zero hay lấy state đo làm reference một cách âm thầm.

## 4. Phân vai WBC và joint impedance trên Jetson

Đã bỏ phương án STM32 tính joint/Cartesian impedance. Jetson tạo `tau_final`; STM32 không thêm \(K_p e+K_d\dot e\). Nếu dùng WBC P10 nguyên bản, `tau_wbc_cmd` đã chứa tác dụng phản hồi từ các task tracking và có thể là lệnh chính. **Không cộng thêm joint impedance một cách mặc định**: điều đó có thể tạo hai vòng feedback trên cùng sai số và làm torque cuối vượt giới hạn mà WBC đã kiểm tra.

Nếu cần luật joint impedance riêng trên Jetson, phải thiết kế cách tách WBC nominal torque và feedback hoặc sửa formulation/task gains, sau đó kiểm tra closed-loop cùng torque/contact limits. Không mặc định lấy `tau_wbc_cmd` rồi trừ một biểu thức \(K_p e+K_d\dot e\) để gọi phần còn lại là feedforward: nghiệm HQP phụ thuộc active constraints, priority và phân phối lực tiếp xúc.

`dq_ref` vẫn được truyền Jetson → STM32 theo quyết định giao tiếp, nhưng có được driver sử dụng như speed setpoint hay không tùy motor mode. Trong torque/current mode thuần, torque tạo gia tốc theo động lực học; speed đo về là feedback cho Jetson, không phải một input vật lý bắt buộc để motor quay.

## 5. Dữ liệu nội bộ C++ và payload Ethernet

`ControlOutput` nội bộ Jetson có thể giữ `q_joint_ref`, `dq_joint_ref`, `udot_joint_cmd`, `lambda_cmd`, `tau_wbc_cmd` cùng timestamp, validity và contact mode. Tầng điều khiển Jetson quyết định `tau_final`; đây là giá trị duy nhất STM32 được phép áp dụng sau kiểm tra an toàn.

Theo [contract Ethernet 500 Hz](jetson_stm32_ethernet_500hz.md), mỗi command cho một STM32 mang **4 cặp `dq_ref`, `tau_final`**, header/mode/status và CRC; **không** mang `q_joint_ref`, `Kp`, `Kd`, `udot_joint_cmd` hay Cartesian reference. Feedback trả joint position/velocity, torque/current estimate, fault/health và thông tin về lệnh đã áp dụng. CAN IDs và cách ánh xạ hai field này sang motor driver vẫn để sau khi chọn model động cơ.

## 6. Triển khai và test theo README

- **Giai đoạn 15:** giữ dynamics, torque/friction limits và P10 rolling task; test residual/active-contact dimensions.
- **Giai đoạn 16:** xuất `udot_joint_cmd` và `tau_wbc_cmd`; test block indexing, actuated-row dynamics, torque/friction/rolling feasibility và contact-set transitions.
- **Giai đoạn 17:** tạo `JointReferenceGenerator` và `ControlOutput`; test IK/FK round-trip, differential-IK velocity residual, wheel rolling-speed consistency, trajectory continuity, timestamp/stale-input/failure status và synthetic end-to-end.
- **Sau core:** triển khai adapter Ethernet theo contract 500 Hz; benchmark deadline 2 ms, freshness của feedback, torque cuối cùng, timeout/fallback và an toàn actuator trên hardware riêng. Cách phối hợp WBC với joint impedance riêng trên Jetson phải được chốt trước khi bật thêm feedback.

Tất cả giá trị model, gain, friction, torque limit và kinematic geometry chưa biết đều là input/config hoặc synthetic fixture có nhãn; tài liệu này không gán thông số cho robot chưa được chọn.
