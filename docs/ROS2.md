# Tích hợp ROS 2

Tài liệu này trả lời hai câu hỏi: ROS 2 đóng vai trò gì trong dự án, và triển khai nó theo lộ trình nào.

## 1. ROS 2 có làm dự án chuyên nghiệp hơn không?

| Khía cạnh | Có ROS 2 | Không có ROS 2 (ESP32 độc lập) |
|---|---|---|
| Giá trị portfolio / CV | **Cao.** URDF, MoveIt 2 và `ros2_control` là bộ công cụ chuẩn của ngành | Trung bình |
| Mô phỏng và hiển thị 3D | RViz, Gazebo, tư thế robot hiển thị theo thời gian thực | Chỉ có hình xuất từ Python |
| Lập kế hoạch né vật cản | MoveIt 2 tự tính | Tự viết |
| Mở rộng (camera, AI, nhiều robot) | Dễ, nhờ hệ sinh thái node có sẵn | Khó |
| **Độ chính xác vị trí** | **Không đổi.** Vẫn bị giới hạn bởi servo RC vòng hở | Như nhau |
| Phần cứng cần thêm | Máy tính chạy Ubuntu 24.04 + ROS 2 Jazzy (hoặc WSL2 trên Windows) | Không |
| Độ phức tạp | Cao: C++, cấu hình YAML, khởi tạo nhiều node | Thấp |

**Kết luận.** ROS 2 nâng tính chuyên nghiệp và khả năng mở rộng, nhưng không làm robot chính xác hơn. Độ chính xác do quy trình hiệu chỉnh servo quyết định (xem `kinematics/README.md`, mục 5). Nên làm ROS 2 sau khi robot đã chạy ổn định với firmware ESP32.

## 2. Kiến trúc đề xuất

```
┌──────────────────────── Máy tính (Ubuntu 24.04 / WSL2, ROS 2 Jazzy) ────────────────────────┐
│                                                                                            │
│  RViz 2  ◄──  robot_state_publisher  ◄──  /joint_states                                    │
│                                                                                            │
│  MoveIt 2 (move_group)                                                                     │
│     ├─ IK: plugin bọc bộ giải closed-form của kinematics.py                                 │
│     └─ planner (OMPL) ──► /arm_controller/follow_joint_trajectory                          │
│                                                                                            │
│  ros2_control                                                                              │
│     ├─ joint_trajectory_controller (J1–J5)                                                 │
│     ├─ gripper_action_controller (J6)                                                      │
│     └─ robot6dof_hardware (SystemInterface, C++) ──── USB serial 115200, 50 Hz ────┐        │
└────────────────────────────────────────────────────────────────────────────────────┼────────┘
                                                                                     ▼
                                              ESP32 firmware: nhận góc khớp → áp hiệu chỉnh
                                              (DIR/SCALE/TRIM) → xung PWM 50 Hz cho 6 servo
```

ESP32 chỉ làm phần thời gian thực: nhận góc, áp hiệu chỉnh, phát xung. Toàn bộ lập kế hoạch chạy trên máy tính.

**Firmware chạy được ở hai chế độ, dùng chung một giao thức serial:**
- **Độc lập:** ESP32 tự chạy động học ngược, điều khiển qua web.
- **ROS 2:** ESP32 chỉ thực thi các góc được gửi tới.

## 3. Lộ trình triển khai

| Giai đoạn | Nội dung | Trạng thái | Ước lượng |
|---|---|---|---|
| 0 | Gói `robot6dof_description`: URDF, mesh, launch RViz (sinh tự động từ CAD và đã kiểm chứng) | **Xong** | — |
| 1 | Firmware ESP32-S3 với giao thức JSON qua USB: lệnh `stream` cho góc khớp, dòng trạng thái 20 Hz, `stop` (xem `firmware/PROTOCOL.md`) | **Xong** (biên dịch được, chưa chạy trên phần cứng) | — |
| 2 | Thêm khớp J6 (tay kẹp) vào URDF dưới dạng khớp `mimic` cho hai má kẹp | Chưa làm | 0,5 ngày |
| 3 | `robot6dof_moveit_config` bằng MoveIt Setup Assistant; ma trận va chạm; nhóm `arm` và `gripper` | Chưa làm | 1–2 ngày |
| 4 | Plugin IK (C++) bọc bộ giải closed-form. Bộ giải mặc định KDL không hợp với cánh tay 5 bậc khi yêu cầu đủ 6 bậc tư thế | Chưa làm | 2 ngày |
| 5 | `robot6dof_hardware`: `hardware_interface::SystemInterface` nói chuyện với ESP32; cấu hình controller | Chưa làm | 2–3 ngày |
| 6 | Mô phỏng không cần phần cứng: `mock_components/GenericSystem` (+ Gazebo nếu cần) | Chưa làm | 1 ngày |
| 7 (tuỳ chọn) | Camera + AprilTag để gắp theo thị giác | — | — |

## 4. Chạy thử gói đã có

Cần Ubuntu 24.04 (hoặc WSL2 trên Windows 11) và ROS 2 Jazzy.

```bash
cd ros2_ws
rosdep install --from-paths src -y --ignore-src
colcon build --symlink-install
source install/setup.bash
ros2 launch robot6dof_description display.launch.py
```

Cửa sổ `joint_state_publisher_gui` hiện thanh trượt cho J1–J5, kéo để xem robot chuyển động trong RViz.

**Lưu ý:** gói này chưa được chạy thử trên máy có ROS 2. Phần đã kiểm chứng là URDF và mesh (bằng `pytest`, mục 4 của `kinematics/README.md`).

**Sau khi sửa CAD,** chạy lại `python kinematics/export_urdf.py` để cập nhật URDF và mesh.
