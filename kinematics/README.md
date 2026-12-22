# Động học, va chạm và hiệu chỉnh: `kinematics/`

Module giải động học dạng đóng (closed-form) cho cánh tay 5 khớp định vị và tay kẹp song song. Module chỉ dùng `numpy`, không có vòng lặp số học, viết để chuyển nguyên trạng sang C++ cho ESP32.

| Thông số | Giá trị |
|---|---|
| Khớp | J1–J5 định vị, J6 tay kẹp |
| Tầm với | ~305 mm tính từ vai |
| Gắp từ trên xuống, vật cao 20 mm | bán kính 101 – 244 mm quanh trục đế |
| Sai số tính toán | < 1 × 10⁻⁶ mm |
| Sai số vị trí trên robot thật (dự kiến) | chưa hiệu chỉnh: 95 % ≤ 41 mm · sau `calibrate.py`: 95 % ≤ 6 mm |
| Thời gian giải | ~0,5 ms (Python) |

---

## 1. Cấu trúc

| File | Vai trò |
|---|---|
| `kinematics.py` | Động học thuận/ngược, kiểm tra va chạm, quy đổi servo, quỹ đạo thẳng, đọc/ghi hiệu chỉnh |
| `robot_hull.py` | Điểm bao lồi của các khâu lấy từ CAD (tự sinh) |
| `cad_bridge.py` | Đọc mô hình CAD lắp ráp, đưa về hệ toạ độ robot, gán chi tiết cho từng khâu |
| `make_hull.py` | Sinh lại `robot_hull.py` |
| `export_urdf.py` | Xuất URDF và mesh sang gói ROS 2 `ros2_ws/src/robot6dof_description` |
| `calibrate.py` | Hiệu chỉnh servo trên robot thật (in tờ mẫu, lập kế hoạch, khớp tham số, tự kiểm tra) |
| `error_budget.py` | Ngân sách sai số: mô phỏng Monte Carlo ảnh hưởng của servo lên vị trí tay kẹp |
| `check_kinematics.py` | Báo cáo kiểm chứng trên CAD và xuất hình minh hoạ vào `out/` |
| `tests/` | Kiểm thử tự động (`pytest`) |

## 2. Hệ toạ độ và quy ước

- **Gốc:** chân trục J1 trên mặt bàn. **x** hướng ra trước, **y** sang trái (nhìn từ sau robot), **z** hướng lên. Đơn vị mm và độ.
- **Tư thế 0:** mọi khớp bằng 0°, chính là tư thế lắp ráp, khi đó mọi servo ở 90°.

| Khớp | Trục quay | Chiều dương | Servo |
|---|---|---|---|
| J1 | z | ngược chiều kim đồng hồ (nhìn từ trên) | MG996R |
| J2 | y | Arm 01 nghiêng ra trước | MG996R |
| J3 | y | cẳng tay cúi xuống | MG996R |
| J4 | dọc cẳng tay | quy tắc bàn tay phải, ngón cái chỉ ra trước | MG90S |
| J5 | y của cổ tay | đầu kẹp cúi xuống | MG90S |
| J6 | — | mở tay kẹp | MG90S |

### Thông số hình học (đo trên CAD)

| | |
|---|---|
| Trục J2 | x = 13,7 mm · z = 97,5 mm |
| J2 → J3 (Arm 01) | 120,0 mm |
| J3 → tâm cổ tay | 117,3 mm dọc cẳng tay, lệch ngang 12,5 mm |
| Tâm cổ tay → TCP (giữa hai má kẹp) | 67,5 mm khi J6 = 10° |
| Mũi má kẹp vượt TCP | 11 mm |
| Khe hở má kẹp | 1,6 mm (J6 = −33°) đến 35,6 mm (J6 = +40°) |

Trục J4 và J5 cắt nhau, nên bài toán ngược tách được thành hai phần: J1–J3 đưa tâm cổ tay tới vị trí, J4–J5 xoay hướng kẹp. Mỗi điểm có tối đa 8 nghiệm. Bộ giải loại các nghiệm vượt giới hạn khớp hoặc va chạm, rồi chọn nghiệm khuỷu hướng lên và gần tư thế hiện tại nhất.

## 3. Sử dụng

```python
import kinematics as K

q   = K.ik((200, 0, 30), (0, 0, -1))      # gắp thẳng từ trên xuống, cách trục đế 200 mm
j6  = K.gripper_j6_for_gap(24)            # góc J6 để kẹp vật rộng 24 mm
s   = K.joint_to_servo_deg(q, j6)         # 6 góc servo 0–180° (đã áp dụng hiệu chỉnh)
us  = K.servo_deg_to_us(s)                # độ rộng xung (µs)

p, a, R = K.fk(q, j6)                     # động học thuận: vị trí TCP, hướng kẹp, ma trận hướng
path = K.plan_line((200, 0, 90), (200, 0, 30), (0, 0, -1))   # đi thẳng, bước 20 ms, ≤ 60°/s mỗi khớp
```

**Xử lý lỗi.** `ik` ném `IKError` kèm lý do khi điểm nằm ngoài tầm với, khi một khớp vượt giới hạn, hoặc khi tay sẽ chạm bàn hay đâm vào đế.

**Hiệu chỉnh.** Nếu có file `calibration.json`, module tự nạp các tham số `DIR`, `SCALE`, `TRIM`, dải xung và giới hạn khớp từ file đó.

## 4. Kiểm chứng

```bash
python -m pytest -q           # 7 kiểm thử, ~20 s
python check_kinematics.py    # báo cáo trên CAD + hình trong out/
```

| Kiểm tra | Phương pháp | Kết quả |
|---|---|---|
| Thuận → ngược → thuận | 2 000 tư thế ngẫu nhiên | sai số < 1 × 10⁻⁶ mm, < 1 × 10⁻⁴ ° |
| Đối chiếu độc lập với URDF | `yourdfpy` đọc URDF, so với `fk` trên 500 tư thế | sai số < 1 × 10⁻⁶ mm |
| Mesh URDF khớp CAD | 6 khâu × 10 tư thế, so từng đỉnh lưới | sai lệch < 0,01 mm |
| Trục khớp so với tâm horn trên CAD | khoảng cách từ trục tới tâm horn | J1 0,00 · J2 0,29 · J3 0,23 mm |
| Kiểm tra va chạm nhanh so với lưới CAD | 465 tư thế sát bàn | bỏ sót 0 |
| Hiệu chỉnh | 100 robot ảo có sai lệch servo ngẫu nhiên | 95 %: 40 → 6 mm |

## 5. Độ chính xác trên robot thật

Bộ giải là chính xác. Sai số thực tế đến từ servo RC, vốn chạy vòng hở: mạch điều khiển chỉ biết góc đã ra lệnh, không biết góc thật. Có thể chạy lại phân tích bằng `python error_budget.py`.

| Nguồn sai số | Độ lớn | Cách xử lý |
|---|---|---|
| Horn lệch răng trục | tới ±7° (MG996R), ±9° (MG90S) | `TRIM` từ `calibrate.py` |
| Độ dốc xung → góc | ±5 % | `SCALE` từ `calibrate.py` |
| Vùng chết | 5 µs (MG996R), 10 µs (MG90S) ≈ 0,5–0,9° | không khử được |
| Độ rơ bánh răng | ~1° (MG996R), ~1,5° (MG90S) | không khử được; tiếp cận điểm gắp từ cùng một phía |

**Độ nhạy:** lệch 1° ở J1, J2 hoặc J3 làm tâm kẹp dịch khoảng 3 mm; ở J4 khoảng 0,8 mm; ở J5 khoảng 1,2 mm.

| Mức hiệu chỉnh | Trung vị | 95 % |
|---|---|---|
| Chưa hiệu chỉnh | 21 mm | 41 mm |
| Chỉnh `TRIM` bằng mắt ở 90° | 7 mm | 17 mm |
| `calibrate.py` (10 điểm chạm) | 2–3 mm | 5–6 mm |
| Độ lặp lại (quay lại cùng một điểm) | 2 mm | 4 mm |

![Sai số vị trí](out/sai_so_vi_tri.png)

## 6. Quy trình hiệu chỉnh trên robot thật

1. **Xác định chiều quay.** Cho mọi servo về 90°. Tăng từng khớp thêm 10° rồi so với bảng ở mục 2. Khớp nào quay ngược thì đặt `dir = -1` cho khớp đó trong `calibration.json`.
2. **In tờ mẫu.** Chạy `python calibrate.py sheet` để tạo `out/calibration_sheet.pdf`. In khổ A4 ở tỉ lệ 100 % và kiểm tra thước 100 mm. Cắt giấy theo cung đứt nét, đặt vết cắt sát vành đế, giữ vạch giữa hướng thẳng ra trước rồi dán cố định.
3. **Lập kế hoạch.** Chạy `python calibrate.py plan` để tạo `calibration_data.csv`, trong đó có sẵn góc servo khởi đầu cho 10 điểm.
4. **Chạm điểm.** Đóng kín tay kẹp. Chỉnh từng khớp cho mũi hai má kẹp chạm tâm mỗi dấu + theo đúng hướng ghi trên tờ, rồi ghi 6 góc servo vào CSV.
5. **Khớp tham số.** Chạy `python calibrate.py fit`. Lệnh này in sai số trước và sau khi khớp, rồi ghi `calibration.json`. Nếu sai số dư vượt 8 mm, chạm lại điểm được cảnh báo.

Trục x của robot được định nghĩa theo vạch giữa của tờ giấy. Nếu tờ giấy đặt hơi lệch góc, phần lệch đó được `TRIM` của J1 hấp thụ.

![Vùng làm việc](out/vung_lam_viec.png)
