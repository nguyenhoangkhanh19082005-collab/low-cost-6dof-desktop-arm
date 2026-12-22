# Cánh tay robot để bàn 6 servo, chi phí thấp

[English](README.md) | **Tiếng Việt**

Cánh tay robot in 3D dùng servo phổ thông và một mạch ESP32-S3. Dự án có cổ tay và tay kẹp song song tự thiết kế, bộ giải động học, mô hình 3D điều khiển trên trình duyệt, và phần phân loại vật bằng camera đang chuẩn bị.

<p align="center">
  <img src="kinematics/out/gap_tha.gif" width="620" alt="Mô phỏng gắp thả bằng động học ngược">
</p>

> [!IMPORTANT]
> **Tình trạng tháng 12/2026.** Thiết kế, firmware và phần mềm đã viết xong và qua kiểm thử tự động. Cánh tay thật đang được lắp, nên **chưa có phần nào chạy trên robot thật**. Các ảnh động là ảnh dựng. Ảnh và video thật sẽ được thêm sau khi chạy thử.

Phần khung (đế, thân xoay, bắp tay, cẳng tay) lấy từ cánh tay 4 trục của **[Mad Scientist](https://www.youtube.com/watch?v=wzj4bfTa_mA)**. Dự án này thêm cổ tay, tay kẹp, mạch điện và phần mềm. Xem [Ghi công](#ghi-công).

## Thử ngay, không cần phần cứng

Cần có [Git](https://git-scm.com) và [Python 3](https://www.python.org).

```bash
git clone https://github.com/nguyenhoangkhanh19082005-collab/low-cost-6dof-desktop-arm.git
cd low-cost-6dof-desktop-arm
python -m http.server 8765 --bind 127.0.0.1 --directory digital_twin
```

Mở <http://127.0.0.1:8765>. Trang chạy sẵn ở chế độ **Mô phỏng**: kéo thanh trượt để xem trước tư thế, rồi bấm **Thực hiện**. Trên Windows có thể nhấp đúp `digital_twin/MO_GIAO_DIEN.cmd`.

![Giao diện digital twin, tư thế xem trước màu hổ phách](docs/images/digital_twin.png)

Ảnh trên dùng hình dạng CAD đầy đủ. Bản tải về hiện bốn chi tiết gốc dưới dạng khối đơn giản hoá, [lý do ở đây](docs/ORIGINAL_FILES.md).

## Bắt đầu từ đâu

| Tôi muốn... | Xem |
|---|---|
| Xem cánh tay chuyển động | [Digital twin](digital_twin/README.md) |
| In chi tiết | [Phiếu in 3D](GOI_IN_3D_robot6dof/PHIEU_IN_3D.txt) và [file gốc của tác giả](docs/ORIGINAL_FILES.md) |
| Mua linh kiện | [Danh sách mua sắm](DANH_SACH_MUA_SAM.md) |
| Lắp ráp | [Sách lắp ráp 26 trang](HUONG_DAN_LAP_RAP_ROBOT_6DOF.pdf) và [22 ảnh động từng bước](wrist_6dof/out/huong_dan_lap/gif) |
| Đấu dây, hàn mạch | [Sơ đồ mạch](SO_DO_MACH_DIEN_ROBOT_6DOF.pdf) |
| Nạp bằng Arduino IDE và chạy robot lần đầu | [Hướng dẫn nạp và chạy](HUONG_DAN_NAP_VA_CHAY_ROBOT.md) |
| Nạp và vận hành ESP32-S3 | [Hướng dẫn firmware](firmware/README.md) |
| Gửi lệnh từ chương trình riêng | [Giao thức JSON](firmware/PROTOCOL.md) |
| Hiểu phần động học và hiệu chỉnh | [Động học](kinematics/README.md) |

## Thông số

| | |
|---|---|
| Khớp | 5 khớp định vị (J1–J5) và tay kẹp (J6), tổng 6 servo |
| Servo | 3 × MG996R (đế, vai, khuỷu), 3 × MG90S (xoay cổ tay, gập cổ tay, kẹp) |
| Tải | tối đa 50 g |
| Vùng gắp từ trên xuống | bán kính 101–244 mm tính từ trục đế, nửa phía trước |
| Độ mở kẹp | khoảng 1,6–35,6 mm, hàm song song |
| Điều khiển | ESP32-S3-DevKitC-1, xuất PWM trực tiếp; USB-C và Wi-Fi dùng song song |
| Nguồn | 12 V, hạ áp còn 6 V cho servo |
| Độ chính xác dự kiến (95 %) | khoảng 41 mm khi chưa hiệu chỉnh, khoảng 6 mm sau hiệu chỉnh (theo mô phỏng) |

Cánh tay có 5 khớp định vị nên khi gắp thẳng từ trên xuống, tay kẹp không xoay tự do quanh trục đứng được. Độ chính xác bị giới hạn bởi servo phổ thông chạy vòng hở, không phải bởi bộ giải.

## Tình trạng và lộ trình

| Hạng mục | Tình trạng |
|---|---|
| Thiết kế cổ tay, tay kẹp, vỏ servo | Xong, đã in. Hai chi tiết sửa đổi đang chờ in lại |
| Sách lắp ráp, danh sách mua sắm, sơ đồ mạch | Xong |
| Động học, va chạm, URDF, công cụ hiệu chỉnh | Xong, đã kiểm thử bằng phần mềm |
| Firmware ESP32-S3 | Biên dịch được, kiểm thử trên máy tính đạt. Chưa chạy trên phần cứng |
| Digital twin | Chạy ở chế độ mô phỏng. Chưa nối robot thật |
| Lắp ráp, chạy thử, hiệu chỉnh | **Đang làm** |
| Phân loại vật bằng HALCON | Phần hình học và lập kế hoạch gắp đã kiểm thử. Mã HALCON đã viết, chưa chạy lần nào |
| ROS 2 | Có gói mô tả robot, chưa chạy trên ROS 2. MoveIt 2 và `ros2_control` làm sau ([lộ trình](docs/ROS2.md)) |

Sơ đồ hệ thống, cấu trúc thư mục và lệnh kiểm thử nằm trong [README tiếng Anh](README.md#how-it-fits-together).

## An toàn

- Nguồn 12 V dùng điện lưới 220 V. Che kín cầu đấu, rút phích trước khi chạm vào.
- Chỉnh mạch hạ áp về 6,0 V **trước khi** nối servo.
- Mất nguồn servo thì cánh tay rơi xuống. Để tay ngoài tầm với và đưa robot về tư thế PARK trước khi tắt.

## Ghi công

Dự án này bắt nguồn từ cánh tay 4 trục của **Mad Scientist** ([kênh YouTube](https://www.youtube.com/@madScientist99)), được chia sẻ công khai trong video [How I Built This 3D Printed Robotic Arm](https://www.youtube.com/watch?v=wzj4bfTa_mA). Xin cảm ơn tác giả về ý tưởng và về việc chia sẻ thiết kế.

| Của tác giả gốc | Dự án này thêm vào |
|---|---|
| Đế, thân xoay, bắp tay (Arm 01), cẳng tay (Arm 02) | Khớp gập cổ tay, tay kẹp song song, vỏ che servo |
| Ý tưởng cánh tay 4 trục ban đầu | Mạch điều khiển, firmware, động học, digital twin, vision, tài liệu |

Kho này không chép lại file gốc vì tác giả không ghi giấy phép. [Cách tải file gốc](docs/ORIGINAL_FILES.md).

Thành phần bên thứ ba đi kèm: [three.js](https://threejs.org) (MIT, [giấy phép](digital_twin/vendor/THREE_LICENSE.txt)) và phông Barlow (SIL OFL, [giấy phép](digital_twin/fonts/OFL.txt)).

## Giấy phép

| File | Giấy phép |
|---|---|
| Mã nguồn, trừ hai script CAD ở dòng dưới | [MIT](LICENSE) |
| Phần cứng do dự án thiết kế: script CAD `wrist_6dof/wrist_cad.py` và `wrist_6dof/covers_cad.py`, file STEP và STL, lưới 3D, sơ đồ mạch | [CC BY-SA 4.0](LICENSE-HARDWARE) |
| Sách lắp ráp, hướng dẫn, ảnh và ảnh động | [CC BY-SA 4.0](LICENSE-HARDWARE) |
| three.js và phông Barlow đi kèm | Giấy phép riêng, liên kết ở trên |

Hai giấy phép này chỉ áp dụng cho phần do dự án tạo ra, không cấp quyền gì đối với thiết kế gốc của Mad Scientist, kể cả khi thiết kế đó xuất hiện trong ảnh dựng, sách lắp ráp hay lưới 3D đơn giản hoá.
