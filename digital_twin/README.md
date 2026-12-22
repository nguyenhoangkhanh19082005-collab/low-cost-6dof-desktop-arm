# Digital twin 3D cho robot6dof

Giao diện web để quan sát và điều khiển cánh tay. Mô hình 3D lấy từ CAD thật của robot. Giao diện chạy được **ngay cả khi chưa có phần cứng**: bộ mô phỏng trong trình duyệt dùng cùng giao thức, cùng giới hạn tốc độ và cùng cách kiểm tra va chạm như firmware.

## 1. Mở giao diện

Thanh trên cùng có ba chế độ: **Mô phỏng**, **USB**, **Wi-Fi**.

| Trường hợp | Cách mở |
|---|---|
| Chưa có robot | Nhấp đúp `MO_GIAO_DIEN.cmd` (cần Python), chọn **Mô phỏng** |
| Điều khiển qua cáp Type-C | Nhấp đúp `MO_GIAO_DIEN.cmd`, mở bằng **Chrome hoặc Edge**, bấm **USB**, chọn cổng COM của robot |
| Điều khiển qua Wi-Fi của robot | Vào mạng `robot6dof`, mở `http://192.168.4.1`. Giao diện được nạp sẵn trong ESP32 |
| Laptop điều khiển qua Wi-Fi nhà | Nhấp đúp `MO_GIAO_DIEN.cmd`, bấm **Wi-Fi**, địa chỉ `ws://robot6dof.local:81/` (sửa ở **Hệ thống → Kết nối**) |

Không mở trực tiếp `index.html` bằng cách nhấp đúp: trình duyệt chặn module JavaScript khi chạy từ `file://`.

## 2. Các thẻ điều khiển

| Thẻ | Dùng để |
|---|---|
| Khớp | Kéo thanh trượt J1–J5 và độ mở kẹp. Bóng **màu hổ phách** là tư thế xem trước; bấm **Thực hiện** để robot đi tới đó. Bật **Điều khiển trực tiếp** thì robot đi theo thanh trượt ngay. Thanh dưới mỗi khớp là tải trọng lực so với mô-men kẹt của servo |
| Toạ độ | Nhập X, Y, Z của tâm kẹp và hướng kẹp. Giao diện giải động học ngay và báo trước nếu điểm ngoài tầm, vượt giới hạn hoặc sẽ va chạm. Bật **Chọn điểm trên mặt bàn** rồi bấm lên lưới để lấy toạ độ. **Di chuyển** đi theo không gian khớp; **Đi thẳng tới điểm** giữ tâm kẹp trên đường thẳng |
| Chương trình | Ghi lần lượt các tư thế, chọn đi thẳng hoặc dừng ở từng điểm, rồi chạy một lần hoặc lặp |
| Hệ thống | PARK, READY, tắt và bật servo, hiệu chỉnh servo, kết nối, trạng thái chi tiết. Ở chế độ mô phỏng có nút **Giả lập mất điện** để thử quy trình khôi phục |

Nút **Dừng** (hoặc phím Space) luôn ở góc trên bên phải. Nút này cũng xoá trạng thái lỗi.

Khi đường đi thẳng tới đích quét qua đế, robot **tự đi vòng**: nâng tay lên, xoay đế khi tay đang ở trên cao, rồi hạ xuống đích. Giao diện báo trước bằng dòng chữ màu hổ phách.

Vòng nét đứt trên mặt bàn là vùng gắp được từ trên xuống: bán kính 101–244 mm tính từ trục J1.

## 3. Ký hiệu màu

| Màu | Ý nghĩa |
|---|---|
| Màu in thật của chi tiết | Tư thế **đã ra lệnh** cho servo |
| Bóng hổ phách | Tư thế xem trước, chưa thực hiện |
| Bóng đỏ | Tư thế xem trước bị chặn: chạm bàn, đâm vào đế hoặc không có đường đi an toàn. Lý do ghi ngay dưới các thanh trượt |
| Bóng xanh ngọc | Tư thế **đo được** từ biến trở servo. Chỉ có khi lắp mạch phản hồi (xem `firmware/README.md`) |

Servo RC thường không báo được góc thật. Nếu không lắp mạch phản hồi, mô hình 3D hiển thị góc đã ra lệnh, không phải góc thật. Sai lệch thực tế khoảng 6 mm sau hiệu chỉnh, như đã nêu trong `kinematics/README.md`.

## 4. Cấu trúc và kiểm thử

| File | Nội dung |
|---|---|
| `js/kinematics.js` | Động học, va chạm, trọng lực, chuyển từ `kinematics/kinematics.py` |
| `js/robot_data.js` | Dữ liệu hình học, sinh bởi `kinematics/export_targets.py` |
| `js/sim.js` | Bộ mô phỏng firmware |
| `js/link.js` | Kết nối Wi-Fi (WebSocket) tới ESP32 |
| `js/serial.js` | Kết nối USB (Web Serial) tới ESP32 |
| `js/scene.js` | Cảnh 3D (three.js 0.170) |
| `js/app.js` | Bảng điều khiển |
| `meshes_public/` | Lưới 3D đi kèm kho, bốn chi tiết gốc của tác giả được thay bằng khối đơn giản hoá (xem [`docs/ORIGINAL_FILES.md`](../docs/ORIGINAL_FILES.md)) |
| `meshes/` | Lưới 3D đầy đủ, rút gọn còn 64 000 tam giác. Không có trong Git, sinh bởi `kinematics/export_twin_meshes.py` khi có file gốc. Giao diện tự ưu tiên thư mục này |
| `build.py` | Nén giao diện vào `firmware/data/` để nạp vào ESP32 |

```powershell
node digital_twin/test/test_kinematics.mjs   # 1 398 phép so sánh với mô hình Python
node digital_twin/test/test_sim.mjs          # 31 kiểm tra luồng: READY, đường thẳng, chương trình, mất điện, kéo trực tiếp, đi vòng
node digital_twin/test/test_serial.mjs       # 8 kiểm tra kết nối USB với cổng giả lập
```

Sau khi đổi CAD: chạy lại `kinematics/export_targets.py`, `kinematics/export_twin_meshes.py` và `digital_twin/build.py`.

three.js (giấy phép MIT, `vendor/THREE_LICENSE.txt`) và phông Barlow (SIL OFL) được đóng gói kèm để giao diện chạy không cần Internet.
