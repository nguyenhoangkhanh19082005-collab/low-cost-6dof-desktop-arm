# Firmware ESP32-S3 cho robot6dof

Firmware điều khiển 6 servo, giải động học ngay trên ESP32-S3 và phục vụ giao diện digital twin qua Wi-Fi. Cùng một giao thức JSON chạy trên cổng USB (cho ROS 2) và WebSocket (cho trình duyệt), chi tiết ở [PROTOCOL.md](PROTOCOL.md).

## 1. Tình trạng

| Hạng mục | Trạng thái |
|---|---|
| Biên dịch PlatformIO (espressif32 6.9.0, Arduino core 2.x) | **Đã kiểm chứng**: không cảnh báo, RAM 17 %, Flash 28 % |
| Biên dịch Arduino IDE (core esp32 3.3.7) | **Đã kiểm chứng**: `robot6dof` và `set_90`, không lỗi |
| Khôi phục mất điện, mất nguồn servo, nút dừng (`robot.cpp`) | **Đã kiểm chứng** trên máy tính với đồng hồ và flash giả lập |
| Động học C++ so với mô hình Python | **Đã kiểm chứng** trên 1 398 vectơ: sai số FK 7,9·10⁻⁵ mm (float) |
| Ảnh LittleFS chứa giao diện (1,23 MB nén) | **Đã kiểm chứng**: dựng được, chiếm 24 % phân vùng |
| Chạy trên ESP32-S3 thật, servo thật | **Chưa kiểm chứng** (chưa lắp phần cứng) |

## 2. Đấu dây

| Tín hiệu | Chân ESP32-S3 | Ghi chú |
|---|---|---|
| Servo J1 đế (MG996R) | GPIO11 | dây cam/vàng |
| Servo J2 vai (MG996R) | GPIO12 | |
| Servo J3 khuỷu (MG996R) | GPIO13 | |
| Servo J4 xoay cổ tay (MG90S) | GPIO14 | |
| Servo J5 gập cổ tay (MG90S) | GPIO15 | |
| Servo J6 kẹp (MG90S) | GPIO16 | |
| Nút dừng | GPIO0 (nút BOOT trên mạch) | bấm: dừng; giữ 2 s: về PARK |
| GND servo | GND ESP32 | **bắt buộc nối chung mass** |

Nguồn: tổ ong 12 V 20 A → mạch hạ áp ~6 V cho 6 servo. ESP32-S3 cấp qua cổng USB (laptop, hoặc cốc sạc USB khi chạy Wi-Fi độc lập).

Mức tín hiệu 3,3 V của ESP32-S3 điều khiển được MG996R và MG90S. Nếu một servo rung khi đứng yên, thêm tụ 470–1000 µF / 10 V sát đầu nối nguồn servo.

**Sơ đồ mạch và cách hàn board lỗ:** [`SO_DO_MACH_DIEN_ROBOT_6DOF.pdf`](../SO_DO_MACH_DIEN_ROBOT_6DOF.pdf), sinh bởi `hardware/make_wiring_docs.py`. Mạch chỉ dùng điện trở, gồm 5 trang:

| Trang | Nội dung |
|---|---|
| 1 | Sơ đồ khối và đường nguồn |
| 2 | Sơ đồ nguyên lý |
| 3 | Board lỗ 9 × 7 cm, mặt linh kiện |
| 4 | Board lỗ, mặt hàn |
| 5 | Linh kiện, thứ tự hàn, đo kiểm |

Mỗi đường tín hiệu servo có:

- một điện trở 330 Ω nối tiếp, bảo vệ chân GPIO;
- một điện trở 10 kΩ kéo xuống GND, để servo không giật khi ESP32 đang khởi động.

Board có sẵn cầu chia 10 kΩ / 3,3 kΩ vào GPIO10 để đo điện áp servo. Sau khi hàn, bật bằng `kVbusSensePin = 10` trong `config.h` rồi nạp lại firmware.

ESP32-S3 luôn lấy điện qua USB, **không nối 6 V vào chân 5V**. Vì vậy servo có kéo dòng mạnh, kể cả khi mạch không có tụ, cũng không làm ESP32 khởi động lại.

### Phần cứng tuỳ chọn (mặc định: không lắp)

Bật bằng cách sửa `include/config.h` rồi biên dịch lại.

| Tuỳ chọn | Hằng số | Cách lắp | Tác dụng |
|---|---|---|---|
| Đo điện áp nguồn servo | `kVbusSensePin` | cầu chia 10 kΩ / 3,3 kΩ từ đường 6 V vào GPIO10 | Phát hiện mất nguồn servo trong ~30 ms, lưu trạng thái ngay |
| Đọc góc thật của servo | `kFeedbackPins` | hàn dây từ chân giữa biến trở trong servo, qua cầu chia 10 kΩ / 10 kΩ, vào GPIO1–9 | Biết vị trí thật khi khởi động; digital twin hiện bóng xanh ngọc |
| Ngắt nguồn servo | `kServoPowerPin` | MOSFET logic-level hoặc relay trên đường 6 V, điều khiển từ GPIO21 | Tắt hẳn servo khi về PARK |

Hai tuỳ chọn đầu chỉ cần điện trở và dây. Mục đọc góc phải mở vỏ servo, nên chỉ làm khi thật cần.

## 3. Nạp firmware và giao diện

**Dùng Arduino IDE:** làm theo [HUONG_DAN_NAP_VA_CHAY_ROBOT.md](../HUONG_DAN_NAP_VA_CHAY_ROBOT.md). Sketch ở `arduino/robot6dof`, sinh từ mã nguồn trong thư mục này bằng `make_arduino_sketch.py`. Sketch `arduino/set_90` đưa servo về 90° để lắp.

**Dùng PlatformIO:**

```powershell
pip install platformio
python digital_twin/build.py           # nén giao diện vào firmware/data
cd firmware
pio run -t upload                      # nạp firmware
pio run -t uploadfs                    # nạp giao diện vào LittleFS
pio device monitor                     # xem nhật ký, 115200 baud
```

Lần biên dịch đầu tải bộ công cụ ESP32 (~7 phút). Các lần sau mất khoảng 15 giây.

## 4. Hai chế độ điều khiển: USB và Wi-Fi

Hai chế độ chạy cùng lúc, không cần nạp lại firmware để đổi. Chọn chế độ ở thanh trên cùng của giao diện.

| Chế độ | Cách nối | Mở giao diện |
|---|---|---|
| **USB** | Cáp Type-C từ laptop vào mạch ESP32-S3. Cắm cổng nào cũng được: firmware nghe cả cổng `UART` (qua chip chuyển USB) lẫn cổng `USB` (USB gốc của ESP32-S3) | Nhấp đúp `digital_twin/MO_GIAO_DIEN.cmd`, mở bằng **Chrome hoặc Edge**, bấm **USB**, chọn cổng COM của robot. Lần sau giao diện tự nối lại |
| **Wi-Fi** (robot tự phát) | Laptop hoặc điện thoại vào mạng `robot6dof`, mật khẩu `robot6dof` | `http://192.168.4.1` (giao diện nạp sẵn trong ESP32) |
| **Wi-Fi** (mạng nhà) | Gửi `{"cmd":"set_wifi","ssid":"...","pass":"..."}` một lần rồi khởi động lại | `http://robot6dof.local` |

Chế độ USB dùng Web Serial, chỉ có trên Chrome và Edge, và chỉ khi giao diện mở từ chính laptop (`http://127.0.0.1`). Firefox và trang tải từ robot qua Wi-Fi không dùng được USB.

**Khi dùng USB:**

- Đóng PlatformIO monitor, Arduino Serial Monitor trước. Mỗi cổng COM chỉ một chương trình mở được.
- ROS 2 dùng đúng cổng và giao thức này (xem `docs/ROS2.md`).
- Nếu mạch tự khởi động lại mỗi lần bấm USB, hãy cắm sang cổng `USB` của mạch. Giao diện nhả cả RTS (chân reset) và DTR (chân BOOT), nhưng điều này **chưa thử trên mạch thật**.
- **Nối chung GND** giữa ESP32 và nguồn servo vẫn bắt buộc.

**Đổi mật khẩu Wi-Fi riêng** (`kApPassword` trong `config.h`) trước khi dùng ở nơi đông người.

## 5. Quy trình khởi động và tắt máy

1. **Trước khi cấp điện**, đưa cánh tay bằng tay về gần tư thế PARK: tay gập về phía trước, kẹp chúc xuống, tì nhẹ lên mặt bàn trước đế (xem `kinematics/out/tu_the_park_ready.png`). Sau lần tắt máy đúng cách, cánh tay đã nằm sẵn ở đó.
2. Cấp điện. Firmware bật từng servo một, cách nhau 250 ms, theo thứ tự J6 → J1, để dòng khởi động không dồn vào một lúc.
3. Dùng bình thường.
4. Tắt máy: bấm **Về PARK rồi tắt servo** trong giao diện (lệnh `shutdown`). Firmware ghi "tắt đúng cách" vào bộ nhớ flash. Sau đó mới rút điện.

### Tư thế PARK: gập thấp, mặt bàn làm phanh

| Thông số | Giá trị |
|---|---|
| Góc khớp J1–J5 | 0°, 25°, 42°, 0°, −10° |
| Góc servo J1–J6 | 90°, 115°, 132°, 90°, 80°, 90° |
| Tâm kẹp | x = 111 mm, z = 40 mm; điểm thấp nhất của kẹp cách bàn 25 mm |
| Tải trọng lực khi giữ | J2 8 %, J3 3 %, J5 2 % mô-men kẹt |

MG996R và MG90S **không có phanh**, và hộp số bánh răng thẳng không tự hãm, nên khi mất điện cánh tay có thể trôi. Ở tư thế gập thấp, nó chỉ sụp tối đa khoảng 25 mm rồi tì lên mặt bàn. Khi có điện lại, servo chỉ cần nhấc kẹp lên một đoạn ngắn.

Khoảng hở 25 mm được để lại có chủ đích. Trước khi hiệu chỉnh, sai số servo có thể tới vài chục mm. Nếu để sát bàn hơn, kẹp có thể bị lệnh ép xuống bàn và làm J2 kẹt, nóng. Sau lần chạy đầu tiên, hãy nhìn kẹp ở PARK: nếu nó chạm bàn, chỉnh TRIM của J2 trước khi dùng tiếp.

## 6. Mất điện đột ngột

### Servo RC không "mất góc"

Mỗi servo có biến trở bên trong và tự quay tới đúng góc ứng với độ rộng xung nhận được. Vì vậy, sau khi có điện lại, cùng một lệnh vẫn cho cùng một góc. Hiệu chỉnh (`calibration`) được lưu trong flash nên cũng không mất.

**Vấn đề thật sự có hai:**

| Vấn đề | Nguyên nhân | Cách firmware xử lý |
|---|---|---|
| Cánh tay sụp xuống khi mất điện, rồi giật mạnh khi có điện lại | Servo RC không báo được vị trí, nên vừa có xung là lao về góc được lệnh với tốc độ tối đa | Lệnh đầu tiên sau khi khởi động là **tư thế cuối cùng đã lưu**, không phải một tư thế cố định, nên quãng giật ngắn nhất có thể. Bật từng servo một (J6 → J1). Nếu có đọc góc thật thì bắt đầu từ góc đo được, không giật. |
| Công việc dở dang (đang chạy chương trình, đang kẹp vật) | Firmware không biết đã làm tới đâu | Lưu phiên làm việc vào flash: tư thế lệnh, bước chương trình, cờ "tắt đúng cách". Ghi mỗi 2 s khi đang chạy, và ghi ngay khi có thay đổi lớn. |

### Sau khi có điện lại

Nếu lần tắt trước **không** đúng cách, robot vào chế độ **Chờ xử lý mất điện** và từ chối mọi lệnh di chuyển. Giao diện hiện ba lựa chọn:

| Lựa chọn | Lệnh | Robot làm gì |
|---|---|---|
| Tiếp tục chương trình | `recover` / `resume` | Nhấc kẹp lên 40 mm, rồi chạy tiếp từ bước đang làm dở |
| Nhấc lên và về PARK | `recover` / `park` | Nhấc kẹp lên 40 mm, rồi về PARK |
| Bỏ qua | `recover` / `dismiss` | Giữ nguyên tư thế, chờ lệnh mới |

Việc nhấc lên trước giúp kẹp không kéo lê vật hay cạ mặt bàn.

### Giới hạn cần biết

- Khi không lắp mạch đo điện áp, tư thế lưu có thể cũ tới 2 s. Nếu mất điện giữa một động tác nhanh, cú giật lúc khởi động có thể dài hơn. Lắp cầu chia điện áp (2 điện trở) để lưu ngay lúc mất điện.
- **Khi ESP32 lấy điện từ laptop qua USB**, mất điện nguồn tổ ong chỉ làm tắt servo, còn ESP32 vẫn chạy. Nếu không lắp cầu chia đo điện áp, firmware không biết servo đã mất điện. Nó vẫn tiếp tục chương trình, và khi điện về thì servo lao thẳng tới góc đang lệnh. Vì vậy **nên lắp cầu chia 10 kΩ / 3,3 kΩ** (2 điện trở) khi dùng USB. Có cầu chia, firmware dừng ngay, ngừng phát xung, và khi nguồn trở lại thì bật từng servo một rồi chờ bạn chọn cách khôi phục như mục trên.
- Muốn ESP32 kịp lưu thì nó phải còn điện lâu hơn servo vài chục ms. Cấp ESP32 từ mạch hạ áp riêng, thêm diode và tụ 1000 µF ở đầu vào 5 V của ESP32.
- Flash chịu khoảng 100 000 lần xoá. Với nhịp ghi 2 s khi đang chạy, phân vùng NVS dùng được khoảng 6 năm nếu robot chạy 4 giờ mỗi ngày.
- Vật đang kẹp có thể rơi khi mất điện. Firmware không biết điều này.

## 7. Mã nguồn

| File | Nội dung |
|---|---|
| `include/config.h` | Chân, tốc độ, Wi-Fi |
| `lib/robot_kinematics/` | Động học closed-form, va chạm, trọng lực (sinh dữ liệu bằng `kinematics/export_targets.py`) |
| `src/servo_output.*` | Xung PWM 50 Hz bằng LEDC 14 bit |
| `src/motion.*` | Hàng đợi chuyển động, nội suy min-jerk, giới hạn tốc độ, kiểm tra va chạm mỗi chu kỳ |
| `src/persist.*` | Lưu phiên, hiệu chỉnh, Wi-Fi vào NVS |
| `src/robot.*` | Máy trạng thái: khởi động, khôi phục, chương trình, nút bấm, giám sát nguồn |
| `src/protocol.*` | Giao thức JSON |
| `src/net.*` | Wi-Fi, máy chủ web, WebSocket |
| `test/host/` | Kiểm thử trên máy tính: động học C++, bộ điều khiển chuyển động (`motion.cpp`, đối chiếu với bản JS) và khôi phục mất điện (`robot.cpp`): `python test/host/run_host_test.py` |
