# Hướng dẫn nạp bằng Arduino IDE và chạy robot lần đầu

Làm lần lượt từ trên xuống. Chưa bước nào dưới đây được thử trên robot thật: chương trình đã biên dịch được với đúng Arduino IDE core esp32 3.3.7 và đạt mọi kiểm thử trên máy tính, nhưng **hãy luôn để tay gần công tắc nguồn servo ở những lần chạy đầu**.

## 1. Hai chương trình cần nạp

| Thứ tự | Sketch | Dùng khi nào |
|---|---|---|
| 1 | `firmware/arduino/set_90/set_90.ino` | **Trước và trong khi lắp.** Đưa servo về 90° để gắn horn, thử từng servo |
| 2 | `firmware/arduino/robot6dof/robot6dof.ino` | **Sau khi lắp xong.** Firmware chính của robot |

> **Không nạp firmware chính khi chưa lắp xong.** Nó đưa servo về tư thế PARK (90/115/132/90/80/90°), không phải 90°. Gắn horn lúc đó sẽ lệch.

## 2. Chuẩn bị Arduino IDE (một lần)

1. **Boards Manager:** cài `esp32` của Espressif Systems. Máy này đã có bản 3.3.7.
2. **Library Manager:** cài đúng hai thư viện sau. `set_90` không cần thư viện nào.

| Thư viện | Tác giả | Bản đã thử | Trên máy này |
|---|---|---|---|
| `ArduinoJson` | Benoit Blanchon | 7.4.3 | đã có |
| `WebSockets` | Markus Sattler | 2.7.3 | **chưa có, cần cài** |

3. Mở sketch, chọn **Tools → Board → esp32 → ESP32S3 Dev Module**, rồi đặt:

| Mục trong menu Tools | Giá trị |
|---|---|
| USB CDC On Boot | **Disabled** |
| USB Mode | **Hardware CDC and JTAG** |
| Flash Size | **8MB (64Mb)** |
| Partition Scheme | **Custom** (IDE tự lấy `partitions.csv` cạnh sketch) |
| PSRAM | **Disabled** |
| Upload Mode | UART0 / Hardware CDC |
| Port | cổng COM của mạch |

Các mục khác để mặc định. Cài đặt này dùng chung cho cả hai sketch.

**Kiểm tra dung lượng flash:** nhìn chữ khắc trên vỏ kim loại của module. `N8` hoặc `N8R2`/`N8R8` là 8 MB; `N16R8` là 16 MB và vẫn dùng được cài đặt trên. `N4` chỉ có 4 MB, **không** chạy được bảng phân vùng này.

Lần biên dịch đầu mất vài phút, các lần sau dưới một phút.

## 3. Đưa servo về 90° và lắp

1. Chỉnh mạch hạ áp đúng **6,0 V** bằng đồng hồ **trước khi** cắm servo. Nối chung GND giữa nguồn servo và ESP32.
2. Cắm cáp USB vào cổng ghi **UART** (hoặc `COM`), nạp `set_90`.
3. Mở Serial Monitor: **115200 baud**, kiểu xuống dòng **New Line**.

| Gõ | Kết quả |
|---|---|
| `90` | cả 6 servo về 90° |
| `3 100` | servo J3 tới 100° |
| `off` | ngừng phát xung, servo thả lỏng |

4. Gắn horn khi servo đang ở 90°, theo `HUONG_DAN_LAP_RAP_ROBOT_6DOF.pdf`.
5. Lắp xong, thử chiều quay từng khớp với bước nhỏ, ví dụ `2 95`. Ghi lại khớp nào quay ngược so với bảng chiều dương ở mục 2 của `kinematics/README.md`.

Chân tín hiệu: J1 → GPIO11, J2 → 12, J3 → 13, J4 → 14, J5 → 15, J6 → 16. Đối chiếu với chữ in trên mạch của bạn trước khi hàn.

## 4. Nạp firmware chính

1. Tắt nguồn 6 V của servo.
2. Nạp `robot6dof.ino`.
3. (Tuỳ chọn, chỉ cần cho Wi-Fi) Nạp giao diện web: đóng Serial Monitor, nhấp đúp `firmware/arduino/NAP_GIAO_DIEN_WEB.cmd`, nhập cổng COM. Điều khiển qua USB không cần bước này.
4. **Vẫn tắt nguồn 6 V.** Nhấp đúp `digital_twin/MO_GIAO_DIEN.cmd`, mở bằng Chrome hoặc Edge, bấm **USB**, chọn cổng COM.
5. Thẻ **Hệ thống → Hiệu chỉnh servo**: khớp nào quay ngược ở mục 3 thì chọn **ngược**, bấm **Lưu vào robot**. Phải làm trước khi cấp 6 V, nếu không khớp đó sẽ quay sai hướng ngay lúc khởi động. Xong thì rút USB.
6. Đưa cánh tay bằng tay về gần PARK: gập về trước, kẹp chúc xuống, cách bàn khoảng 25 mm (xem `kinematics/out/tu_the_park_ready.png`).
7. Bật nguồn 6 V **rồi mới** cắm USB cho ESP32. Servo bật lần lượt J6 → J1. Mở lại giao diện.

Nút dừng: nút **Dừng** hoặc phím cách trong giao diện; nút **BOOT** trên mạch (giữ 2 giây: về PARK).

## 5. Thứ tự chạy thử

| Bước | Làm gì | Đạt khi |
|---|---|---|
| 1 | Di chuyển từng khớp 5° và so với mô hình 3D | Cánh tay thật quay cùng chiều với mô hình |
| 2 | Nhìn kẹp ở PARK. Kẹp chạm bàn thì chỉnh TRIM của J2 | Kẹp cách bàn khoảng 25 mm, J2 không rung, không nóng |
| 3 | Di chuyển từng khớp ±10° | Không kẹt dây, không va |
| 4 | Thẻ **Hệ thống**: bấm về READY, sau đó **Về PARK** | Chuyển động êm |
| 5 | Hiệu chỉnh TRIM và SCALE theo mục 6 của `kinematics/README.md` | Sai số từ khoảng 41 mm xuống khoảng 6 mm |
| 6 | Ghi 3–4 điểm, chạy chương trình không tải | Lặp lại đúng đường đi |
| 7 | Gắp vật nhẹ, rồi tăng dần tới tối đa 50 g | Vật không rơi |
| 8 | Rút nguồn khi đang chạy chương trình, cắm lại | Giao diện hỏi cách tiếp tục và nhớ đúng bước |

Tắt máy: bấm **Về PARK rồi tắt servo**, chờ dừng hẳn rồi mới rút điện.

## 6. Bật cầu chia đo điện áp (nên làm)

Board trong `SO_DO_MACH_DIEN_ROBOT_6DOF.pdf` có sẵn cầu chia 10 kΩ / 3,3 kΩ vào GPIO10. Hàn xong thì sửa `kVbusSensePin = -1` thành `10` trong **cả hai** file `firmware/arduino/robot6dof/config.h` và `firmware/include/config.h`, rồi nạp lại.

Khi mất nguồn 6 V mà ESP32 vẫn có điện từ USB, firmware sẽ dừng và ngừng phát xung. Nguồn trở lại thì servo bật từng cái một, không lao cùng lúc. Nếu cắm USB trước khi bật nguồn servo, firmware cũng chờ có nguồn rồi mới bật servo.

**Chưa hàn cầu chia thì phải để `-1`**, nếu không robot sẽ từ chối di chuyển vì tưởng không có nguồn.

## 7. Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `WebSocketsServer.h: No such file` | Chưa cài thư viện `WebSockets` của Markus Sattler |
| `Set Tools > USB Mode to...` | Đặt USB Mode = Hardware CDC and JTAG |
| Nạp báo `Failed to connect` | Giữ BOOT, bấm RESET, thả BOOT, nạp lại. Thử cáp USB khác (nhiều cáp chỉ sạc) |
| Không thấy cổng COM | Thử cổng Type-C còn lại; cài driver CP210x hoặc CH343 tuỳ chip trên mạch |
| Mạch khởi động lại liên tục, báo lỗi `partition` hoặc `flash` | Sai Flash Size hoặc module chỉ có 4 MB |
| Serial Monitor trống | Cáp phải ở cổng **UART**, tốc độ 115200 |
| Giao diện không mở được cổng USB | Đóng Serial Monitor: mỗi cổng COM chỉ một chương trình dùng được |
| Vào `192.168.4.1` báo `Not found` | Chưa nạp giao diện web (mục 4, bước 3) |
| Servo rung, ESP32 mất kết nối khi servo chạy | Thiếu GND chung, dây nguồn servo quá mảnh, hoặc điện áp tụt dưới 5 V |
| Servo nóng khi đứng yên | Tắt nguồn ngay. Khớp đang bị kẹt hoặc TRIM sai |
| Báo "Nguồn 6 V của servo đang tắt" dù có nguồn | `kVbusSensePin` bật nhưng cầu chia chưa nối |

## 8. Muốn sửa code

Mã gốc nằm ở `firmware/src`, `firmware/include`, `firmware/lib`. Thư mục `firmware/arduino/robot6dof` được **sinh ra** từ đó: sửa bản gốc, chạy `python firmware/make_arduino_sketch.py`, rồi nạp lại. Sửa giao diện trong `digital_twin/` thì chạy `python firmware/make_web_image.py`.
