# Vision: phân loại vật bằng HALCON (MVTec)

Webcam cố định nhìn xuống bàn. HALCON tìm các vật nằm trên mặt bàn gỗ đen, đo vị trí, kích thước và màu, rồi kiểm tra móp méo qua viền ngoài. Máy tính sau đó gửi lệnh gắp và thả cho robot qua USB.

| Trạng thái | |
|---|---|
| Hình học camera → robot, lập kế hoạch gắp, kết nối robot | Đã viết, **14/14 kiểm thử đạt** (không cần camera) |
| Phần HALCON (`vision_halcon.py`) | Đã viết theo tài liệu HALCON, **chưa chạy với HALCON thật** |
| Chạy trên robot thật | Chưa làm |

---

## 1. Cài đặt

| Bước | Lệnh hoặc cách làm |
|---|---|
| 1. Cài HALCON và giấy phép | Theo khoá học. Biến môi trường trên máy đang trỏ tới `HALCON-24.11-Progress-Steady`, nhưng **thư mục cài đặt không còn**. Cần cài lại |
| 2. Gói Python khớp phiên bản HALCON | `pip install mvtec-halcon==24111.0.0` (HALCON 24.11.1). Phiên bản khác thì đổi số cho khớp |
| 3. Thư viện cổng nối tiếp | `pip install pyserial` |
| 4. Kiểm tra | `python -c "import halcon"` không báo lỗi |

Trước khi chạy, đóng digital twin nếu nó đang dùng cùng cổng USB. **Một cổng COM chỉ một chương trình mở được.** Digital twin vẫn dùng được qua Wi-Fi hoặc qua cổng Type-C còn lại của ESP32-S3.

---

## 2. Bố trí bàn làm việc

Đơn vị mm, trong hệ toạ độ robot: gốc ở chân trục J1, x hướng ra trước, y sang trái.

| Mục | Giá trị | Ghi chú |
|---|---|---|
| Vùng gắp | x 120–210, y −70…70 | Đặt vật trong vùng này. Xa hơn thì cánh tay không với tới ở độ cao di chuyển an toàn |
| Độ cao di chuyển ngang | ≥ 90 | Tự nâng lên bằng điểm thả cao nhất đã dạy |
| Tư thế chờ khi chụp ảnh | Tâm kẹp (55, −118, 90) | Cánh tay xoay sang phải, ra khỏi khung hình. Dạy lại được |
| Camera | Đặt thẳng trên vùng gắp, khoảng (180, 0, 450) | Đo bằng thước rồi ghi vào `CAMERA_POSITION_MM` trong `config.py` |
| Nền | Bàn gỗ đen, mờ | Vật sáng màu tách nền dễ. Vật đen hoặc xám đậm cần lót giấy trắng và đặt `OBJECT_POLARITY = "dark"` |

### Vật gắp được

| Điều kiện | Giới hạn | Lý do |
|---|---|---|
| Bề rộng theo hướng khép kẹp | ≤ 27 mm | Kẹp mở tối đa 35,5 mm, cần chừa 8 mm để bù sai số robot (~6 mm) |
| Chiều cao | ≥ 20 mm | Tâm hàm kẹp không xuống thấp hơn 17 mm so với mặt bàn |
| Khối lượng | ≤ 50 g | Giới hạn của servo |

**Hướng khép kẹp cố định.** Khi gắp thẳng từ trên xuống, hàm kẹp luôn khép theo hướng từ đế robot nhìn ra vật. Lý do: cánh tay chỉ có 5 khớp định vị, không còn bậc tự do nào để xoay kẹp quanh trục đứng.

Với vật dài, hãy đặt **cạnh hẹp quay về phía robot**. Nếu không gắp được vì lý do này, chương trình sẽ báo "turn it so its narrow side faces the robot".

**Hàm kẹp tụt xuống khi khép.** Tay kẹp dùng cơ cấu tay quay, nên lệnh `gripper` khép từ 35,5 mm về 13 mm làm đệm hàm kẹp đi xuống khoảng 19 mm. Từ 27 mm về 13 mm thì đi xuống khoảng 7 mm.

Bộ lập kế hoạch đã tính điểm này. Nó hạ kẹp đang mở tới vị trí cao hơn, để hàm kẹp chạm vật đúng độ cao gắp khi khép lại. Nếu tự viết lệnh gắp, hãy tính đến độ tụt này, nếu không hàm kẹp sẽ đâm xuống bàn.

---

## 3. Webcam bị mờ khi để gần

Webcam thường có khoảng lấy nét gần nhất khoảng 30–50 cm. Đặt gần hơn thì ảnh mờ, và không có cách xử lý ảnh nào lấy lại được chi tiết đã mất. Thứ tự nên thử:

| Cách | Tác dụng | Chi phí |
|---|---|---|
| **Đặt camera cao hơn**, tới khoảng cách nét nhất | Ảnh 2K (2560 px) phủ khoảng 600 mm ở độ cao 45 cm, tức **~0,25 mm/pixel**. Vẫn đủ đo vị trí và kích thước | Không |
| Chỉnh nét bằng số đo | `python sorter.py focus` in ra độ nét. Dịch camera hoặc xoay vòng lấy nét tới khi số này cao nhất | Không |
| Khoá lấy nét và phơi sáng | Ghi `ACQ_SETTINGS` trong `config.py`, với tên thông số lấy từ Image Acquisition Assistant của HDevelop. Ảnh sẽ giống nhau giữa các lần chụp | Không |
| Lấy trung bình nhiều khung | `FRAMES_TO_AVERAGE = 4`: giảm nhiễu (không chữa được mờ) | Không |
| Ánh sáng tán xạ đều | Giảm bóng đổ làm sai viền vật | Đèn bàn có sẵn |
| Đèn chiếu xiên thấp | Làm nổi vết móp trên bề mặt vật | Có thể phải mua, **hỏi người dùng trước** |
| Ống kính macro kẹp điện thoại | Cho phép đặt gần mà vẫn nét | **Tốn tiền, hỏi người dùng trước** |

**Nói thẳng:** với webcam này, vết móp hay méo nhỏ hơn khoảng 1–2 mm (4–8 pixel) sẽ khó phát hiện ổn định. Chương trình hiện chỉ bắt lỗi qua **hình dạng viền ngoài**: độ lồi (`convexity`) dưới `MIN_CONVEXITY = 0.93`, tức vật bị móp vào hoặc cong mép. Muốn phát hiện lỗi bề mặt cần ảnh nét hơn và ánh sáng xiên. Hướng nâng cao ở mục 7.

---

## 4. Quy trình chạy lần đầu

Chạy mọi lệnh trong thư mục `vision/`.

| Bước | Lệnh | Việc cần làm |
|---|---|---|
| 1. Chỉnh nét | `python sorter.py focus` | Đặt tờ A4 hiệu chỉnh lên bàn. Chỉnh camera tới khi độ nét cao nhất. Bấm Ctrl+C để thoát |
| 2. (Tuỳ chọn) Hiệu chỉnh méo ống kính | HDevelop → Calibration Assistant, với tấm hiệu chỉnh HALCON in ra giấy | Lưu thông số camera vào `calib/camera_params.dat`. Từ đó mọi ảnh được nắn méo trước khi xử lý. Nên làm nếu sai số ở bước 3 lớn hơn 2 mm |
| 3. Hiệu chỉnh camera → robot | `python calibrate_camera.py` | Tờ A4 sinh bởi `kinematics/calibrate.py sheet`, vết khuyết ôm sát vành đế. Bấm chuột vào tâm dấu T01 → T10 theo thứ tự. Chương trình in sai số từng dấu; **trung bình nên < 1 mm** |
| 4. Dạy màu | `python sorter.py teach-color red` | Mỗi lần đặt đúng **một** vật mẫu trong vùng gắp. Lặp lại cho từng màu |
| 5. Dạy điểm thả | Dùng digital twin đưa kẹp tới trên miệng sọt, rồi `python teach.py drop A --port COM5` | Lặp cho `B` và `REJECT`. Xem lại bằng `python teach.py list` |
| 6. Thử nhận diện | `python sorter.py detect` | Viền xanh lá: gắp được, ghi sọt sẽ thả. Viền đỏ: không gắp được, ghi lý do |
| 7. Chạy một vật | `python sorter.py run --port COM5 --once` | Đứng cạnh, tay đặt sẵn trên nút dừng |
| 8. Chạy liên tục | `python sorter.py run --port COM5` | Mỗi lần gắp một vật rồi chụp lại ảnh. Dừng khi vùng gắp trống hai lần liên tiếp |

Quy tắc phân loại nằm trong `config.py`:
- `SORT_RULES`: tên màu → tên sọt.
- Vật có lỗi và vật không nhận ra màu đi vào sọt `DEFAULT_DROP` (`REJECT`).
- Chiều cao từng loại vật ghi trong `OBJECT_HEIGHT_MM`; loại chưa khai báo dùng 20 mm.

**Hiệu chỉnh lại camera (bước 3) khi:** camera bị xê dịch, đổi tiêu cự hoặc lấy nét, hoặc robot bị dời chỗ.

---

## 5. Cách hoạt động

```
webcam ──► HALCON: trung bình 4 khung → nắn méo (nếu có) → kênh V của HSV
           → ngưỡng trong vùng gắp → tách từng vật → hình chữ nhật bao, màu, độ lồi
      ──► workcell.py: pixel → mm (homography) → bù thị sai theo chiều cao → chọn sọt
           → kiểm tra động học ngược, hướng khép kẹp, độ mở → chuỗi lệnh
      ──► robot_link.py: JSON qua USB 115200 baud → ESP32-S3
```

| Kỹ thuật | Lý do chọn |
|---|---|
| **Homography trên mặt bàn**, không dùng hand-eye calibration | Robot không phải di chuyển khi hiệu chỉnh, nên sai số servo ~6 mm không lọt vào kết quả hiệu chỉnh camera |
| Kênh V (độ sáng lớn nhất của R, G, B) | Vật xanh dương bão hoà cũng nổi rõ trên nền đen như vật trắng. Ảnh xám thông thường thì không |
| Ngưỡng tự động `max_separability` (giống Otsu) với mức sàn 60 | Tự thích nghi với ánh sáng, nhưng không tách nhầm vân gỗ khi bàn trống |
| Bù thị sai (parallax) | Mặt trên của vật cao 20 mm, cách tâm camera 100 mm, bị lệch khoảng 4,4 mm nếu không bù |
| Phân loại màu theo sắc độ | Bỏ ảnh hưởng của độ sáng, nên bóng đổ nhẹ không đổi kết quả |

### File

| File | Nội dung |
|---|---|
| `config.py` | Mọi thông số: vùng gắp, quy tắc phân loại, camera, ngưỡng |
| `workcell.py` | Hình học và lập kế hoạch gắp. Chỉ dùng numpy, không cần HALCON |
| `vision_halcon.py` | Camera, tìm vật, cửa sổ hiển thị (HALCON) |
| `calibrate_camera.py` | Hiệu chỉnh camera → robot |
| `teach.py` | Dạy điểm thả và tư thế chờ, lưu ở `calib/points.json` |
| `sorter.py` | Các lệnh `focus`, `detect`, `teach-color`, `snapshot`, `run` |
| `robot_link.py` | Kết nối USB với firmware |
| `tests/` | `python -m pytest -q` |

Dữ liệu hiệu chỉnh nằm trong `calib/` (homography, màu, điểm thả, thông số camera). Thư mục này riêng cho từng bàn làm việc.

---

## 6. Lỗi thường gặp

| Thông báo | Nguyên nhân và cách xử lý |
|---|---|
| `HALCON Python interface not found` | Chưa cài HALCON, hoặc gói `mvtec-halcon` khác phiên bản |
| `camera not calibrated` | Chạy `calibrate_camera.py` |
| `drop point A not taught yet` | Chạy `teach.py drop A --port COMx` |
| `object is 32 mm wide along the jaws` | Xoay vật cho cạnh hẹp hướng về robot |
| `object too low to grasp` | Vật thấp hơn 20 mm. Khai báo chiều cao đúng trong `OBJECT_HEIGHT_MM`, hoặc lót vật lên |
| `outside the pick zone` | Đặt vật vào vùng x 120–210, y −70…70 |
| Sai số hiệu chỉnh > 2 mm | Bấm lại cho chính xác, hoặc làm bước 2 (méo ống kính) |
| Robot gắp lệch đều một phía | Robot chưa được hiệu chỉnh (`kinematics/calibrate.py`), hoặc ghi sai `CAMERA_POSITION_MM` |

---

## 7. Hướng phát triển (chưa làm)

| Hướng | Công cụ HALCON | Ghi chú |
|---|---|---|
| Nhận dạng theo hình dạng thay vì màu | `create_shape_model`, `find_shape_model` | Hợp với chi tiết cơ khí có hình cố định |
| Phát hiện lỗi bề mặt | Deep Learning Anomaly Detection, hoặc so sánh với ảnh mẫu (`create_variation_model`) | Cần ảnh nét hơn. Kiểm tra giấy phép Deep Learning có trong bản HALCON của bạn không |
| Phân loại bằng học máy | `create_class_mlp` (đặc trưng hình dạng và màu), hoặc Deep Learning Classification | Gần với dự án cũ dùng mô hình Hugging Face, nhưng chạy trong HALCON |
| Bù sai số robot bằng camera | Dán dấu lên tay kẹp, đo độ lệch với vật trước khi hạ | Vượt được mức ~6 mm của servo |
| Thử nghiệm trong HDevelop trước | Mở ảnh lưu bằng `sorter.py snapshot`, dựng lại chuỗi xử lý ở mục 5 | Cách học HALCON tốt nhất: chỉnh tham số trực quan, rồi đưa sang Python |
