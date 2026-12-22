# Đề xuất: Cánh tay robot 6 bậc tiết kiệm chi phí (MG996R + MG90S)

> Tài liệu được lập ngày 17/12/2026, dựa trên tài nguyên trong thư mục này (STL, schematic, code của tác giả kênh *Mad Scientist*, video "How I Built This 3D Printed Robotic Arm").
> Giá linh kiện là **ước tính** theo mặt bằng giá linh kiện tại Việt Nam (Shopee, hshop, Linh Kiện Cầu Giấy…). Hãy kiểm tra lại giá trước khi mua.

---

## 1. Tài nguyên của tác giả thực chất là gì?

| Hạng mục | Thực tế trong thư mục | Hệ quả cho dự án 6 bậc của bạn |
|---|---|---|
| **Cơ khí (STL)** | 5 chi tiết: Base, Waist, Arm 01, Arm 02 v3, Arm 03. Cao ~27 cm, đế Ø121 mm. Tổng thể tích nhựa (đặc) ~295 cm³. | Đây là tay **4 bậc** (xoay đế, vai, khuỷu, cổ tay gập), **chưa có gripper**. Muốn 6 bậc phải thiết kế thêm cụm cổ tay + kẹp. |
| **Code** | `robotic_arm_4ax_code.ino`: dạy bằng chiết áp rồi phát lại (record & play), **4 servo**. | Không dùng thẳng cho 6 trục được (xem mục 5). |
| **Mạch** | Arduino Nano, 7 cổng servo (D3, D5, D6, D7, D9, D10, D11), 7 cổng chiết áp, nguồn servo qua **LM338** (ổn áp tuyến tính), 7809, relay, 2 nút bấm. | Mạch đã có sẵn đủ cổng cho 6 servo, nhưng phần nguồn tốn tiền và tỏa nhiều nhiệt (xem mục 4). |

Ước lượng theo thể tích: model ráp hoàn chỉnh lớn hơn tổng các chi tiết ~116 cm³, gần đúng bằng thể tích **3 × MG996R + 1 × MG90S**. Vậy nhiều khả năng tác giả dùng MG996R cho đế/vai/khuỷu và MG90S cho cổ tay. Cấu hình này khớp với hướng đi bên dưới.

---

## 2. Quyết định quan trọng nhất: chỉ mua MG996R bản **180°**

**Không dùng MG996R 360° cho khớp robot.** Bản 360° là servo quay liên tục: lệnh PWM chỉ điều khiển **tốc độ và chiều quay**, servo **không biết nó đang ở góc nào**. Muốn dùng làm khớp thì phải gắn thêm encoder và viết vòng điều khiển riêng, tốn tiền hơn và khó hơn hẳn.
→ Mua **MG996R 180°** và **MG90S 180°**.

---

## 3. Phân bổ servo cho từng khớp (đã kiểm tra mô-men)

Kiểm tra ở trường hợp xấu nhất: tay duỗi thẳng nằm ngang. Chiều dài khâu: vai→khuỷu 12 cm, khuỷu→cổ tay 10 cm, cổ tay→đầu kẹp 7 cm (tầm với ~29 cm, gần với kích thước tay của tác giả). Vật nặng 50 g.

| Khớp | Servo | Mô-men cần | Mô-men servo (stall) | Đánh giá |
|---|---|---|---|---|
| J1 – Xoay đế | MG996R | Nhỏ, nếu có **ổ bi đỡ** | 9.4 kg·cm @4.8V / 11 @6V | ✅ Bắt buộc có ổ bi để trục servo không phải đỡ cả cánh tay |
| J2 – Vai | MG996R | **4.5 kg·cm** (3.0 khi không tải) | 11 @6V | ⚠️ ~40% stall. Đủ để chạy, nhưng hàng clone thường yếu hơn thông số → **thêm lò xo cân bằng** |
| J3 – Khuỷu | MG996R | 1.9 kg·cm | 11 @6V | ✅ Dư nhiều |
| J4 – Xoay cổ tay | MG90S | Rất nhỏ | ~1.8–2.2 | ✅ |
| J5 – Gập cổ tay | MG90S | 0.44 kg·cm (0.67 với vật 100 g) | ~1.8–2.2 | ✅ ~25–35% |
| J6 – Kẹp | MG90S | Nhỏ | ~1.8–2.2 | ✅ |

**Kết luận:** 3 × MG996R + 3 × MG90S là cấu hình hợp lý về giá và mô-men, với tải ≤ 50–100 g. Muốn tay dài hơn hoặc kẹp nặng hơn thì phải thêm lò xo/đối trọng cho khớp vai, **chưa cần** nâng cấp lên servo 20–25 kg (DS3218), loại đắt gấp 2–3 lần.

> Thông số MG90S ngoài thị trường không thống nhất (1.8–2.8 kg·cm). Thiết kế với giá trị thấp 1.8 kg·cm cho an toàn.

---

## 4. Ba điểm giúp tiết kiệm nhiều nhất

### 4.1. Bỏ LM338, dùng nguồn xung 5–6V
Mạch của tác giả hạ áp cho servo bằng LM338, loại ổn áp **tuyến tính**. Ví dụ hạ 12V xuống 6V ở dòng 3A thì phần điện năng thừa, khoảng **18W**, biến thành nhiệt. Mạch dùng 2 LM338 mắc song song mà không có điện trở cân dòng, nên 2 IC chia dòng không đều.
→ Dùng **nguồn tổ ong 5V 10A** (~170–220k). Phần lớn loại này có biến trở chỉnh áp, nên vặn lên ~5.8–6.0V để servo khỏe hơn ~15%. Rẻ hơn, mát hơn, đơn giản hơn.

Ngân sách dòng điện: MG996R kẹt có thể kéo tới ~2.5A mỗi con, còn khi chạy bình thường là 0.5–0.9A. Nguồn 10A dư cho 6 servo. Thêm **tụ 1000–2200 µF** sát rail servo để chống sụt áp khi khởi động.

### 4.2. Không cần PCA9685, không cần đặt PCB
- Với 6 servo, **ESP32** hoặc Arduino Nano điều khiển trực tiếp được, không cần mạch PCA9685 (~70–90k).
- Hàn trên **board đục lỗ** (~20k) thay vì đặt PCB JLCPCB. Tiền mạch thì rẻ nhưng phí ship về VN thường 200–400k.

### 4.3. Dùng ESP32 thay Arduino Nano (đắt hơn ~30k nhưng đáng)
- **RAM:** Code record & play lưu 180 bước × số trục × 2 byte. Với 6 trục là 2160 byte, **vượt RAM 2 KB của Nano**. ESP32 có 520 KB.
- **Không cần chiết áp/tay master:** ESP32 có Wi-Fi, nên điều khiển và dạy chuyển động được bằng thanh trượt trên điện thoại. Tiết kiệm phần chiết áp và tay master in 3D.
- Đủ nhanh để chạy **động học ngược (IK)** về sau.
- Tín hiệu 3.3V của ESP32 vẫn điều khiển MG996R/MG90S bình thường. Phải **nối chung GND** giữa ESP32 và nguồn servo.

---

## 5. Hướng đi cơ khí đề xuất

**Phương án khuyến nghị: tận dụng 4 chi tiết của tác giả, chỉ thiết kế mới cụm cổ tay.**

1. **Giữ nguyên** Base, Waist, Arm 01 cho J1–J3 (MG996R). Phần này tác giả đã chạy thực tế.
2. **Sửa/thay Arm 02 – Arm 03** thành cụm cổ tay 3 bậc dùng MG90S:
   - J4 xoay cổ tay: MG90S nằm dọc trục cẳng tay.
   - J5 gập cổ tay: MG90S, giá chữ U.
   - J6 kẹp: MG90S, kẹp bánh răng song song (rất nhiều mẫu miễn phí trên Printables/Thingiverse, chỉ cần chỉnh lỗ bắt servo).
3. **Bổ sung để tăng độ bền mà gần như không tốn tiền:**
   - Ổ bi ở đế (lazy-susan 3" ~30–40k, hoặc rãnh in 3D + bi thép 6 mm).
   - Ổ bi 608 (~10k) ở phía đối diện horn tại vai và khuỷu, để trục servo không bị lực ngang.
   - Lò xo kéo từ Waist lên Arm 01 để cân bằng khớp vai.
   - **Horn kim loại 25T** cho vai và khuỷu (~15–20k/cái). Horn nhựa đi kèm hay trượt răng.

> Trước khi sửa Arm 02, xem lại video để xác nhận hốc servo ở cuối Arm 02 dành cho MG90S hay MG996R. Mình chỉ suy ra từ thể tích, chưa xác nhận được.

**Thông số in:** PLA (PETG nếu có), 3–4 vách, infill 20–25% gyroid. Chi tiết chịu lực (Waist, Arm 01) dùng 30–40%. Tổng nhựa ~350–450 g.

---

## 6. Bảng chi phí ước tính (phương án khuyến nghị)

| Hạng mục | SL | Đơn giá ước tính | Thành tiền |
|---|---|---|---|
| MG996R 180° | 3 | ~85–110k | ~255–330k |
| MG90S 180° | 3 | ~40–55k | ~120–165k |
| ESP32 DevKit (hoặc Nano clone ~80k) | 1 | ~100–130k | ~100–130k |
| Nguồn tổ ong 5V 10A | 1 | ~170–220k | ~170–220k |
| Tụ 2200 µF, domino, dây, jack DC, board đục lỗ | — | — | ~60–80k |
| Horn kim loại 25T | 2 | ~15–20k | ~30–40k |
| Ổ bi 608 ×2 + lazy-susan / bi thép | — | — | ~50–70k |
| Lò xo kéo, bulông M3/M4, đai ốc | — | — | ~30–50k |
| Nhựa PLA (~400 g, đã có máy in) | — | ~250k/kg | ~100k |
| **Tổng (đã có máy in 3D)** | | | **≈ 0.95 – 1.2 triệu** |
| Dự phòng: +1 MG90S, +1 MG996R | | | +~130–160k |
| *Nếu không có máy in, thuê in ~400 g* | | | *+0.8 – 1.6 triệu* |

So với làm theo nguyên bản (PCB đặt + LM338 + 7809 + relay + 7 chiết áp + PCA9685), phương án này rẻ hơn khoảng **300–600k** và nguồn điện đáng tin cậy hơn.

---

## 7. Mẹo tránh "mất tiền oan"

1. **Test từng servo trước khi lắp:** quét 0→180°, kiểm tra rung ở điểm giữa và tiếng rè. Clone MG996R kém chất lượng khá phổ biến. Mua ở shop cho đổi trả.
2. **Chống giật khi cấp nguồn:** ghi góc mong muốn (`write()`) **trước** khi `attach()`, và attach từng servo cách nhau ~200 ms. Nếu không, cả 6 servo cùng giật về 90°, gây sụt áp, reset vi điều khiển và có thể vỡ chi tiết in.
3. **Không để servo kẹt cứng** (kẹp siết quá chặt, đâm vào giới hạn cơ khí). Đây là cách nhanh nhất để cháy MG90S. Trong code, giới hạn góc của kẹp chỉ vừa khép.
4. **Code của tác giả có lỗi chân:** `servo_1.attach(15)` trùng với chân đọc chiết áp `A1` (= D15 trên Nano). Nếu dùng lại code này thì đổi sang chân khác.
5. **Lắp tay ở tư thế 90°:** dùng `Set 90°.ino` đưa servo về giữa rồi mới bắt horn, để có đủ hành trình hai phía.

---

## 8. Lộ trình gợi ý

| Giai đoạn | Việc | Chi phí phát sinh |
|---|---|---|
| 1 | Mua servo + ESP32 + nguồn, test từng servo trên breadboard | ~650–850k |
| 2 | In Base/Waist/Arm 01, lắp J1–J3, viết firmware điều khiển bằng web slider | nhựa |
| 3 | Thiết kế + in cụm cổ tay J4–J6 và gripper | nhựa + MG90S |
| 4 | Thêm record & play (lưu nhiều bước trên ESP32), lò xo cân bằng | ~10k |
| 5 (tùy chọn) | Động học ngược, điều khiển theo tọa độ XYZ | 0 |

Chia giai đoạn như vậy giúp bạn **dừng sớm nếu servo không đạt** mà không mất tiền in và phụ kiện.

---

### Nguồn tham khảo
- Datasheet MG996R (TowerPro): https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2017/kmv48_rp625/kmv48_rp625/kmv48_rp625/MG996RTowerPro.pdf
- So sánh MG995 / MG996R / SG90: https://robocraze.com/blogs/post/mg995-vs-mg996r-vs-sg90-servo-comparison
- MG996R (Core Electronics): https://core-electronics.com.au/mg996r-metal-gear-servo-11-kg-cm.html.plain.md
