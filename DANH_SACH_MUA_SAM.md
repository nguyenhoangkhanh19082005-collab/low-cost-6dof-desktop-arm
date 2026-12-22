# Danh sách mua sắm: cánh tay robot 6 bậc (MG996R + MG90S + ESP32)

> Lập ngày 17/12/2026. Giá là **ước tính** theo mặt bằng shop linh kiện / Shopee ở Việt Nam, cần kiểm tra lại khi mua.
> Ký hiệu: ✅ **đã có** · 🔴 **bắt buộc** · 🟡 **nên có** · ⚪ **tùy chọn**

---

## A. Những thứ bạn đã có (kiểm tra đủ số lượng)

| Món | Cần | Ghi chú |
|---|---|---|
| ✅ Servo **MG996R bản 180°** | **3** | J1 đế, J2 vai, J3 khuỷu. Không dùng bản 360° |
| ✅ Servo **MG90S bản 180°** | **3** | J4 xoay cổ tay, J5 gập cổ tay, J6 kẹp. Mỗi con kèm 3 horn + vít M2 |
| ✅ ESP32 DevKit | 1 | |
| ✅ Nguồn tổ ong **12V 20A** | 1 | **Không** cắm thẳng vào servo, xem mục B |
| ✅ In 3D | 14 chi tiết | Gửi bạn in gói `GOI_IN_3D_robot6dof.zip`, ~265–315 g PLA. Nhờ gửi kèm ~30 cm sợi nhựa 1.75 mm làm chốt |

> **Mạch hiện dùng khác mục B và C ở hai điểm:** ESP32 lấy điện qua cổng USB nên **không cần LM2596**, và mạch chạy được khi **không có tụ** (có tụ vẫn tốt hơn). Đấu dây theo `SO_DO_MACH_DIEN_ROBOT_6DOF.pdf`, không nối 5 V hay 6 V vào chân 5V của ESP32 khi đang cắm USB.

---

## B. Điện – nguồn (bắt buộc)

| | Món | SL | Giá ước tính | Dùng để |
|---|---|---|---|---|
| 🔴 | **Mạch hạ áp DC-DC ≥ 10A**, chỉnh được áp (loại "300W 20A" hoặc XL4016 8A) | 1 | 70–180k | 12V → **6.0V** cho rail 6 servo. Loại 20A mát và dư dòng hơn |
| 🔴 | Mạch hạ áp nhỏ **LM2596** (hoặc mini-360) | 1 | 20–30k | 12V → **5V** cấp cho ESP32 (chân VIN/5V) |
| 🔴 | Tụ hóa **2200 µF 16V** | 2 | 5–10k | Đặt sát rail servo, chống sụt áp khi 6 servo cùng khởi động |
| 🔴 | Cầu chì ống 5×20 **10A** + đế cầu chì gắn dây | 1 bộ | 10–15k | Đầu ra 12V trước mạch hạ áp. Nguồn 20A chập là cháy dây |
| 🔴 | Dây nguồn AC 3 chân có phích + công tắc bập bênh | 1 | 25–40k | Cấp 220V cho nguồn tổ ong (bỏ qua nếu nguồn đã có dây) |
| 🔴 | Nắp che hoặc hộp cho cầu đấu 220V của nguồn tổ ong | 1 | 0–20k | **An toàn**: cầu đấu AC để hở rất dễ bị giật. Có thể in 3D |

## C. Điện – đấu nối (bắt buộc)

| | Món | SL | Giá ước tính | Dùng để |
|---|---|---|---|---|
| 🔴 | Board đục lỗ (phíp đồng) 7×9 cm | 1 | 10–15k | Mạch phân phối nguồn + tín hiệu servo |
| 🔴 | Hàng rào đực 40 chân (2.54 mm) | 2 | 5–10k | Làm 6 cổng cắm servo 3 chân |
| 🔴 | Hàng rào cái 20 chân | 2 | 5–10k | Đế cắm ESP32 (để rút ra nạp code/thay được) |
| 🔴 | Domino / cầu đấu KF301 2 chân | 4 | 8–12k | Đấu dây nguồn vào/ra |
| 🔴 | Dây điện mềm **18–20 AWG** đỏ + đen | mỗi màu 1–2 m | 15–30k | Đường nguồn chính 6V và 12V |
| 🔴 | **Dây nối dài servo 30 cm** (đực–cái) | 4 | 20–35k | Dây J3–J6 không đủ dài để chạy dọc tay về đế |
| 🔴 | Dây cắm test (jumper) đực–cái, bó 40 sợi | 1 | 15–20k | Thử nghiệm trên breadboard trước khi hàn |
| 🟡 | Ống co nhiệt các cỡ | 1 bộ | 15–25k | Bọc mối hàn, nhất là phía 12V |
| 🔴 | Ống luồn dây (bạn tự chọn cỡ, tự thiết kế giá giữ) | 1–1.5 m | 10–25k | Luồn toàn bộ dây servo dọc cánh tay |
| 🟡 | Dây rút nhựa nhỏ | 1 bịch | 5–15k | Gom dây gọn |

## D. Cơ khí: ốc vít mua lẻ (bản theo lỗ in thực tế đã thử)

> **Kết quả thử thực tế:** vít M3 không đút được mũi vào lỗ "M3", vít M2 thì lọt; vít M2 không đút được vào lỗ "M2". Như vậy lỗ in ra nhỏ hơn thiết kế khoảng 0.3–0.5 mm:
> - Lỗ "M3" (tai servo J1, J2, J3, chốt xoay J5, cột bánh răng): còn khoảng **Ø2.05 – 2.35 mm** → hợp với **vít M2.5** (lõi ren 2.0 mm nên đút mũi vào được, ren ăn 30–90%).
> - Lỗ "M2" (tai servo J4, J5, J6): còn khoảng **Ø1.2 – 1.55 mm** → hợp với **vít M1.6** (cỡ tiệm hay bán, tương đương M1.5), hoặc vít M2 đã có nhưng phải hơ nóng.
>
> **Riêng Part B và W3 bản in lại (22/12/2026) đã bù độ co 0,3 mm:** M2 và M2.5 lọt hoặc tự tạo ren đúng cỡ, không cần hơ nóng.
>
> **Không cần in lại chi tiết khác, không cần mua vít tự ren.** Mang 1 chi tiết đã in ra tiệm, vặn thử 1 con M2.5 và 1 con M1.6 trước khi mua đủ số lượng.

### D0. Hai loại lỗ

| Loại lỗ | Ở đâu | Vít đúng thì |
|---|---|---|
| **Lỗ mồi** (lỗ tịt, vít ăn ren vào nhựa) | Tai servo trên Base, Waist, Arm 02, Part A, Part B; boss chốt J5; cột bánh răng | Vít to hơn lỗ một chút, phải **vặn bằng tua vít** để vít tự tạo ren |
| **Lỗ xuyên** (vít đi qua, ăn vào chi tiết bên dưới) | Lỗ Ø3 trên Waist và Arm 01 (bắt horn tròn), bích vỏ C1/C2, lỗ tai MG996R, tay dưới Part B, lỗ giữa bánh răng | Vít **lọt qua dễ dàng**. Vít M2 lọt ở đây là đúng |

### D1. Bảng vít theo từng vị trí

| | Vị trí | Vít | SL | Ghi chú |
|---|---|---|---|---|
| 🔴 | Tai servo J1 → Base | **M2.5 × 8** + long đen M3 | 4 | Long đen M3 to hơn, che kín lỗ tai MG996R (lỗ tai rộng ~4.5 mm) |
| 🔴 | Tai servo J2 → Waist, J3 → Arm 02 (qua bích vỏ C1, C2) | **M2.5 × 10** + long đen M3 | 8 | |
| ✅ | Horn tròn J1 → Waist | **M2 × 8 đã có** + long đen M2 | 2 | Lọt qua lỗ Waist, ăn ren vào lỗ horn |
| ✅ | Horn tròn J2, J3 → Arm 01 | **M2 × 10 đã có** + long đen M2 | 4 | Như trên |
| ✅ | Tai servo J4 → Arm 02 | **M2 × 10 đã có** | 2 | Lỗ này thiết kế to hơn lỗ cổ tay: thử vặn M2; kẹt thì hơ nóng vít. Lọt thì dùng M2.5 × 10 |
| 🔴 | Tai servo J5 → Part A | **M1.6 × 8** + long đen M2 | 2 | Hoặc M2 × 8 đã có + **bắt buộc hơ nóng** |
| ✅ | Tai servo J6 → Part B (bản in lại) | **M2 × 8 đã có** + long đen M2 | 2 | Lỗ đã bù độ co: vặn thẳng, không hơ nóng. Part B bản cũ: dùng M1.6 × 8 |
| ✅ | Horn J4 → Part A | **M2 × 6 đã có** | 2 | Đi qua rãnh của Part A, ăn vào lỗ horn. Mũi vít ló ~1,4 mm dưới horn: nếu cạ Arm 02 thì cắt bớt ~1 mm |
| ✅ | Horn J5 → Part B, horn J6 → bánh răng | **M2 × 6 đã có** (+ long đen M2 ở J5) | 4 | J5 (Part B bản sửa): vít từ mặt trên, qua rãnh dài, ăn vào 2 lỗ horn. J6 (W3 bản in lại): cũng từ mặt trên, qua rãnh dài, **không** lót long đen, **không** bắt từ dưới lên (đầu vít cấn thanh nối) |
| 🔴 | Chốt xoay J5 (dưới cổ tay) | **M2.5 × 8** + long đen M2.5 | 1 + 1 | Lọt qua tay dưới Part B, ăn ren vào boss Part A → khớp quay trơn |
| 🔴 | Trục bánh răng bị động | **M2.5 × 16** + long đen M2.5 | 1 + 1 | Lọt qua bánh răng, ăn ren vào cột |
| 🔴 | 6 chốt khớp tay kẹp | **kẹp giấy thép Ø ~1 mm** + keo 502 | 1 hộp nhỏ | Duỗi thẳng, cắt 2 đoạn 10 mm, 2 đoạn 12 mm, 2 đoạn 17 mm |
| ✅ | Vít tâm horn | có sẵn trong túi phụ kiện servo | 6 | |

**Chốt kẹp giấy:** đầu cắm vào **ngàm** và **đỉnh cột** thì nhỏ 1 giọt keo 502 cho cố định. Đầu đi qua **tay quay** và **thanh nối** để khô, chốt phải quay tự do.

### D2. Tổng số cần mua thêm

| | Món | SL cần | Nên mua |
|---|---|---|---|
| 🔴 | Vít **M2.5 × 8** | 5 | 7 |
| 🔴 | Vít **M2.5 × 10** | 8 | 10 |
| 🔴 | Vít **M2.5 × 16** | 1 | 2 |
| 🔴 | Vít **M1.6 × 8** (hoặc M1.5 × 8) | 2 | 4 |
| 🔴 | Long đen **M3** (lót dưới vít M2.5 ở tai MG996R) | 12 | 14 |
| 🔴 | Long đen **M2.5** | 2 + tối đa 6 để chèn chốt xoay J5 | 10 |
| 🔴 | Long đen **M2** | 12 | 14 |
| 🔴 | Kẹp giấy thép + keo 502 | 1 hộp + 1 tuýp | |
| 🟡 | Vít gỗ đầu bằng **3 × 12** (bắt đế xuống tấm gỗ) | 4 | 4 |
| 🟡 | Tấm gỗ / MDF ~20×20 cm, dày 9–12 mm | 1 | 1 |
| ⚪ | Ruột xe đạp cũ / băng keo cao su dán mặt kẹp | ít | |

**Đã có, dùng lại:** M2 × 6, M2 × 8, M2 × 10. **Không cần đai ốc.** Vít M3 đã mua không dùng cho lỗ in nữa, để dành làm việc khác (bắt mạch điện, tấm gỗ…). Nếu túi phụ kiện MG996R còn **đệm cao su + khoen đồng** thì lắp vào lỗ tai servo trước khi bắt vít.

### D3. Mẹo xử lý lỗ, không cần in lại

- **Vít kẹt ngay đầu lỗ:** kẹp vít bằng kìm, hơ đầu vít trên bật lửa 3–5 giây, đặt vào lỗ rồi vặn từ từ. Nhựa mềm ra, vít tự tạo ren. Để nguội 1 phút rồi mới siết chặt.
- **Vít xoay trơn, không bám:** nhét 1–2 đoạn tăm tre với 1 giọt keo 502 vào lỗ, chờ khô rồi bắt lại.
- **Khớp quay bị kẹt** (chốt J5, bánh răng, thanh nối): hơ nóng vít/chốt rồi xoay qua lại trong lỗ của chi tiết quay để nới lỗ, tới khi quay nhẹ.
- **Đừng vặn quá tay:** vít trong nhựa chỉ cần vừa chặt. Vặn thêm sẽ làm toét ren.

## E. Dụng cụ (chỉ mua nếu chưa có)

| | Món | Giá ước tính | Vì sao cần |
|---|---|---|---|
| 🔴 | **Đồng hồ vạn năng (VOM)** | 80–150k | **Bắt buộc** để chỉnh mạch hạ áp đúng 6.0V / 5.0V **trước** khi nối servo |
| 🔴 | Mỏ hàn + thiếc + nhựa thông | 80–150k | Hàn board, hàng rào, dây nguồn |
| 🟡 | Bật lửa + kìm mỏ nhọn | 10–30k | Hơ nóng vít để vặn vào lỗ in bị chật (xem D3) |
| 🟡 | Tua vít đầu nhỏ (PH0, PH1) | 20–40k | Vít M2 của servo |
| ⚪ | Kìm cắt, kìm tuốt dây | 30–60k | |

## F. Tùy chọn

| | Món | SL | Giá ước tính | Ghi chú |
|---|---|---|---|---|
| ⚪ | MG90S dự phòng | 1 | 40–55k | MG90S ở tay kẹp dễ cháy nếu bị ép cứng lâu |
| ⚪ | Biến trở 10k (B10K) + núm vặn | 6 | 25–40k | Chỉ cần nếu muốn điều khiển/dạy bằng núm vặn như tác giả. Điều khiển bằng web trên điện thoại qua Wi-Fi ESP32 thì **không cần** |
| ⚪ | Nút nhấn 12 mm + LED | 2 + 1 | 5–10k | Nút Ghi / Phát cho chế độ record & play bằng tay |

---

## Tổng chi phí ước tính

| Nhóm | Ước tính |
|---|---|
| B + C + D bắt buộc | **≈ 240 – 495k** |
| Thêm các món 🟡 nên có ở C, D | +≈ 35 – 70k |
| Dụng cụ nếu chưa có: VOM + mỏ hàn | +≈ 160 – 300k |
| Dụng cụ nên có: mũi khoan nhỏ + tua vít | +≈ 50 – 100k |
| Tùy chọn (F) | +≈ 70 – 105k |

Mức thấp: chọn mạch hạ áp XL4016 8A, nguồn đã có dây AC, tự in nắp che. Mức cao: mạch 20A.

---

## Sơ đồ đấu nguồn (tóm tắt)

```
220V ─ công tắc ─ [Nguồn tổ ong 12V 20A]
                          │ +12V
                       [cầu chì 10A]
                    ┌─────┴─────────────┐
           [Buck ≥10A → 6.0V]     [LM2596 → 5.0V]
                    │                    │
        rail +6V ── tụ 2200µF ×2         └── VIN (5V) ESP32
                    │
          6 cổng servo (dây đỏ)       Dây vàng/cam (tín hiệu) → 6 chân GPIO ESP32
                    │
GND chung: GND nguồn, GND 2 mạch hạ áp, GND servo, GND ESP32 nối chung
```

**Thứ tự an toàn khi lắp lần đầu:**
1. Chỉnh 2 mạch hạ áp bằng VOM khi **chưa** nối tải: 6.0V và 5.0V.
2. Cắm ESP32, nạp sketch `firmware/arduino/set_90` để đưa cả 6 servo về 90°.
3. Cắm từng servo một, kiểm tra quay êm rồi mới lắp lên cánh tay.
