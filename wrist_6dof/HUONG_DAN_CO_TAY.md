# Cụm cổ tay 6 bậc (J5 gập + J6 kẹp ngàm song song): hướng dẫn in và lắp

Cụm này thay cho **Arm 03** của tác giả và lắp vào horn của servo **J4**. J4 là MG90S nằm sẵn trong đầu Arm 02, trục quay dọc theo cẳng tay.
Chuỗi khớp hoàn chỉnh:

| Khớp | Servo | Vị trí |
|---|---|---|
| J1 xoay đế | MG996R | Base / Waist (của tác giả) |
| J2 vai | MG996R | Waist (của tác giả) |
| J3 khuỷu | MG996R | Arm 02 (của tác giả) |
| J4 xoay cổ tay | MG90S | đầu Arm 02 (của tác giả) |
| **J5 gập cổ tay** | MG90S | **W1 part A** (mới) |
| **J6 kẹp** | MG90S | **W2 part B** (mới) |

![lắp ráp](out/render_assembly.png)

---

## 1. Thông số đã kiểm tra

| Hạng mục | Giá trị |
|---|---|
| Khối lượng cả cụm (2 × MG90S + nhựa + vít) | **≈ 55 g**, trong đó nhựa ≈ 24 g |
| Kích thước | dài tối đa 115 mm (từ mặt horn J4 tới đầu ngàm) × rộng 73 mm khi mở hết × cao 63 mm |
| Kiểu kẹp | **ngàm song song** (cơ cấu hình bình hành): 2 mặt kẹp luôn song song, áp đều lên vật ở mọi độ mở |
| Độ mở kẹp | **0–35 mm**. Mặt kẹp dài 22 mm, cao 16 mm, có rãnh nhám dọc |
| Hành trình servo J6 | từ +40° (mở hết) tới −35° (2 mặt kẹp chạm nhau), tính từ tư thế lắp |
| Hành trình J5 | ±100° không va chạm (đã quét kiểm tra) |
| Khe hở với đầu Arm 02 khi J4 quay 360° | 2.0 mm |
| Bánh răng | module 1.25, 14 răng, khoảng cách tâm 17.5 mm |

Độ mở theo góc servo J6 (tính từ tư thế lắp):

| Servo J6 | +40° | +20° | 0° | −20° | −30° | −35° |
|---|---|---|---|---|---|---|
| Khe giữa 2 mặt kẹp | 35.6 mm | 32.7 mm | 24.3 mm | 11.6 mm | 4.0 mm | 0 mm |

Từ lúc mở hết tới lúc khép, ngàm vừa khép vào vừa tiến ra trước khoảng 23 mm. Đây là đặc điểm của cơ cấu hình bình hành, mặt kẹp vẫn luôn song song.

**Mô-men khi tay duỗi ngang, kẹp vật 50 g** (hình học tay gốc: vai→khuỷu 127 mm, khuỷu→cổ tay 95 mm):

| Khớp | Cần | % lực kẹt servo | Đánh giá |
|---|---|---|---|
| J5 (MG90S) | 0.51 kg·cm | 23–28% | ✅ thoải mái |
| Khuỷu (MG996R) | 2.01 kg·cm | 18–21% | ✅ |
| Vai (MG996R) | 4.90 kg·cm | 45–52% | ⚠️ đủ, nhưng phải chạy mềm và giới hạn tải (mục 8) |

Lý do cụm nhẹ:
- Servo J5 đặt trên **phần cố định** (part A), nên J5 chỉ phải nâng phần kẹp (36 g).
- Khớp J5 được đỡ **hai đầu**: horn ở trên, chốt M3 ở dưới. Trục servo không bị bẻ.
- Tấm chịu lực dày 3 mm, có khoét giảm khối lượng. Mọi thứ dồn sát trục J4.

Các con số trên tính được bằng `python mass_torque.py`.

---

## 2. ⚠️ Nguồn 12V 20A: KHÔNG cắm thẳng vào servo

MG996R và MG90S chỉ chịu **4.8–6V**. Cấp 12V là cháy ngay. Cần thêm mạch hạ áp DC-DC:

| Dùng cho | Mạch gợi ý | Đặt áp |
|---|---|---|
| Rail servo (6 con) | Buck **≥ 10A** (loại "300W 20A" ~150k, hoặc XL4016 8A ~70k) | **6.0V** |
| ESP32 | LM2596 hoặc mini-360 (~25k) | 5.0V → chân VIN/5V |

- Chỉnh áp ra bằng đồng hồ **trước** khi nối servo.
- Nối **chung GND** giữa ESP32 và rail servo.
- Thêm tụ 1000–2200 µF ngay tại rail servo.

---

## 3. File

| File | Mô tả | Số lượng in |
|---|---|---|
| `out/W1_partA_J5_mount.stl` | Part A: đĩa bắt horn J4 + giá servo J5 | 1 |
| `out/W2_partB_gripper_frame.stl` | Part B: khung chữ U quay theo J5 + đế servo J6 + cột bánh răng bị động + 2 cột thanh nối | 1 |
| `out/W3_banh_rang_tay_quay_chu_dong.stl` | Bánh răng + tay quay chủ động (gắn horn J6) | 1 |
| `out/W4_banh_rang_tay_quay_bi_dong.stl` | Bánh răng + tay quay bị động (quay trên vít M3) | 1 |
| `out/W5_thanh_noi_truoc_x2.stl` | Thanh nối phía trước | **2** |
| `out/W6a_ngam_kep_trai.stl`, `out/W6b_ngam_kep_phai.stl` | 2 ngàm kẹp (đối xứng nhau) | 1 + 1 |
| `out/*.step`, `out/W0_assembly_reference.step` | Để mở trong Fusion/FreeCAD/SolidWorks | |
| `out/render_kep_mo_het.png`, `render_kep_giua.png`, `render_kep_gan_dong.png` | Ảnh kẹp ở 3 độ mở | |
| `out/ROBOT_6DOF_hoan_chinh.glb` | **Toàn bộ tay 6 bậc trong 1 file**, có màu và tên từng chi tiết. Mở bằng 3D Viewer của Windows, Fusion, Blender | |
| `out/ROBOT_6DOF_hoan_chinh.stl` | Toàn bộ tay gộp thành 1 khối lưới (chỉ để xem, **không** dùng để in) | |
| `out/render_ROBOT_6DOF_hoan_chinh.png` | Ảnh toàn tay | |
| `wrist_cad.py` | Mô hình tham số. Sửa số rồi chạy lại để xuất STL mới | |
| `check_wrist.py` | Kiểm tra va chạm + render | |
| `full_arm_assembly.py` | Ghép tay của tác giả + cổ tay mới, kiểm tra khe hở khi J4 quay, xuất file toàn tay | |
| `mass_torque.py` | Khối lượng, trọng tâm, mô-men | |
| `out/C1_vo_servo_vai_J2.stl`, `out/C2_vo_servo_khuyu_J3.stl` | Vỏ bọc servo vai và khuỷu | 1 + 1 |
| `covers_cad.py` | Mô hình tham số vỏ bọc servo | |

---

## 4. Kích thước servo đã dùng (đối chiếu datasheet)

**MG90S** (dùng cho J4, J5, J6). Mô hình đã chỉnh theo datasheet MG90S:

| Biến trong `wrist_cad.py` | Ý nghĩa | Datasheet | Mô hình dùng |
|---|---|---|---|
| `SV_L`, `SV_W` | dài, rộng thân | 22.5 × 12 | 22.8 × 12.2 (hốc rộng hơn chút) |
| `SV_TAB_L` | dài tổng 2 tai | 32.5 | 32.5 |
| `SV_TAB_Z` | đáy servo → **mặt dưới** tai bắt vít | 21 | 21.0 |
| `SV_SPLINE + HORN_UP` | đáy servo → **đỉnh horn** | 35.5 | 35.5 |
| `SV_HOLE_P` | khoảng cách 2 lỗ vít trên tai | (không ghi) | 27.7 (đo từ Arm 02 của tác giả) |

Kiểm tra chéo với hốc J4 trong Arm 02 của tác giả: từ mặt tai tới đỉnh horn đo được ~11.8 mm, datasheet cho 12.0 mm, khớp. Thân servo theo datasheet nằm gọn trong hốc Arm 02, không chạm.

**MG996R** (J1–J3, nằm trong các chi tiết của tác giả, thiết kế không sửa): datasheet 40.7 × 19.7 mm. Hốc servo khuỷu trong Arm 02 đo được 41.0 × 21.0 mm, vừa.

> Bản vẽ trong datasheet MG90S **không vẽ đúng tỉ lệ**, và hàng clone hay lệch. Trước khi in, đo 1 con thật bằng thước kẹp 2 số: **đáy → mặt dưới tai** và **đáy → đỉnh horn** (horn đã lắp). Nếu lệch hơn 0.3 mm so với bảng trên thì sửa `SV_TAB_Z`, `SV_SPLINE` rồi chạy lại `python wrist_cad.py`. Hai số này quyết định khoảng cách giữa tay trên và tay dưới của part B.

---

## 5. In

Thông số chung: PLA hoặc PETG, lớp 0.2 mm (bánh răng nên 0.12–0.16), **4 vách**, infill 40% gyroid, trên/dưới 5 lớp.

| Chi tiết | Hướng đặt | Support |
|---|---|---|
| W1 part A | **mặt đĩa (mặt có hốc horn) úp xuống bàn** | không cần |
| W2 part B | mặt dưới deck úp xuống bàn | **có**, tree support, chỉ dưới tay trên |
| W3, W4 | nằm phẳng, mặt có hốc horn úp xuống | không cần |
| W5 (×2) | nằm phẳng | không cần |
| W6a, W6b | **mặt phẳng rộng phía trên của ngàm úp xuống bàn**, mặt kẹp dựng đứng hướng lên | không cần |

Sau khi in:
- **Part B và W3 bản in lại (22/12/2026) đã bù độ co lỗ vít (`HOLE_COMP` trong `wrist_cad.py`): không cần khoan lỗ vít.** Các dòng dưới dành cho bản in cũ và lỗ chốt.
- Khoan sửa lỗ: Ø3.3 cho lỗ xoay ở tay dưới part B và lỗ giữa bánh răng bị động. Ø2.5 cho lỗ mồi M3 ở boss part A và cột bánh răng bị động.
- Lỗ chốt: khoan **Ø2.1** cho lỗ quay (đầu tay quay W3/W4, 2 đầu thanh nối W5). Khoan **Ø1.7** cho lỗ chốt cố định (2 lỗ trên mỗi ngàm W6, đỉnh 2 cột thanh nối trên part B).
- Kiểm tra 2 bánh răng xoay trơn bằng tay. Nếu kẹt thì chà nhẹ đỉnh răng.

---

## 6. Vật tư thêm

> Cỡ vít đã đổi theo lỗ in thực tế (lỗ in ra nhỏ hơn thiết kế 0.3–0.5 mm). Bảng đầy đủ ở `DANH_SACH_MUA_SAM.md` mục D, và trong sách `HUONG_DAN_LAP_RAP_ROBOT_6DOF.pdf`.

| Vật tư | SL | Dùng cho |
|---|---|---|
| Vít M2.5 × 8 + long đen M2.5 | 1 | chốt xoay J5 phía dưới (part B → boss part A). **Không dùng vít dài hơn**: sẽ đâm vào đáy servo J5 |
| Vít M2.5 × 16 + long đen M2.5 | 1 | trục bánh răng bị động |
| Vít M1.6 × 8 + long đen M2 | 2 | tai servo J5 (hoặc M2 × 8 hơ nóng) |
| Vít M2 × 8 + long đen M2 | 2 | tai servo J6 (Part B bản in lại, vặn thẳng) |
| Vít M2 × 6 | 6 | horn J4, J5 (kèm long đen M2), J6 |
| Horn đi kèm MG90S | 3 | J4: horn 2 cánh **cắt ngắn còn ≤ 22 mm**. J5: horn 1 cánh, để nguyên. J6: horn 1 cánh |
| **Chốt: kẹp giấy thép Ø ~1 mm** | 6 đoạn | 2 × 10 mm (cột thanh nối), 2 × 12 mm (lỗ sau ngàm), 2 × 17 mm (lỗ trước ngàm). Keo 502 ở đầu cắm vào ngàm/cột |

---

## 7. Lắp ráp (đúng thứ tự)

> Bước 0: chạy servo J4, J5, J6 về **90°** (sketch `firmware/arduino/set_90`) rồi mới gắn horn.

1. **J4:** cắt horn 2 cánh còn ≤ 22 mm. Gắn lên trục J4 với vít tâm, cánh horn nằm ngang.
2. **Part A → horn J4 (2 vít M2 × 6):** úp đĩa part A lên horn (horn nằm trong rãnh). Bắt 2 vít M2 × 6 qua 2 rãnh bên vào lỗ horn. Mồi trước bằng mũi khoan 1.5 mm nếu cần.
   *Làm bước này trước khi lắp servo J5, vì sau đó sẽ khó đưa tua vít vào.*
3. **Servo J5 → part A:** đặt servo, trục ra hướng lên và nằm phía trước. Tai sau nằm trong khe ở tấm lưng. Luồn dây servo dưới đệm tai sau rồi ra bên hông. Bắt 2 vít tai.
4. **Horn J5 → tay trên part B (bản sửa 21/12/2026):**
   - Đặt horn 1 cánh **nguyên chiếc** vào hốc ở mặt dưới tay trên, cánh hướng về phía kẹp. Đầu cánh ló ra ngoài qua cửa sổ ở thanh ngang.
   - Bắt 2 vít M2 × 6 + long đen M2 **từ mặt trên**, qua rãnh dài (cách tâm 6–13 mm), vào 2 lỗ bất kỳ trên cánh horn. Tay trên dày 4 mm (2,4 mm nhựa trên hốc horn).
   - *Part B bản in cũ (không có rãnh):* cắt cánh horn còn 13,5 mm, khoan Ø2 qua tay trên, bắt M2 × 4 từ mặt trên.
5. **Part B → J5:**
   - Luồn tay dưới của B vào dưới boss part A, tay trên chụp lên trục J5 sao cho B chĩa thẳng ra trước.
   - Bắt vít tâm horn qua lỗ Ø5.2 trên tay trên.
   - Khung part B bản sửa cao hơn 3 mm (bù chiều cao thực tế của cụm servo J5, chưa đo chính xác). Nếu tay dưới còn hở dưới boss part A: **chèn long đen M2.5** cho hết hở, không ép cong khung.
   - Bắt vít M2.5 × 8 (kèm long đen) từ dưới lên qua tay dưới vào boss. Chèn thêm bao nhiêu long đen thì vít được dài thêm đúng bấy nhiêu (chèn ≥ 2 mm → M2.5 × 10); dài hơn sẽ đâm vào đáy servo J5. Vặn sát rồi **nới 1/4 vòng** để khớp quay trơn, sau đó chấm một giọt keo/sơn móng tay vào đầu vít.
6. **Servo J6 → part B:** thả servo từ trên xuống lỗ deck, tai đặt lên mặt deck, trục ra nằm phía trong (gần trục cổ tay). Bắt 2 vít tai.
7. **2 thanh nối W5:** ép 1 chốt ngắn (~10 mm) vào lỗ trên đỉnh mỗi cột phía trước part B, rồi xỏ thanh nối W5 vào chốt. Thanh phải quay tự do.
8. **Bánh răng bị động W4:** M2.5 × 16 + long đen, xuyên W4 vào cột bánh răng. Vặn tới khi hết rơ nhưng vẫn quay nhẹ.
9. **Bánh răng chủ động W3:**
   - Bắt horn 1 cánh vào hốc dưới W3: bắt 2 vít M2 × 6 **từ mặt trên**, qua rãnh dài (cách tâm 6–13 mm), vào 2 lỗ horn. Không lót long đen. Không bắt từ dưới lên: đầu vít sẽ cấn thanh nối khi khe kẹp nhỏ hơn ~8 mm.
   - Với J6 đang ở 90°, ấn W3 lên trục J6 sao cho **2 tay quay đối xứng nhau**, mỗi tay chĩa ra ngoài và lệch về phía trước khoảng 40° so với hướng chĩa thẳng sang hai bên (như ảnh `render_kep_giua.png`) và ăn khớp với W4.
   - Bắt vít tâm horn qua lỗ giữa W3.
10. **2 ngàm W6:** mỗi ngàm có 2 lỗ chốt. Đặt ngàm lên trên tay quay và thanh nối cùng bên (mặt kẹp hướng vào trong). Xỏ chốt ~12 mm qua lỗ sau của ngàm vào đầu tay quay, chốt ~17 mm qua lỗ trước của ngàm xuống đầu thanh nối (thanh nối nằm thấp hơn bánh răng). Chốt ép chặt trong ngàm, quay tự do trong tay quay/thanh nối. Hơ nóng nhẹ rồi miết bẹt đầu dưới chốt để không tuột.
11. **Kiểm tra bằng tay:** quay W3. Hai ngàm phải khép/mở đều, mặt kẹp luôn song song, không kẹt ở đâu.
12. **Giới hạn phần mềm:** giới hạn góc J6 từ **+40°** (mở hết) tới **khoảng −33°** (gần chạm) so với tư thế lắp. Khi kẹp vật, dừng lại khi vừa ép, **không** để servo ép cứng lâu vì sẽ cháy MG90S.

**Mẹo gắp dễ hơn:** dán 1 lớp băng keo cao su, ruột xe đạp hoặc in thêm miếng TPU lên mặt kẹp để tăng ma sát.

---

## 7b. Vỏ bọc servo (thẩm mỹ)

![vỏ bọc](out/render_vo_boc_servo.png)

**Chỗ nào được bọc:**

| Servo | Tình trạng | Xử lý |
|---|---|---|
| J1 (đế) | nằm kín trong vòng Base | không cần |
| **J2 (vai)** | thân thò ra sau má Waist ~29 mm | **C1** vỏ bo tròn, ~6 g, gắn trên Waist nên **không** thêm tải cho J2 |
| **J3 (khuỷu)** | thân thò ra sau Arm 02 ~29 mm | **C2** vỏ bo tròn, ~5 g, thêm ~0.07 kg·cm cho J2 (~0.6%, không đáng kể) |
| J4 | nằm trong đầu Arm 02 | không cần |
| J5, J6 (cổ tay) | để hở | **không bọc**, giữ cổ tay nhẹ |

Đã kiểm tra trên mô hình: vỏ không chạm servo (khe 0.5 mm) và không chạm nhựa của tác giả. Vỏ nằm trong bóng của má Waist / đuôi Arm 02, nên không làm hẹp hành trình khớp.

**Lắp vỏ:**
1. Lắp servo J2 vào Waist như bình thường, nhưng **chưa** bắt vít tai.
2. Úp vỏ C1 lên thân servo từ phía sau. Bích của vỏ nằm **dưới** 2 tai servo, lỗ bích trùng lỗ tai.
3. Bắt 4 vít **M2.5 × 10** + long đen M3 xuyên qua bích, qua tai servo vào Waist. Lỗ mồi trong Waist sâu 7.5 mm, vít dài hơn sẽ chạm đáy lỗ.
4. Servo J3 + vỏ C2 làm tương tự. C2 chỉ có bích ở tai phía khuỷu. Cả 4 vít tai J3 đều dùng **M2.5 × 10** + long đen M3.
5. Dây servo ra ở khe sát đáy vỏ (J2: phía dưới, J3: phía cẳng tay). Hông vỏ có 4 khe thoát nhiệt, đừng dán kín.

**Đi dây:** bạn tự làm ống luồn dây sau. Dây servo J2 ra ở khe sát đáy vỏ C1, dây J3 ra ở khe phía cẳng tay của vỏ C2. Nhớ chừa vòng dây dư ở các khớp.

---

## 8. Khớp vai J2: giữ MG996R, không dùng lò xo

Tay duỗi ngang (tư thế nặng nhất), J2 phải gánh:

| Trường hợp | Mô-men | % lực kẹt MG996R ở 6V (11 kg·cm) |
|---|---|---|
| Không kẹp vật | 3.27 kg·cm | 30% |
| Kẹp vật 40 g, chạy mềm (tăng tốc từ từ) | ~5.1 kg·cm | ~47% |
| Kẹp vật 50 g, chạy mềm | ~5.5 kg·cm | ~50% |
| Kẹp vật 50 g, servo nhảy góc đột ngột | ~8.5 kg·cm | ~77% ❌ |

Vậy MG996R **đủ sức** nếu tuân thủ 4 điều:

1. **Cấp 6.0V** cho rail servo, không chạy 5V (yếu đi ~15%).
2. **Chạy mềm trong firmware:** không gọi `write()` nhảy thẳng sang góc đích. Cho J2 tiến từng bước nhỏ, tối đa khoảng 60°/s, và tăng tốc/giảm tốc dần ở đầu và cuối hành trình. Đây là việc quan trọng nhất.
3. **Vật kẹp nên ≤ 40 g, tối đa 50 g.** Kẹp ngàm song song dài hơn kẹp cũ nên vật nằm xa vai hơn khoảng 20 mm.
4. **Không giữ tay duỗi thẳng ngang lâu.** Khi chờ, gập khuỷu lại để trọng tâm về gần vai. Servo gánh tải gần 50% liên tục sẽ nóng lên.

Nếu J2 rung hoặc kêu khi giữ tư thế ngang, servo đang hụt lực. Giảm vật kẹp, hoặc giới hạn góc vai trong code để tay không duỗi hết.

---

## 9. Muốn chỉnh thiết kế?

Mọi kích thước nằm ở đầu file `wrist_cad.py`. Sửa xong thì chạy:

```powershell
python wrist_cad.py
```

```powershell
python check_wrist.py
```

```powershell
python mass_torque.py
```

```powershell
python covers_cad.py
```

```powershell
python full_arm_assembly.py
```

```powershell
python export_print_pack.py
```

Thông số hay chỉnh nhất:
- `CRANK_L`: chiều dài tay quay và thanh nối (24 mm). Dài hơn thì mở rộng hơn nhưng nặng hơn và kẹp yếu hơn.
- `PSI_CLOSE`: góc tay quay khi 2 mặt kẹp chạm nhau (75°). Quyết định mặt kẹp lùi vào bao nhiêu.
- `PAD_X0`, `PAD_X1`: vị trí và chiều dài mặt kẹp.
- `A_J5`: khoảng cách mặt horn J4 → trục J5.
- `CLR`: khe hở lắp ghép (0.25 mm). Tăng lên nếu máy in bị nở.
- `R_SWEEP`: khe hở quét của khung B quanh giá servo J5.
