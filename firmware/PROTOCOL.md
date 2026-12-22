# Giao thức điều khiển robot6dof

Mỗi lệnh là một đối tượng JSON trên một dòng (USB, 115200 baud, cổng `UART` hoặc `USB` của mạch) hoặc một khung văn bản WebSocket (cổng 81). USB và Wi-Fi dùng chung bộ lệnh và có thể dùng cùng lúc. Đơn vị: mm, độ, giây.

```json
{"cmd": "move_pose", "p": [180, 0, 40], "a": [0, 0, -1], "id": 7}
```

Mọi lệnh đều có phản hồi:

```json
{"t": "reply", "cmd": "move_pose", "id": 7, "ok": false, "err": "target out of reach"}
```

`id` là tuỳ chọn và được gửi trả nguyên vẹn để ghép phản hồi với lệnh.

## Chuyển động

Lệnh chuyển động được xếp vào hàng đợi (48 đoạn) và chạy lần lượt. Mỗi đoạn được kiểm tra giới hạn khớp, va chạm với bàn và đế, và góc servo 0–180° **trước khi** nhận.

Khi đường thẳng trong không gian khớp tới đích quét qua bàn hoặc đế, robot tự đi vòng: nâng tay về tư thế 0, xoay J1 khi tay đang ở trên cao, rồi hạ xuống đích. Lệnh chỉ bị từ chối khi cả đường vòng cũng không an toàn.

| Lệnh | Tham số | Ý nghĩa |
|---|---|---|
| `move_joints` | `q` [5], `j6`, `speed` | Đi tới góc khớp J1–J5 (độ). `speed` là hệ số 0–1,5 nhân với tốc độ tối đa |
| `move_pose` | `p` [3], `a` [3], `j6`, `speed` | Tâm kẹp tới `p`, hướng kẹp `a` (mặc định thẳng xuống). Quỹ đạo trong không gian khớp |
| `move_linear` | `p`, `a`, `j6`, `speed` | Như trên nhưng tâm kẹp đi đường thẳng. `speed` tính bằng mm/s (mặc định 60) |
| `jog_joint` | `j` (1–6), `d` | Nhích một khớp `d` độ |
| `jog_cart` | `d` [3] | Nhích tâm kẹp theo đường thẳng (mm) |
| `gripper` | `gap` hoặc `j6` | Đặt độ mở kẹp (mm) hoặc góc J6 |
| `stream` | `q`, `j6` | Đích liên tục cho ROS 2 hoặc thanh trượt trực tiếp. Đích mới thay đích cũ; tốc độ vẫn bị giới hạn. Đích không hợp lệ hoặc bị đế chắn thì bị từ chối, cánh tay đứng yên, **không** chuyển sang trạng thái lỗi. Lệnh khác bất kỳ kết thúc chế độ này |
| `stop` | | Dừng ngay, xoá hàng đợi, **xoá luôn trạng thái lỗi** |
| `park`, `ready` | | Về tư thế PARK hoặc READY |

## Chương trình

| Lệnh | Tham số | Ý nghĩa |
|---|---|---|
| `program_add` | `linear`, `dwell` | Ghi tư thế cuối hàng đợi thành một bước (tối đa 64) |
| `program_get` | | Trả về `steps` |
| `program_delete` | `index` | Xoá một bước (đếm từ 0) |
| `program_clear` | | Xoá chương trình |
| `play` | `from`, `loop` | Chạy từ bước `from` (đếm từ 0), lặp lại nếu `loop` |

Chương trình lưu ở `/program.json` trong LittleFS.

## Nguồn và khôi phục

| Lệnh | Tham số | Ý nghĩa |
|---|---|---|
| `shutdown` | | Về PARK, ghi "tắt đúng cách", ngừng phát xung |
| `power_on` | | Bật lại servo sau `shutdown` |
| `recover` | `action`: `resume`, `park`, `dismiss` | Chỉ dùng ở chế độ `recovery`, xem README mục 6 |
| `clear_fault` | | Xoá lỗi sau khi đã kiểm tra robot |

## Hiệu chỉnh và cấu hình

| Lệnh | Tham số | Ý nghĩa |
|---|---|---|
| `get_calib` | | Trả về `dir`, `scale`, `trim`, `pulse_min`, `pulse_max`, `limits` |
| `set_calib` | cùng khoá với `kinematics/calibration.json` | Lưu vào flash. Từ chối giá trị vô lý (scale ngoài 0,5–2, TRIM quá ±45°) |
| `servo_raw` | `s` [6] | Đặt góc servo trực tiếp (vẫn kiểm tra giới hạn) |
| `fb_raw` | | Đọc điện áp phản hồi (mV), nếu có lắp |
| `set_fb` | `mv0` [6], `mv180` [6] | Lưu điện áp phản hồi ở 0° và 180° |
| `set_wifi` | `ssid`, `pass` | Lưu Wi-Fi nhà, có hiệu lực sau khi khởi động lại |
| `net` | | Địa chỉ IP |
| `ping`, `reboot` | | |
| `serial_status` | `on` | Chỉ trên USB: bật/tắt dòng trạng thái 20 Hz |

## Trạng thái

WebSocket nhận dòng trạng thái 20 Hz:

```json
{"t":"status","mode":"idle","q":[0,25,42,0,-10],"j6":0,"servo":[90,115,132,90,80,90],
 "us":[1500,1778,1967,1500,1389,1500],"tcp":[111,12.5,40],"approach":[0.491,0,-0.871],
 "gap":24.3,"tau":[0,0.87,0.33,0.02,0.04],"queue":false,"step":-1,"fault":"","outputs":true,"program":0}
```

| Trường | Ý nghĩa |
|---|---|
| `mode` | `boot`, `idle`, `moving`, `playing`, `streaming`, `recovery`, `parked`, `fault` |
| `q`, `j6` | Góc khớp **đã ra lệnh** (độ) |
| `servo`, `us` | Góc servo sau hiệu chỉnh, độ rộng xung (µs) |
| `tcp`, `approach`, `gap` | Vị trí tâm kẹp, hướng kẹp, độ mở kẹp |
| `tau` | Mô-men trọng lực trên J1–J5 (kg·cm) |
| `vbus`, `fb` | Chỉ có khi lắp mạch đo điện áp hoặc phản hồi góc |
| `recovery` | Chỉ có ở chế độ `recovery`: `playing`, `step` lúc mất điện |
