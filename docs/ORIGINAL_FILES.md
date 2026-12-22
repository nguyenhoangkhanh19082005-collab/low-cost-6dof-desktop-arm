# File gốc của Mad Scientist / Original author's files

**English.** The base, waist, upper arm and forearm come from the 4-axis arm by Mad Scientist. The author shares the files publicly but states no licence, so they are not copied here. Download them from the links in the description of [How I Built This 3D Printed Robotic Arm](https://www.youtube.com/watch?v=wzj4bfTa_mA) and place the STL files as shown below.

**Tiếng Việt.** Đế, thân xoay, Arm 01 và Arm 02 là thiết kế của Mad Scientist. Tác giả chia sẻ file công khai nhưng không ghi giấy phép, nên kho này không chép lại. Hãy tải từ liên kết trong phần mô tả video [How I Built This 3D Printed Robotic Arm](https://www.youtube.com/watch?v=wzj4bfTa_mA) (mục *Arm stl files*).

## Vị trí đặt file

Đặt vào thư mục `Robotic arm stl files/` ở gốc kho, giữ nguyên tên. Git đã bỏ qua thư mục này.

| File | Chi tiết |
|---|---|
| `Robotic Arm 3D Model - Base.stl` | Đế |
| `Robotic Arm 3D Model - Waist.stl` | Thân xoay |
| `Robotic Arm 3D Model - Arm 01.stl` | Bắp tay |
| `Robotic Arm 3D Model - Arm 02 v3.stl` | Cẳng tay |

`Arm 03` không dùng: cụm cổ tay mới thay cho chi tiết này.

## Phần nào cần các file này

| Việc | Cần file gốc? |
|---|---|
| Động học, digital twin (mô phỏng), firmware, kiểm thử | Không |
| In các chi tiết 05–13 trong `GOI_IN_3D_robot6dof/` | Không |
| In các chi tiết 01–04 để lắp robot hoàn chỉnh | **Có** |
| Chạy lại CAD toàn tay, sách lắp ráp, xuất URDF và lưới 3D | **Có** |

Có file gốc rồi, chạy lệnh sau để tạo đủ 14 file in, đã đặt sẵn đúng hướng:

```powershell
python wrist_6dof/export_print_pack.py
```

## Mô hình 3D trong kho

Lưới 3D công khai (`digital_twin/meshes_public/` và gói ROS 2) thay bốn chi tiết trên bằng khối bao đơn giản hoá, chỉ thể hiện kích thước và vị trí, không dùng để in được. Các chi tiết tự thiết kế giữ nguyên hình dạng.

Muốn digital twin hiện hình dạng đầy đủ, đặt file gốc như trên rồi chạy `python kinematics/export_twin_meshes.py`. Kết quả nằm trong `digital_twin/meshes/` và chỉ lưu trên máy bạn.
