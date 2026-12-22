@echo off
rem Writes the web page (giao_dien_web.bin) to the ESP32-S3 with the esptool of the Arduino IDE.
rem 0x310000 is the "spiffs" partition in robot6dof\partitions.csv.
chcp 65001 >nul
setlocal
cd /d "%~dp0"
if not exist giao_dien_web.bin (
  echo Thiếu file giao_dien_web.bin. Tạo bằng lệnh: python firmware\make_web_image.py
  pause
  exit /b 1
)
set "TOOL="
for /d %%D in ("%LOCALAPPDATA%\Arduino15\packages\esp32\tools\esptool_py\*") do if exist "%%D\esptool.exe" set "TOOL=%%D\esptool.exe"
if not defined TOOL (
  echo Không thấy esptool. Hãy cài gói board "esp32 by Espressif Systems" trong Arduino IDE.
  pause
  exit /b 1
)
echo Nạp giao diện web vào ESP32-S3. Chương trình dạy điểm đã ghi trên robot sẽ bị xoá.
echo Đóng Serial Monitor và giao diện digital twin trước khi nạp.
echo.
set "PORT=%~1"
if not defined PORT set /p "PORT=Cổng COM của ESP32 (ví dụ COM5): "
"%TOOL%" --chip esp32s3 --port "%PORT%" --baud 460800 write_flash 0x310000 giao_dien_web.bin
if errorlevel 1 (echo. & echo NẠP LỖI. Giữ nút BOOT, bấm RESET, thả BOOT rồi chạy lại.) else (echo. & echo Đã nạp xong. Bấm RESET trên mạch.)
pause
