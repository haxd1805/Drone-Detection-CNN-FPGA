# STEP60 — UART Live Monitor V1 (phần mềm PC + đề xuất re-arm FPGA)

**Mục tiêu:** xem ảnh OV5640 grayscale 160×120 và các khung NMS do FPGA Tang Primer 25K tính, trên Windows; không sửa checkpoint STEP57 đã PASS.

## Phân loại kết quả

- **PC offline: ĐÃ PASS** — đọc RAW thật + JSON STEP57, giải mã F/Q, SUM32, nhiều packet liên tiếp, tình huống checksum sai, ảnh không bbox.
- **PC ↔ COM6 trên board: CHƯA KIỂM THỬ TRONG GÓI NÀY** — cần chạy trên máy Windows của bạn với FPGA thật.
- **Live video liên tục từ FPGA: CHƯA TRIỂN KHAI VÀO RTL ĐANG CHẠY** — cần re-arm capture, pipeline, UART. Bộ `rtl/` chỉ là **candidate độc lập**, chưa được kết nối với thiết kế STEP57.
- **Gowin synthesis, P&R, timing, SRAM, board của re-arm mới: CHƯA PASS**.

**Lưu ý tên bước:** `tools.zip` đã có `step58_replay_step57_board_nms.py` và `step59_replay_paper_board_pc_int8.py`. Vì thế đặt tên live monitor là STEP60, tránh đè STEP58/59.

## Cách chạy trên Windows

Giải nén gói STEP60 vào một thư mục mới, ví dụ:

`C:\FPGA\Projects\UAV_CNN_RETRAIN_V2\tools\STEP60_UART_LIVE_MONITOR_V1`

Mở CMD/PowerShell tại thư mục đó:

```bat
py -m pip install -r requirements.txt
py -m unittest discover -s tests -v
```

### 1) Xem dữ liệu thật đã chụp (không cần board)

```bat
py step60_live_monitor.py --mode replay --replay sample_board --scale 4
```

Hoặc nhấp `RUN_DEMO_WINDOWS.bat`.

Dòng trên dùng lại **một** snapshot đã chụp từ FPGA và lặp lại để xem giao diện; nó **không phải** camera thật đang stream.

### 2) Xem dữ liệu FPGA qua COM6

**Quan trọng:** đóng mọi Serial Monitor, PuTTY, Python script khác đang giữ COM6. Cắm và cấp nguồn FPGA. Kết nối đúng COM UART trước đó đã chạy được STEP57.

```bat
py step60_live_monitor.py --mode serial --port COM6 --baud 115200 --save-dir captures
```

Hoặc nhấp `RUN_COM6_WINDOWS.bat`.

Sau khi cửa sổ đã mở, **SRAM Program/reset FPGA** giống cách thu STEP57. Phần mềm sẽ tự đọc frame hoàn chỉnh và vẽ bbox. Với firmware STEP57 một lần, nó chỉ hiển thị 1 ảnh; sau đó hiển thị ảnh cuối kèm dấu hiệu không có frame mới. **Đây là hành vi đúng, không phải lỗi phần mềm.**

Phím: `S` lưu ảnh+overlay+RAW+JSON; `C` bật/tắt bbox candidate màu cam; `Q`/`Esc` thoát. Tham số `--save-dir captures` lưu toàn bộ frame hợp lệ kèm `detections.csv`. `--headless --max-frames 1` dành cho thử qua console.

Cần baud cao hơn: thay đổi **cả RTL UART TX và Python RX**, kiểm tra timing và đường USB-UART thực tế. Chỉ nâng `--baud` ở Python sẽ mất đồng bộ.

### 3) Kiểm tra RTL theo cơ chế read-only

```bat
py step60_board_preflight.py --project-dir "C:\duong_dan\PROJECT_STEP57_DA_COPY" --report "C:\duong_dan\reports\step60_board_preflight.json"
```

Script ghi hash SHA256, liệt kê file và các vị trí tín hiệu có khả năng liên quan. Nó **không sửa** source. Chỉ dùng trên **bản sao Gowin project STEP57 đang chạy**, tuyệt đối không sửa thẳng checkpoint frozen.

## Giao thức UART đang dùng (không đổi)

Một packet STEP57:

```
ASCII "OV6SNAP!" (8 byte)
uint16 width, uint16 height, uint32 N (little endian)
N=19200 bytes grayscale, width=160 height=120
uint32 SUM32 (little endian, = sum of pixel byte values modulo 2^32)
F=....\r\n  (57 byte dòng legacy)
Q=....\r\n  (100 byte debug, nếu có bản STEP57)
```

`Q` gồm 6 nibble trạng thái, 4 candidate, 4 result, mỗi candidate/result 11 hex; chọn `result_pulses` kết quả NMS có score khác 0. App kiểm tra F.C và Q.latched_count, Q.race, checksum và bbox hợp lệ. `F` có 4 ký tự đầu (`F=0000` trong capture đã cung cấp): **chưa xác nhận nó là frame ID tăng theo thời gian**, app đếm thứ tự packet nhận riêng để tránh hiểu nhầm.

Bbox **màu xanh** là output của NMS FPGA, không phải chạy YOLO/CNN trên Windows; candidates **màu cam** để debug tùy chọn. Score Q8/255 là giá trị số sau lượng tử hóa, không mặc nhiên là xác suất đã calibration.

## Các bước cần thiết để thành live nhiều frame

Với 115200 8N1, 19.2 KB/frame mất ít nhất khoảng **1.68 giây**, nên tối đa lý thuyết ~0.59 FPS, chưa kể CNN, UART metadata, đồng bộ chụp, chờ camera. Đây mới là "ảnh cập nhật liên tục" chứ chưa mượt như video 25 FPS.

Cần tạo **bản sao** STEP57 Gowin project rồi tích hợp có kiểm soát:

1. Tìm đường khởi động snapshot camera, tín hiệu `capture_done`/đã chốt RAW SRAM, tín hiệu toàn bộ CNN/NMS hoàn thành, và điều kiện **UART đã phát xong cả stop bit cuối của Q**. Đừng tự giả định `frame_complete` nghĩa là UART xong.
2. Xác minh camera OV5640 vẫn liên tục đưa pixel DVP sau warmup, địa chỉ SRAM được reset đúng khi bắt đầu frame mới và buffer không bị CNN/stream đọc đồng thời với ghi mới. Nếu chỉ có một buffer, phải tuần tự capture → infer → transmit → capture.
3. Mỗi frame mới phải clear latch, count, NMS state và Q candidate data. Không dùng global reset nếu có thể phá SCCB/camera, clock PLL hoặc model ROM; thêm local start/clear theo điều kiện module đã hỗ trợ.
4. Chỉ re-arm sau khi packet F/Q đã phát xong. **Không** lấy done sớm hơn UART; nếu re-arm giữa packet, ảnh và bbox có thể đến từ hai frame khác nhau.
5. Sau khi tích hợp, chạy testbench ≥3 frame gồm detection 1, detection 0, detection 2; kiểm tra checksum, bbox, không mất UART byte, không race, đồng bộ SRAM. Sau đó Gowin synthesis/P&R/timing và kiểm thử board COM6 ≥10 frame thay đổi thật.

`rtl/step60_rearm_controller_candidate.v` là **FSM tham khảo độc lập** (capture → infer → uart → capture). **Chưa được kết nối** vào camera/core/UART STEP57; các port `capture_done`, `inference_done`, `uart_packet_done` phải ánh xạ từ RTL thật. Có testbench kèm theo nhưng chưa mô phỏng ở đây nếu máy thiếu `iverilog`/`vvp`. Không sao chép FSM vào board mà chưa rà soát handshake/CDC.

## Dữ liệu mẫu và nguồn

`sample_board/snapshot_gray160x120.raw` cùng `step57_board_debug_capture.json` lấy từ một frame thật người dùng gửi:

- SHA256 RAW `10a1ab2bf235abcf54daf840757f3ffae21b5c510b7208b7fb74b69af8488706`
- SUM32 `3234492`
- F.C = 1, Q.race = 0, NMS box = `(66,31,82,47)`, score_q8 = 248.

`tools.zip` đầu vào chỉ có script Python, không chứa nguyên bản **Gowin `.gprj` và RTL đã stage** trong source project thực tế; vì vậy không thể sửa chính xác để chạy live trên board chỉ từ gói này. Cần cung cấp **bản sao project Gowin đang chạy (ít nhất board top, core, camera snapshot controller, UART snapshot TX, UART diagnostic TX và các dependency liên quan)** để tạo bản STEP60 RTL áp dụng được, không đụng bản frozen.
