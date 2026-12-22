# STEP62 + OLED — Baseline evaluation (UART camera)

Báo cáo tự động: dữ liệu lấy từ các JSON do UART Monitor lưu, **không chỉnh CNN/weights/RTL**.

## Thống kê theo frame

| Nhóm | JSON hợp lệ | Frame có bbox | Tổng bbox | Tỉ lệ frame có bbox | Score lớn nhất | Warning |
|---|---:|---:|---:|---:|---:|---:|
| negative_100 | 100 | 27 | 45 | 27.0% | 253 | 0 |
| positive_40 | 247 | 179 | 246 | 72.5% | 255 | 0 |
| sky_negative_10 | 0 | 0 | 0 | N/A | — | 0 |

## Cách đọc số liệu

- `negative_100` và `sky_negative_10` được người dùng xác nhận không có UAV: mỗi frame có bbox là **frame FP**. Tỉ lệ trên là tỉ lệ **frame có phát hiện**, không phải FPR chuẩn ở mức ảnh độc lập.
- `positive_40`: số bbox / frame có bbox **không phải** true-positive, recall hoặc AP50. Phải xem overlay, gắn nhãn theo frame và có GT bbox mới tính IoU/AP50.
- Một ảnh trên laptop có thể sinh nhiều frame UART. Mỗi frame không tự động tương ứng một ảnh trong bộ 01–50.
- Tập ảnh kiểm thử AI tổng hợp chiếu lại trên màn hình laptop là **display-domain test**, không thay thế đánh giá UAV thật ngoài trời.
- Các nhóm cảnh liên tiếp có tương quan; không coi tất cả frame là mẫu thống kê độc lập.

## Ghi chú chất lượng (chờ điền sau khi đánh giá thủ công)

- UAV gần: kiểm tra bbox chỉ ở cánh quạt / bị chia thành nhiều phần.
- UAV xa: kiểm tra bbox bao đúng toàn bộ UAV.
- Có cây: kiểm tra bbox đặt trên ngọn cây, dù score cao.
- Trời/mây thuần túy: kiểm tra FP.

## Khả năng chuyển sang retrain

**Chưa chuyển sang huấn luyện ngay.** Khóa bản thu này làm baseline chẩn đoán; chụp thêm hard-negative riêng cho train, nhóm theo cảnh/nguồn để hạn chế leakage. Giữ frozen checkpoint và test chưa mở.

## Dữ liệu còn thiếu để báo cáo AP50 / recall thực sự

- Ánh xạ ảnh trình chiếu 01–50 ↔ khoảng frame UART; hoặc xem trực tiếp từng overlay.
- Nhãn `CORRECT`, `PARTIAL`, `BACKGROUND_FP`, `MIXED`, `MISS`, `UNCLEAR` cho các frame có UAV.
- Ground-truth bbox trên ảnh **camera 160×120** (không phải bbox ảnh JPG trên laptop) nếu tính IoU.


**Chưa thấy dữ liệu** `C:\FPGA\Projects\UAV_CNN_RETRAIN_V2\STEP62_CAMERA_AEC60_V1\reports\sky_negative_10`; để trống thay vì suy đoán.
