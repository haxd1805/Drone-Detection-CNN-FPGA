# STEP62 — Bộ phân tích baseline UART + CNN (chỉ bổ sung công cụ)

**Không tạo project Gowin mới. Không sửa RTL, CST, GPRJ, weights, OLED hoặc bitstream.**

## Cài vào STEP62 hiện tại

Sao chép **thư mục `tools\evaluation`** trong gói vào:

`C:\FPGA\Projects\UAV_CNN_RETRAIN_V2\STEP62_CAMERA_AEC60_V1\tools\evaluation`

Sau đó tại OSS CAD Suite / CMD:

```bat
cd /d C:\FPGA\Projects\UAV_CNN_RETRAIN_V2\STEP62_CAMERA_AEC60_V1
tools\evaluation\RUN_BASELINE_ANALYSIS.cmd
```

Hoặc:

```bat
py tools\evaluation\analyze_captures.py
```

Công cụ chỉ dùng thư viện tiêu chuẩn Python, không cần pip.

## Nơi chương trình tìm dữ liệu đã thu

- `reports\negative_100\frame_*.json` — 100 frame phòng KHÔNG UAV;
- `reports\positive_40\frame_*.json` — UAV hiển thị trên màn hình;
- `reports\sky_negative_10\frame_*.json` — trời/mây không UAV.

Nếu thư mục thực tế khác, chạy:

```bat
py tools\evaluation\analyze_captures.py --negative-dir "reports\negative_100" --positive-dir "reports\positive_40" --sky-dir "reports\sky_negative_10"
```

Lưu ý: nếu đã lưu toàn bộ nhóm ảnh UAV và trời/mây trong **một thư mục duy nhất**, phải chia/đánh dấu frame theo nhóm trước khi tính FP, tránh coi frame UAV là negative. Nếu chưa tách được, dùng `--positive-dir` trỏ tới thư mục chung nhưng kết quả đó chỉ để review thủ công, không được dùng làm thống kê nhóm positive/negative chính thức.

## Đầu ra

Chương trình tạo trong `reports\baseline_eval_v1`:

- `baseline_summary.md`: số frame, số frame có bbox, số bbox, score, warning.
- `baseline_stats.json`: số liệu để viết báo cáo.
- `frames_all.csv`: toàn bộ frame và bbox do UART báo.
- `review_positive.csv`: bảng review UAV, chưa có GT.
- `hard_negative_diagnostic.csv`: frame no-UAV có detection nhầm — **chỉ để phân tích**, chưa được tự động đưa vào TRAIN.
- `REVIEW_FRAMES.html`: trang xem overlay từng frame, chọn nhãn, nhập số ảnh trình chiếu (nếu biết), ghi chú, nhấn **Xuất review_manual.csv** để lưu lựa chọn.

## Quy tắc nhãn khi xem ảnh UAV

- `CORRECT`: bbox bao đúng UAV (đúng đối tượng, bao gần đủ thân và cánh).
- `PARTIAL`: bbox chỉ một phần UAV (ví dụ cánh quạt).
- `BACKGROUND_FP`: tất cả bbox ở cây/dây điện/góc nhà, không trúng UAV.
- `MIXED`: có bbox đúng UAV **và** bbox nhầm nền trên cùng frame.
- `MISS`: có UAV thật nhưng CNN không tạo bbox.
- `UNCLEAR`: ảnh mờ, khó đánh giá.

Một số tiêu chí cần xem **tất cả** bbox trong frame. Nếu có nhiều bbox, `MIXED` tốt hơn ghi `CORRECT` khi vẫn có FP ở cây.

## Điều không thể suy ra tự động

- AP50, IoU, recall, precision theo đối tượng **không thể tính chỉ từ F/Q** nếu không có GT bbox và ánh xạ ảnh laptop ↔ frame camera.
- Tỷ lệ frame có detection ở positive không phải recall.
- 40 ảnh UAV trình chiếu có thể tạo ~200 frame UART; không được đồng nhất chỉ số ảnh với F0.
- Dataset AI tổng hợp được chiếu qua laptop đánh giá tính năng ở **display domain**, không phải kết quả ngoài trời.

## Bước tiếp theo sau baseline

Giữ bản thu `negative_100` và `positive_40` làm **baseline chẩn đoán**. Thu **hard negatives mới ở các cảnh khác/phiên khác** (ngọn cây, dây điện, góc nhà, quạt, vật thể tối), gán nhãn **không UAV**, deduplicate theo cảnh, sau đó mới chuẩn bị tập train có kiểm soát. Không retrain và không chỉnh FPGA ngay.
