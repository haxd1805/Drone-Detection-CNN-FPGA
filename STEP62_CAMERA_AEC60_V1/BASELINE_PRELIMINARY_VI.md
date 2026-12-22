# STEP62 + OLED — Kết quả baseline sơ bộ (theo dữ liệu người dùng đã gửi trong hội thoại)

**Trạng thái:** dữ liệu quan sát/báo cáo thủ công; chưa đối chiếu toàn bộ JSON/nhãn GT trên PC của người dùng.

## Âm tính — 100 frame trong phòng, không UAV

- 100 frame UART đã thu đủ, `race=0`, `warnings=[]` trong log đã gửi.
- **27/100 frame có ít nhất một bbox giả (27%)**.
- **Tổng 45 bbox giả** (từ thống kê trường `F.C`).
- F0001–F0032 (51 frame đầu): **27 frame có bbox giả**; từ F0033–F0063 (49 frame cuối) **0 bbox**. Người dùng ghi nhận ít nhất **40 frame cuối camera đứng yên trên trần** không có bbox.
- Các FP quan sát nổi bật ở đường viền tối, dây điện, ngọn cây/cấu trúc tương phản. Có FP score lớn (ví dụ ~231, 245, 252/255), nên chỉ tăng ngưỡng nhẹ không thể giải quyết toàn bộ.

## Trình chiếu UAV qua laptop

- Ảnh UAV gần: CNN nhiều lúc chỉ bao cánh quạt / một phần UAV.
- Ảnh UAV nhỏ xa: có trường hợp bbox khá chính xác.
- Có cây/ngọn cây: xuất hiện bbox giả, có trường hợp score gần cực đại.
- Chưa có toàn bộ JSON, ảnh ↔ frame mapping và nhãn GT nên **không công bố AP50, recall, precision**.

## Trình chiếu 10 ảnh trời/mây không có UAV

- Người dùng báo cáo không xuất hiện bbox trong cả **10 ảnh trình chiếu**.
- Đây là quan sát theo **ảnh trình chiếu**, chưa được tự động đối chiếu số frame UART tương ứng.

## Hướng ra quyết định

1. Chạy `tools\\evaluation\\RUN_BASELINE_ANALYSIS.cmd` để tạo báo cáo chính xác từ JSON gốc.
2. Dùng `REVIEW_FRAMES.html` đánh dấu đúng/sai một phần/mixed trên từng frame.
3. Giữ baseline không đổi; thu hard-negative **mới** cho training, không dùng luôn toàn bộ frame đánh giá để retrain.
4. Chỉ so sánh mô hình ứng viên sau retrain khi có tập validation/tập test độc lập.
5. Chưa cập nhật weights RTL/FPGA, chưa bật buzzer/cloud để tránh báo giả.
