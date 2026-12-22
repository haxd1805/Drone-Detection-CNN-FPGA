# CHƯƠNG ĐÁNH GIÁ HIỆU NĂNG PHẦN CỨNG HỆ THỐNG PHÁT HIỆN UAV NHỎ TRÊN FPGA (CHECKPOINT STEP62 + OLED)

> **Nguồn dữ liệu và tính toàn vẹn của đối tượng đo:**
> Toàn bộ số liệu trong báo cáo này được trích xuất và đo đạc trực tiếp từ thiết kế phần cứng chốt **STEP62 + OLED** tại `STEP62_CAMERA_AEC60_V1/gowin_project/UAV_CNN_PRIMER25K_V2_BOARD_STEP4/UAV_CNN_PRIMER25K_V2_BOARD_STEP4.gprj` và file bitstream đang chạy trên board `impl/pnr/UAV_CNN_PRIMER25K_V2_BOARD_STEP4.fs` (`SHA256: 9DE250C9B349142D1CFC59751D09D71510FEBDFC93C08DE603BEA2D0FD861479`, tạo ngày `02/11/2026 16:18:35`). Quá trình đo hoàn toàn không chỉnh sửa RTL, ROM hay cấu hình tổng hợp của bản demo.

---

## 1. Phương pháp luận và Phân loại Chứng cứ Thực nghiệm

Để đảm bảo tính chặt chẽ khoa học khi trình bày trong luận văn, mọi thông số kỹ thuật được phân định rõ theo **5 nguồn chứng cứ**:

| Ký hiệu | Loại chứng cứ | Phương pháp thu thập và công cụ | Phạm vi áp dụng trong báo cáo |
|---|---|---|---|
| **[CALC]** | Tính toán lý thuyết từ kiến trúc | Đếm trực tiếp từ cấu hình lớp trong RTL & ROM | Số tham số, số phép tính MAC, số phép toán (OPs), GOPS_peak, thời gian truyền byte UART lý thuyết |
| **[SIM]** | Mô phỏng chính xác từng chu kỳ (Cycle-Accurate RTL Simulation) | **Icarus Verilog 13.0** (OSS CAD Suite) chạy trên RTL và ROM thật của `STEP62` | Chu kỳ từng trạng thái FSM và từng lớp CNN (P1), chu kỳ toàn chuỗi 4-tile + Argmax + Decoder + NMS (P2) |
| **[PNR]** | Báo cáo sau tổng hợp và đặt dây (Post-PnR Report) | **Gowin EDA V1.9.12.02** trên chip `GW5A-LV25MG121NC1/I0` | Tài nguyên `LUT`, `ALU`, `FF`, `BSRAM`, `DSP`, tần số F_max, Setup Slack (P3) và công suất ước lượng (P5) |
| **[BIT-EXACT]** | Đối chiếu trùng khớp từng bit giữa mô phỏng và mạch thật | So sánh đầu ra NMS của mô phỏng Icarus với log `.json` thu từ FPGA qua UART | Kiểm chứng toàn chuỗi trên ảnh thực tế `frame_00001_F005D.raw` (có UAV) và `frame_00001_F0000.raw` (không có UAV) |
| **[HW-PC]** | Đo thực nghiệm hệ thống qua log thời gian thực | Phân tích dấu thời gian (timestamp) trên 688 khoảng khung hình liên tiếp tại PC UART Monitor | Chu kỳ khung hình toàn cục T_frame và tốc độ FPS_system trong `captures_step62/detections.csv` và `DEMO_UAV_20261112/detections.csv` |

---

## 2. Phân tích Hiệu quả Cắt tỉa Kênh có Cấu trúc (Structured Channel Pruning) và Lượng tử hóa INT8

### 2.1. Đối chiếu kiến trúc trước và sau cắt tỉa kênh

Mô hình gốc sử dụng cấu hình kênh **6 – 12 – 18 – 18** ở bốn lớp tích chập 3×3 và **5 kênh** ở lớp Head 1×1. Phương pháp **Structured Channel Pruning dựa trên chuẩn L1-norm** xếp hạng mức độ đóng góp của từng bộ lọc và loại bỏ nguyên vẹn các kênh yếu, đưa mạng về cấu hình **Moderate 6 – 10 – 14 – 14**:

| Lớp mạng | Kích thước đầu vào (H × W) | Số kênh Gốc (C_in → C_out) | Số kênh Sau Pruning (C_in → C_out) | Tham số Trọng số + Bias (Gốc → Pruned) | Số phép tính MAC / tile (Gốc → Pruned) | Mức giảm MAC |
|---|---|---|---|---:|---:|---:|
| **Conv1 + ReLU** (3×3) | 96 × 96 | 1 → 6 | 1 → 6 | 60 → 60 | 497.664 → 497.664 | 0,00% |
| **MaxPool1** (2×2, stride 2) | 96×96 → 48×48 | 6 | 6 | 0 → 0 | — | — |
| **Conv2 + ReLU** (3×3) | 48 × 48 | 6 → 12 | 6 → 10 | 660 → 550 | 1.492.992 → 1.244.160 | −16,67% |
| **MaxPool2** (2×2, stride 2) | 48×48 → 24×24 | 12 → 10 | 10 | 0 → 0 | — | — |
| **Conv3 + ReLU** (3×3) | 24 × 24 | 12 → 18 | 10 → 14 | 1.962 → 1.274 | 1.119.744 → 725.760 | −35,19% |
| **Conv4 + ReLU** (3×3) | 24 × 24 | 18 → 18 | 14 → 14 | 2.934 → 1.778 | 1.679.616 → 1.016.064 | −39,51% |
| **Head** (1×1, tuyến tính) | 24 × 24 | 18 → 5 | 14 → 5 | 95 → 75 | 51.840 → 40.320 | −22,22% |
| **TỔNG CỘNG (1 Tile 96×96)** | — | **6–12–18–18→5** | **6–10–14–14→5** | **5.711 → 3.737 (−34,56%)** | **4.841.856 → 3.523.968** | **−27,22%** |
| **TỔNG CỘNG (1 Frame = 4 Tiles)** | 4 crop từ 160×120 | — | — | **3.737 tham số** | **19.367.424 → 14.095.872** | **−27,22%** |

### 2.2. Ý nghĩa phần cứng của Structured Channel Pruning kết hợp lượng tử hóa INT8/Q24

1. **Loại bỏ hoàn toàn chi phí giải mã chỉ mục thưa (Zero-Index Overhead):** Khác với cắt tỉa phi cấu trúc (unstructured pruning) đòi hỏi lưu trữ ma trận thưa dạng CSR/bitmap và mạng định tuyến chéo phức tạp để bỏ qua từng trọng số bằng 0, **Structured Channel Pruning** thu gọn trực tiếp chiều kênh C_in, C_out. Nhờ đó, bộ tăng tốc `uav_cnn_pingpong_4mac_packed_moderate_v1.v` giữ được cấu trúc truy cập bộ nhớ tuần tự, tất định và chuyển 100% tỷ lệ giảm MAC lý thuyết (**−27,22%**) thành tỷ lệ giảm chu kỳ tính toán thực tế.
2. **Đóng gói trọng số 32-bit (4-MAC Packed Weight ROM):** Bốn trọng số `INT8` của 4 kênh đầu ra liên tiếp (`oc .. oc+3`) tại cùng một vị trí tap `(ci, ky, kx)` được ghép thành một từ 32-bit duy nhất. Thiết kế này chỉ cần **1 cổng đọc BSRAM 32-bit mỗi chu kỳ** thay vì 4 cổng đọc 8-bit độc lập, ngăn chặn hiện tượng công cụ tổng hợp Gowin phải nhân bản (replicate) ROM trọng số ra 4 lần.
3. **Bảo toàn chất lượng phát hiện với số học hoàn toàn số nguyên:** Mạng sử dụng activation `U8` (các lớp ẩn sau ReLU), trọng số `S8` theo từng kênh đầu ra, thanh ghi cộng dồn có dấu 64-bit, bias `INT32`, và tái lượng tử hóa (requantization) bằng phép nhân điểm tĩnh `Q24` kèm làm tròn half-away-from-zero (`+ 8.388.608 >> 24`). Trên tập thẩm định Roboflow V10 (142 tile), checkpoint chốt Step4 đạt **F1 = 78,54%**, **AP50 = 69,99%**, và đối chiếu phần cứng–Python INT8 khớp **112/112 tile ứng viên trước NMS**.

---

## 3. Phân tích Độ trễ Suy luận CNN theo Từng Lớp và Từng Trạng thái FSM (P1)

### 3.1. Bảng kết quả đo chu kỳ và thời gian từng lớp CNN (trên 1 tile 96×96)

Số liệu dưới đây được trích xuất từ `PERF_01_CNN_LAYER_LATENCY.csv` và `PERF_01_CNN_STATE_BREAKDOWN.csv` bằng testbench `tb_perf_cnn_layer.v` tại tần số `f_clk = 50 MHz` (`T_clk = 20 ns`):

| Lớp (theo `debug_layer`) | Chu kỳ Khởi tạo (`INIT`) | Chu kỳ Tính MAC (`ISSUE` + `ACCUM`) | Chu kỳ Gộp Pool (`POS_DONE`) | Chu kỳ Requant Q24 (`MUL` + `ROUND` + `FINISH`) | Chu kỳ Ghi & Chuyển (`WRITE` + `ADVANCE`) | Tổng số chu kỳ lớp **[SIM]** | Thời gian @ 50 MHz (ms) | Tỷ trọng thời gian CNN |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **Conv1 + Pool1** (`l=0`) | 4.609 | 331.776 | 18.432 | 223.488 | 27.648 | **605.953** | **12,11906** | 21,06% |
| **Conv2 + Pool2** (`l=1`) | 1.729 | 746.496 | 6.912 | 103.680 | 11.520 | **870.337** | **17,40674** | **30,25%** |
| **Conv3** (`l=2`) | 2.305 | 414.720 | 2.304 | 134.784 | 16.128 | **570.241** | **11,40482** | 19,82% |
| **Conv4** (`l=3`) | 2.305 | 580.608 | 2.304 | 134.784 | 16.128 | **736.129** | **14,72258** | 25,59% |
| **Head 1×1** (`l=4`) | 1.153 | 32.256 | 1.152 | 54.144 | 5.760 | **94.465** | **1,88930** | 3,28% |
| **TỔNG TOÀN CNN (1 Tile)** | **12.101** | **2.105.856** | **31.104** | **650.880** | **77.184** | **2.877.125** | **57,54250** | **100,00%** |
| *Tỷ trọng theo chức năng* | *0,42%* | *73,19%* | *1,08%* | *22,62%* | *2,68%* | *100,00%* | — | — |
| **Nạp 9.216 byte vào CNN** | — | — | — | — | — | **9.217** (nếu cấp liên tục 1 px/cyc) / **27.647** (qua `uav_tile96_reader_v1` 3 cyc/px) | **0,18434** / **0,55294** | — |

### 3.2. Ba nhận xét kỹ thuật quan trọng từ số liệu P1

1. **Tính tất định tuyệt đối theo dữ liệu (100% Data-Independent Latency):**
   Khi chạy mô phỏng trên **4 tile đầu vào có phân bố pixel hoàn toàn khác nhau** (`step62_F005D_tile0` cắt từ ảnh camera thực tế, `train_tile`, `edges_tile`, `gradient_tile`), tổng số chu kỳ từ `start` đến `done` đều bằng chính xác **2.877.125 chu kỳ** và số chu kỳ của từng trạng thái trong từng lớp không lệch dù chỉ 1 chu kỳ.
   - *Nguyên nhân:* Vòng lặp dịch-cộng nối tiếp trong `S_REQ_MUL` dừng khi `req_multiplier <= 1`, trong đó `req_multiplier = layer_mult(layer, ch)` là hằng số hệ số tỷ lệ Q24 cố định trong ROM của từng kênh đầu ra, không phụ thuộc giá trị activation `req_multiplicand`.
   - *Ý nghĩa thực tiễn:* Bộ tăng tốc có thời gian đáp ứng hoàn toàn tất định (jitter = 0), rất phù hợp cho các vòng điều khiển thời gian thực trên thiết bị bay.
2. **Cơ chế gộp MaxPool trực tiếp vào bộ cộng dồn (Fused On-the-Fly MaxPooling):**
   Ở `Conv1` và `Conv2`, phép MaxPool 2×2 không ghi feature map kích thước đầy đủ (96×96×6 = 55.296 byte) ra RAM rồi đọc lại, mà tính lần lượt 4 vị trí `pool_pos = 0..3` trong cửa sổ 2×2, so sánh trực tiếp trên thanh ghi 64-bit `pool_max0..3` tại trạng thái `S_POS_DONE`, rồi **chỉ thực hiện Requant Q24 và ghi RAM một lần duy nhất cho mỗi cửa sổ 2×2**.
   - Cách làm này vừa giảm dung lượng BSRAM Ping-Pong từ 55.296 byte xuống còn đúng **13.824 byte/bank** (48×48×6), vừa tiết kiệm được 3/4 số lần chạy bộ tái lượng tử hóa Q24 ở hai lớp đầu.
3. **Phát hiện điểm nghẽn phụ tại bộ tái lượng tử hóa nối tiếp Q24 (`S_REQ_MUL`):**
   Mặc dù phép nhân-cộng tích chập chiếm **73,19%** thời gian (2.105.856 chu kỳ), giai đoạn tái lượng tử hóa Q24 (`S_REQ_MUL` + `ROUND` + `FINISH`) chiếm tới **22,62% tổng thời gian suy luận** (650.880 chu kỳ cho 38.592 byte đầu ra của cả 5 lớp, tức trung bình **16,87 chu kỳ cho mỗi byte đầu ra**, riêng `S_REQ_MUL` mất trung bình 14,87 chu kỳ dịch-cộng).
   - Đặc biệt ở `Conv1+Pool1`, số byte đầu ra cần ghi là 48×48×6 = 13.824 byte (nhiều nhất trong 5 lớp), nên riêng Requant ở `Conv1` tiêu tốn **223.488 chu kỳ** (chiếm 36,88% thời gian của lớp `Conv1+Pool1`). Tương tự ở `Head 1×1`, do kernel chỉ là 1×1, thời gian Requant (54.144 chu kỳ) thậm chí lớn hơn thời gian tính MAC (32.256 chu kỳ).
   - Đây là kết quả của quyết định thiết kế ưu tiên tiết kiệm khối DSP (dùng bộ nhân dịch-cộng bằng LUT thay vì khối nhân phần cứng 32×64 bit).

---

## 4. Phân tích Độ trễ Toàn Hệ thống từ Camera tới Phát hiện (End-to-End Timeline — P2)

### 4.1. Kiểm chứng trùng khớp từng bit (Bit-Exact) trên ảnh thực tế của STEP62

| Khung hình kiểm thử | Kết quả 4 ứng viên từ RTL (`dbg_cand_*`) | Kết quả sau NMS từ RTL (`result_*`) | Đối chiếu với file `.json` thu từ FPGA thật |
|---|---|---|---|
| **Ảnh dương** `frame_00001_F005D.raw` (Frame #93) | Tile 0..3 đều phát hiện `det=1`, `score_q8 = 231` (`0xE7`), `box = (68, 54)–(89, 71)` | Giữ lại **1 bbox**: `tile=0`, `score_q8=231`, `x1=68, y1=54, x2=89, y2=71` (`0x44, 0x36, 0x59, 0x47`) | **Khớp 100%** với `F=005D D=1 C=1 T=0 S=E7 X1=44 Y1=36 X2=59 Y2=47` trong `frame_00001_F005D.json` |
| **Ảnh âm** `frame_00001_F0000.raw` (Frame #0) | Tile 0..3 đều `det=0`, `score_q8 = 0, 1, 1, 1` (< ngưỡng 128) | `result_valid = 0` (0 bbox) | **Khớp 100%** với `F=0000 D=0 C=0 T=F S=00` trong `frame_00001_F0000.json` |

### 4.2. Bảng phân rã các mốc thời gian từ T0 đến T8

| Mốc / Khoảng thời gian | Mô tả chi tiết hoạt động phần cứng | Số chu kỳ `sys_clk` (50 MHz) | Thời gian (ms) | Tỷ trọng trong Core phát hiện (`T3→T6`) | Tỷ trọng trong Chu kỳ toàn hệ thống (`T8`) | Loại chứng cứ |
|---|---|---:|---:|---:|---:|---|
| **1. `T0 → T1` (Thu nhận & Tiền xử lý Camera)** | OV5640 xuất VGA 640×480 YUV422 (`HTS=1896, VTS=984` => 3.731.328 xung `cam_pclk` ~43,75 MHz), lọc trung bình 4×4 `(sum16+8)>>4` ghi vào 2 bank BSRAM 160×120. | ~4.264.375 (1 frame VGA trọn vẹn) / *(~3.250.000 TB từ lúc rearm)* | **85,288 ms** *(TB ~65,0 ms)* | — | **3,28% – 4,30%** | **[CALC]** + **[HW-PC]** |
| **2. `T1 → T3` (Truyền UART Snapshot ảnh xám)** | Gửi `16 B` header (`OV6SNAP!`) + `19.200 B` pixel + `4 B` `SUM32` = **19.220 byte** ở `115.200 baud` (`4.340 cyc/byte` + `115.283 cyc` đọc BSRAM). | **83.530.083** | **1.670,602 ms** | — | **84,30%** | **[CALC]** + **[SIM]** |
| **3a. Nạp 4 Tile 96×96 (`4 × TileLoad`)** | `uav_tile96_reader_v1` đọc 4 vùng chồng lấn (0,0), (64,0), (0,24), (64,24): 9.216 px × 3 cyc/px = 27.647 cyc/tile. | **110.588** | **2,21176 ms** | 0,951% | 0,112% | **[SIM]** |
| **3b. Suy luận CNN trên 4 Tile (`4 × CNN`)** | 4 lần chạy `uav_cnn_pingpong_4mac_packed_moderate_v1` (2.877.125 cyc/tile). | **11.508.500** | **230,17000 ms** | **98,987%** | **11,615%** | **[SIM]** |
| **3c. Head Argmax trên 4 Tile (`4 × Argmax`)** | `cnn_head_argmax_v1` quét 576 ô objectness (576 × 3 cyc) + đọc `tx, ty, tw, th` (4 × 3 cyc) = 1.741 cyc/tile. | **6.964** | **0,13928 ms** | 0,060% | 0,007% | **[SIM]** |
| **3d. BBox Decoder trên 4 Tile (`4 × Decoder`)** | `uav_c47_bbox_decoder_contract05_v1_1` tra 5 LUT sigmoid, nhân/chia 255, cắt biên [0..95] và cộng offset tile (6 cyc/tile). | **24** | **0,00048 ms** | 0,0002% | <0,001% | **[SIM]** |
| **3e. Reset CNN giữa các Tile + Handshake** | Giữ `cnn_rst_n = 0` trong 8 chu kỳ + chờ 4 chu kỳ giữa các tile (3 × 13 cyc) và chuyển trạng thái FSM. | **65** | **0,00130 ms** | 0,0006% | <0,001% | **[SIM]** |
| **3f. 4-Tile NMS IoU ≥ 0,5 (`T5 → T6`)** | `uav_c47_four_tile_nms_pipelined_v1_3` tính diện tích bằng nhân dịch-cộng 8-bit và kiểm tra `2 * inter >= union`. | **85** (ảnh dương) / **2** (ảnh âm) | **0,00170 ms** / **0,00004 ms** | 0,0007% | <0,001% | **[SIM]** |
| **TỔNG CỘNG CORE PHÁT HIỆN 4-TILE (`T3 → T6`)** | Toàn bộ quá trình đọc 4 tile + 4×CNN + 4×Argmax + 4×Decoder + NMS trên FPGA (chốt kết quả ra màn hình OLED). | **11.626.226** (dương) / **11.626.143** (âm) | **232,52452 ms** / **232,52286 ms** | **100,00%** | **11,73%** | **[SIM]** |
| **4. `T6 → T7` (Truyền kết quả UART F + Q)** | `uart_cam85_frame_diag_tx_v5` truyền 157 ký tự ASCII dòng `F=...` và `Q=...` ở 115.200 baud, sau đó kích `snapshot_rearm`. | **681.540** | **13,63080 ms** | — | **0,69%** | **[CALC]** + **[SIM]** |
| **TỔNG THỜI GIAN GIỮ FRAME TRÊN FPGA (`T1 → T7`)** | Từ lúc có frame xám trong BSRAM đến lúc truyền xong cả ảnh lẫn dòng `F/Q` và giải phóng camera. | **95.837.851** | **1.916,757 ms** | — | **96,72%** | **[SIM]** + **[CALC]** |
| **5. Chu kỳ toàn cục thực đo trên PC (`T8`)** | Khoảng cách thời gian giữa các frame liên tiếp ghi nhận tại PC UART Monitor (`T1→T7` + thời gian chờ cạnh lên `VSYNC` kế tiếp & thu 1 frame VGA). | ~99.085.000 | **1.981,7 ms** (`captures_step62`, N=218) / **1.983,0 ms** (`DEMO_UAV_20261112`, N=470) | — | **100,00%** | **[HW-PC]** |

### 4.3. Tổng kết 3 chỉ số Tốc độ khung hình (FPS) cần phân biệt rõ khi bảo vệ

1. **Tốc độ suy luận 1 tile của lõi CNN (`CNN Tile Rate`):** `50e6 / 2.877.125 = 17,378 tiles/s` (`57,54 ms/tile`).
2. **Tốc độ phát hiện toàn khung 4-tile của phần cứng FPGA khi không truyền ảnh thô UART (`Standalone FPGA Detection FPS`):** `50e6 / 11.626.226 = 4,3006 FPS` (`232,52 ms/frame`). Nếu tính thêm 13,63 ms truyền dòng kết quả `F/Q` mà bỏ truyền ảnh snapshot 19.220 byte, tốc độ đạt `1000 / (232,52 + 13,63) = 4,062 FPS`.
3. **Tốc độ hiển thị kèm stream ảnh xám 160×120 qua UART 115200 về PC (`Full Snapshot-Monitoring FPS`):** `1 / 1,9817 s = 0,5046 FPS` (buổi demo ngày 12/11: `0,5043 FPS`).

---

## 5. Phân tích Tài nguyên Phần cứng và Timing trên Gowin GW5A-LV25 (P3)

| Khối chức năng / Module trong `STEP62 + OLED` | Logic (`LUT + ALU`) | Riêng `LUT` | Riêng `ALU` | Thanh ghi `FF` | Khối `BSRAM` | Khối `DSP` | Tỷ trọng Logic | Vai trò trong hệ thống |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| **1. Bộ tăng tốc CNN C47 (`u_core/cnn` tổng)** | **3.798** | 3.081 | 717 | **967** | **21** | **4** | **42,99%** | 4-lane INT8×U8 MAC, FSM, Q24 nối tiếp, 2 bank Ping-Pong (16 BSRAM) + ROM trọng số (5 BSRAM) |
| **2. Giao tiếp UART Chẩn đoán F/Q (`u_frame_uart`)** | **1.215** | 1.188 | 27 | **1.214** | 0 | 0 | 13,75% | Đóng gói và truyền chuỗi 157 ký tự ASCII `F=...` và `Q=...` |
| **3. Giải mã BBox (`u_core/bbox`)** | **941** | 827 | 114 | **189** | **5** | **4** | 10,65% | 5 bảng LUT Sigmoid (5 pROM BSRAM), nhân/chia tọa độ, cộng offset tile |
| **4. Lọc 4-Tile NMS (`u_core/nms`)** | **660** | 477 | 183 | **394** | 0 | 0 | 7,47% | Tính diện tích giao/hợp bằng dịch-cộng và loại bỏ trùng lặp IoU ≥ 0,5 |
| **5. Hiển thị OLED SSD1306 (`u_oled` + `u_i2c`)** | **600** | 600 | 0 | **152** | 0 | 0 | 6,79% | Điều khiển trực tiếp màn hình OLED 128×64 qua I²C 100 kHz |
| **6. Khởi tạo Camera SCCB (`u_cam_control`)** | **595** | 595 | 0 | **166** | 0 | **1** | 6,73% | Cấp XCLK 25 MHz, chuỗi nguồn/reset và nạp bảng 96 thanh ghi AEC60 |
| **7. Truyền UART Snapshot + Rearm (`u_snapshot` + `u_rearm`)** | **312** | 281 | 31 | **149** | 0 | 0 | 3,53% | Đọc BSRAM camera phát gói `OV6SNAP!` 19.220 byte và bảo vệ rearm |
| **8. Thu nhận DVP & Box-filter 4×4 (`u_core/cam`)** | **220** | 174 | 46 | **105** | **17** | 0 | 2,49% | Nhận VGA YUV422, lọc trung bình 4×4, lưu 2 bank chẵn/lẻ (16 SDPB + 1 RAM tổng dọc) |
| **9. Head Argmax (`u_core/argmax`)** | **120** | 112 | 8 | **93** | 0 | 0 | 1,36% | Quét 576 ô tìm cực đại objectness và đọc 4 tham số hồi quy |
| **10. Bộ điều phối & Đọc Tile (`arbiter` + `adapter` + `scheduler` + top)** | **338** | 282 | 56 | **188** | 0 | 0 | 3,83% | Cắt 4 tile 96×96, điều phối FSM toàn cục, POR và đệm dữ liệu OLED |
| **TỔNG SAU PLACE & ROUTE (Toàn chip STEP62 + OLED)** | **8.835** | **7.617** | **1.218** | **3.617** *(3.613 logic + 4 I/O)* | **48** *(33 SDPB + 15 pROM)* | **5** *(8 MULT12×12 + 1 MULTALU27×18)* | **100,00%** | **Chiếm 39% Logic, 16% FF, 52% CLS (5.885/11.520), 86% BSRAM, 18% DSP, 24% I/O (20/86)** |

---

## 6. Phân tích Thông lượng Tính toán (MAC / Operations / GOPS) và Hiệu suất Kiến trúc (P4)

- **GOPS đỉnh lý thuyết (`GOPS_peak`):** `0,2000 GOPS` (`200,0 MOPS` tại 50 MHz, 4 lane / 2 chu kỳ = 2 MAC/cyc = 4 OPs/cyc).
- **GOPS hiệu dụng của lõi CNN (`GOPS_CNN`):** `0,12248 GOPS` (`122,48 MOPS`), đạt **61,24%** đỉnh lý thuyết.
- **GOPS hiệu dụng của toàn chuỗi phát hiện 4-tile (`GOPS_core`):** `0,12124 GOPS` (`121,24 MOPS`), đạt **60,62%** đỉnh lý thuyết.
- **Phân tích nguyên nhân hao hụt:** `61,24% = 83,67% (hiệu suất lấp đầy 4-lane do số kênh 6, 10, 14, 5) × 73,19% (tỷ lệ chu kỳ MAC trên tổng chu kỳ)`.

---

## 7. Phân tích Công suất, Năng lượng và Hiệu suất Năng lượng GOPS/W (P5)

| Chỉ số đánh giá | Tính trên Toàn chip FPGA bảo thủ (`P = 165,44 mW`) **[PNR]** | Tính trên Toàn chip hiệu chỉnh `cam_pclk` 43,75 MHz (`P ~ 130,4 mW`) **[CALC]** | Tính trên phạm vi Lõi CNN + Tĩnh (`P = 95,45 mW`) **[PNR]** | Tính riêng Công suất động Lõi CNN (`P_dyn,CNN = 42,00 mW`) **[PNR]** |
|---|---:|---:|---:|---:|
| **Năng lượng suy luận 1 tile** (`57,5425 ms`) | **9,520 mJ** | 7,504 mJ | **5,493 mJ** | 2,417 mJ |
| **Năng lượng phát hiện 1 frame 4-tile** (`232,525 ms`) | **38,468 mJ** | 30,321 mJ | **22,195 mJ** | 9,767 mJ |
| **Hiệu suất năng lượng Lõi CNN** (`0,12248 GOPS`) | **0,7403 GOPS/W** | 0,9393 GOPS/W | **1,2831 GOPS/W** | **2,9159 GOPS/W** |
| **Hiệu suất năng lượng Chuỗi phát hiện 4-tile** (`0,12124 GOPS`) | **0,7328 GOPS/W** | 0,9298 GOPS/W | **1,2702 GOPS/W** | **2,8864 GOPS/W** |


---

## 8. Đánh giá Tổng hợp: Ưu điểm, Hạn chế và Hướng Phát triển (Dùng cho Chương Kết luận Luận văn)

### 8.1. Những đóng góp và ưu điểm nổi bật đã được chứng minh bằng số liệu

1. **Hệ thống khép kín hoàn toàn trên chip (Complete Standalone Edge SoC-less Pipeline):** Toàn bộ chuỗi từ khởi tạo camera SCCB, thu ảnh DVP, lọc giảm mẫu $4 \times 4$, cắt 4 tile chồng lấn, suy luận CNN INT8 đã cắt tỉa, tìm cực đại Argmax, giải mã BBox bằng LUT, lọc trùng lặp NMS IoU 0,5 đến hiển thị trực tiếp lên màn hình OLED SSD1306 đều vận hành độc lập trên một FPGA cỡ nhỏ (Tang Primer 25K), **không cần CPU nhúng (ARM/RISC-V), không cần DRAM ngoài và không cần PC tham gia tính toán**.
2. **Chi phí tài nguyên logic và DSP cực thấp, công suất dưới 0,17 W:** Nhờ kết hợp Structured Channel Pruning (−34,56% tham số, −27,22% MAC), đóng gói trọng số 32-bit 4-lane và bộ nhớ Ping-Pong gộp MaxPool, riêng lõi CNN chỉ dùng **3.798 Logic (16,5% chip), 967 FF (4,2% chip), 21 BSRAM và 4 khối DSP**, tiêu thụ công suất động chỉ **42,0 mW** (toàn chip kể cả camera và ngoại vi chỉ **165,4 mW**).
3. **Độ trễ hoàn toàn tất định và kiểm chứng Bit-Exact 100%:** Thời gian suy luận không phụ thuộc dữ liệu đầu vào (**57,5425 ms/tile**, **232,525 ms/frame 4-tile**), và kết quả mô phỏng RTL khớp từng bit với dữ liệu thực tế thu từ phần cứng.

### 8.2. Hạn chế hiện tại và Nguyên nhân định lượng

1. **Tốc độ khung hình khi bật truyền ảnh về PC bị giới hạn bởi băng thông UART 115200 baud (0,5046 FPS):** Phân tích timeline P2 chỉ ra rằng việc truyền 19.220 byte ảnh xám thô mỗi frame chiếm tới **1.670,60 ms (84,30% chu kỳ frame)**, trong khi bản thân FPGA xử lý xong toàn bộ 4 tile + NMS chỉ trong **232,52 ms (4,30 FPS)**.
2. **Bộ nhân tái lượng tử hóa nối tiếp Q24 (`S_REQ_MUL`) chiếm 22,62% chu kỳ CNN:** Việc dùng bộ dịch-cộng nối tiếp giúp tiết kiệm DSP nhưng tiêu tốn 650.880 chu kỳ/tile.
3. **Lịch trình MAC 2 chu kỳ (`S_MAC_ISSUE` $\to$ `S_MAC_ACCUM`) và độ lẻ số kênh (6, 10, 14, 5):** Làm số MAC trung bình mỗi chu kỳ trong pha tính toán đạt $1,673\text{ MAC/cyc}$ thay vì $4,0\text{ MAC/cyc}$ nếu pipeline 1 chu kỳ/tap và làm tròn số kênh lên bội số của 4.
4. **Độ phân giải đầu vào 160×120 grayscale và 1 candidate/tile:** Thiết kế ưu tiên vừa khít 48/56 BSRAM trên chip nên giảm mẫu $4 \times 4$ từ VGA xuống $160 \times 120$ và chọn 1 ô có điểm objectness cao nhất mỗi tile; cách này rất hiệu quả cho bài toán phát hiện 1–2 UAV nhỏ nhưng có thể bỏ sót nếu có nhiều UAV nằm sát nhau trong cùng một tile $96 \times 96$.

### 8.3. Ba hướng tối ưu hóa định lượng cho công trình tiếp theo (không cần thay đổi mô hình AI)

| Hướng cải tiến | Thay đổi kỹ thuật cụ thể | Hiệu quả định lượng tính từ số liệu đã đo |
|---|---|---|
| **1. Tách chế độ truyền ảnh debug UART (hoặc nâng baud lên 921.600 / 2 Mbps)** | Khi bay thực tế chỉ truyền dòng kết quả `F/Q` 157 byte và hiển thị OLED, tắt `snapshot_hold` 19.220 byte (hoặc chỉ gửi ảnh mỗi $N$ frame). | Giảm thời gian giữ frame từ **1.916,8 ms** xuống còn **246,15 ms** ($232,52 + 13,63\text{ ms}$), tăng tốc độ hệ thống thực tế từ **0,50 FPS lên 4,06 FPS (gấp 8,1 lần)** ngay trên kiến trúc hiện tại. |
| **2. Pipeline hóa phép nhân Q24 bằng 2 khối DSP sẵn có (còn trống 23/28 DSP)** | Thay trạng thái lặp `S_REQ_MUL` (~14,87 chu kỳ/điểm) bằng bộ nhân DSP 2 chu kỳ cho phép nhân $64\text{ bit} \times 32\text{ bit}$. | Tiết kiệm $\sim \mathbf{496.500\text{ chu kỳ/tile}}$, giảm độ trễ 1 tile từ **57,54 ms xuống 47,61 ms (−17,3%)**, nâng tốc độ lõi 4-tile lên **5,19 FPS**. |
| **3. Pipeline chồng lấn đọc RAM/ROM 1 chu kỳ/tap (`S_MAC_ISSUE` song song `S_MAC_ACCUM`)** | Phát địa chỉ tap $k+1$ đồng thời khi đang nhân-cộng tap $k$ (tận dụng thanh ghi đầu ra BSRAM). | Giảm một nửa số chu kỳ MAC (tiết kiệm **1.052.928 chu kỳ/tile = −36,6%**), kết hợp với mục 2 sẽ đưa thời gian 1 tile xuống **26,55 ms**, đạt **~9,3 FPS** cho toàn bộ 4 tile trên cùng xung nhịp 50 MHz. |
