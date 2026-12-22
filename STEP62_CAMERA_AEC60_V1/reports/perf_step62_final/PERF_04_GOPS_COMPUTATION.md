# BÁO CÁO P4: TÍNH TOÁN MAC, OPERATIONS VÀ GOPS CỦA BỘ TĂNG TỐC CNN C47 (STEP62)

**Nguồn căn cứ:**
- RTL chuẩn đang chạy trên board: `STEP62_CAMERA_AEC60_V1/gowin_project/UAV_CNN_PRIMER25K_V2_BOARD_STEP4/src/uav_cnn_pingpong_4mac_packed_moderate_v1.v`
- Báo cáo timing P&R: `impl/pnr/UAV_CNN_PRIMER25K_V2_BOARD_STEP4.timing_paths` & `.sdc` (`sys_clk = 50,0 MHz`, chu kỳ `20,0 ns`, worst-case setup slack `+0,011 ns`)
- Bảng đo chu kỳ mô phỏng Icarus: `reports/perf_step62_final/PERF_01_CNN_LAYER_LATENCY.csv` và `PERF_02_END_TO_END_TIMELINE.csv`

---

## 1. Số tham số và số phép tính MAC / Operations lý thuyết

Mô hình CNN sau **Structured Channel Pruning (L1-norm)** chuyển từ cấu hình kênh gốc **6 – 12 – 18 – 18** (5.711 tham số; 4.841.856 MAC/tile) sang cấu hình **Moderate 6 – 10 – 14 – 14** với **Head 1×1 → 5 kênh** (3.737 tham số; giảm **34,56%** tham số và **27,22%** MAC).

Theo quy ước chuẩn trong các công trình tăng tốc CNN trên FPGA:
$$\text{1 MAC} = 1\text{ phép nhân} + 1\text{ phép cộng} = \mathbf{2\text{ OPs (Operations)}}$$

### 1.1. Bảng phân rã theo từng lớp trên **1 tile (96×96×1)**

| Lớp | Kích thước đầu vào ($H \times W \times C_{\text{in}}$) | Kernel | Kích thước đầu ra trước Pool ($H \times W \times C_{\text{out}}$) | Số MAC / tile | Số OPs / tile ($2 \times \text{MAC}$) | Tỷ trọng MAC |
|---|---|---|---:|---:|---:|---:|
| **Conv1 + ReLU** (+ Pool1 2×2) | $96 \times 96 \times 1$ | $3 \times 3$ | $96 \times 96 \times 6$ (sau Pool: $48 \times 48 \times 6$) | 497.664 | 995.328 | 14,12% |
| **Conv2 + ReLU** (+ Pool2 2×2) | $48 \times 48 \times 6$ | $3 \times 3$ | $48 \times 48 \times 10$ (sau Pool: $24 \times 24 \times 10$) | 1.244.160 | 2.488.320 | 35,31% |
| **Conv3 + ReLU** | $24 \times 24 \times 10$ | $3 \times 3$ | $24 \times 24 \times 14$ | 725.760 | 1.451.520 | 20,60% |
| **Conv4 + ReLU** | $24 \times 24 \times 14$ | $3 \times 3$ | $24 \times 24 \times 14$ | 1.016.064 | 2.032.128 | 28,83% |
| **Head 1×1** | $24 \times 24 \times 14$ | $1 \times 1$ | $24 \times 24 \times 5$ | 40.320 | 80.640 | 1,14% |
| **Tổng 1 tile (96×96)** | | | | **3.523.968** | **7.047.936 (0,007048 GOP)** | **100,00%** |
| **Tổng 1 frame (4 tiles)** | 4 crop 96×96 từ ảnh 160×120 | | | **14.095.872** | **28.191.744 (0,028192 GOP)** | — |

*(Lưu ý: Số OPs trên chỉ tính riêng phép nhân-cộng của các lớp tích chập và Head 1×1; không cộng thêm phép so sánh MaxPool, requantization Q24, BBox Decoder hay NMS).*

---

## 2. Công suất tính toán đỉnh lý thuyết (Theoretical Peak GOPS)

Trong module `uav_cnn_pingpong_4mac_packed_moderate_v1.v`:
- Có **4 nhánh nhân-cộng song song (4 MAC lanes)** tính đồng thời 4 kênh đầu ra (`oc, oc+1, oc+2, oc+3`) từ cùng một byte feature đầu vào.
- Tuy nhiên, để thỏa mãn timing 50 MHz trên BSRAM đồng bộ của Gowin GW5A-LV25, mỗi tap tích chập đi qua **2 trạng thái liên tiếp**:
  1. `S_MAC_ISSUE` (1 chu kỳ): phát địa chỉ tổ hợp đọc RAM feature và ROM trọng số 32-bit packed.
  2. `S_MAC_ACCUM` (1 chu kỳ): nhận dữ liệu từ RAM/ROM và thực hiện 4 phép nhân-cộng song song vào `acc0..acc3`.
- Như vậy, ở tốc độ đỉnh khi cả 4 lane đều hợp lệ, phần cứng hoàn thành **4 MAC mỗi 2 chu kỳ clock**, tức trung bình:
  $$\text{MAC}_{\text{peak/cycle}} = \frac{4\text{ MAC}}{2\text{ cycles}} = \mathbf{2,0\text{ MAC/cycle}} = \mathbf{4,0\text{ OPs/cycle}}$$
- Tại tần số clock hệ thống $f_{\text{clk}} = 50\text{ MHz}$:
  $$\text{GOPS}_{\text{peak}} = \frac{2 \times \text{MAC}_{\text{peak/cycle}} \times f_{\text{clk}}}{10^9} = \frac{4,0 \times 50 \times 10^6}{10^9} = \mathbf{0,2000\text{ GOPS}}\text{ (200,0 MOPS)}$$

---

## 3. Hiệu suất sử dụng lane (Lane Occupancy) và GOPS hiệu dụng theo từng lớp

Vì số kênh đầu ra sau pruning là `6, 10, 14, 14, 5` (không chia hết cho 4), nhóm 4 kênh cuối cùng của mỗi lớp chỉ kích hoạt 2 lane (với `6, 10, 14` kênh) hoặc 1 lane (với `5` kênh ở Head):

| Lớp | Số nhóm 4 kênh ($\lceil C_{\text{out}}/4 \rceil$) | Lane trung bình hoạt động khi tính MAC | Cycles MAC (`ISSUE+ACCUM`) | Tổng cycles lớp (gồm Requant + Pool + Write) | Thời gian @ 50 MHz (ms) | GOPS hiệu dụng trong lớp | Hiệu suất đạt được so với $\text{GOPS}_{\text{peak}}$ |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Conv1 + Pool1** | $\lceil 6/4 \rceil = 2$ (4 + 2) | $6/8 = 75,00\%$ | 331.776 | 605.953 | 12,119 | **0,0821 GOPS** | 41,06% |
| **Conv2 + Pool2** | $\lceil 10/4 \rceil = 3$ (4+4+2) | $10/12 = 83,33\%$ | 746.496 | 870.337 | 17,407 | **0,1429 GOPS** | 71,47% |
| **Conv3** | $\lceil 14/4 \rceil = 4$ (4+4+4+2) | $14/16 = 87,50\%$ | 414.720 | 570.241 | 11,405 | **0,1273 GOPS** | 63,64% |
| **Conv4** | $\lceil 14/4 \rceil = 4$ (4+4+4+2) | $14/16 = 87,50\%$ | 580.608 | 736.129 | 14,723 | **0,1380 GOPS** | 69,02% |
| **Head 1×1** | $\lceil 5/4 \rceil = 2$ (4 + 1) | $5/8 = 62,50\%$ | 32.256 | 94.465 | 1,889 | **0,0427 GOPS** | 21,34% |
| **Toàn CNN (1 tile)** | — | **83,67%** | **2.105.856** | **2.877.125** | **57,5425** | **0,12248 GOPS** | **61,24%** |

---

## 4. Tổng hợp GOPS ở 3 phạm vi đo (bắt buộc tách bạch khi viết luận văn)

| Phạm vi định nghĩa | Công thức | Chu kỳ / Thời gian (@ 50 MHz) | Tốc độ khung/tile | Thông lượng tính toán (**GOPS**) | Hiệu suất so với đỉnh (0,200 GOPS) | Ý nghĩa trong báo cáo |
|---|---|---:|---:|---:|---:|---|
| **1. Riêng lõi CNN (1 tile, `start` $\to$ `done`)** | $\dfrac{7.047.936 \times 50\text{ MHz}}{2.877.125 \times 10^9}$ | 2.877.125 cycles (`57,5425 ms`) | 17,378 tiles/s | **0,12248 GOPS** (122,48 MOPS) | **61,24%** | Đánh giá kiến trúc bộ tăng tốc CNN độc lập |
| **2. Toàn chuỗi phát hiện 4-tile trên FPGA (`T3` $\to$ `T6`: TileReader + 4×CNN + Argmax + Decoder + NMS)** | $\dfrac{28.191.744 \times 50\text{ MHz}}{11.626.226 \times 10^9}$ | 11.626.226 cycles (`232,5245 ms`) | **4,3006 FPS** | **0,12124 GOPS** (121,24 MOPS) | **60,62%** | Thông lượng thực của toàn bộ pipeline xử lý ảnh + AI + hậu xử lý trên FPGA khi không bị chặn bởi stream ảnh UART |
| **3. Toàn hệ thống kèm truyền ảnh debug UART 115200 (`T1` $\to$ `T7` / PC Monitor)** | $\dfrac{28.191.744 \times 0,5046\text{ FPS}}{10^9}$ | $\sim 99,09 \times 10^6$ cycles (`1.981,7 ms`) | **0,5046 FPS** | **0,01423 GOPS** (14,23 MOPS) | 7,11% | Tốc độ quan sát trên PC khi bật truyền toàn bộ ảnh xám 19.220 byte qua UART 115200 baud mỗi frame |
