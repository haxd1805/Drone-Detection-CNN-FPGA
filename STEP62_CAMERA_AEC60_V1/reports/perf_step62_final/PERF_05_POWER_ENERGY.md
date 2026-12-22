# BÁO CÁO P5: CÔNG SUẤT, NĂNG LƯỢNG VÀ HIỆU SUẤT NĂNG LƯỢNG (STEP62 + OLED)

**Nguồn căn cứ:**
- Báo cáo phân tích công suất sau Place & Route của đúng checkpoint demo `STEP62 + OLED`:
  `STEP62_CAMERA_AEC60_V1/gowin_project/UAV_CNN_PRIMER25K_V2_BOARD_STEP4/impl/pnr/UAV_CNN_PRIMER25K_V2_BOARD_STEP4.power.html`
- Bitstream đối chứng: `UAV_CNN_PRIMER25K_V2_BOARD_STEP4.fs` (SHA256: `9DE250C9B349142D1CFC59751D09D71510FEBDFC93C08DE603BEA2D0FD861479`).
- Tình trạng thiết bị đo: Không có USB power meter / ampe kế phần cứng; toàn bộ số công suất dưới đây là **Gowin Post-PnR Power Estimation** và được ghi rõ điều kiện giả định.

---

## 1. Tổng hợp công suất ước lượng từ Gowin Power Analysis (Vectorless Default)

**Điều kiện cấu hình trong báo cáo Gowin (`V1.9.12.02`):**
- Chip: `GW5A-LV25MG121NC1/I0` (Commercial grade, Typical process, nhiệt độ môi trường $25,0^\circ\text{C}$, không tản nhiệt).
- Tỷ lệ chuyển trạng thái mặc định (Default Toggle Rate): `0.125` (12,5% trên cả I/O và logic nội; chưa nạp file VCD/SAIF).
- Nhiệt độ mối nối ước lượng (Junction Temperature): $30,59^\circ\text{C}$ ($\Theta_{JA} = 33,8^\circ\text{C/W}$).

### 1.1. Công suất tổng và theo đường nguồn (Supply Rails)

| Nguồn / Thành phần | Điện áp (V) | Dòng tĩnh Quiescent (mA) | Dòng động Dynamic (mA) | Công suất tĩnh (mW) | Công suất động (mW) | Tổng công suất (mW) | Tỷ trọng |
|---|---:|---:|---:|---:|---:|---:|---:|
| **VCC (Core)** | 0,90 | 30,004 | 121,109 | 27,004 | 108,998 | **136,002** | 82,21% |
| **VCCX (Aux)** | 3,30 | 3,000 | 0,453 | 9,900 | 1,495 | **11,395** | 6,89% |
| **VCCIO33 (I/O)** | 3,30 | 1,014 | 0,453 | 3,346 | 1,495 | **4,840** | 2,93% |
| **VCCLDO** | 3,30 | 4,000 | 0,000 | 13,200 | 0,000 | **13,200** | 7,98% |
| **TỔNG TOÀN CHIP FPGA** | — | — | — | **53,448 mW** | **111,988 mW** | **165,437 mW (0,1654 W)** | **100,00%** |

### 1.2. Công suất động theo loại khối phần cứng (By Block Type)

| Loại khối | Công suất (mW) | Tỷ trọng trong Dynamic Power | Nhận xét kỹ thuật |
|---|---:|---:|---|
| **BSRAM (48/56 khối)** | **103,672** | **92,57%** | Chiếm đại đa số công suất động do 17 BSRAM camera + 21 BSRAM CNN + 5 BSRAM decoder |
| **I/O (20 chân)** | **8,811** (tĩnh 5,422 + động 3,389) | 3,03% | Giao tiếp DVP camera, SCCB, UART và I²C OLED |
| **Logic (7.617 LUT + 1.218 ALU + 3.617 FF)** | **3,367** | 3,01% | Toàn bộ FSM, bộ cộng dồn 64-bit, dịch-cộng Q24, NMS |
| **DSP (5 khối / 8 MULT12X12)** | **1,560** | 1,39% | 4-lane INT8×U8 MAC và bộ nhân tọa độ |

### 1.3. Công suất động phân rã theo từng module trong `STEP62` (By Hierarchy)

| Module trong thiết kế | Đường dẫn Hierarchy | Công suất động (mW) | Tỷ trọng động | Ghi chú quan trọng |
|---|---|---:|---:|---|
| **Camera Capture + Downsample 4×4** | `u_core/cam` | **62,348** | 57,41% | *Lưu ý:* do `cam_pclk` chưa khai báo trong `.sdc`, Gowin mặc định gán `cam_pclk = 100 MHz`. Thực tế OV5640 chạy $\sim 42\text{–}43,75\text{ MHz}$, nên công suất thực của khối này thấp hơn ước lượng mặc định khoảng $2,3\times$ ($\sim 27\text{ mW}$). |
| **Bộ tăng tốc CNN C47 (tổng)** | `u_core/cnn` | **42,004** | 38,68% | Gồm 37,844 mW tại 2 bank RAM ping-pong (`u_bank_a` + `u_bank_b`), 2,540 mW tại các ROM trọng số, và 1,620 mW tại logic/DSP của CNN. |
| **BBox Decoder (5 LUT Sigmoid)** | `u_core/bbox` | **1,826** | 1,68% | 5 pROM BSRAM + bộ nhân/cắt tọa độ |
| **Khởi tạo Camera SCCB + XCLK** | `u_cam_control` | **1,337** | 1,23% | Bảng 96 thanh ghi AEC60 + I²C SCCB |
| **UART F/Q Diagnostic TX** | `u_frame_uart` | **0,362** | 0,33% | Truyền 157 ký tự kết quả |
| **4-Tile NMS** | `u_core/nms` | **0,331** | 0,30% | NMS IoU 0.5 |
| **OLED SSD1306 I²C** | `u_oled` | **0,121** | 0,11% | Hiển thị trực tiếp kết quả trên board |
| **UART Snapshot + Rearm** | `u_snapshot` + `u_rearm` | **0,108** | 0,10% | Truyền frame xám 160×120 |
| **Arbiter + TileReader + Adapter + Argmax + Scheduler** | Các khối còn lại trong `u_core` | **0,150** | 0,14% | Điều phối luồng dữ liệu |
| **Tổng Hierarchy Dynamic** | `uav_cam85_c47_board_stage_v6` | **108,599** | 100,00% | (+ 3,389 mW I/O dynamic = 111,988 mW) |

---

## 2. Năng lượng tiêu thụ và Hiệu suất năng lượng (GOPS/W)

Để đảm bảo tính trung thực khoa học, bảng dưới trình bày **cả 2 cách quy chiếu công suất**:
- **Cách A (Toàn chip FPGA — Bảo thủ nhất):** lấy toàn bộ $P_{\text{chip}} = \mathbf{165,437\text{ mW}}$ (`0,16544 W`, gồm cả tĩnh + động của mọi khối trên chip).
- **Cách B (Phạm vi lõi CNN + Tĩnh phân bổ hoặc Động thuần CNN):** riêng khối `u_core/cnn` tiêu thụ $P_{\text{cnn,dyn}} = \mathbf{42,004\text{ mW}}$ công suất động (hoặc nếu cộng toàn bộ công suất tĩnh của chip $53,448 + 42,004 = \mathbf{95,452\text{ mW}}$ như trường hợp isolated).

| Chỉ số đánh giá | Công thức | Tính trên Toàn chip FPGA ($P = 0,16544\text{ W}$) | Tính trên Lõi CNN + Quiescent ($P = 0,09545\text{ W}$) | Tính trên Dynamic riêng CNN ($P = 0,04200\text{ W}$) |
|---|---|---:|---:|---:|
| **Năng lượng 1 tile CNN** ($T_{\text{tile}} = 57,5425\text{ ms}$) | $E_{\text{tile}} = P \times T_{\text{tile}}$ | **9,520 mJ / tile** | **5,493 mJ / tile** | **2,417 mJ / tile** |
| **Năng lượng 1 frame phát hiện 4-tile** ($T_{\text{4tiles+NMS}} = 232,525\text{ ms}$) | $E_{\text{frame,core}} = P \times T_{\text{core}}$ | **38,468 mJ / frame** | **22,195 mJ / frame** | **9,767 mJ / frame** |
| **Hiệu suất năng lượng lõi CNN** ($\text{GOPS}_{\text{CNN}} = 0,12248$) | $\text{GOPS/W} = \dfrac{\text{GOPS}_{\text{CNN}}}{P}$ | **0,7403 GOPS/W** | **1,2831 GOPS/W** | **2,9159 GOPS/W** |
| **Hiệu suất năng lượng chuỗi phát hiện 4-tile** ($\text{GOPS}_{\text{core}} = 0,12124$) | $\text{GOPS/W} = \dfrac{\text{GOPS}_{\text{core}}}{P}$ | **0,7328 GOPS/W** | **1,2702 GOPS/W** | **2,8864 GOPS/W** |

> **Lưu ý trình bày trong luận văn:**
> - Con số **0,740 GOPS/W** (với $P_{\text{total}} = 165,44\text{ mW}$, $E_{\text{frame}} = 38,47\text{ mJ}$) là con số **an toàn và chặt chẽ nhất** vì đã tính toàn bộ công suất tĩnh và động của cả hệ thống FPGA (gồm cả camera capture BSRAM, decoder, NMS, UART, OLED).
> - Khi so sánh với các bài báo chỉ báo cáo công suất của riêng lõi accelerator CNN (không có camera capture trên chip), có thể dẫn thêm con số **1,283 GOPS/W** ($95,45\text{ mW}$, gồm Quiescent + CNN dynamic) để đối chiếu tương đương phạm vi.
