#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OUTDOOR FIELD-TEST LIVE MONITOR & UART EVALUATOR (STEP62 / C47-FAST)
--------------------------------------------------------------------
Plug-and-play PC ground-station for outdoor UAV testing with the 3D-printed
Tang Primer 25K + OV5640 + ST7735 camera box.

Features:
  1. Auto-detects COM port (hot-plug friendly: waits for USB power-on and auto-reconnects).
  2. Dual-mode UART decoder (never hangs):
       - FULL SNAPSHOT MODE: OV6SNAP! + 160x120 raw grayscale + SUM32 + F=... + Q=...
         (from UAV_CNN_PRIMER25K_V2_BOARD_TFT_ST7735_FAST_FIELDTEST.fs or STEP4)
       - FAST TELEMETRY MODE: F=...\r\n + Q=...\r\n at full real-time FPS
         (from standalone UAV_CNN_PRIMER25K_V2_BOARD_TFT_ST7735_FAST.fs)
  3. Live Dual-Pane Display:
       - Left : STEP60_PREVIEW-identical 160x120 (4x = 640x480) camera view + green FPGA NMS BBox
       - Right: Live Outdoor Field-Test Metrics (Detection Rate %, False Positive / Frame)
                + real-time scrolling UART log terminal (F=... / Q=...)
  4. 1-Key Scene Tagging for 200-300 frame Field Test:
       [1] Tag incoming frames as POSITIVE (Co UAV -> computes Detection Rate %)
       [2] Tag incoming frames as NEGATIVE (Khong UAV: troi/cay/nha -> computes FP/frame)
       [SPACE] PAUSE metric counting while moving/repositioning camera (still displays & logs)
       [S] Bookmark current frame into best_fig9/ (ready for Fig. 9 / Hinh 3.20-3.21 in thesis!)
       [C] Toggle orange pre-NMS candidate boxes
       [Q / ESC] Finish & write BAO_CAO_FIELD_TEST_SUMMARY.txt + .md
"""
from __future__ import annotations

import argparse
import csv
import json
import queue
import re
import shutil
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional

import numpy as np

MAGIC = b"OV6SNAP!"
ROTATE_VIEW_180 = True  # Xoay anh hien thi 180 do (BBox xoay theo). Doi False neu muon goc nhu cu.
WIDTH, HEIGHT, N_PIXELS = 160, 120, 160 * 120

F_PATTERN = re.compile(
    r"^F=([0-9A-F]{4}) D=([01]) C=([0-4]) T=([0-9A-F]) S=([0-9A-F]{2}) "
    r"X1=([0-9A-F]{2}) Y1=([0-9A-F]{2}) X2=([0-9A-F]{2}) Y2=([0-9A-F]{2}) "
    r"E=([01]) L=([01])$"
)
Q_PATTERN = re.compile(r"^Q=([0-9A-F]{6}):([0-9A-F]{44}):([0-9A-F]{44})$")


def require_cv2():
    try:
        import cv2
        return cv2
    except ImportError as exc:
        raise SystemExit(
            "Thieu thu vien opencv-python. Hay chay: py -m pip install opencv-python pyserial numpy"
        ) from exc


@dataclass(frozen=True)
class Box:
    tile: int
    score_q8: int
    x1: int
    y1: int
    x2: int
    y2: int

    def valid(self, width: int = WIDTH, height: int = HEIGHT) -> bool:
        return 0 <= self.x1 < self.x2 < width and 0 <= self.y1 < self.y2 < height

    def as_dict(self) -> dict:
        return {
            "tile": self.tile,
            "score_q8": self.score_q8,
            "x1": self.x1,
            "y1": self.y1,
            "x2": self.x2,
            "y2": self.y2,
            "box": [self.x1, self.y1, self.x2, self.y2],
        }


@dataclass
class FrameRecord:
    has_image: bool
    frame: Optional[bytes]
    checksum: Optional[int]
    f_line: str
    q_line: Optional[str]
    frame_id: int
    detected: bool
    declared_count: int
    boxes: list[Box]
    candidates: list[Box]
    fault_e: int
    fault_l: int
    warnings: list[str]
    timestamp_str: str


def parse_f_line(f_str: str) -> Optional[dict]:
    m = F_PATTERN.fullmatch(f_str.strip())
    if not m:
        return None
    vals = [int(x, 16) for x in m.groups()]
    fid, det, cnt, tile, score, x1, y1, x2, y2, fe, fl = vals
    return {
        "frame_id": fid,
        "detected": bool(det),
        "count": cnt,
        "tile": tile,
        "box": Box(tile, score, x1, y1, x2, y2),
        "fault_e": fe,
        "fault_l": fl,
    }


def parse_q_line(q_str: str) -> Optional[dict]:
    m = Q_PATTERN.fullmatch(q_str.strip())
    if not m:
        return None
    head, cands_hex, res_hex = m.groups()
    mask, cand_p, res_p, res_e, latched, race = (int(c, 16) for c in head)
    candidates: list[Box] = []
    for i in range(4):
        seg = cands_hex[i * 11 : (i + 1) * 11]
        if int(seg[0], 16):
            candidates.append(Box(i, *[int(seg[k : k + 2], 16) for k in (1, 3, 5, 7, 9)]))
    results: list[Box] = []
    for i in range(min(4, res_p)):
        seg = res_hex[i * 11 : (i + 1) * 11]
        tile = int(seg[0], 16)
        sc, x1, y1, x2, y2 = (int(seg[k : k + 2], 16) for k in (1, 3, 5, 7, 9))
        if sc > 0:
            results.append(Box(tile, sc, x1, y1, x2, y2))
    return {
        "mask": mask,
        "cand_pulses": cand_p,
        "result_pulses": res_p,
        "result_edges": res_e,
        "latched_count": latched,
        "race": race,
        "candidates": candidates,
        "results": results,
    }


def build_record(
    f_line: str,
    q_line: Optional[str] = None,
    frame_bytes: Optional[bytes] = None,
    board_sum: Optional[int] = None,
) -> FrameRecord:
    fm = parse_f_line(f_line)
    if fm is None:
        raise ValueError(f"Invalid F= line: {f_line!r}")

    warnings: list[str] = []
    if fm["fault_e"] or fm["fault_l"]:
        warnings.append(f"FPGA flag E={fm['fault_e']} L={fm['fault_l']}")

    boxes = [fm["box"]] if (fm["detected"] and fm["box"].valid()) else []
    candidates: list[Box] = []

    if q_line:
        qm = parse_q_line(q_line)
        if qm is not None:
            boxes = [b for b in qm["results"] if b.valid()]
            candidates = [c for c in qm["candidates"] if c.valid()]
            if qm["latched_count"] != fm["count"]:
                warnings.append("F.C != Q.latched")
            if qm["race"]:
                warnings.append("Q.race != 0")
        else:
            warnings.append("Malformed Q= line")

    checksum = None
    has_img = False
    if frame_bytes is not None:
        if len(frame_bytes) != N_PIXELS:
            raise ValueError(f"Wrong image size {len(frame_bytes)}")
        checksum = sum(frame_bytes) & 0xFFFFFFFF
        if board_sum is not None and checksum != board_sum:
            raise ValueError(f"SUM32 mismatch board={board_sum} host={checksum}")
        has_img = True

    return FrameRecord(
        has_image=has_img,
        frame=frame_bytes,
        checksum=checksum,
        f_line=f_line.strip(),
        q_line=q_line.strip() if q_line else None,
        frame_id=fm["frame_id"],
        detected=fm["detected"] or (len(boxes) > 0),
        declared_count=fm["count"],
        boxes=boxes,
        candidates=candidates,
        fault_e=fm["fault_e"],
        fault_l=fm["fault_l"],
        warnings=warnings,
        timestamp_str=datetime.now().strftime("%H:%M:%S.%f")[:-3],
    )


class HybridUartDecoder:
    """Decodes BOTH OV6SNAP! binary+ASCII packets AND standalone F=/Q= telemetry lines."""

    def __init__(self, ser, stop_cb):
        self.ser = ser
        self.stop_cb = stop_cb
        self.buf = bytearray()

    def _fill(self, min_bytes: int = 1, timeout: float = 0.5) -> bool:
        deadline = time.monotonic() + timeout
        while len(self.buf) < min_bytes:
            if self.stop_cb():
                return False
            waiting = getattr(self.ser, "in_waiting", 0) or 0
            chunk = self.ser.read(max(1, min(4096, waiting if waiting else (min_bytes - len(self.buf)))))
            if chunk:
                self.buf.extend(chunk)
            elif time.monotonic() >= deadline:
                return False
        return True

    def _read_exact(self, n: int, timeout: float = 8.0) -> Optional[bytes]:
        if not self._fill(n, timeout=timeout):
            return None
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def _read_ascii_line(self, timeout: float = 2.0, max_len: int = 240) -> Optional[str]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not self.stop_cb():
            nl = self.buf.find(b"\n")
            if nl != -1:
                if nl > max_len:
                    del self.buf[:1]
                    return None
                raw = bytes(self.buf[: nl + 1])
                del self.buf[: nl + 1]
                return raw.decode("ascii", errors="replace").strip()
            if len(self.buf) > max_len:
                del self.buf[:1]
                return None
            self._fill(len(self.buf) + 1, timeout=0.15)
        return None

    def next_record(self) -> Optional[FrameRecord]:
        while not self.stop_cb():
            if not self._fill(1, timeout=0.25):
                continue

            # Check if buffer has OV6SNAP! magic or F= telemetry line
            idx_snap = self.buf.find(MAGIC)
            idx_f = self.buf.find(b"F=")

            if idx_snap != -1 and (idx_f == -1 or idx_snap <= idx_f):
                # Discard any noise before OV6SNAP!
                if idx_snap > 0:
                    del self.buf[:idx_snap]
                del self.buf[: len(MAGIC)]
                hdr = self._read_exact(8, timeout=4.0)
                if not hdr:
                    continue
                w, h, n = struct.unpack("<HHI", hdr)
                if (w, h, n) != (WIDTH, HEIGHT, N_PIXELS):
                    continue
                pixels = self._read_exact(N_PIXELS, timeout=10.0)
                if not pixels:
                    continue
                sbytes = self._read_exact(4, timeout=2.0)
                if not sbytes:
                    continue
                board_sum = struct.unpack("<I", sbytes)[0]
                f_line = self._read_ascii_line(timeout=3.0)
                if not f_line or not f_line.startswith("F="):
                    continue
                # Optional Q= line right after F=
                q_line = None
                if self._fill(2, timeout=0.30) and bytes(self.buf[:2]) == b"Q=":
                    q_line = self._read_ascii_line(timeout=2.0)
                return build_record(f_line, q_line, pixels, board_sum)

            if idx_f != -1:
                # Make sure we didn't catch partial 'OV6SNAP' right before F=
                if idx_f > 0:
                    # Keep last 7 bytes only if they could be a prefix of OV6SNAP!
                    del self.buf[:idx_f]
                f_line = self._read_ascii_line(timeout=1.5)
                if not f_line:
                    continue
                if parse_f_line(f_line) is None:
                    continue
                q_line = None
                if self._fill(2, timeout=0.15) and bytes(self.buf[:2]) == b"Q=":
                    q_line = self._read_ascii_line(timeout=1.0)
                return build_record(f_line, q_line, None, None)

            # Neither magic nor F= yet: trim old garbage keeping last 8 bytes
            if len(self.buf) > 64:
                del self.buf[:-8]
            else:
                self._fill(len(self.buf) + 1, timeout=0.1)
        return None


def auto_detect_port(preferred: Optional[str]) -> Optional[str]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return preferred
    ports = list(list_ports.comports())
    if preferred and preferred.upper() != "AUTO":
        for p in ports:
            if p.device.upper() == preferred.upper():
                return p.device
        return None
    # Score ports: on FTDI FT2232H (VID_0403&PID_6010, Tang Primer 25K),
    # Channel A (...A / MI_00) is JTAG and Channel B (...B / MI_01) is UART!
    scored = []
    for p in ports:
        hwid = (p.hwid or "").upper()
        desc = f"{p.description} {p.manufacturer} {p.hwid}".lower()
        score = 0
        if any(k in desc for k in ("sipeed", "ftdi", "ch340", "cp210", "usb serial", "usb-serial", "uart", "bl702")):
            score += 10
        if "0403:6010" in hwid or "VID_0403+PID_6010" in hwid:
            if re.search(r"SER=[^ \s]+B\b", hwid) or "MI_01" in hwid:
                score += 50   # Channel B = FPGA UART TX/RX
            elif re.search(r"SER=[^ \s]+A\b", hwid) or "MI_00" in hwid:
                score -= 50   # Channel A = JTAG (never carries UART text)
        if "bluetooth" in desc:
            score -= 100
        scored.append((score, p.device, p.description))
    if not scored:
        return None
    scored.sort(reverse=True)
    return scored[0][1]


def render_step60_view(
    rec: Optional[FrameRecord],
    scale: int = 4,
    show_candidates: bool = False,
    port_label: str = "COM6",
    fps: float = 0.0,
) -> np.ndarray:
    """Renders the exact STEP60_PREVIEW.png camera + green BBox + bottom status block."""
    cv2 = require_cv2()
    img_w, img_h = WIDTH * scale, HEIGHT * scale
    info_h = 130
    canvas = np.zeros((img_h + info_h, img_w, 3), dtype=np.uint8)

    if rec is None:
        canvas[:img_h] = 18
        cv2.putText(
            canvas,
            f"DANG CHO KET NOI HOP CAMERA ({port_label})...",
            (22, img_h // 2 - 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (120, 220, 255),
            2,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            "Hay cam cap USB / cap nguon cho hop FPGA Tang Primer 25K",
            (22, img_h // 2 + 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (190, 190, 190),
            1,
            cv2.LINE_AA,
        )
        return canvas

    if rec.has_image and rec.frame is not None:
        raw = np.frombuffer(rec.frame, dtype=np.uint8).reshape(HEIGHT, WIDTH)
        rgb = cv2.cvtColor(raw, cv2.COLOR_GRAY2BGR)
    else:
        # Telemetry-only fallback radar grid (160x120)
        rgb = np.full((HEIGHT, WIDTH, 3), 24, dtype=np.uint8)
        cv2.line(rgb, (96, 0), (96, HEIGHT - 1), (50, 50, 50), 1)
        cv2.line(rgb, (64, 0), (64, HEIGHT - 1), (50, 50, 50), 1)
        cv2.line(rgb, (0, 96), (WIDTH - 1, 96), (50, 50, 50), 1)
        cv2.line(rgb, (0, 24), (WIDTH - 1, 24), (50, 50, 50), 1)

    if show_candidates:
        for c in rec.candidates:
            cv2.rectangle(rgb, (c.x1, c.y1), (c.x2, c.y2), (0, 170, 255), 1)
    for b in rec.boxes:
        cv2.rectangle(rgb, (b.x1, b.y1), (b.x2, b.y2), (0, 255, 0), 2)

    if ROTATE_VIEW_180:
        rgb = cv2.rotate(rgb, cv2.ROTATE_180)

    up = cv2.resize(rgb, (img_w, img_h), interpolation=cv2.INTER_NEAREST)
    if not rec.has_image:
        cv2.putText(
            up,
            "TELEMETRY-ONLY MODE (Hinh hien thi tren man TFT 1.8\" cua hop)",
            (12, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (130, 210, 255),
            1,
            cv2.LINE_AA,
        )
    canvas[:img_h] = up

    sum_txt = "SUM32 OK" if rec.has_image else "UART F/Q LIVE"
    warn_txt = " | ".join(rec.warnings) if rec.warnings else "No protocol warnings"
    box_txt = (
        "  ".join(f"T{b.tile}: S={b.score_q8}/255 [{b.x1},{b.y1},{b.x2},{b.y2}]" for b in rec.boxes)
        or "No detected boxes"
    )
    lines = [
        f"STEP62 UART MONITOR   [{port_label}]  F[0:4]=0x{rec.frame_id:04X}  FPS={fps:.2f}",
        f"CNN/NMS: {rec.declared_count}  | Display boxes: {len(rec.boxes)}  | {sum_txt}",
        box_txt,
        warn_txt[:88],
        "Keys: [1] Co UAV  [2] Khong UAV  [SPACE] Tam dung  [S] Luu Fig.9  [C] Cand  [Q] Thoat",
    ]
    for i, text in enumerate(lines):
        col = (0, 255, 120) if (i == 2 and rec.boxes) else ((0, 180, 255) if (i == 3 and rec.warnings) else (215, 230, 215))
        cv2.putText(
            canvas,
            text,
            (8, img_h + 22 + i * 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.43,
            col,
            1,
            cv2.LINE_AA,
        )
    return canvas


def render_dashboard(
    left_view: np.ndarray,
    scene_mode: str,
    stats: dict,
    uart_lines: deque,
    status_banner: str,
    saved_fig9_count: int,
    target_frames: int = 250,
    baud: int = 3000000,
) -> np.ndarray:
    """Combines Left Camera/BBox view + Right Field-Test Metrics & Live UART Terminal."""
    cv2 = require_cv2()
    h, left_w, _ = left_view.shape
    right_w = 590
    dash = np.zeros((h, left_w + right_w, 3), dtype=np.uint8)
    dash[:, :left_w] = left_view
    dash[:, left_w:] = (20, 24, 31)
    cv2.line(dash, (left_w, 0), (left_w, h), (70, 85, 105), 2)

    x0 = left_w + 14

    # Header bar
    cv2.rectangle(dash, (left_w + 2, 0), (left_w + right_w, 38), (32, 42, 58), -1)
    cv2.putText(
        dash,
        "BANG DO HIEN TRUONG NGOAI TROI & UART LOG TRUC TIEP",
        (x0, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (110, 220, 255),
        1,
        cv2.LINE_AA,
    )

    # Active scene tagging badge
    if scene_mode == "POS_UAV":
        badge_col = (25, 135, 55)
        badge_txt = "CHE DO [1]: CANH CO UAV (Tinh Detection Rate %)"
    elif scene_mode == "NEG_BG":
        badge_col = (150, 85, 20)
        badge_txt = "CHE DO [2]: KHONG UAV - NEN TROI/CAY/NHA (Tinh Bao Gia)"
    else:
        badge_col = (45, 95, 145)
        badge_txt = "CHE DO [SPACE]: TAM DUNG DEM (Dang di chuyen / doi goc)"

    cv2.rectangle(dash, (x0, 48), (left_w + right_w - 14, 82), badge_col, -1)
    cv2.rectangle(dash, (x0, 48), (left_w + right_w - 14, 82), (210, 230, 245), 1)
    cv2.putText(dash, badge_txt, (x0 + 10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1, cv2.LINE_AA)

    # Progress toward 200-300 frames
    counted = stats["pos_total"] + stats["neg_total"]
    prog = min(1.0, counted / float(max(1, target_frames)))
    cv2.putText(
        dash,
        f"Tien do khung da gan nhan: {counted} / {target_frames} khung  (Tong thu: {stats['all_total']})",
        (x0, 104),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        (220, 228, 238),
        1,
        cv2.LINE_AA,
    )
    bar_x1, bar_y1, bar_x2, bar_y2 = x0, 112, left_w + right_w - 14, 126
    cv2.rectangle(dash, (bar_x1, bar_y1), (bar_x2, bar_y2), (45, 52, 65), -1)
    if prog > 0:
        cv2.rectangle(
            dash,
            (bar_x1, bar_y1),
            (bar_x1 + int((bar_x2 - bar_x1) * prog), bar_y2),
            (50, 205, 100) if counted >= 200 else (60, 175, 245),
            -1,
        )
    cv2.rectangle(dash, (bar_x1, bar_y1), (bar_x2, bar_y2), (110, 125, 145), 1)

    # Metrics Cards
    det_rate = (100.0 * stats["pos_detected"] / stats["pos_total"]) if stats["pos_total"] else 0.0
    fp_per_frame = (stats["neg_fp_boxes"] / float(stats["neg_total"])) if stats["neg_total"] else 0.0
    fp_frame_rate = (100.0 * stats["neg_fp_frames"] / stats["neg_total"]) if stats["neg_total"] else 0.0

    cv2.rectangle(dash, (x0, 136), (left_w + right_w - 14, 238), (28, 35, 46), -1)
    cv2.rectangle(dash, (x0, 136), (left_w + right_w - 14, 238), (65, 80, 100), 1)

    m_lines = [
        (f"1) Detection Rate (Co UAV)     : {det_rate:6.2f}%  ({stats['pos_detected']} / {stats['pos_total']} khung)", (110, 250, 140)),
        (f"2) False Positive / Frame (BG) : {fp_per_frame:6.4f}   ({stats['neg_fp_boxes']} hop / {stats['neg_total']} khung)", (130, 215, 255)),
        (f"   Ty le khung bi bao gia      : {fp_frame_rate:6.2f}%  ({stats['neg_fp_frames']} / {stats['neg_total']} khung)", (185, 205, 225)),
        (f"3) Anh dep da danh dau Fig. 9  : {saved_fig9_count} anh (Bam [S] de chon anh dep)", (255, 220, 120)),
    ]
    for idx, (m_txt, m_col) in enumerate(m_lines):
        cv2.putText(dash, m_txt, (x0 + 10, 158 + idx * 23), cv2.FONT_HERSHEY_SIMPLEX, 0.44, m_col, 1, cv2.LINE_AA)

    # Status line
    cv2.putText(dash, f"Trang thai: {status_banner[:66]}", (x0, 258), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (170, 210, 250), 1, cv2.LINE_AA)

    # UART Live Terminal Box
    term_y1, term_y2 = 268, h - 10
    cv2.rectangle(dash, (x0, term_y1), (left_w + right_w - 14, term_y2), (10, 13, 18), -1)
    cv2.rectangle(dash, (x0, term_y1), (left_w + right_w - 14, term_y2), (65, 80, 100), 1)
    cv2.putText(
        dash,
        f"UART SERIAL LOG TRUC TIEP ({baud} 8N1 - F=... / Q=...):",
        (x0 + 8, term_y1 + 19),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.41,
        (130, 180, 230),
        1,
        cv2.LINE_AA,
    )
    cv2.line(dash, (x0, term_y1 + 26), (left_w + right_w - 14, term_y1 + 26), (45, 55, 70), 1)

    max_rows = max(5, (term_y2 - (term_y1 + 34)) // 20)
    recent = list(uart_lines)[-max_rows:]
    for idx, (is_det, line_txt) in enumerate(recent):
        col = (80, 255, 120) if is_det else (195, 205, 215)
        cv2.putText(
            dash,
            line_txt[:70],
            (x0 + 8, term_y1 + 44 + idx * 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            col,
            1,
            cv2.LINE_AA,
        )

    return dash


def write_summary_report(session_dir: Path, stats: dict, saved_fig9: int) -> Path:
    det_rate = (100.0 * stats["pos_detected"] / stats["pos_total"]) if stats["pos_total"] else 0.0
    fp_per_frame = (stats["neg_fp_boxes"] / float(stats["neg_total"])) if stats["neg_total"] else 0.0
    fp_frame_rate = (100.0 * stats["neg_fp_frames"] / stats["neg_total"]) if stats["neg_total"] else 0.0
    avg_score = (sum(stats["pos_scores"]) / len(stats["pos_scores"])) if stats["pos_scores"] else 0.0

    md_text = f"""# BÁO CÁO KẾT QUẢ ĐO HIỆN TRƯỜNG NGOÀI TRỜI (OUTDOOR FIELD TEST)
- **Thời gian thực hiện:** {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
- **Thư mục lưu phiên đo:** `{session_dir}`
- **Tổng số khung hình thu qua UART:** `{stats['all_total']}` khung
- **Tổng số khung hình gán nhãn đánh giá:** `{stats['pos_total'] + stats['neg_total']}` khung
- **Số ảnh tiêu biểu đã lưu cho Fig. 9 (`best_fig9/`):** `{saved_fig9}` ảnh

## Bảng tổng hợp chỉ số thực nghiệm ngoài trời (Dùng đưa vào Mục 3.4 của quyển Báo cáo)

| Chỉ tiêu đánh giá ngoài trời | Giá trị đo thực tế | Chi tiết |
| :--- | :---: | :--- |
| **Số khung cảnh CÓ UAV (Positive Frames)** | `{stats['pos_total']}` | Drone / mô hình UAV trên nền trời & cây/nhà |
| **Số khung phát hiện đúng (True Positive Frames)** | `{stats['pos_detected']}` | Khung có BBox trùng mục tiêu UAV |
| **Tỷ lệ phát hiện đúng (Detection Rate)** | **`{det_rate:.2f}%`** | `{stats['pos_detected']} / {stats['pos_total']}` khung |
| **Điểm tự tin trung bình khi phát hiện (`Score Q8`)** | `{avg_score:.1f} / 255` | Tương đương `{avg_score / 2.55:.1f}%` |
| **Số khung cảnh KHÔNG UAV (Negative Frames)** | `{stats['neg_total']}` | Nền trời, mây, tán cây, tòa nhà không có UAV |
| **Số khung bị báo giả / Tổng số hộp báo giả** | `{stats['neg_fp_frames']}` khung (`{stats['neg_fp_boxes']}` hộp) | Tỷ lệ khung báo giả: `{fp_frame_rate:.2f}%` |
| **Tỷ lệ báo giả trên khung (False Positive / Frame)** | **`{fp_per_frame:.4f}`** | `{stats['neg_fp_boxes']} / {stats['neg_total']}` hộp/khung |
| **Lỗi truyền thông / Checksum (`E`, `L`, `SUM32`)** | `{stats['fault_count']}` | Đảm bảo toàn vẹn dữ liệu UART |

## Các tệp dữ liệu đã trích xuất tự động
1. **Log UART gốc từ FPGA:** `{session_dir / 'uart_raw.log'}`
2. **Bảng chi tiết từng khung hình (CSV):** `{session_dir / 'detections.csv'}`
3. **Toàn bộ ảnh chụp `160x120` & ảnh đè khung BBox:** `{session_dir / 'frames'}`
4. **3-4 ảnh đẹp đã chọn cho Fig. 9 (Hình 3.20 / 3.21):** `{session_dir / 'best_fig9'}`
"""
    md_path = session_dir / "BAO_CAO_FIELD_TEST_SUMMARY.md"
    txt_path = session_dir / "BAO_CAO_FIELD_TEST_SUMMARY.txt"
    md_path.write_text(md_text, encoding="utf-8")
    txt_path.write_text(md_text, encoding="utf-8")
    return md_path


def serial_reader_loop(port_pref: str, baud: int, out_q: queue.Queue, stop_evt: threading.Event):
    try:
        import serial
    except ImportError:
        out_q.put(("status", "Loi: Thieu pyserial! Chay: py -m pip install pyserial"))
        return

    while not stop_evt.is_set():
        port = auto_detect_port(port_pref)
        if not port:
            out_q.put(("status", f"Dang cho cam USB hop camera (cong {port_pref})..."))
            stop_evt.wait(1.0)
            continue

        ser = None
        try:
            ser = serial.Serial(
                port=None,
                baudrate=baud,
                timeout=0.15,
                write_timeout=1.0,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
            )
            ser.port = port
            ser.dtr = False
            ser.rts = False
            ser.open()
            out_q.put(("port", port))
            out_q.put(("status", f"Da ket noi {port} @ {baud} 8N1 - Dang nhan du lieu FPGA..."))
            decoder = HybridUartDecoder(ser, stop_evt.is_set)
            while not stop_evt.is_set():
                try:
                    rec = decoder.next_record()
                    if rec is not None:
                        out_q.put(("record", rec))
                except ValueError as ve:
                    out_q.put(("status", f"Bo qua goi loi ({ve}); dang dong bo lai..."))
        except Exception as exc:
            out_q.put(("status", f"Mat ket noi {port} ({exc}) - Dang thu ket noi lai..."))
            stop_evt.wait(1.2)
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass


def replay_reader_loop(replay_dir: Path, interval: float, out_q: queue.Queue, stop_evt: threading.Event):
    out_q.put(("port", "REPLAY-DEMO"))
    jsons = sorted(replay_dir.glob("frame_*.json"))
    if jsons:
        out_q.put(("status", f"Che do xem thu {len(jsons)} khung that tu {replay_dir.name}"))
        idx = 0
        while not stop_evt.is_set():
            jp = jsons[idx % len(jsons)]
            doc = json.loads(jp.read_text(encoding="utf-8"))
            raw_p = jp.with_suffix(".raw")
            raw_bytes = raw_p.read_bytes() if raw_p.is_file() else None
            rec = build_record(doc["f"], doc.get("q"), raw_bytes, doc.get("checksum"))
            out_q.put(("record", rec))
            idx += 1
            stop_evt.wait(interval)
        return

    # Single sample_board fallback
    raw_bytes = (replay_dir / "snapshot_gray160x120.raw").read_bytes()
    doc = json.loads((replay_dir / "step57_board_debug_capture.json").read_text(encoding="utf-8"))
    out_q.put(("status", "Che do REPLAY khung mau STEP57"))
    while not stop_evt.is_set():
        rec = build_record(doc["legacy_F"], doc.get("debug_Q"), raw_bytes, None)
        out_q.put(("record", rec))
        stop_evt.wait(interval)


def save_frame_bundle(
    rec: FrameRecord,
    idx: int,
    scene_mode: str,
    left_img: np.ndarray,
    dash_img: np.ndarray,
    frames_dir: Path,
) -> Path:
    cv2 = require_cv2()
    frames_dir.mkdir(parents=True, exist_ok=True)
    stem = f"frame_{idx:05d}_F{rec.frame_id:04X}_{scene_mode}"
    overlay_path = frames_dir / f"{stem}_overlay.png"
    cv2.imwrite(str(overlay_path), left_img)
    cv2.imwrite(str(frames_dir / f"{stem}_dashboard.png"), dash_img)
    if rec.has_image and rec.frame is not None:
        (frames_dir / f"{stem}.raw").write_bytes(rec.frame)
        _img = np.frombuffer(rec.frame, dtype=np.uint8).reshape(HEIGHT, WIDTH)
        if ROTATE_VIEW_180:
            _img = cv2.rotate(_img, cv2.ROTATE_180)
        cv2.imwrite(str(frames_dir / f"{stem}.png"), _img)
    meta = {
        "index": idx,
        "timestamp": rec.timestamp_str,
        "scene_mode": scene_mode,
        "frame_id": rec.frame_id,
        "detected": rec.detected,
        "declared_count": rec.declared_count,
        "has_image": rec.has_image,
        "checksum": rec.checksum,
        "f": rec.f_line,
        "q": rec.q_line,
        "warnings": rec.warnings,
        "boxes": [b.as_dict() for b in rec.boxes],
        "candidates": [c.as_dict() for c in rec.candidates],
    }
    (frames_dir / f"{stem}.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return overlay_path


def main() -> int:
    ap = argparse.ArgumentParser(description="Outdoor Field-Test Live Camera + UART Monitor")
    ap.add_argument("--mode", choices=["serial", "replay"], default="serial")
    ap.add_argument("--port", default="AUTO", help="COM port (e.g. COM6) or AUTO")
    ap.add_argument("--baud", type=int, default=3000000)
    ap.add_argument("--scale", type=int, default=4)
    ap.add_argument("--initial-tag", choices=["POS_UAV", "NEG_BG", "PAUSED"], default="POS_UAV")
    ap.add_argument("--target-frames", type=int, default=250)
    ap.add_argument("--out-root", type=Path, default=Path(r"C:\DATN\field_test_outdoor\sessions"))
    ap.add_argument("--replay", type=Path, default=Path(r"C:\FPGA\Projects\UAV_CNN_RETRAIN_V2\STEP62_CAMERA_AEC60_V1\tools\uart_monitor\captures_step62"))
    ap.add_argument("--demo-interval", type=float, default=0.5)
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--preview-out", type=Path, help="Optional: save rendered dashboard PNG for verification")
    args = ap.parse_args()

    cv2 = require_cv2()

    ts_folder = datetime.now().strftime("session_%Y%m%d_%H%M%S")
    session_dir = args.out_root / ts_folder
    frames_dir = session_dir / "frames"
    best_dir = session_dir / "best_fig9"
    frames_dir.mkdir(parents=True, exist_ok=True)
    best_dir.mkdir(parents=True, exist_ok=True)

    uart_log_f = open(session_dir / "uart_raw.log", "a", encoding="utf-8")
    csv_f = open(session_dir / "detections.csv", "a", newline="", encoding="utf-8-sig")
    csv_w = csv.writer(csv_f)
    csv_w.writerow([
        "time", "seq_num", "scene_tag", "frame_hex", "detected", "declared_count",
        "drawn_boxes", "best_tile", "best_score_q8", "x1", "y1", "x2", "y2",
        "has_image", "sum32", "fault_e", "fault_l", "f_line"
    ])

    out_q: queue.Queue = queue.Queue()
    stop_evt = threading.Event()
    if args.mode == "serial":
        worker = threading.Thread(target=serial_reader_loop, args=(args.port, args.baud, out_q, stop_evt), daemon=True)
    else:
        worker = threading.Thread(target=replay_reader_loop, args=(args.replay, args.demo_interval, out_q, stop_evt), daemon=True)
    worker.start()

    scene_mode = args.initial_tag
    show_candidates = False
    active_port = args.port
    status_banner = "Khoi dong trinh thu thap Field Test..."
    uart_lines: deque = deque(maxlen=40)
    arrivals: deque = deque(maxlen=25)
    last_rec: Optional[FrameRecord] = None
    last_left: Optional[np.ndarray] = None
    last_dash: Optional[np.ndarray] = None
    last_overlay_saved: Optional[Path] = None
    saved_fig9_count = 0

    stats = {
        "all_total": 0,
        "pos_total": 0,
        "pos_detected": 0,
        "pos_scores": [],
        "neg_total": 0,
        "neg_fp_frames": 0,
        "neg_fp_boxes": 0,
        "fault_count": 0,
    }

    win_name = "UAV FPGA - Outdoor Field Test Monitor (Camera + Live UART)"
    print(f"[FIELD-TEST] Phien do luu tai: {session_dir}", flush=True)
    print("[PHIM TAT] [1]=Co UAV | [2]=Khong UAV (Nen troi/cay) | [SPACE]=Tam dung | [S]=Chon anh Fig.9 | [Q]=Ket thuc", flush=True)

    try:
        while True:
            try:
                kind, payload = out_q.get(timeout=0.04)
            except queue.Empty:
                kind, payload = None, None

            if kind == "port":
                active_port = payload
            elif kind == "status":
                status_banner = payload
                print(f"[INFO] {payload}", flush=True)
            elif kind == "record":
                rec: FrameRecord = payload
                last_rec = rec
                stats["all_total"] += 1
                idx = stats["all_total"]
                now_m = time.monotonic()
                arrivals.append(now_m)
                fps = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 and arrivals[-1] > arrivals[0] else 0.0

                if rec.fault_e or rec.fault_l:
                    stats["fault_count"] += 1

                if scene_mode == "POS_UAV":
                    stats["pos_total"] += 1
                    if rec.detected:
                        stats["pos_detected"] += 1
                        if rec.boxes:
                            stats["pos_scores"].append(max(b.score_q8 for b in rec.boxes))
                elif scene_mode == "NEG_BG":
                    stats["neg_total"] += 1
                    if rec.detected or len(rec.boxes) > 0:
                        stats["neg_fp_frames"] += 1
                        stats["neg_fp_boxes"] += max(1, len(rec.boxes))

                # Raw UART log file & console & GUI scrolling terminal
                uart_log_f.write(f"[{rec.timestamp_str}] [{scene_mode}] {rec.f_line}\n")
                if rec.q_line:
                    uart_log_f.write(f"[{rec.timestamp_str}] [{scene_mode}] {rec.q_line}\n")
                uart_log_f.flush()

                uart_lines.append((rec.detected, f"[{rec.timestamp_str[:-4]}] {rec.f_line}"))
                if rec.q_line:
                    uart_lines.append((rec.detected, f"   {rec.q_line[:64]}..."))

                b0 = rec.boxes[0] if rec.boxes else None
                csv_w.writerow([
                    rec.timestamp_str, idx, scene_mode, f"{rec.frame_id:04X}",
                    int(rec.detected), rec.declared_count, len(rec.boxes),
                    b0.tile if b0 else "", b0.score_q8 if b0 else "",
                    b0.x1 if b0 else "", b0.y1 if b0 else "", b0.x2 if b0 else "", b0.y2 if b0 else "",
                    int(rec.has_image), rec.checksum if rec.checksum is not None else "",
                    rec.fault_e, rec.fault_l, rec.f_line
                ])
                csv_f.flush()

                print(
                    f"[#{idx:04d}][{scene_mode}] {rec.f_line} | boxes={len(rec.boxes)} | "
                    f"PosDet={stats['pos_detected']}/{stats['pos_total']} | NegFP={stats['neg_fp_boxes']}/{stats['neg_total']}",
                    flush=True,
                )

                last_left = render_step60_view(rec, args.scale, show_candidates, active_port, fps)
                last_dash = render_dashboard(
                    last_left, scene_mode, stats, uart_lines, status_banner, saved_fig9_count, args.target_frames, args.baud
                )
                last_overlay_saved = save_frame_bundle(rec, idx, scene_mode, last_left, last_dash, frames_dir)

                if idx % 10 == 0:
                    write_summary_report(session_dir, stats, saved_fig9_count)

                if args.preview_out and idx == args.max_frames:
                    args.preview_out.parent.mkdir(parents=True, exist_ok=True)
                    cv2.imwrite(str(args.preview_out), last_dash)

                if args.max_frames and idx >= args.max_frames:
                    break

            if not args.headless:
                if last_left is None:
                    last_left = render_step60_view(None, args.scale, show_candidates, active_port, 0.0)
                dash_now = render_dashboard(
                    last_left, scene_mode, stats, uart_lines, status_banner, saved_fig9_count, args.target_frames, args.baud
                )
                cv2.imshow(win_name, dash_now)
                key = cv2.waitKey(25) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    break
                elif key == ord("1"):
                    scene_mode = "POS_UAV"
                    status_banner = "Da chuyen sang [1] CANH CO UAV (Tinh Detection Rate)"
                elif key == ord("2"):
                    scene_mode = "NEG_BG"
                    status_banner = "Da chuyen sang [2] CANH KHONG UAV (Tinh Bao gia FP/frame)"
                elif key == ord(" "):
                    scene_mode = "PAUSED"
                    status_banner = "TAM DUNG DEM CHI SO (Van hien thi camera & ghi log)"
                elif key in (ord("c"), ord("C")):
                    show_candidates = not show_candidates
                elif key in (ord("s"), ord("S")) and last_overlay_saved is not None and last_dash is not None:
                    saved_fig9_count += 1
                    dst_ov = best_dir / f"Fig9_choice_{saved_fig9_count:02d}_{last_overlay_saved.name}"
                    dst_db = best_dir / f"Fig9_choice_{saved_fig9_count:02d}_dashboard.png"
                    shutil.copy2(last_overlay_saved, dst_ov)
                    cv2.imwrite(str(dst_db), last_dash)
                    status_banner = f"Da luu anh dep #{saved_fig9_count} vao best_fig9/!"
                    print(f"[SAVED FIG.9] {dst_ov}", flush=True)

                try:
                    if cv2.getWindowProperty(win_name, cv2.WND_PROP_VISIBLE) < 1:
                        break
                except cv2.error:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        worker.join(timeout=2.0)
        uart_log_f.close()
        csv_f.close()
        if not args.headless:
            cv2.destroyAllWindows()
        summary_path = write_summary_report(session_dir, stats, saved_fig9_count)
        print(f"\n[HOAN TAT] Da xuat bao cao tong hop tai: {summary_path}", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
