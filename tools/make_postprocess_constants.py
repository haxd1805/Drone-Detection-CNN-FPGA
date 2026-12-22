import argparse
import json
import math
from pathlib import Path

import torch


def load_torch(path):
    try:
        return torch.load(path, map_location="cpu", weights_only=False)
    except TypeError:
        return torch.load(path, map_location="cpu")


def s8_from_hex(text):
    v = int(text.strip(), 16) & 0xFF
    return v - 256 if v >= 128 else v


def sigmoid(x):
    # Stable enough for the small calibrated logit range used here.
    return 1.0 / (1.0 + math.exp(-x))


def clip01(v):
    return max(0.0, min(1.0, v))


def main():
    ap = argparse.ArgumentParser(
        description="Generate TinyUAV V3 INT8 post-processing constants/LUT."
    )
    ap.add_argument(
        "--package",
        default=r"C:\UAV_CNN_FPGA\ai\runs\tiny_uav_v3_pruned_s1_int8_ptq\int8_package.pth",
    )
    ap.add_argument(
        "--head_hex",
        default=r"data\uav_v3_s1\head_s8.hex",
    )
    ap.add_argument(
        "--out_dir",
        default=r"data\uav_v3_s1",
    )
    ap.add_argument(
        "--conf",
        type=float,
        default=0.90,
    )
    args = ap.parse_args()

    package_path = Path(args.package)
    head_path = Path(args.head_hex)
    out_dir = Path(args.out_dir)

    if not package_path.exists():
        raise FileNotFoundError(f"INT8 package not found: {package_path.resolve()}")

    if not (0.0 < args.conf < 1.0):
        raise ValueError("--conf must be strictly between 0 and 1.")

    pkg = load_torch(package_path)
    head_scale = float(pkg["activation_scales"]["head"])
    grid = int(pkg.get("grid_size", 24))

    if head_scale <= 0.0:
        raise RuntimeError(f"Invalid head scale: {head_scale}")

    # Because sigmoid is monotonic:
    # sigmoid(q * scale) >= conf
    # iff q >= logit(conf)/scale.
    conf_logit = math.log(args.conf / (1.0 - args.conf))
    obj_thresh_s8 = math.ceil(conf_logit / head_scale)
    obj_thresh_s8 = max(-127, min(127, obj_thresh_s8))

    conf_q8 = int(round(args.conf * 255.0))
    conf_q8 = max(0, min(255, conf_q8))

    # LUT index uses the raw 8-bit two's-complement bit pattern:
    #   index 0..127   -> q = 0..127
    #   index 128..255 -> q = -128..-1
    lut = []
    for raw in range(256):
        q = raw if raw < 128 else raw - 256
        p = sigmoid(q * head_scale)
        q8 = int(round(p * 255.0))
        q8 = max(0, min(255, q8))
        lut.append(q8)

    lut_path = out_dir / "sigmoid_head_q8.hex"
    out_dir.mkdir(parents=True, exist_ok=True)
    with lut_path.open("w", encoding="ascii") as f:
        for v in lut:
            f.write(f"{v:02X}\n")

    info = {
        "grid_size": grid,
        "input_size": 96,
        "head_scale": head_scale,
        "confidence_threshold": args.conf,
        "confidence_logit_threshold": conf_logit,
        "objectness_threshold_s8": obj_thresh_s8,
        "confidence_threshold_q8": conf_q8,
        "sigmoid_lut_format": "Q0.8-like unsigned 0..255, value ~= sigmoid(q_s8 * head_scale)*255",
        "sigmoid_lut_index": "raw 8-bit two's-complement bit pattern",
        "sigmoid_lut_file": lut_path.name,
    }

    # Optional reference decode of the current golden head.
    if head_path.exists():
        vals = [
            s8_from_hex(line)
            for line in head_path.read_text(encoding="ascii").splitlines()
            if line.strip()
        ]

        expected = 5 * grid * grid
        if len(vals) != expected:
            raise RuntimeError(
                f"{head_path}: expected {expected} values, got {len(vals)}"
            )

        cells = grid * grid
        obj = vals[0:cells]
        best_cell = max(range(cells), key=lambda i: obj[i])

        gx = best_cell % grid
        gy = best_cell // grid

        q_obj = vals[best_cell]
        q_tx = vals[cells + best_cell]
        q_ty = vals[2*cells + best_cell]
        q_tw = vals[3*cells + best_cell]
        q_th = vals[4*cells + best_cell]

        score = sigmoid(q_obj * head_scale)
        tx = sigmoid(q_tx * head_scale)
        ty = sigmoid(q_ty * head_scale)
        w = sigmoid(q_tw * head_scale)
        h = sigmoid(q_th * head_scale)

        xc = (gx + tx) / grid
        yc = (gy + ty) / grid

        box_norm = [
            clip01(xc - w / 2.0),
            clip01(yc - h / 2.0),
            clip01(xc + w / 2.0),
            clip01(yc + h / 2.0),
        ]
        box_px = [v * 96.0 for v in box_norm]

        info["golden_best"] = {
            "cell": best_cell,
            "grid_x": gx,
            "grid_y": gy,
            "obj_s8": q_obj,
            "tx_s8": q_tx,
            "ty_s8": q_ty,
            "tw_s8": q_tw,
            "th_s8": q_th,
            "score": score,
            "detected_at_threshold": score >= args.conf,
            "box_normalized_xyxy": box_norm,
            "box_pixels_xyxy": box_px,
        }

    json_path = out_dir / "postprocess_constants.json"
    with json_path.open("w", encoding="utf-8") as f:
        json.dump(info, f, indent=2)

    print()
    print("=" * 72)
    print("TINY UAV V3 INT8 POST-PROCESS CONSTANTS")
    print("=" * 72)
    print(f"Head scale              : {head_scale:.10f}")
    print(f"Confidence threshold    : {args.conf:.4f}")
    print(f"Logit threshold         : {conf_logit:.10f}")
    print(f"OBJ_THRESH_S8           : {obj_thresh_s8}")
    print(f"CONF_THRESH_Q8          : {conf_q8}")
    print(f"Sigmoid LUT             : {lut_path}")
    print(f"Constants JSON          : {json_path}")

    if "golden_best" in info:
        g = info["golden_best"]
        print()
        print("Current golden head reference:")
        print(f"  Best cell             : {g['cell']}")
        print(f"  Grid x,y              : ({g['grid_x']}, {g['grid_y']})")
        print(
            f"  obj,tx,ty,tw,th s8    : "
            f"{g['obj_s8']}, {g['tx_s8']}, {g['ty_s8']}, "
            f"{g['tw_s8']}, {g['th_s8']}"
        )
        print(f"  Confidence            : {g['score']:.8f}")
        print(f"  Detected @ {args.conf:.2f}       : {g['detected_at_threshold']}")
        print(
            "  Box xyxy normalized   : "
            + ", ".join(f"{v:.6f}" for v in g["box_normalized_xyxy"])
        )
        print(
            "  Box xyxy @96px        : "
            + ", ".join(f"{v:.3f}" for v in g["box_pixels_xyxy"])
        )

    print("=" * 72)
    print("POST-PROCESS CONSTANT GENERATION COMPLETE.")


if __name__ == "__main__":
    main()
