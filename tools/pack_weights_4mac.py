from pathlib import Path
import math

# Run this script from:
#   C:\FPGA\Projects\UAV_CNN_PRIMER25K
#
# It converts the original output-channel-major INT8 weight files into
# 32-bit packed words for the 4-MAC accelerator:
#
#   bits  7:0  = weight for oc+0
#   bits 15:8  = weight for oc+1
#   bits 23:16 = weight for oc+2
#   bits 31:24 = weight for oc+3
#
# Missing lanes in the last group are padded with zero.

ROOT = Path("data/uav_v3_s1")

LAYERS = {
    "conv1": {"out_c": 6,  "stride": 9},
    "conv2": {"out_c": 12, "stride": 54},
    "conv3": {"out_c": 18, "stride": 108},
    "conv4": {"out_c": 18, "stride": 162},
    "head":  {"out_c": 5,  "stride": 18},
}


def read_hex_bytes(path: Path):
    vals = []
    for raw in path.read_text(encoding="utf-8").splitlines():
        # Remove common comment styles.
        line = raw.split("//", 1)[0].split("#", 1)[0].strip()
        if not line:
            continue

        for tok in line.replace(",", " ").split():
            if tok.startswith("@"):
                raise ValueError(
                    f"{path}: @address syntax is not expected in these exported files."
                )
            v = int(tok, 16)
            if not 0 <= v <= 0xFF:
                raise ValueError(f"{path}: value {tok} is not one byte.")
            vals.append(v)
    return vals


def pack_layer(name: str, out_c: int, stride: int):
    src = ROOT / f"{name}_weights_i8.hex"
    dst = ROOT / f"{name}_weights_i8_packed4.hex"

    weights = read_hex_bytes(src)
    expected = out_c * stride

    if len(weights) != expected:
        raise RuntimeError(
            f"{name}: expected {expected} input bytes, found {len(weights)} in {src}"
        )

    groups = math.ceil(out_c / 4)
    packed = []

    for g in range(groups):
        for inner in range(stride):
            lanes = []
            for lane in range(4):
                ch = g * 4 + lane
                if ch < out_c:
                    value = weights[ch * stride + inner]
                else:
                    value = 0
                lanes.append(value)

            word = (
                lanes[0]
                | (lanes[1] << 8)
                | (lanes[2] << 16)
                | (lanes[3] << 24)
            )
            packed.append(word)

            # Self-check byte ordering.
            assert ((word >> 0)  & 0xFF) == lanes[0]
            assert ((word >> 8)  & 0xFF) == lanes[1]
            assert ((word >> 16) & 0xFF) == lanes[2]
            assert ((word >> 24) & 0xFF) == lanes[3]

    with dst.open("w", encoding="utf-8", newline="\n") as f:
        for word in packed:
            f.write(f"{word:08X}\n")

    print(
        f"{name:5s}: {len(weights):4d} byte weights -> "
        f"{len(packed):4d} packed 32-bit words -> {dst}"
    )


def main():
    if not ROOT.exists():
        raise SystemExit(
            f"Cannot find {ROOT}. Run this script from the Primer25K project root."
        )

    for name, cfg in LAYERS.items():
        pack_layer(name, cfg["out_c"], cfg["stride"])

    print("\nExpected packed line counts:")
    print("  conv1 = 18")
    print("  conv2 = 162")
    print("  conv3 = 540")
    print("  conv4 = 810")
    print("  head  = 36")
    print("\nPACKING COMPLETE.")


if __name__ == "__main__":
    main()
