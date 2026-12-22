#!/usr/bin/env python3
"""Conservative, reversible STEP62 demo cleanup. Standard library only.

Run from anywhere; place this file at STEP62_CAMERA_AEC60_V1/tools/evaluation/.
Without arguments it PREVIEWS. --apply moves selected diagnostic assets to
an archive SIBLING under the project root. --restore <manifest.json> undoes.
Never touches Gowin/FPGA assets, UART monitor, baseline captures or training.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
from datetime import datetime

EXPECTED = "STEP62_CAMERA_AEC60_V1"
SCRIPTS = [
    "STEP62_B2_CANDIDATE_A.py",
    "STEP62_B13_STAGE_HARDNEG.py",
    "STEP62_B21_COMPARE_C47_FP32.py",
    "STEP62_B23_AUDIT_OV5640_SPLIT_V1.py",
    "STEP62_B24_PAIRED_CAMERA_FP32_V1.py",
    "STEP62_B25_COLLECT_REVIEW_FRAMES.py",
    "STEP62_HARDNEG_CURATION_V1.py",
    "STEP62_D1_D4_D5_C47_AUDIT_V1.py",
]
REPORT_FOLDERS = [
    "hardneg_new_v1",
    "b21_candidate_a_fp32_compare",
    "b23_ov5640_independence_audit",
    "b24_paired_camera_fp32",
    "diagnostics_a2_v1",
    "diagnostics_a3_v1",
    "diagnostics_a3_both_2",
    "diagnostics_a3_both_28",
]
PRESERVE_REPORTS = [
    "baseline_eval_split", "baseline_eval_v1", "negative_100", "positive_40",
    "mixed_50_split", "camera_fp10", "diagnostics_a3_both_all_28",
]
PRESERVE_EVALUATION = [
    "analyze_captures.py", "REBUILD_STEP62_REVIEW_V2.py",
    "RUN_BASELINE_ANALYSIS.cmd", "SPLIT_MIXED_50_CAPTURE.py",
]


def root_from_script() -> Path:
    file = Path(__file__).resolve()
    root = file.parent.parent.parent
    if root.name != EXPECTED or file.parent.name.lower() != "evaluation" or file.parent.parent.name.lower() != "tools":
        raise SystemExit("[STOP] Put CLEAN_STEP62_FOR_DEMO_V1.py inside STEP62_CAMERA_AEC60_V1\\tools\\evaluation")
    if not (root / "reports").is_dir() or not (root / "tools" / "evaluation").is_dir():
        raise SystemExit("[STOP] Missing project directories; nothing moved")
    return root


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def inventory_fpga(root: Path):
    # RECORD fingerprints; do not copy, move, or alter FPGA artifacts.
    endings = {".fs", ".gprj", ".cst", ".hex", ".mem"}
    out = []
    for base, dirs, files in os.walk(root):
        # Avoid large unneeded tool/report caches for fingerprint inventory.
        dirs[:] = [d for d in dirs if d.lower() not in {"reports", "tools", "__pycache__"}]
        for name in files:
            p = Path(base) / name
            if p.suffix.lower() in endings and p.is_file() and not p.is_symlink():
                out.append({"path": str(p.relative_to(root)), "bytes": p.stat().st_size,
                            "sha256": sha256_file(p)})
    return sorted(out, key=lambda x: x["path"].lower())


def plan_paths(root: Path):
    items = []
    for name in SCRIPTS:
        p = root / "tools" / "evaluation" / name
        if p.exists():
            items.append(p)
    for name in REPORT_FOLDERS:
        p = root / "reports" / name
        if p.exists():
            items.append(p)
    # Files in reports root are copies/exchanges, not primary captures.
    for p in (root / "reports").glob("*.zip"):
        if p.is_file():
            items.append(p)
    # Preserve everything else, by explicit allowlist: no broad glob of directories.
    return sorted(items, key=lambda p: str(p).lower())


def atomic_json(path: Path, data: dict):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def preview(root: Path, items):
    print("[MODE] PREVIEW ONLY. Nothing moved or deleted.")
    print("[PROJECT]", root)
    print("[ARCHIVE PARENT]", root.parent / "_ARCHIVE_STEP62_PRE_DEMO")
    for p in items:
        print("[MOVE CANDIDATE]", p.relative_to(root))
    print("[TOTAL]", len(items), "files/folders eligible for archiving")
    print("[KEEP] tools/uart_monitor, existing evaluation basics, baseline raw captures, STEP62 FPGA/CST/RTL/ROM/Gowin files")
    print("[KEEP] root training/, datasets/, TEST, all deployed weights/checkpoints")
    print("[NEXT] Run the same command with --apply to move selected diagnostic assets")


def apply(root: Path, items):
    if not items:
        print("[PASS] No matching diagnostic assets; nothing to archive")
        return
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = root.parent / "_ARCHIVE_STEP62_PRE_DEMO"
    arch = base / ("archive_" + stamp)
    if arch.exists():
        raise SystemExit("[STOP] Archive destination already exists; retry after one second")
    for src in items:
        if src.is_symlink():
            raise SystemExit(f"[STOP] Unexpected symbolic link: {src}")
    arch.mkdir(parents=True, exist_ok=False)
    data = {"version": 1, "project_root": str(root), "archive_root": str(arch),
            "created": datetime.now().isoformat(), "moved": [], "failed": None}
    manifest = arch / "MOVE_MANIFEST.json"
    atomic_json(manifest, data)
    try:
        inventory = inventory_fpga(root)
        atomic_json(arch / "FPGA_LOCKED_FINGERPRINTS.json", {"files": inventory,
             "note": "Only SHA256/read operations. These assets stayed in original locations."})
        print("[LOCKED] Fingerprinted", len(inventory), "FPGA/Gowin config artifacts; unchanged")
        for src in items:
            rel = src.relative_to(root)
            dst = arch / "archived_from_STEP62" / rel
            if dst.exists():
                raise RuntimeError(f"archive collision at {dst}")
            dst.parent.mkdir(parents=True, exist_ok=True)
            # A marker first, so interrupted moves can be recovered manually.
            record = {"relative_path": str(rel), "type": "directory" if src.is_dir() else "file", "status": "moving"}
            data["moved"].append(record)
            atomic_json(manifest, data)
            shutil.move(str(src), str(dst))
            record["status"] = "archived"
            atomic_json(manifest, data)
            print("[ARCHIVED]", rel)
    except Exception as exc:
        data["failed"] = str(exc)
        atomic_json(manifest, data)
        print("[STOP] Error; moved files are recoverable via the manifest:", exc)
        print("[RESTORE] py tools\\evaluation\\CLEAN_STEP62_FOR_DEMO_V1.py --restore", '"' + str(manifest) + '"')
        raise SystemExit(2)
    print("[PASS] Diagnostic archive created without permanent deletion")
    print("[MANIFEST]", manifest)
    print("[RESTORE] py tools\\evaluation\\CLEAN_STEP62_FOR_DEMO_V1.py --restore", '"' + str(manifest) + '"')
    print("[SAFE] UART monitor, original captures, main FPGA project, training/checkpoints and datasets unchanged")


def restore(root: Path, manifest: Path):
    if not manifest.is_file():
        raise SystemExit(f"[STOP] No manifest file: {manifest}")
    data = json.loads(manifest.read_text(encoding="utf-8"))
    original = Path(data["project_root"]).resolve()
    if original != root:
        raise SystemExit(f"[STOP] Manifest belongs to a different project: {original}")
    arch = Path(data["archive_root"]).resolve()
    if not arch.is_dir() or arch not in manifest.resolve().parents:
        raise SystemExit("[STOP] Invalid archive manifest location")
    entries = list(reversed(data.get("moved", [])))
    # Refuse conflicts first; do not overwrite any newly created files/dirs.
    for r in entries:
        rel = Path(r["relative_path"])
        if rel.is_absolute() or ".." in rel.parts:
            raise SystemExit("[STOP] Unsafe relative path in archive")
        src = arch / "archived_from_STEP62" / rel
        dst = root / rel
        if src.exists() and dst.exists():
            raise SystemExit(f"[STOP] Restore conflict (would overwrite): {dst}")
    count = 0
    for r in entries:
        rel = Path(r["relative_path"])
        src = arch / "archived_from_STEP62" / rel
        dst = root / rel
        if src.exists():
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(src), str(dst))
            count += 1
            r["status"] = "restored"
            atomic_json(manifest, data)
            print("[RESTORED]", rel)
    print(f"[PASS] Restored {count} files/folders. Checkpoint and FPGA were never moved")


def main():
    ap = argparse.ArgumentParser(description="Safe reversible cleanup of STEP62 diagnostics for demo")
    x = ap.add_mutually_exclusive_group()
    x.add_argument("--apply", action="store_true", help="Move selected diagnostics to external sibling archive")
    x.add_argument("--restore", metavar="MOVE_MANIFEST.json", help="Undo a previous archive (refuses overwrite conflicts)")
    args = ap.parse_args()
    root = root_from_script()
    if args.restore:
        restore(root, Path(args.restore)); return
    items = plan_paths(root)
    if args.apply:
        apply(root, items)
    else:
        preview(root, items)

if __name__ == "__main__":
    main()
