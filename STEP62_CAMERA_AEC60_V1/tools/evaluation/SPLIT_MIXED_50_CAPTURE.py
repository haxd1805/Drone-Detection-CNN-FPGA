#!/usr/bin/env python3
# Identify and split a mixed 50-image test run (positive 01-40 + sky-only 41-50).
# Only reads original capture folder, copies assets to a separate report directory.
# No FPGA project, RTL, CST or original capture file is changed.
from __future__ import annotations
import argparse
import csv
import html
import json
import os
import re
import shutil
from pathlib import Path


def capture_num(path: Path) -> int:
    m = re.match(r'frame_(\d+)_', path.name)
    if not m:
        raise ValueError('Unexpected frame filename: ' + path.name)
    return int(m.group(1))


def read_frames(folder: Path):
    frames = sorted(folder.glob('frame_*.json'), key=capture_num)
    ns = [capture_num(p) for p in frames]
    if len(ns) != len(set(ns)):
        raise ValueError('Duplicate capture index detected')
    return list(zip(ns, frames))


def metadata(path: Path):
    try:
        d = json.loads(path.read_text(encoding='utf-8-sig'))
        f = str(d.get('f') or '')
        m = re.search(r'\bC=([0-9a-fA-F]+)\b', f)
        c = int(m.group(1),16) if m else d.get('declared_count','?')
        return str(c), f
    except Exception as e:
        return '?', 'JSON error: ' + str(e)


def create_index(frames, output, last):
    output.mkdir(parents=True,exist_ok=True)
    subset = frames[-last:] if last > 0 else frames
    items = []
    for n,p in subset:
        plain = p.with_suffix('.png')
        overlay = p.with_name(p.stem + '_overlay.png')
        img = plain if plain.is_file() else overlay if overlay.is_file() else None
        if img is None:
            continue
        c,f = metadata(p)
        src = os.path.relpath(img, output).replace('\\','/')
        items.append(f'<article><img loading="lazy" src="{html.escape(src,quote=True)}">'
                     f'<strong>Capture #{n:05d}</strong><small>C={html.escape(c)}</small>'
                     f'<small>{html.escape(f)}</small></article>')
    template = '''<!doctype html><html lang="vi"><head><meta charset="UTF-8"><title>STEP62 — Mixed 50 capture review</title>
<style>body{font-family:Arial,sans-serif;background:#f4f6f8;color:#152230;margin:0}header{position:sticky;top:0;background:white;padding:14px 22px;border-bottom:1px solid #ccd5de}h2{margin:0 0 7px}p{margin:5px 0}main{padding:14px;display:grid;grid-template-columns:repeat(auto-fill,minmax(230px,1fr));gap:12px}article{background:white;border:1px solid #d7e0e7;border-radius:7px;padding:10px}article img{width:100%;aspect-ratio:4/3;object-fit:contain;background:#121722}strong,small{display:block;margin-top:6px;overflow-wrap:anywhere}small{font-size:11px;color:#526170}</style></head><body>
<header><h2>STEP62 — Ranh giới UAV / Sky-only</h2><p>Xem theo thứ tự camera thu. Tìm thời điểm laptop đổi từ ảnh 40 (UAV) sang ảnh 41 (chỉ trời/mây).</p><p>Ghi <b>Capture # đầu tiên chắc chắn đang chiếu ảnh 41</b>, và nếu có ảnh chuyển tiếp, ghi thêm <b>Capture # cuối cùng chắc chắn còn ảnh UAV</b>.</p><p><b>Không xác định Sky-only chỉ dựa trên C=0</b> vì ảnh UAV nhỏ cũng có thể bị bỏ sót.</p></header>
<main>__ITEMS__</main></body></html>'''
    path = output/'SELECT_SKY_BOUNDARY.html'
    path.write_text(template.replace('__ITEMS__','\n'.join(items)), encoding='utf-8')
    return path, len(items)


def copy_assets(json_file, dest):
    dest.mkdir(parents=True,exist_ok=True)
    stem=json_file.stem
    copied=0
    for p in json_file.parent.glob(stem+'*'):
        if p.is_file() and (p.name==stem+p.suffix or p.name.startswith(stem+'_')):
            shutil.copy2(p, dest / p.name)
            copied+=1
    return copied


def split(frames,out,last_uav,first_sky):
    if last_uav>=first_sky:
        raise ValueError('last-uav-frame must be less than first-sky-frame')
    available={n for n,p in frames}
    if last_uav not in available or first_sky not in available:
        raise ValueError('Boundary capture index does not exist in the source')
    target={k:out/d for k,d in [('UAV','positive_uav_only'),('SKY','sky_only'),('UNCERTAIN','transition_excluded')]}
    if any(d.exists() and any(d.iterdir()) for d in target.values()):
        raise RuntimeError('Split output already contains frames; choose another --out folder to avoid mixing runs.')
    counts={k:0 for k in target}
    manifest=[]
    for num,p in frames:
        group = 'UAV' if num<=last_uav else 'SKY' if num>=first_sky else 'UNCERTAIN'
        nfiles=copy_assets(p,target[group]);counts[group]+=1
        c,f=metadata(p)
        manifest.append((num,group,p.name,c,nfiles,f))
    out.mkdir(parents=True,exist_ok=True)
    with (out/'split_manifest.csv').open('w',encoding='utf-8-sig',newline='') as fo:
        w=csv.writer(fo)
        w.writerow(['capture_index','group','json_file','bbox_count','files_copied','F_line'])
        w.writerows(manifest)
    (out/'split_summary.txt').write_text(
        '\n'.join([f'Original folder remains unchanged: {frames[0][1].parent}',
                   f'UAV section: {counts["UAV"]} frames, through capture #{last_uav:05d}',
                   f'Sky section: {counts["SKY"]} frames, from capture #{first_sky:05d}',
                   f'Uncertain transition: {counts["UNCERTAIN"]} excluded frames',
                   'Frame counts do not equal independent laptop image counts.'])+'\n',
        encoding='utf-8')
    return counts


def main():
    ap=argparse.ArgumentParser(description='Separate a mixed STEP62 laptop-photo test without changing originals')
    # Installed under STEP62/tools/evaluation/SPLIT_MIXED_50_CAPTURE.py
    root=Path(__file__).resolve().parents[2]
    ap.add_argument('--root',type=Path,default=root)
    ap.add_argument('--source',type=Path,default=Path('reports/positive_40'))
    ap.add_argument('--out',type=Path,default=Path('reports/mixed_50_split'))
    ap.add_argument('--index',action='store_true',help='Generate review page only')
    ap.add_argument('--last',type=int,default=90,help='Show N last capture frames in index, 0 for all')
    ap.add_argument('--first-sky-frame',type=int,help='First capture # that definitely shows sky-only laptop photo')
    ap.add_argument('--last-uav-frame',type=int,help='Last capture # that definitely shows UAV; default first-sky-1')
    args=ap.parse_args()
    root=args.root.resolve()
    source=(args.source if args.source.is_absolute() else root/args.source).resolve()
    out=(args.out if args.out.is_absolute() else root/args.out).resolve()
    if not source.is_dir():
        ap.error('Cannot find source directory: '+str(source))
    frames=read_frames(source)
    if not frames:
        ap.error('No frame_*.json in '+str(source))
    print(f'[SOURCE] {len(frames)} frames from capture #{frames[0][0]} to #{frames[-1][0]}')
    if args.index or args.first_sky_frame is None:
        page, count=create_index(frames,out,args.last)
        print(f'[INDEX] {page} (showing {count} frames)')
        if args.first_sky_frame is None:
            print('[NEXT] Find image #41 boundary in the HTML; use --first-sky-frame N [--last-uav-frame M]')
            return
    first=args.first_sky_frame
    last=args.last_uav_frame if args.last_uav_frame is not None else first-1
    counts=split(frames,out,last,first)
    print('[PASS] Only copied images/JSON; original frame folder untouched.')
    print('[RESULT] UAV={UAV}, SKY={SKY}, EXCLUDED={UNCERTAIN}'.format(**counts))
    print('[OUTPUT]',out/'split_manifest.csv')
    print('[NEXT] py tools\\evaluation\\analyze_captures.py --positive-dir reports\\mixed_50_split\\positive_uav_only --sky-dir reports\\mixed_50_split\\sky_only --out reports\\baseline_eval_split')


if __name__=='__main__':
    main()
