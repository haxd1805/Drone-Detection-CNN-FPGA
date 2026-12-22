#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A2: select 28 camera captures to diagnose STEP62. Read-only to existing data.

Reads 100 no-UAV room frames, split 222 UAV-screen frames, 25 sky-only frames.
Writes a NEW diagnostic folder under reports; no project/FPGA modification.
Only Python standard library is required.
"""
from __future__ import annotations
import argparse, csv, hashlib, html, json, re, shutil, sys
from dataclasses import dataclass
from pathlib import Path
from collections import Counter

OFFSETS = ((0, 0), (64, 0), (0, 24), (64, 24))
PAT = re.compile(r'^frame_(\d+)_F([0-9A-Fa-f]{4})\.json$')

@dataclass
class Frame:
    category: str
    path: Path
    capture: int
    fid: str
    raw: Path
    png: Path
    overlay: Path
    checksum: int
    scores: list
    boxes: list
    q: str
    f: str
    def max_score(self): return max(self.scores, default=0)
    def count(self): return len(self.boxes)


def digest(blob): return hashlib.sha256(blob).hexdigest()


def load_group(folder, category):
    if not folder.is_dir(): raise RuntimeError(f'Missing group: {folder}')
    out = []
    for p in folder.glob('frame_*.json'):
        m = PAT.fullmatch(p.name)
        if not m: continue
        d = json.loads(p.read_text(encoding='utf-8-sig'))
        if d.get('warnings'): continue
        f = str(d.get('f',''))
        if re.search(r'\b(?:E|L)=[1-9A-Fa-f]', f): continue
        raw=p.with_suffix('.raw'); png=p.with_suffix('.png');ov=p.with_name(p.stem+'_overlay.png')
        if not raw.is_file() or not png.is_file(): continue
        b=raw.read_bytes()
        if len(b)!=19200: continue
        check=d.get('checksum')
        if check is None or int(check)!=(sum(b)&0xffffffff): continue
        boxes=d.get('boxes') or []
        scores=[int(x['score_q8']) for x in boxes if isinstance(x,dict) and 'score_q8' in x]
        out.append(Frame(category,p,int(m[1]),m[2],raw,png,ov,int(check),scores,boxes,
                         str(d.get('q') or ''),f))
    return sorted(out,key=lambda e:e.capture)


def choose(frames, n, scoring, occupied, min_gap=3):
    result=[]
    for min_distance in (min_gap, 1, 0):
        for f in sorted(frames,key=scoring,reverse=True):
            key=(f.category,f.capture)
            if key in occupied:continue
            if min_distance and any(x.category==f.category and abs(x.capture-f.capture)<min_distance
                                    for x in result): continue
            occupied.add(key);result.append(f)
            if len(result)==n:return result
    return result


def select(data):
    neg=data['negative_100'];pos=data['positive_uav_only'];sky=data['sky_only']
    occupied=set();chosen=[]
    tasks=[
     ('NEG_FP_HIGH', [f for f in neg if f.count() and f.max_score()>=200], 5,lambda f:f.max_score()),
     ('NEG_FP_LOW', [f for f in neg if f.count() and f.max_score()<200], 2,lambda f:-f.max_score()),
     ('NEG_TN', [f for f in neg if not f.count()],3,lambda f:-f.capture),
     ('POS_MULTI_BOX',[f for f in pos if f.count()>=2],3,lambda f:f.count()*1000+f.max_score()),
     ('POS_SINGLE_HIGH',[f for f in pos if f.count()==1 and f.max_score()>=200],4,lambda f:f.max_score()),
     ('POS_SINGLE_LOW',[f for f in pos if f.count()==1 and f.max_score()<200],3,lambda f:-f.max_score()),
     ('POS_NO_BOX',[f for f in pos if not f.count()],4,lambda f:-f.capture),
     ('SKY_TN',[f for f in sky if not f.count()],4,lambda f:-f.capture),
    ]
    for name,pool,n,scoring in tasks:
        found=choose(pool,n,scoring,occupied)
        if len(found)<n:
            # Fill with unselected frames from the same original group, but mark the fallback.
            origin = neg if name.startswith('NEG_') else pos if name.startswith('POS_') else sky
            fill = choose(origin,n-len(found),scoring,occupied)
            found+=fill
            print(f'[WARN] {name} pool has {len(found)-len(fill)}/{n} qualified; {len(fill)} fallback samples')
        chosen.extend((name if f in pool else 'FALLBACK_'+name, f) for f in found)
    return chosen


def make(out,selected,root,counts):
    out.mkdir(parents=True, exist_ok=False)
    inp=out/'inputs';inp.mkdir()
    rows=[]; cards=[]
    for index,(reason,f) in enumerate(selected,1):
        folder=inp/f'{index:02d}_{f.category}_CAP{f.capture:05d}'
        folder.mkdir()
        raw=f.raw.read_bytes()
        assert len(raw)==160*120
        (folder/'gray160x120.raw').write_bytes(raw)
        (folder/'board_packet.json').write_bytes(f.path.read_bytes())
        for k,(xx,yy) in enumerate(OFFSETS):
            tile=b''.join(
                raw[(yy+y)*160+xx:(yy+y)*160+xx+96] for y in range(96))
            assert len(tile)==9216
            (folder/f'tile{k}_96x96_u8.raw').write_bytes(tile)
        name=(f'{index:02d}_{f.category}_CAP{f.capture:05d}')
        for path,dest in ((f.png,folder/'camera.png'),(f.overlay,folder/'overlay.png')):
            if path.is_file():shutil.copy2(path,dest)
        box_fields=[]
        for b in f.boxes:
            if not isinstance(b,dict): continue
            box_fields.append(dict(tile=b.get('tile'),score_q8=b.get('score_q8'),box=b.get('box')))
        rows.append(dict(index=index,reason=reason,group=f.category,capture_index=f.capture,
            frame_hex=f.fid,board_C=len(box_fields),board_max_score=f.max_score(),
            board_boxes=json.dumps(box_fields,ensure_ascii=False),checksum=f.checksum,
            frame_sha256=digest(raw),source_json=str(f.path.relative_to(root)),
            source_raw=str(f.raw.relative_to(root)),
            selected_raw=str((folder/'gray160x120.raw').relative_to(out)),
            review_status='',note=''))
        png=f'{name}/overlay.png' if (folder/'overlay.png').is_file() else f'{name}/camera.png'
        cards.append(f'<article><img src="inputs/{html.escape(png)}" loading="lazy"><h3>{index:02d} · {html.escape(reason)}</h3>'
             f'<p>{html.escape(f.category)} · Capture {f.capture} · FPGA C={f.count()} · Smax={f.max_score()}</p>'
             '<p>Đánh dấu kết quả trên CSV: CORRECT / PARTIAL / BACKGROUND_FP / MIXED / MISS / UNCLEAR.</p></article>')
    with (out/'selection_manifest.csv').open('w',encoding='utf-8-sig',newline='') as w:
        ww=csv.DictWriter(w,fieldnames=list(rows[0]) if rows else ['index']);ww.writeheader();ww.writerows(rows)
    (out/'selection_manifest.json').write_text(json.dumps({'selection_version':'A2_V1',
        'counts_in_source':counts,'num_selected':len(rows),'rows':rows},indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    css='<style>body{font-family:Arial,sans-serif;background:#f4f6f8;color:#263541;margin:0}header{padding:18px 24px;background:white;border-bottom:1px solid #cbd5e1}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:12px;padding:14px}article{background:white;border:1px solid #ccd6dc;padding:9px;border-radius:8px}img{width:100%;height:245px;object-fit:contain;background:#171c22}h3{font-size:15px;margin:8px 0}p{font-size:12px;color:#495866}</style>'
    doc='<!doctype html><html lang="vi"><head><meta charset="utf-8"><title>A2 diagnostic contact sheet</title>'+css+'</head><body><header><h2>A2 · Mẫu OV5640 đại diện</h2><p>Ảnh gốc UART; không được suy diễn nhãn đúng/sai chỉ từ số bbox. Trình duyệt không dùng JavaScript.</p></header><main>'+''.join(cards)+'</main></body></html>'
    (out/'CONTACT_SHEET.html').write_text(doc,encoding='utf-8')
    (out/'summary.txt').write_text('A2 STEP62 representative camera frames\n'+
         'Sources (valid RAW+JSON) = '+repr(counts)+'\nSelected = '+str(len(rows))+'\n'+
         'WARNING: Positive group has UAV on projected laptop images; FP bbox may appear on background.\n'+
         'Annotation is required before calling detections correct.\n'+
         'NO FPGA/RTL/CST/Gowin/weights files changed.\n',encoding='utf-8')
    return rows


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[2])
    ap.add_argument('--out',default='reports/diagnostics_a2_v1')
    args=ap.parse_args();root=args.root.resolve();dest=(root/args.out).resolve()
    if not (root/'gowin_project').is_dir():raise RuntimeError('Run in STEP62 root (project missing)')
    groups={'negative_100':'reports/negative_100',
            'positive_uav_only':'reports/mixed_50_split/positive_uav_only',
            'sky_only':'reports/mixed_50_split/sky_only'}
    data={k:load_group(root/v,k) for k,v in groups.items()}
    counts={k:len(v) for k,v in data.items()}
    print('[SOURCE]',counts)
    if not all(counts.values()):raise RuntimeError('Missing RAW+JSON; check split and captures before continuing')
    if dest.exists():raise RuntimeError(f'Destination already exists; will not overwrite: {dest}')
    selected=select(data)
    rows=make(dest,selected,root,counts)
    print('[PASS] Selected',len(rows),'unique captures and prepared exact 160x120 RAW + four 96x96 tiles')
    print('[OUTPUT]',dest)
    print('[OPEN]',dest/'CONTACT_SHEET.html')
    print('[SAFE] Original captures / RTL / weights / bitstream untouched')

if __name__=='__main__':
    try:main()
    except (Exception,) as exc: print('[HOLD] A2:',exc,file=sys.stderr);sys.exit(2)
