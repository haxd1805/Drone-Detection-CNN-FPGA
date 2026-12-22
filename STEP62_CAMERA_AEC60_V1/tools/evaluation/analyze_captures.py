#!/usr/bin/env python3
# STEP62 camera/UART evaluation. Standard library only. No RTL/CST/Gowin writes.
from __future__ import annotations
import argparse
import csv
import html
import json
import re
from collections import Counter
from pathlib import Path
from datetime import datetime
from urllib.parse import quote

F_RE = re.compile(r'\b([A-Za-z][A-Za-z0-9]*)=([0-9A-Fa-f]+)\b')
DATASETS = [('negative_100','negative_100', 'NO_UAV'), ('positive_40','positive_40','UAV_ON_LAPTOP'),('sky_negative_10','sky_negative_10','NO_UAV_SKY')]


def parse_f(line):
    out={}
    for key,val in F_RE.findall(str(line or '')):
        try:out[key.upper()] = int(val,16)
        except ValueError: pass
    return out


def load_frame(p, kind, root):
    doc=json.loads(p.read_text(encoding='utf-8-sig'))
    f = parse_f(doc.get('f') or doc.get('f_line') or '')
    raw_boxes = doc.get('boxes', []) or []
    boxes=[]
    for b in raw_boxes:
        if not isinstance(b,dict):continue
        try:
            boxes.append({a:int(b.get(a, 0)) for a in ('tile','score_q8','x1','y1','x2','y2')})
        except (TypeError,ValueError):continue
    declared=doc.get('declared_count')
    if declared is None:declared=f.get('C',len(boxes))
    try:declared=int(declared)
    except (ValueError,TypeError):declared=len(boxes)
    frame=doc.get('frame_id',f.get('F',0))
    try:frame=int(frame)
    except (ValueError,TypeError):frame=f.get('F',0)
    warnings=doc.get('warnings') or []
    if not isinstance(warnings,list):warnings=[str(warnings)]
    raw_img=p.with_suffix('.png')
    overlay=p.with_name(p.stem+'_overlay.png')
    return {'dataset':kind,'json_path':p,'image_path':raw_img if raw_img.is_file() else None,
        'overlay_path':overlay if overlay.is_file() else raw_img if raw_img.is_file() else None,
        'frame_id':frame,'declared_count':declared,'num_boxes':len(boxes),'boxes':boxes,
        'max_score_q8':max([b['score_q8'] for b in boxes],default=None),
        'warnings':warnings,'q':doc.get('q',''),'f':doc.get('f',''),
        'error_e':f.get('E'), 'lost_l':f.get('L'),'checksum':doc.get('checksum')}


def collect(root, directory_overrides):
    results={}
    for key,dirname,label in DATASETS:
        folder=directory_overrides.get(key) or root/'reports'/dirname
        if not folder.is_absolute():folder=root/folder
        js=sorted(folder.glob('frame_*.json')) if folder.is_dir() else []
        errs=[]; rows=[]
        for p in js:
            try:rows.append(load_frame(p,key,root))
            except Exception as exc:errs.append((str(p),str(exc)))
        results[key]={'folder':folder,'label':label,'frames':rows,'errors':errs}
    return results


def csv_file(p,fields,rows):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore')
        w.writeheader()
        w.writerows(rows)


def relative(p,root):
    if not p:return ''
    try:return p.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:return str(p)


def bursts(frames):
    segments=[]; current=[]
    for f in frames:
        if f['num_boxes']>0:
            if current and f['frame_id']!=current[-1]['frame_id']+1:
                segments.append(current);current=[]
            current.append(f)
        elif current:
            segments.append(current);current=[]
    if current:segments.append(current)
    return segments


def summarize(data):
    out={}
    for key,entry in data.items():
        ff=entry['frames']; yes=[f for f in ff if f['num_boxes']>0]; bb=[b for f in ff for b in f['boxes']]
        scores=[b['score_q8'] for b in bb]
        out[key]={'frames':len(ff),'with_detection':len(yes),'box_count':len(bb),
            'detection_fraction':len(yes)/len(ff) if ff else None,
            'score_min':min(scores) if scores else None,'score_max':max(scores) if scores else None,
            'score_ge_128':sum(s>=128 for s in scores),'score_ge_200':sum(s>=200 for s in scores),
            'score_ge_240':sum(s>=240 for s in scores),
            'warning_frames':sum(bool(f['warnings']) for f in ff),
            'error_frames':sum(f['error_e'] not in (0,None) or f['lost_l'] not in (0,None) for f in ff),
            'fp_bursts':len(bursts(ff)) if key!='positive_40' else None,
            'parse_errors':len(entry['errors'])}
    return out


def report_markdown(data,stats):
    lines=['# STEP62 + OLED — Baseline evaluation (UART camera)',
      '', 'Báo cáo tự động: dữ liệu lấy từ các JSON do UART Monitor lưu, **không chỉnh CNN/weights/RTL**.',
      '', '## Thống kê theo frame',
      '', '| Nhóm | JSON hợp lệ | Frame có bbox | Tổng bbox | Tỉ lệ frame có bbox | Score lớn nhất | Warning |',
      '|---|---:|---:|---:|---:|---:|---:|']
    for key,dirname,label in DATASETS:
        x=stats[key]
        rate=f"{x['detection_fraction']*100:.1f}%" if x['detection_fraction'] is not None else 'N/A'
        lines.append(f"| {key} | {x['frames']} | {x['with_detection']} | {x['box_count']} | {rate} | {x['score_max'] if x['score_max'] is not None else '—'} | {x['warning_frames']} |")
    lines+=['','## Cách đọc số liệu',
    '', '- `negative_100` và `sky_negative_10` được người dùng xác nhận không có UAV: mỗi frame có bbox là **frame FP**. Tỉ lệ trên là tỉ lệ **frame có phát hiện**, không phải FPR chuẩn ở mức ảnh độc lập.',
    '- `positive_40`: số bbox / frame có bbox **không phải** true-positive, recall hoặc AP50. Phải xem overlay, gắn nhãn theo frame và có GT bbox mới tính IoU/AP50.',
    '- Một ảnh trên laptop có thể sinh nhiều frame UART. Mỗi frame không tự động tương ứng một ảnh trong bộ 01–50.',
    '- Tập ảnh kiểm thử AI tổng hợp chiếu lại trên màn hình laptop là **display-domain test**, không thay thế đánh giá UAV thật ngoài trời.',
    '- Các nhóm cảnh liên tiếp có tương quan; không coi tất cả frame là mẫu thống kê độc lập.',
    '', '## Ghi chú chất lượng (chờ điền sau khi đánh giá thủ công)',
    '', '- UAV gần: kiểm tra bbox chỉ ở cánh quạt / bị chia thành nhiều phần.',
    '- UAV xa: kiểm tra bbox bao đúng toàn bộ UAV.',
    '- Có cây: kiểm tra bbox đặt trên ngọn cây, dù score cao.',
    '- Trời/mây thuần túy: kiểm tra FP.',
    '', '## Khả năng chuyển sang retrain',
    '', '**Chưa chuyển sang huấn luyện ngay.** Khóa bản thu này làm baseline chẩn đoán; chụp thêm hard-negative riêng cho train, nhóm theo cảnh/nguồn để hạn chế leakage. Giữ frozen checkpoint và test chưa mở.',
    '', '## Dữ liệu còn thiếu để báo cáo AP50 / recall thực sự',
    '', '- Ánh xạ ảnh trình chiếu 01–50 ↔ khoảng frame UART; hoặc xem trực tiếp từng overlay.',
    '- Nhãn `CORRECT`, `PARTIAL`, `BACKGROUND_FP`, `MIXED`, `MISS`, `UNCLEAR` cho các frame có UAV.',
    '- Ground-truth bbox trên ảnh **camera 160×120** (không phải bbox ảnh JPG trên laptop) nếu tính IoU.',
    '']
    for key,entry in data.items():
        if entry['errors']:
            lines+=['',f"## Lỗi đọc {key}"]+[f'- `{p}`: {msg}' for p,msg in entry['errors'][:15]]
        if not entry['frames']:
            lines.append(f"\n**Chưa thấy dữ liệu** `{entry['folder']}`; để trống thay vì suy đoán.")
    return '\n'.join(lines)+'\n'


def build_gallery(out,data,root):
    items=[]
    for key,entry in data.items():
        for f in entry['frames']:
            src=f['overlay_path']
            if not src:continue
            rel=Path(__import__('os').path.relpath(src, out)).as_posix()
            items.append({'dataset':key,'fid':f"{f['frame_id']:04X}",
                'name':f['json_path'].stem,'url':rel,'count':f['num_boxes'],
                'score':f['max_score_q8'] if f['max_score_q8'] is not None else '',
                'default':'NEGATIVE_FP' if key!='positive_40' and f['num_boxes'] else 'NO_UAV_OK' if key!='positive_40' else 'UNREVIEWED'})
    v=json.dumps(items,ensure_ascii=False).replace('<','\\u003c')
    template='''<!doctype html><html lang="vi"><head><meta charset="UTF-8"><title>STEP62 · Review camera baseline</title>
<style>body{font-family:Segoe UI,Arial,sans-serif;background:#f6f8fa;color:#1c2933;margin:0}header{background:#fdfefe;position:sticky;top:0;padding:14px 22px;border-bottom:1px solid #dde3ea;z-index:3;display:flex;align-items:center;gap:14px;flex-wrap:wrap}header b{font-size:19px}button,select,input{font:inherit;border:1px solid #bac5cf;border-radius:6px;padding:7px;background:#fff}button{cursor:pointer}#gallery{display:grid;grid-template-columns:repeat(auto-fit,minmax(305px,1fr));gap:14px;margin:20px;align-items:start}.card{background:white;border:1px solid #dce4eb;border-radius:9px;padding:11px}.card img{width:100%;height:auto;max-height:390px;object-fit:contain;background:#0e1115}.topline{display:flex;justify-content:space-between;gap:8px;align-items:center;margin-bottom:8px}.small{font-size:12px;color:#526273}.card input{box-sizing:border-box;width:100%}.card select{width:100%;margin:7px 0}aside{padding:12px 22px;color:#465761;font-size:13px}a{color:#235c81}</style></head><body>
<header><b>STEP62 — Camera review</b><label>Nhóm <select id="group"><option value="all">Tất cả</option><option value="positive_40">UAV (positive)</option><option value="negative_100">Phòng (negative)</option><option value="sky_negative_10">Trời/mây (negative)</option></select></label><label>Chỉ frame có bbox <input id="onlyboxes" type="checkbox"></label><button id="export">Xuất review_manual.csv</button><span class="small" id="count"></span></header>
<aside>Review từng frame: đối với ảnh có UAV, hãy chọn CORRECT / PARTIAL / BACKGROUND_FP / MIXED / MISS / UNCLEAR. Tải CSV trước khi đóng trang; không giả định một frame = một ảnh trình chiếu. Ảnh gốc/overlay được đọc tại chỗ, không upload Internet.</aside><main id="gallery"></main>
<script>const D=__DATA__; const statuses=['UNREVIEWED','CORRECT','PARTIAL','BACKGROUND_FP','MIXED','MISS','UNCLEAR','NEGATIVE_FP','NO_UAV_OK'];
const view=new Map(D.map((x,i)=>[i,{status:x.default,image_id:'',note:''}]));
function escapeHTML(s){return String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]))}
function draw(){let group=document.getElementById('group').value, only=document.getElementById('onlyboxes').checked, html='';let shown=[];
D.forEach((x,i)=>{if(group!=='all'&&x.dataset!==group)return;if(only&&x.count===0)return; shown.push(i);let q=view.get(i);html+=`<section class="card"><div class="topline"><b>${escapeHTML(x.name)}</b><span class="small">${escapeHTML(x.dataset)} · C=${x.count} · S=${x.score}</span></div><img loading="lazy" src="${encodeURI(x.url)}"><select data-index="${i}" data-field="status">${statuses.map(s=>`<option value="${s}" ${q.status===s?'selected':''}>${s}</option>`).join('')}</select><input data-index="${i}" data-field="image_id" placeholder="Số ảnh trình chiếu (1–50), nếu biết" value="${escapeHTML(q.image_id)}"><input data-index="${i}" data-field="note" placeholder="Ghi chú: cánh quạt / cây / bbox lệch..." value="${escapeHTML(q.note)}"></section>`});document.getElementById('gallery').innerHTML=html;document.getElementById('count').textContent=shown.length+' / '+D.length+' frames';}
document.getElementById('gallery').addEventListener('input',e=>{let t=e.target;if(t.dataset.index!==undefined)view.get(+t.dataset.index)[t.dataset.field]=t.value;});
['group','onlyboxes'].forEach(id=>document.getElementById(id).addEventListener('change',draw));
function csv(s){return '"'+String(s??'').replaceAll('"','""')+'"';}
document.getElementById('export').onclick=()=>{let rows=[['dataset','frame_hex','json_stem','num_boxes','max_score_q8','display_image_id','review_status','notes']];D.forEach((x,i)=>{let q=view.get(i);rows.push([x.dataset,x.fid,x.name,x.count,x.score,q.image_id,q.status,q.note])});let txt='\ufeff'+rows.map(r=>r.map(csv).join(',')).join('\r\n');let a=document.createElement('a');a.href=URL.createObjectURL(new Blob([txt],{type:'text/csv;charset=utf-8'}));a.download='review_manual.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1500)};draw();</script></body></html>'''
    (out/'REVIEW_FRAMES.html').write_text(template.replace('__DATA__',v),encoding='utf-8')


def main(argv=None):
    ap=argparse.ArgumentParser(description='Analyze STEP62 UART Monitor JSONs; never change RTL/FPGA files')
    default_root=Path(__file__).resolve().parents[2]
    ap.add_argument('--root',type=Path,default=default_root,help='STEP62 project folder')
    ap.add_argument('--negative-dir',type=Path)
    ap.add_argument('--positive-dir',type=Path)
    ap.add_argument('--sky-dir',type=Path)
    ap.add_argument('--out',type=Path,help='Report folder; default ROOT/reports/baseline_eval_v1')
    a=ap.parse_args(argv)
    root=a.root.resolve()
    dirs={k:v for k,v in [('negative_100',a.negative_dir),('positive_40',a.positive_dir),('sky_negative_10',a.sky_dir)] if v is not None}
    data=collect(root,dirs)
    out=(a.out if a.out else root/'reports'/'baseline_eval_v1').resolve()
    out.mkdir(parents=True,exist_ok=True)
    stats=summarize(data)
    all_rows=[]; hard_rows=[]; pos_rows=[]
    for key,entry in data.items():
        for f in entry['frames']:
            row={'dataset':key,'frame_hex':f"{f['frame_id']:04X}",'declared_count':f['declared_count'],
               'display_box_count':f['num_boxes'],'max_score_q8':f['max_score_q8'],
               'boxes_json':json.dumps(f['boxes'],separators=(',',':')),
               'warnings':'|'.join(map(str,f['warnings'])),'error_e':f['error_e'],'lost_l':f['lost_l'],
               'image_path':relative(f['image_path'],root),'overlay_path':relative(f['overlay_path'],root),
               'json_path':relative(f['json_path'],root)}
            all_rows.append(row)
            if key=='positive_40':
                pos_rows.append({**row,'display_image_id':'','manual_review':'UNREVIEWED',
                    'gt_x1':'','gt_y1':'','gt_x2':'','gt_y2':'','notes':''})
            elif f['num_boxes']>0:
                hard_rows.append({**row,'review_confirm_no_uav':'YES_BY_CAPTURE_DESIGN',
                    'scene_group':'','train_eligible':'NO_EVAL_CAPTURE','notes':'Diagnostic only; collect fresh distinct scene for training'})
    fields=['dataset','frame_hex','declared_count','display_box_count','max_score_q8','boxes_json','warnings','error_e','lost_l','image_path','overlay_path','json_path']
    csv_file(out/'frames_all.csv',fields,all_rows)
    csv_file(out/'review_positive.csv',fields+['display_image_id','manual_review','gt_x1','gt_y1','gt_x2','gt_y2','notes'],pos_rows)
    csv_file(out/'hard_negative_diagnostic.csv',fields+['review_confirm_no_uav','scene_group','train_eligible','notes'],hard_rows)
    (out/'baseline_summary.md').write_text(report_markdown(data,stats),encoding='utf-8')
    (out/'baseline_stats.json').write_text(json.dumps(stats,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    build_gallery(out,data,root)
    print('[STEP62 EVAL] No project / RTL / CST modification')
    for key in stats:
        s=stats[key];print(f"[{key}] frames={s['frames']} with_bbox={s['with_detection']} total_bbox={s['box_count']} warnings={s['warning_frames']} errors={s['parse_errors']}")
    print('[OUTPUT]',out)
    if sum(x['frames'] for x in stats.values())==0:
        print('[HOLD] No JSON captures detected. Check folders with --negative-dir, --positive-dir, --sky-dir.')
    else:print('[PASS] Generated baseline report + HTML review + CSV manifests; manual labeling remains necessary.')
    return 0

if __name__=='__main__':
    raise SystemExit(main())
