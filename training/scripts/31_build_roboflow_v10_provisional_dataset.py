#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Script 31: build a PROVISIONAL 160x120 -> 4 x 96x96 gray UAV development dataset.

Read-only original ZIP; read Script29 GROUP_RESPLIT positive proposals and Script30
human-reviewed blank-label decisions. Never auto-promote raw blank labels.

 py training\\scripts\\31_build_roboflow_v10_provisional_dataset.py --smoke-test
 py training\\scripts\\31_build_roboflow_v10_provisional_dataset.py --dry-run
 py training\\scripts\\31_build_roboflow_v10_provisional_dataset.py --build

NOTE: POSITIVE_ROBOFLOW_CANDIDATE is NOT human-relabelled. The original Script 21
training preflight is intentionally incompatible; later training must explicitly
support this provenance rather than silently misrepresenting it.
"""
from __future__ import annotations
import argparse
import collections
import csv
import hashlib
import importlib.util
import io
import json
import math
import random
import shutil
import tempfile
import zipfile
from pathlib import Path
try:
    from PIL import Image,ImageDraw
except ImportError as exc:
    raise SystemExit('Missing Pillow: py -m pip install pillow') from exc

ROOT=Path(__file__).resolve().parents[2]
SCRIPTS=ROOT/'training'/'scripts'
ZIP_PATH=ROOT/'datasets'/'raw'/'UAV Drone Detection.v10i.yolov8.zip'
REPORT29=ROOT/'training'/'reports'/'roboflow_v10_preflight_29'
REPORT30=ROOT/'training'/'reports'/'roboflow_v10_review30'
OUT=ROOT/'datasets'/'processed'/'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
VALID_SPLITS=('train','val','test')
MANIFEST_COLS=('split','tile_name','source_image_path','source_sha256','source_group','review_decision',
              'tile_number','x','y','label_count','tile_type','label_provenance','raw_original_split')


def script_module(path,name):
    if not path.exists(): raise RuntimeError('Missing prerequisite Script: '+str(path))
    spec=importlib.util.spec_from_file_location(name,path)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def csv_rows(path):
    if not path.is_file():raise RuntimeError('Missing required CSV: '+str(path))
    with path.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))


def sha256(raw):return hashlib.sha256(raw).hexdigest()


def build_canonical_groups(records, s29):
    """Same union by strong hash and source stem or mp4/mov sequence as Script29."""
    parent={}
    def find(s):
        parent.setdefault(s,s)
        if parent[s]!=s:parent[s]=find(parent[s])
        return parent[s]
    def union(a,b):
        a,b=find(a),find(b)
        if a!=b:parent[max(a,b)]=min(a,b)
    sha_owner={}
    for r in records:
        src=s29.source_stem(r['image_path'])
        g=s29.sequence_key(src) or src
        if r['sha'] in sha_owner:union(g,sha_owner[r['sha']])
        else:sha_owner[r['sha']]=g
    return {r['image_path']:find(s29.sequence_key(s29.source_stem(r['image_path']))
                                or s29.source_stem(r['image_path'])) for r in records}


def validate_and_plan(pack, rep29, rep30, s29, require_complete=True):
    if not pack.is_file():raise RuntimeError('Missing original Roboflow ZIP: '+str(pack))
    pos=csv_rows(rep29/'positive_tile_GROUP_RESPLIT_PROPOSAL.csv')
    groups=csv_rows(rep29/'source_groups_GROUP_RESPLIT_PROPOSAL.csv')
    decision_rows=csv_rows(rep30/'human_empty_label_decisions.csv')
    queue=csv_rows(rep30/'empty_label_review_QUEUE.csv')
    if not pos:raise RuntimeError('Script29 GROUP_RESPLIT proposal empty')
    if not decision_rows:raise RuntimeError('No human review decisions. Finish Script30 first.')
    qmap={r['image_path']:r for r in queue}
    if len(qmap)!=len(queue):raise RuntimeError('Duplicate Script30 queue image')
    dmap={r['image_path']:r for r in decision_rows}
    if len(dmap)!=len(decision_rows):raise RuntimeError('Duplicate Script30 human decisions')
    if require_complete and len(qmap)!=len(dmap):
        raise RuntimeError(f'Not all Script30 images reviewed: {len(dmap)}/{len(qmap)}')
    if not all(d in qmap for d in dmap):raise RuntimeError('Script30 decisions outside review queue')
    positive_split={r['group_key']:r['proposed_split'] for r in groups}
    if len(positive_split)!=len(groups):raise RuntimeError('Duplicate group proposal key')
    if any(s not in VALID_SPLITS for s in positive_split.values()):raise RuntimeError('Unknown group split in Script29')
    files=[]
    with zipfile.ZipFile(pack) as z:
        for path in s29.zip_entries(z):
            raw=z.read(path)
            files.append({'image_path':path,'sha':sha256(raw)})
        paths={r['image_path']:r for r in files}
        canonical=build_canonical_groups(files,s29)
        pos_verified=[]
        used_keys=set()
        for r in pos:
            img=r['image_path'];name=(img,int(r['tile_id']))
            if name in used_keys:raise RuntimeError('Duplicated positive tile proposal '+str(name))
            used_keys.add(name)
            if img not in paths:raise RuntimeError('Positive source missing: '+img)
            if paths[img]['sha']!=r['sha256']:raise RuntimeError('Changed positive image SHA256: '+img)
            if r['group_key']!=canonical[img]:raise RuntimeError('Group mismatch Script29 vs current ZIP: '+img)
            if positive_split.get(r['group_key'])!=r['split']:raise RuntimeError('Positive split/group inconsistency: '+img)
            if r['status']!='GROUP_DISJOINT_PROPOSAL_NOT_APPROVED':raise RuntimeError('Unexpected Script29 proposal status')
            parsed=s29.parse_labels(z.read(r['label_path']),r['label_path'])
            choices={t[0]:t for t in s29.eligible_tiles(parsed)}
            tid=int(r['tile_id'])
            if tid not in choices:raise RuntimeError('No longer eligible positive tile: '+str(name))
            _,(x,y),boxes=choices[tid]
            if (x,y)!=(int(r['tile_x']),int(r['tile_y'])):raise RuntimeError('Tile coords changed: '+img)
            old=json.loads(r['boxes_160_json'])
            if len(old)!=len(boxes) or any(any(abs(float(o)-n)>1e-5 for o,n in zip(a,b)) for a,b in zip(old,boxes)):
                raise RuntimeError('Positive YOLO boxes changed: '+img)
            pos_verified.append({'split':r['split'],'image_path':img,'sha':paths[img]['sha'],
                        'group':r['group_key'],'tile_id':tid,'x':x,'y':y,'boxes':boxes,
                        'kind':'positive','raw_split':img.split('/')[0]})
        neg_sources=[]; has_uav=0; holds=0
        for img,r in dmap.items():
            q=qmap[img]
            if img not in paths:raise RuntimeError('Review image missing from ZIP: '+img)
            if (r['decision'] not in ('NEGATIVE_CONFIRMED','HAS_UAV_NEEDS_LABEL','HOLD')
               or r['image_sha256']!=paths[img]['sha'] or q['image_sha256']!=paths[img]['sha']):
                raise RuntimeError('Invalid review decision / hash: '+img)
            if q['label_path']!=s29.label_for(img) or z.read(q['label_path']).strip():
                raise RuntimeError('Script30 negative requires EMPTY original label: '+img)
            if q['group_hint']!=(s29.sequence_key(s29.source_stem(img)) or s29.source_stem(img)):
                raise RuntimeError('Group hint mismatch: '+img)
            if r['decision']=='HAS_UAV_NEEDS_LABEL':has_uav+=1;continue
            if r['decision']=='HOLD':holds+=1;continue
            neg_sources.append({'image_path':img,'sha':paths[img]['sha'],'group':canonical[img],
                                'raw_split':img.split('/')[0]})
        if not neg_sources:raise RuntimeError('No human-confirmed negative sources')
        pos_sha={r['sha'] for r in pos_verified}
        if any(n['sha'] in pos_sha for n in neg_sources):raise RuntimeError('Conflicting positive/negative image hash')
        # Source groups already assigned to a split inherit that split. New negative-only
        # groups are allocated once, with a fixed seed, never per tile/image.
        unknown=sorted({n['group'] for n in neg_sources if n['group'] not in positive_split})
        rng=random.Random(20261019);rng.shuffle(unknown)
        # Greedy 75/15/10 assignment by SOURCE COUNTS, preserving all original groups.
        group_neg_counts=collections.Counter(n['group'] for n in neg_sources)
        unknown_assign={}
        current=collections.Counter()
        for n in neg_sources:
            if n['group'] in positive_split:current[positive_split[n['group']]]+=1
        total=len(neg_sources)
        fractions={'train':.75,'val':.15,'test':.10}
        for k in unknown:
            desired={sp:total*fractions[sp] for sp in VALID_SPLITS}
            split=max(VALID_SPLITS,key=lambda s:(desired[s]-current[s],('train','val','test').index(s)*-.001))
            unknown_assign[k]=split;current[split]+=group_neg_counts[k]
        neg=[]
        for n in neg_sources:
            split=positive_split.get(n['group'],unknown_assign.get(n['group']))
            if split is None:raise RuntimeError('Negative source group has no assignment')
            for tid,(x,y) in enumerate(s29.ORIGINS,1):
                neg.append({'split':split,'image_path':n['image_path'],'sha':n['sha'],
                            'group':n['group'],'tile_id':tid,'x':x,'y':y,'boxes':[],
                            'kind':'negative','raw_split':n['raw_split']})
    tiles=pos_verified+neg
    collisions=collections.defaultdict(set);source_sets=collections.defaultdict(set);counts=collections.Counter()
    for t in tiles:
        collisions[t['group']].add(t['split']);source_sets[t['sha']].add(t['split'])
        counts[(t['split'],t['kind'])]+=1
    if any(len(v)!=1 for v in collisions.values()) or any(len(v)!=1 for v in source_sets.values()):
        raise RuntimeError('CROSS-SPLIT GROUP/SHA LEAKAGE; refusing build')
    for sp in VALID_SPLITS:
        for kind in ('positive','negative'):
            if counts[sp,kind]==0:raise RuntimeError(f'{sp} has zero {kind} tiles. Do not train.')
    return {'tiles':tiles,'neg_sources':len(neg_sources),'has_uav':has_uav,
            'hold':holds,'counts':counts,'groups_positive':len(positive_split),
            'new_negative_groups':len(unknown),'positive_source_images':len({p['image_path'] for p in pos_verified}),
            'reviewed_images':len(dmap),'all_queue_images':len(qmap)}


def summary(plan,s29):
    counts={sp:{kind:plan['counts'][sp,kind] for kind in ('positive','negative')} for sp in VALID_SPLITS}
    return {'status':'PROVISIONAL_ROBOFLOW_V10_V2_NOT_FINAL_TEST_APPROVAL',
            'version':'ROBOFLOW_V10_FOURTILE_V2', 'source_dataset':'UAV Drone Detection v10 YOLOv8',
            'source_decisions_reviewed':plan['reviewed_images'], 'negative_source_images_human_confirmed':plan['neg_sources'],
            'reviewed_has_uav_needs_label_excluded':plan['has_uav'],
            'reviewed_hold_excluded':plan['hold'], 'candidate_positive_unique_sources':plan['positive_source_images'],
            'positive_note':'Original Roboflow YOLO boxes: group-split candidates; only samples visually spot-checked, not all manually relabeled.',
            'negative_note':'Only images manually confirmed no UAV in Script30; all unreviewed raw empty labels excluded.',
            'source_group_note':'Source group heuristic from Script29; full independence of recordings not proven.',
            'negative_group_note':'New negative-only source groups assigned deterministically, never scattered across splits.',
            'counts':counts, 'written_tiles':len(plan['tiles']),
            'crop_origins':[{'x':x,'y':y} for x,y in s29.ORIGINS],
            'preprocessing':'Pillow grayscale L; BILINEAR resize 160x120; fixed crop 96x96',
            'positive_eligibility':'Full nonpartial boxes; short-side 12-40 px in 160x120; no additional labeling',
            'split_warning':'PROVISIONAL - NO FINAL mAP/F1 CLAIMS; test not for model selection',
            'compatibility_note':'Original Script21 preflight intentionally refuses this provenance. Do not edit old dataset or pretend Roboflow annotations are human relabeled.'}


def preview(tile_samples,out,title):
    n=min(12,len(tile_samples)); cw,ch=280,186;rows=math.ceil(max(1,n)/4)
    sheet=Image.new('RGB',(4*cw,rows*ch+35),'white');d=ImageDraw.Draw(sheet)
    d.text((8,8),title,fill='black')
    for i,(tile,boxes,kind,name) in enumerate(tile_samples[:n]):
        x=i%4*cw;y=35+i//4*ch
        im=tile.resize((160,160),Image.Resampling.NEAREST).convert('RGB')
        p=ImageDraw.Draw(im)
        for xc,yc,w,h in boxes:p.rectangle(((xc-w/2)*160,(yc-h/2)*160,(xc+w/2)*160,(yc+h/2)*160),outline='lime',width=2)
        sheet.paste(im,(x+4,y+4));d.text((x+168,y+8),kind,fill='black');d.text((x+168,y+30),name[:16],fill='black')
    sheet.save(out,quality=88)


def build(plan,srczip,out,s29):
    if out.exists():raise RuntimeError('Refusing to overwrite output dataset: '+str(out))
    out.parent.mkdir(parents=True,exist_ok=True)
    temp=Path(tempfile.mkdtemp(prefix=out.name+'_INCOMPLETE_',dir=str(out.parent)))
    try:
        manifest=[];pictures=collections.defaultdict(list)
        groups=collections.defaultdict(list)
        for entry in plan['tiles']:groups[entry['image_path']].append(entry)
        with zipfile.ZipFile(srczip) as z:
            for image_path,rows in groups.items():
                raw=z.read(image_path);hash_here=sha256(raw)
                if any(row['sha']!=hash_here for row in rows):raise RuntimeError('SHA changed during build: '+image_path)
                with Image.open(io.BytesIO(raw)) as original:
                    grayscale=original.convert('L').resize((s29.W,s29.H),Image.Resampling.BILINEAR)
                for row in rows:
                    ox,oy=row['x'],row['y'];tile=grayscale.crop((ox,oy,ox+s29.T,oy+s29.T))
                    # Globally unique deterministic image+tile id, no collision between ZIP split folders.
                    stem='rf_'+sha256(image_path.encode('utf8'))[:14]+'_t'+str(row['tile_id'])
                    root=temp/'images'/row['split'];labroot=temp/'labels'/row['split']
                    root.mkdir(parents=True,exist_ok=True);labroot.mkdir(parents=True,exist_ok=True)
                    tile.save(root/(stem+'.png'))
                    bx=[]
                    for x0,y0,x1,y1 in row['boxes']:
                        xc=((x0+x1)/2-ox)/s29.T;yc=((y0+y1)/2-oy)/s29.T
                        w=(x1-x0)/s29.T;h=(y1-y0)/s29.T
                        vals=(xc,yc,w,h)
                        if not all(math.isfinite(v) for v in vals) or w<=0 or h<=0 or any(v<-1e-5 or v>1+1e-5 for v in (xc-w/2,xc+w/2,yc-h/2,yc+h/2)):
                            raise RuntimeError('Invalid cropped box: '+image_path)
                        bx.append(vals)
                    with (labroot/(stem+'.txt')).open('w',encoding='utf8') as f:
                        for x,y,w,h in bx:f.write(f'0 {x:.8f} {y:.8f} {w:.8f} {h:.8f}\n')
                    kind=row['kind']
                    if len(pictures[(row['split'],kind)])<12:
                        pictures[(row['split'],kind)].append((tile,bx,kind,stem))
                    manifest.append({'split':row['split'],'tile_name':stem,'source_image_path':image_path,
                                    'source_sha256':hash_here,'source_group':row['group'],
                                    'review_decision':'POSITIVE_ROBOFLOW_CANDIDATE' if kind=='positive' else 'NEGATIVE_CONFIRMED',
                                    'tile_number':row['tile_id'],'x':ox,'y':oy,'label_count':len(bx),'tile_type':kind,
                                    'label_provenance':'ROBOFLOW_RAW_YOLO_PROPOSED' if kind=='positive' else 'HUMAN_SCRIPT30_NEGATIVE',
                                    'raw_original_split':row['raw_split']})
        with (temp/'tile_manifest.csv').open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,fieldnames=MANIFEST_COLS);writer.writeheader();writer.writerows(manifest)
        (temp/'summary.json').write_text(json.dumps(summary(plan,s29),ensure_ascii=False,indent=2)+'\n',encoding='utf8')
        for sp in VALID_SPLITS:
            for kind in ('positive','negative'):
                if pictures[(sp,kind)]:preview(pictures[(sp,kind)],temp/f'preview_{sp}_{kind}.jpg',f'{sp.upper()} {kind.upper()} PROVISIONAL')
        (temp/'README.txt').write_text('Roboflow V10 source and grouped labels are PROVISIONAL.\n'
            'Negative labels ONLY from Script30 human decisions. Positive boxes from Roboflow raw YOLO.\n'
            'No automatic re-label. Do not publish final test metrics, train or deploy without review.\n',encoding='utf8')
        temp.rename(out)
    except Exception:
        print('Build failed; incomplete output retained for inspection:',temp)
        raise
    return out


def synthetic_smoke(s29):
    with tempfile.TemporaryDirectory(prefix='script31_smoke_') as td:
        root=Path(td); pack=root/'source.zip';report29=root/'report29';report30=root/'report30'
        report29.mkdir();report30.mkdir()
        decisions=[];queue=[];prows=[];grouprows=[]
        from PIL import ImageDraw
        with zipfile.ZipFile(pack,'w') as z:
            for j,sp in enumerate(VALID_SPLITS):
                group=f'{sp}_source_mp4'
                grouprows.append({'group_key':group,'proposed_split':sp,'positive_tile_proposals':'1','status':'PROPOSAL'})
                for k,typ in enumerate(('positive','negative')):
                    img=f'{"valid" if sp=="val" else sp}/images/{group}-{k+1:04d}_jpg.rf.123456789abc.png'
                    label=s29.label_for(img)
                    pic=Image.new('RGB',(160,120),(130+25*j+4*k,142+17*j,155+8*j))
                    if typ=='positive': ImageDraw.Draw(pic).rectangle((18,22,40,44),fill='black')
                    b=io.BytesIO();pic.save(b,format='PNG');raw=b.getvalue()
                    z.writestr(img,raw)
                    txt='0 0.18125 0.275 0.1375 0.1833333333\n' if typ=='positive' else ''
                    z.writestr(label,txt)
                    sh=sha256(raw)
                    if typ=='positive':
                        boxes=s29.parse_labels(txt.encode(),label)
                        prows.append({'split':sp,'image_path':img,'label_path':label,
                            'source_stem':s29.source_stem(img),'sequence_group':group,'sha256':sh,
                            'tile_id':'1','tile_x':'0','tile_y':'0','box_count':'1',
                            'short_side_px':'22','boxes_160_json':json.dumps(boxes),
                            'status':'GROUP_DISJOINT_PROPOSAL_NOT_APPROVED','group_key':group,
                            'original_roboflow_split':sp})
                    else:
                        que={'image_path':img,'label_path':label,'original_split':sp,
                             'source_stem':s29.source_stem(img),'group_hint':group,
                             'group_split_proposal':sp,'image_sha256':sh,'reason':'REVIEW'}
                        queue.append(que)
                        decisions.append({**que,'decision':'NEGATIVE_CONFIRMED',
                                          'note':'synthetic','reviewed_at_utc':'x'})
        def write_csv(p,rows):
            with p.open('w',encoding='utf-8-sig',newline='') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
        write_csv(report29/'positive_tile_GROUP_RESPLIT_PROPOSAL.csv',prows)
        write_csv(report29/'source_groups_GROUP_RESPLIT_PROPOSAL.csv',grouprows)
        write_csv(report30/'empty_label_review_QUEUE.csv',queue)
        write_csv(report30/'human_empty_label_decisions.csv',decisions)
        plan=validate_and_plan(pack,report29,report30,s29)
        assert plan['neg_sources']==3 and plan['reviewed_images']==3
        assert all(plan['counts'][(sp,'positive')]==1 for sp in VALID_SPLITS)
        assert all(plan['counts'][(sp,'negative')]==4 for sp in VALID_SPLITS)
        path=build(plan,pack,root/'built',s29)
        assert len(list((path/'images'/'train').glob('*.png')))==5
        assert len(list((path/'labels'/'val').glob('*.txt')))==5
        assert len(csv_rows(path/'tile_manifest.csv'))==15
        assert all((path/f'preview_{sp}_negative.jpg').exists() for sp in VALID_SPLITS)
        # Only accepted human-reviewed blank labels can become negative.
        decisions[0]['decision']='HAS_UAV_NEEDS_LABEL'
        write_csv(report30/'human_empty_label_decisions.csv',decisions)
        try:validate_and_plan(pack,report29,report30,s29)
        except RuntimeError as exc:assert 'zero negative' in str(exc),str(exc)
        else:raise AssertionError('Missing validation negative must fail')
        # Unauthorized SHA or changed human review rows must stop dataset creation.
        decisions[0]['decision']='NEGATIVE_CONFIRMED';decisions[1]['image_sha256']='0'*64
        write_csv(report30/'human_empty_label_decisions.csv',decisions)
        try:validate_and_plan(pack,report29,report30,s29)
        except RuntimeError as exc:assert 'Invalid review decision / hash' in str(exc),str(exc)
        else:raise AssertionError('Invalid review hash must fail')
    print('SMOKE-TEST PASS: 3 group-disjoint splits, positive/negative tile exports, SHA validation, no unreviewed negatives.')
    print('Synthetic files only. NO user original dataset, reports, CNN or RTL modified.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--smoke-test',action='store_true')
    mode.add_argument('--dry-run',action='store_true')
    mode.add_argument('--build',action='store_true')
    args=parser.parse_args()
    s29=script_module(SCRIPTS/'29_roboflow_v10_preflight.py','uav31script29')
    if args.smoke_test:return synthetic_smoke(s29)
    plan=validate_and_plan(ZIP_PATH,REPORT29,REPORT30,s29)
    info=summary(plan,s29)
    print('SCRIPT31 ROBOFLOW V10 - PROVISIONAL 96x96 BUILDER')
    print('Human review decisions:',plan['reviewed_images'],'/',plan['all_queue_images'],
          '| confirmed negative images:',plan['neg_sources'],
          '| unlabeled UAV images excluded:',plan['has_uav'])
    print('Positive candidate source images:',plan['positive_source_images'])
    print('TILES:',info['counts'],'TOTAL:',info['written_tiles'])
    print('Safety: SHA+YOLO+source-group checks PASS; no raw empty labels used automatically; split provisional')
    if args.dry_run:
        print('DRY-RUN PASS. NO files written. Next: --build')
    else:
        dst=build(plan,ZIP_PATH,OUT,s29)
        print('BUILD PASS:',dst)
        print('VIEW: preview_train_positive.jpg, preview_train_negative.jpg, preview_val_positive.jpg, preview_val_negative.jpg')
        print('Do NOT train directly with Script26 yet; a separate trainer preflight for Roboflow provenance is required.')


if __name__=='__main__':
    try:main()
    except (ValueError,RuntimeError,OSError,KeyError,IndexError,TypeError,AssertionError) as exc:
        raise SystemExit('ERROR: '+str(exc))
