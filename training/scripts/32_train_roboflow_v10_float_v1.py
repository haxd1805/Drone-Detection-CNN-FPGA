#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""Script 32: train the unchanged tiny UAV CNN on Roboflow V10 V2 96x96 tiles.

Reuses precisely the topology/decode from Script21 and V3 grid-rank loss/metrics
from Script26. Only the dataset provenance/preflight changes; all files in the
old Kaggle dataset, original Roboflow ZIP, RTL and cameras remain untouched.

Examples:
  py training\scripts\32_train_roboflow_v10_float_v1.py --smoke-test
  py training\scripts\32_train_roboflow_v10_float_v1.py --preflight
  py training\scripts\32_train_roboflow_v10_float_v1.py --train --epochs 20 --batch-size 16

This is FLOAT32 development only; no FPGA bit-exact claim and NO TEST inference.
"""
from __future__ import annotations
import argparse
import collections
import csv
import datetime as dt
import importlib.util
import json
import math
import re
import random
import tempfile
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
SCRIPTS=ROOT/'training'/'scripts'
DATASET=ROOT/'datasets'/'processed'/'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
RUNS=ROOT/'training'/'runs'
STATUS='PROVISIONAL_ROBOFLOW_V10_V2_NOT_FINAL_TEST_APPROVAL'
VERSION='ROBOFLOW_V10_FOURTILE_V2'
ORIGINS=[{'x':0,'y':0},{'x':64,'y':0},{'x':0,'y':24},{'x':64,'y':24}]
POSITIVE_PROVENANCE=('POSITIVE_ROBOFLOW_CANDIDATE','ROBOFLOW_RAW_YOLO_PROPOSED')
NEGATIVE_PROVENANCE=('NEGATIVE_CONFIRMED','HUMAN_SCRIPT30_NEGATIVE')
REQUIRED_COLUMNS={'split','tile_name','source_image_path','source_sha256','source_group',
                  'review_decision','label_count','tile_type','label_provenance'}


def import_script(path, name):
    if not path.is_file():raise ValueError('Missing prerequisite: '+str(path))
    spec=importlib.util.spec_from_file_location(name,path)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def load_dependencies():
    base=import_script(SCRIPTS/'21_train_cnn_baseline_float_v1.py','uav32_script21')
    v3=import_script(SCRIPTS/'26_train_cnn_objectness_ranking_v3.py','uav32_script26')
    torch,nn,Image=base.require_libraries()
    return base,v3,torch,nn,Image


def read_csv(p):
    with p.open('r',encoding='utf-8-sig',newline='') as f:
        reader=csv.DictReader(f)
        if not reader.fieldnames or not REQUIRED_COLUMNS.issubset(set(reader.fieldnames)):
            raise ValueError('Manifest missing required columns: '+str(p))
        return list(reader)


def preflight(root,Image,base,verbose=True):
    """Read-only structural audit; TEST metadata/files inspected, never inferred on."""
    root=Path(root)
    if not root.is_dir():raise ValueError('Missing Roboflow V2 dataset. Run Script31 --build: '+str(root))
    summary_path=root/'summary.json';manifest_path=root/'tile_manifest.csv'
    if not summary_path.is_file() or not manifest_path.is_file():
        raise ValueError('Missing summary.json / tile_manifest.csv')
    meta=json.loads(summary_path.read_text(encoding='utf-8-sig'))
    if meta.get('status')!=STATUS or meta.get('version')!=VERSION:
        raise ValueError('Unexpected summary status/version. Refusing Kaggle/other dataset.')
    if meta.get('crop_origins')!=ORIGINS or 'BILINEAR resize 160x120' not in meta.get('preprocessing',''):
        raise ValueError('Unexpected preprocessing geometry or interpolation')
    if meta.get('source_dataset')!='UAV Drone Detection v10 YOLOv8':
        raise ValueError('Unexpected dataset source provenance')
    if meta.get('negative_source_images_human_confirmed',0)<1:
        raise ValueError('No manually confirmed negative source images')
    if meta.get('reviewed_has_uav_needs_label_excluded',0)<0:
        raise ValueError('Invalid review metadata')
    rows=read_csv(manifest_path)
    if not rows or len(rows)!=meta.get('written_tiles'):
        raise ValueError('Manifest count differs from summary.json')
    if 'counts' not in meta:raise ValueError('Missing dataset split counts')
    counts=collections.Counter();groups=collections.defaultdict(set);sources=collections.defaultdict(set)
    source_paths=collections.defaultdict(set);groups_by_split=collections.defaultdict(set)
    seen=set();items=[];multi=0;collisions=0
    for i,row in enumerate(rows,1):
        split=row['split'];kind=row['tile_type'];name=row['tile_name'];group=row['source_group'];sha=row['source_sha256']
        if split not in ('train','val','test') or kind not in ('positive','negative'):
            raise ValueError(f'Bad split/tile_type at row {i}')
        if not name or name in ('.','..') or '/' in name or '\\' in name or '..' in name:
            raise ValueError(f'Unsafe tile name at row {i}: {name}')
        if not group or not row['source_image_path']:
            raise ValueError(f'Missing group/source at row {i}')
        if not re.fullmatch(r'[0-9a-f]{64}',sha):raise ValueError(f'Bad source SHA256: {name}')
        if (split,name) in seen:raise ValueError(f'Duplicate tile name: {split}/{name}')
        seen.add((split,name))
        got=(row['review_decision'],row['label_provenance'])
        expected=POSITIVE_PROVENANCE if kind=='positive' else NEGATIVE_PROVENANCE
        if got!=expected:
            raise ValueError(f'Unapproved/misrepresented label provenance: {split}/{name}: {got}')
        image_path=root/'images'/split/(name+'.png')
        label_path=root/'labels'/split/(name+'.txt')
        if not image_path.is_file() or not label_path.is_file():
            raise ValueError(f'Missing image or label file for: {split}/{name}')
        with Image.open(image_path) as im:
            if im.mode!='L' or im.size!=(96,96):
                raise ValueError(f'Not grayscale 96x96: {image_path} ({im.mode} {im.size})')
            im.verify()
        boxes=base.boxes_from_label(label_path)
        if (kind=='positive' and not boxes) or (kind=='negative' and boxes):
            raise ValueError(f'Positive/negative label content mismatch: {split}/{name}')
        if int(row['label_count'])!=len(boxes):raise ValueError(f'label_count mismatch for {name}')
        if len(boxes)>1:multi+=1
        cells=collections.Counter((min(23,int(y*24)),min(23,int(x*24))) for x,y,w,h in boxes)
        collisions+=sum(v-1 for v in cells.values())
        counts[(split,kind)]+=1;groups[group].add(split);sources[sha].add(split)
        source_paths[row['source_image_path']].add(split)
        groups_by_split[split].add(group)
        items.append(dict(split=split,kind=kind,name=name,image=image_path,label=label_path,
                          boxes=boxes,source_sha256=sha,source_group=group,
                          source_image_path=row['source_image_path']))
    leaking_groups=[g for g,s in groups.items() if len(s)>1]
    leaking_sha=[h for h,s in sources.items() if len(s)>1]
    leaking_paths=[p for p,s in source_paths.items() if len(s)>1]
    if leaking_groups or leaking_sha or leaking_paths:
        raise ValueError('CROSS-SPLIT LEAKAGE: groups=%d sha=%d paths=%d'%
                         (len(leaking_groups),len(leaking_sha),len(leaking_paths)))
    for spl in ('train','val','test'):
        for kind in ('positive','negative'):
            expected=int(meta['counts'][spl][kind])
            if expected!=counts[(spl,kind)] or expected<=0:
                raise ValueError(f'Wrong split count: {spl}/{kind}: {counts[(spl,kind)]} != {expected}')
    if verbose:
        print('SCRIPT32 - ROBOFLOW V10 V2 DATASET PREFLIGHT: PASS')
        print('Source: '+str(root))
        for spl in ('train','val','test'):
            print(f'{spl}: positive={counts[(spl,"positive")]} negative={counts[(spl,"negative")]} '
                  f'source_groups={len(groups_by_split[spl])}')
        print(f'TOTAL={len(items)} tiles; multi-object={multi}; same-cell collisions={collisions}')
        print('Provenance: raw Roboflow positive candidates + Script30 confirmed negatives; no unverified empty labels.')
        print('WARNING: provisional source groups and spot-checked positive annotations; TEST NOT FOR MODEL SELECTION.')
        print('TEST metadata/files verified, but TEST images will not be passed to the model.')
    report=dict(dataset_summary=meta,tiles=len(items),
                counts={f'{s}_{k}':counts[(s,k)] for s in ('train','val','test') for k in ('positive','negative')},
                groups_by_split={s:sorted(groups_by_split[s]) for s in ('train','val','test')},
                multi_object_tiles=multi,same_cell_collisions=collisions,
                test_scored=False,label_provenance='ROBOFLOW_CANDIDATE_PLUS_HUMAN_NEGATIVES')
    return items,report


def train(args,base,v3,torch,nn,Image,run_root=RUNS):
    random.seed(args.seed);torch.manual_seed(args.seed)
    rows,report=preflight(args.dataset,Image,base,True)
    train_items=[r for r in rows if r['split']=='train']
    val_items=[r for r in rows if r['split']=='val']
    # Keep TEST out of train and validation DataLoaders, including checkpoint choice.
    if len(train_items)<2 or len(val_items)<2:raise ValueError('Too few train/val samples')
    device=('cuda' if torch.cuda.is_available() else 'cpu') if args.device=='auto' else args.device
    if device=='cuda' and not torch.cuda.is_available():raise ValueError('CUDA is unavailable')
    if device=='cpu':torch.set_num_threads(min(args.cpu_threads,max(1,torch.get_num_threads())))
    dataset=base.make_dataset(train_items,Image,torch)
    loader=torch.utils.data.DataLoader(dataset,batch_size=args.batch_size,shuffle=True,num_workers=0)
    model=base.make_model(nn).to(device)
    optimizer=torch.optim.Adam(model.parameters(),lr=args.lr,weight_decay=1e-5)
    run_name=args.run_name or 'roboflow_v10_float_v1_gridrank_'+dt.datetime.now().strftime('%Y%m%d_%H%M%S')
    out=run_root/run_name
    if out.exists():raise ValueError('Refusing to overwrite existing run: '+str(out))
    out.mkdir(parents=True)
    config=dict(dataset=str(args.dataset),variant='ROBOFLOW_V10_V2_FLOAT_BASELINE',
                architecture='Script21 6/12/18/18 + head 5x24x24',
                model_script='21_train_cnn_baseline_float_v1.py',
                loss_script='26_train_cnn_objectness_ranking_v3.py',
                loss='V3 grid-rank unchanged',
                epochs=args.epochs,batch_size=args.batch_size,lr=args.lr,threshold=args.threshold,
                seed=args.seed,device=device,cpu_threads=args.cpu_threads,
                selection='BEST VAL ranking CE and BEST VAL per-tile AP50; no TEST inference',
                inference='one argmax bbox per 96x96 tile; full-frame metrics NOT evaluated',
                warnings=['Float32 development only; NOT FPGA INT8/RTL bit-exact',
                          'Roboflow group split provisional; no final mAP claims',
                          'Roboflow positive boxes spot-checked, not human-relabelled',
                          'Watermarks and repeated video frames may affect generalization'])
    (out/'config.json').write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    (out/'preflight.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    history=[];best_rank=math.inf;best_ap=-1.;best_rank_ep=None;best_ap_ep=None
    print(f'SCRIPT32 ROBOfLOW FLOAT BASELINE; epochs={args.epochs} batch={args.batch_size} '
          f'lr={args.lr} device={device}; Script21 model + Script26 V3 loss',flush=True)
    print('TRAIN for learning; VAL for checkpoint selection; TEST NEVER SCORED.',flush=True)
    def save_history():
        path=out/'history.csv'
        with path.open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=list(history[0]));writer.writeheader();writer.writerows(history)
    for ep in range(1,args.epochs+1):
        model.train();s=0.;count=0
        for x,t,_ in loader:
            x=x.to(device);t=t.to(device)
            optimizer.zero_grad(set_to_none=True)
            pred=model(x)
            loss,_=v3.loss_rank_v3(pred,t,torch)
            if not bool(torch.isfinite(loss)):raise RuntimeError(f'Nonfinite loss at epoch {ep}')
            loss.backward();torch.nn.utils.clip_grad_norm_(model.parameters(),5.)
            optimizer.step()
            s+=float(loss.detach())*len(x);count+=len(x)
        tr=v3.evaluate(model,train_items,device,torch,Image,base,args.threshold)
        va=v3.evaluate(model,val_items,device,torch,Image,base,args.threshold)
        row=dict(epoch=ep,train_optimization_loss=s/count,
                 **{'train_'+k:v for k,v in tr.items()},**{'val_'+k:v for k,v in va.items()})
        history.append(row);save_history()
        print(f"ep {ep:03d}/{args.epochs:03d} train_loss={s/count:.3f} "
              f"TRAIN_top1={tr['gt_top1']}/{tr['positive_tiles']} "
              f"VAL_top1={va['gt_top1']}/{va['positive_tiles']} "
              f"VAL_rank_med={va['median_gt_rank']} "
              f"VAL_AP50={va['ap50']:.4f} VAL_F1={va['f1_50']:.4f}",flush=True)
        state=dict(model_state_dict=model.state_dict(),epoch=ep,seed=args.seed,
                   architecture='TinyUAVFloatV1_6_12_18_18_5',
                   input='grayscale 1x96x96 L/255',output='5x24x24 obj_tx_ty_tw_th',
                   head_decode='single argmax objectness, sigmoid offsets and absolute wh',
                   loss_variant='Script26 V3 spatial grid ranking',
                   data_variant=VERSION,warning='FLOAT32 PROVISIONAL, DO NOT LOAD DIRECTLY TO FPGA')
        if va['rank_ce']<best_rank-1e-10:
            best_rank=va['rank_ce'];best_rank_ep=ep
            torch.save(state,out/'model_best_val_rank.pth')
        if va['ap50']>best_ap+1e-10:
            best_ap=va['ap50'];best_ap_ep=ep
            torch.save(state,out/'model_best_val_ap50.pth')
    result=dict(status='FLOAT_ROBOFLOW_V10_BASELINE_PROVISIONAL_NO_DEPLOYMENT',run=str(out),
                train_tiles=len(train_items),val_tiles=len(val_items),test_scored=False,
                best_val_rank_ce=best_rank,best_val_rank_epoch=best_rank_ep,
                best_val_ap50=best_ap,best_val_ap_epoch=best_ap_ep,
                best_train_top1=max(r['train_gt_top1'] for r in history),
                best_val_top1=max(r['val_gt_top1'] for r in history),
                best_val_f1=max(r['val_f1_50'] for r in history),
                last=history[-1],limitations=config['warnings'])
    (out/'result_summary.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    print('TRAIN COMPLETE:',out,flush=True)
    print('BEST VAL RANK-CE epoch:',best_rank_ep,'BEST VAL AP50 epoch:',best_ap_ep,flush=True)
    print('SEND: history.csv + result_summary.json. NO FPGA DEPLOY. TEST NOT SCORED.',flush=True)
    return out,result


def smoke(base,v3,torch,nn,Image):
    import hashlib
    torch.manual_seed(2026)
    torch.set_num_threads(min(2,torch.get_num_threads()))
    model=base.make_model(nn)
    x=torch.rand(2,1,96,96)
    p=model(x)
    assert tuple(p.shape)==(2,5,24,24)
    target=torch.stack((base.encode_targets([(.42,.55,.19,.21)],torch),
                        base.encode_targets([],torch)))
    loss,_=v3.loss_rank_v3(p,target,torch)
    assert math.isfinite(float(loss.detach()))
    loss.backward()
    assert model.conv1.weight.grad is not None
    with tempfile.TemporaryDirectory(prefix='uav32_smoke_') as tmp:
        root=Path(tmp);csv_rows=[]
        for spl in ('train','val','test'):
            for kind in ('positive','negative'):
                name=f'{spl}_{kind}'
                imgroot=root/'images'/spl;labroot=root/'labels'/spl
                imgroot.mkdir(parents=True,exist_ok=True);labroot.mkdir(parents=True,exist_ok=True)
                Image.new('L',(96,96),160 if kind=='positive' else 55).save(imgroot/(name+'.png'))
                (labroot/(name+'.txt')).write_text(
                    '0 0.420000 0.550000 0.190000 0.210000\n' if kind=='positive' else '',encoding='utf8')
                label_state,label_prov=(POSITIVE_PROVENANCE if kind=='positive' else NEGATIVE_PROVENANCE)
                csv_rows.append(dict(split=spl,tile_name=name,
                    source_image_path=f'{spl}/images/source_{kind}.jpg',
                    source_sha256=hashlib.sha256((spl+kind).encode()).hexdigest(),
                    source_group=f'clip_{spl}',review_decision=label_state,
                    label_provenance=label_prov,label_count=int(kind=='positive'),tile_type=kind))
        with (root/'tile_manifest.csv').open('w',newline='',encoding='utf8') as f:
            writer=csv.DictWriter(f,fieldnames=list(csv_rows[0]));writer.writeheader();writer.writerows(csv_rows)
        m=dict(status=STATUS,version=VERSION,source_dataset='UAV Drone Detection v10 YOLOv8',
               written_tiles=6,negative_source_images_human_confirmed=3,
               reviewed_has_uav_needs_label_excluded=1,
               crop_origins=ORIGINS,preprocessing='Pillow grayscale L; BILINEAR resize 160x120; fixed crop 96x96',
               counts={spl:dict(positive=1,negative=1) for spl in ('train','val','test')})
        (root/'summary.json').write_text(json.dumps(m),encoding='utf8')
        rows,_=preflight(root,Image,base,verbose=False)
        assert len(rows)==6
        d=base.make_dataset([r for r in rows if r['split']=='train'],Image,torch)
        xx,yy,_=d[0];assert xx.shape==(1,96,96) and yy.shape==(5,24,24)
        opt=torch.optim.Adam(model.parameters(),lr=0.001)
        xs=torch.stack([d[i][0] for i in range(2)]);ys=torch.stack([d[i][1] for i in range(2)])
        opt.zero_grad();l,_=v3.loss_rank_v3(model(xs),ys,torch);l.backward();opt.step()
        vm=v3.evaluate(model,[r for r in rows if r['split']=='val'],'cpu',torch,Image,base)
        assert math.isfinite(vm['ap50']) and vm['positive_tiles']==1 and vm['negative_tiles']==1
        # Exercise the full train/save path using ONLY the temporary synthetic dataset.
        from types import SimpleNamespace
        a=SimpleNamespace(dataset=root,seed=2026,device='cpu',cpu_threads=2,batch_size=2,
                          epochs=2,lr=.001,threshold=.5,run_name='synthetic_2epoch')
        saved,report=train(a,base,v3,torch,nn,Image,run_root=root/'temp_runs')
        assert (saved/'model_best_val_rank.pth').is_file()
        assert (saved/'model_best_val_ap50.pth').is_file()
        assert (saved/'history.csv').is_file()
        assert (saved/'result_summary.json').is_file()
        assert report['test_scored'] is False and len(list(csv.DictReader(
            (saved/'history.csv').open(encoding='utf8'))))==2
        # The two typical data hazards must be rejected in preflight.
        csv_rows[0]['review_decision']='POSITIVE_RELABELED'  # disallowed Kaggle provenance
        with (root/'tile_manifest.csv').open('w',newline='',encoding='utf8') as f:
            writer=csv.DictWriter(f,fieldnames=list(csv_rows[0]));writer.writeheader();writer.writerows(csv_rows)
        try:preflight(root,Image,base,False)
        except ValueError as e:assert 'provenance' in str(e)
        else:raise AssertionError('Wrong provenance not rejected')
        csv_rows[0]['review_decision']=POSITIVE_PROVENANCE[0]
        csv_rows[0]['source_group']='clip_val' # cross-split group leakage
        with (root/'tile_manifest.csv').open('w',newline='',encoding='utf8') as f:
            writer=csv.DictWriter(f,fieldnames=list(csv_rows[0]));writer.writeheader();writer.writerows(csv_rows)
        try:preflight(root,Image,base,False)
        except ValueError as e:assert 'LEAKAGE' in str(e)
        else:raise AssertionError('Cross-split group leakage not rejected')
    print('SMOKE-TEST PASS: unchanged Script21 CNN, V3 loss/decode, Roboflow V2 provenance,')
    print('  3 split checks, GT labels, positive/negative gradients, validation eval,')
    print('  rejects wrong Kaggle provenance and cross-split group leakage.')
    print('No original project data/checkpoints/RTL files changed.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    modes=p.add_mutually_exclusive_group(required=True)
    modes.add_argument('--smoke-test',action='store_true')
    modes.add_argument('--preflight',action='store_true')
    modes.add_argument('--train',action='store_true')
    p.add_argument('--dataset',type=Path,default=DATASET)
    p.add_argument('--epochs',type=int,default=20)
    p.add_argument('--batch-size',type=int,default=16)
    p.add_argument('--lr',type=float,default=.001)
    p.add_argument('--threshold',type=float,default=.5)
    p.add_argument('--seed',type=int,default=2026)
    p.add_argument('--device',choices=['auto','cpu','cuda'],default='auto')
    p.add_argument('--cpu-threads',type=int,default=4)
    p.add_argument('--run-name',type=str,default='')
    args=p.parse_args()
    if args.epochs<1 or args.epochs>200 or args.batch_size<1 or args.cpu_threads<1 or not(0<args.lr<1) or not(0<args.threshold<1):
        p.error('Invalid numerical arguments')
    if args.run_name and (Path(args.run_name).name!=args.run_name or any(c in args.run_name for c in '\\/:')):
        p.error('Run name must be a safe simple folder name')
    base,v3,torch,nn,Image=load_dependencies()
    if args.smoke_test:smoke(base,v3,torch,nn,Image)
    elif args.preflight:preflight(args.dataset,Image,base)
    else:train(args,base,v3,torch,nn,Image)


if __name__=='__main__':
    try:main()
    except (ValueError,OSError,RuntimeError,KeyError,AssertionError,TypeError) as e:
        raise SystemExit('ERROR: '+str(e))
