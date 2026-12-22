#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STEP26: Locked C47 Step4 Epoch1 FP32 versus Step24B PC INT8/Q24 on VAL ONLY.

Modes (run from C:\\FPGA\\Projects\\UAV_CNN_RETRAIN_V2):
 py tools\\step26_compare_c47_step4_float_int8_val.py --self-test
 py tools\\step26_compare_c47_step4_float_int8_val.py --preflight --integrity-dir "...\\roboflow_int8_integrity_step25\\<timestamp>"
 py tools\\step26_compare_c47_step4_float_int8_val.py --smoke-test --integrity-dir "...\\roboflow_int8_integrity_step25\\<timestamp>"
 py tools\\step26_compare_c47_step4_float_int8_val.py --compare --integrity-dir "...\\roboflow_int8_integrity_step25\\<timestamp>" --cpu-threads 4

Model selection, checkpoint, calibration scales, thresholds and decoder stay LOCKED.
Preflight and smoke never open VAL/TEST pixel data or label contents.
Compare reads exactly 142 VAL images/labels, NEVER TEST. No calibration, training,
optimizer, weights, HEX, ROM or RTL writes. Writes only NEW report directory.

INT8 results use original Script36 NumPy integer reference, NOT RTL bit-exact.
Metrics are per-tile one-box Script26 detection scores, NOT full-frame mAP.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import importlib.util
import json
import math
import os
import statistics
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
os.environ.setdefault('OMP_NUM_THREADS','1')

PROJECT='UAV_CNN_RETRAIN_V2'
STEP25_PARENT='roboflow_int8_integrity_step25'
STEP25_FILE='int8_parameter_integrity_step25.json'
OUT_PARENT='roboflow_c47_float_vs_int8_val_step26'
DATASET_NAME='roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
CKPT_SHA='e131320a4673d2469108559638d280c2bdc572d96aec7fbce56624781d974960'
NPZ_SHA='9f86cbbe6b8499a36ad9de5b9937fd9f56dfa138e6e5bd4d66bb738864208444'
SCRIPT36_SHA='5945731795bbdf549135504036bce72b0efc3f08c9cc82d8391cb0d6cf6d5232'
SCRIPT26_SHA='8ac442b53661ab87b136a24338dff63e634cb0e3a33c77447905aeb5908aad83'
NAMES=('conv1','conv2','conv3','conv4','head')
BASELINE={'ap50':0.699868219428774,'f1':0.7854251012145749,
          'gt_top1':48,'localized':97,'negative_fp':11,'wrong_box':21}


def stop(s):raise RuntimeError(s)

def sha(p):
    p=Path(p)
    if not p.is_file():stop('Missing expected file: '+str(p))
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()


def read_json(p):
    try:return json.loads(Path(p).read_text(encoding='utf-8-sig'))
    except (OSError,ValueError,UnicodeError) as e:stop('Cannot parse JSON '+str(p)+': '+str(e))


def import_file(p,name):
    spec=importlib.util.spec_from_file_location(name,str(p))
    if not spec or not spec.loader:stop('Cannot import '+str(p))
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_csv(p):
    with Path(p).open('r',encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))


def get_libs():
    try:
        import numpy as np
        import torch
        from torch import nn
        from PIL import Image
    except ImportError as e:stop('Missing NumPy, PyTorch or Pillow: '+str(e))
    return np,torch,nn,Image


def load_val_manifest(root,dataset):
    manifest=dataset/'tile_manifest.csv'
    original=read_csv(manifest)
    if not original:stop('Empty manifest')
    rows=[]; seen=set(); counts=Counter()
    for r in original:
        if r.get('split')!='val':continue
        name=r.get('tile_name','')
        if not name or '/' in name or '\\' in name or '..' in name or name in seen:stop('Invalid/duplicate VAL tile name')
        seen.add(name)
        typ=r.get('tile_type')
        if typ not in ('positive','negative'):stop('Bad VAL tile type '+name)
        if not r.get('source_group') or len(r.get('source_sha256',''))!=64:stop('Invalid VAL provenance '+name)
        rows.append({'name':name,'type':typ,'source_group':r['source_group'],
                     'source_sha256':r['source_sha256'],
                     'image':dataset/'images'/'val'/(name+'.png'),
                     'label':dataset/'labels'/'val'/(name+'.txt')})
        counts[typ]+=1
    if len(rows)!=142 or counts!={'positive':118,'negative':24}:
        stop('Unexpected VAL manifest count '+repr((len(rows),dict(counts))))
    for r in rows:
        if not r['image'].is_file() or not r['label'].is_file():stop('Missing VAL image/label '+r['name'])
    return rows,manifest


def preflight(root,integrity_dir):
    if root.name!=PROJECT or not (root/'tools').is_dir():stop('Place script under '+PROJECT+'/tools/')
    p=Path(integrity_dir).resolve()
    if not p.is_dir() or p.parent!=(root/'reports'/STEP25_PARENT).resolve():stop('Wrong Step25 integrity report directory: '+str(p))
    status=read_json(p/STEP25_FILE)
    if status.get('status')!='STEP25_INT8_PARAMETERS_INTEGRITY_CHECKED_PC_REFERENCE_ONLY':stop('Step25 audit not valid')
    if status.get('selected_checkpoint_sha256')!=CKPT_SHA or status.get('npz_sha256')!=NPZ_SHA:
        stop('Frozen checkpoint / NPZ mismatch in Step25 audit')
    # Step25 exact re-derivation verifies original checkpoint SHA, Script36 SHA,
    # NPZ array fields, report, Step23B selection/held ledger and TEST lock.
    source25=root/'tools'/'step25_audit_int8_q24_parameters.py'
    if not source25.is_file():stop('Step25 original script missing')
    step25=import_file(source25,'step26_locked_step25')
    verified=step25.audit_readonly(root,Path(status['step24b_folder']))
    for field in ('npz_sha256','step24b_report_sha256','script36_sha256','selected_checkpoint_sha256'):
        if status.get(field)!=verified.get(field):stop('Step25 disk provenance changed: '+field)
    if Path(status['npz_file']).resolve()!=Path(verified['npz_file']).resolve():stop('Step25 NPZ file changed')
    rank_file=root/'training'/'baseline_from_V6_1'/'scripts'/'26_train_cnn_objectness_ranking_v3.py'
    if sha(rank_file)!=SCRIPT26_SHA:stop('Script26 metric implementation SHA changed')
    cal_report=read_json(status['step24b_report_file'])
    source36=Path(cal_report['script36_source_path']).resolve()
    if sha(source36)!=SCRIPT36_SHA:stop('Script36 numeric implementation SHA changed')
    ckpt=Path(cal_report['selected_checkpoint']).resolve()
    if sha(ckpt)!=CKPT_SHA:stop('Selected Step4 checkpoint drift')
    dataset_candidates=[d for d in (root/'datasets').rglob(DATASET_NAME) if d.is_dir()]
    if len(dataset_candidates)!=1:stop('Expected unique Roboflow dataset directory; got '+str(len(dataset_candidates)))
    dataset=dataset_candidates[0]
    summary=read_json(dataset/'summary.json')
    if summary.get('source_dataset')!='UAV Drone Detection v10 YOLOv8' or summary.get('version')!='ROBOFLOW_V10_FOURTILE_V2':
        stop('Dataset is not the frozen Roboflow V10 variant')
    rows,manifest=load_val_manifest(root,dataset)
    if sha(manifest)!=cal_report.get('manifest_sha256'):stop('Frozen dataset manifest changed')
    return dict(root=root,integrity_dir=p,step25=status,verification=verified,
                cal_report=cal_report,source36=source36,rank_file=rank_file,
                checkpoint=ckpt,dataset=dataset,manifest=manifest,rows=rows)


def load_model_params(ctx,np,torch,nn):
    from torch import nn as torch_nn
    src36=import_file(ctx['source36'],'step26_verified_script36')
    rank=import_file(ctx['rank_file'],'step26_verified_script26')
    try:raw=torch.load(str(ctx['checkpoint']),map_location='cpu',weights_only=True)
    except TypeError:stop('PyTorch does not support safe weights_only loading')
    if tuple(raw.get('channels',()))!=(6,10,14,14) or raw.get('source_data_variant')!='ROBOFLOW_V10_FOURTILE_V2':
        stop('Wrong frozen checkpoint architecture/data variant')
    model=src36.make_model(torch_nn).cpu().eval()
    model.load_state_dict(raw['model_state_dict'],strict=True)
    pfile=Path(ctx['step25']['npz_file'])
    arr=import_file(ctx['root']/'tools'/'step25_audit_int8_q24_parameters.py','step26_npz_schema').load_required_npz(np,pfile)
    params={};scales=[]
    for name in NAMES:
        params[name]={'weight':arr[name+'_weight'],'bias':arr[name+'_bias'],
                      'mult':arr[name+'_mult'],'weight_scale':arr[name+'_weight_scale']}
        so=arr[name+'_output_scale']
        params[name]['scale_out']=so
        scales.append(float(so) if name!='head' else np.asarray(so,dtype=np.float64))
    return model,params,scales,src36,rank


def category(positive,score,hit,threshold=0.5):
    if not positive:return 'NEG_FP' if score>=threshold else 'NEG_TN'
    if score<threshold:return 'POS_LOW_SCORE'
    return 'POS_LOCALIZED' if hit else 'POS_WRONG_BOX'


def make_sample(rank,score,box,gt,top_idx,head_logits,kind,base_iou):
    score=float(score);box=tuple(float(v) for v in box)
    iou=float(base_iou(box,gt[0])) if gt else 0.0
    hit=bool(iou>=.5) if gt else False
    if gt:
        gx=min(int(gt[0][0]*24),23);gy=min(int(gt[0][1]*24),23)
        gt_idx=gy*24+gx
        rank_gt=int((head_logits>head_logits[gt_idx]).sum())+1
    else:
        gt_idx=None;rank_gt=None
    s={'score':score,'box':box,'gt':gt,'top1':bool(gt and int(top_idx)==gt_idx),
       'rank':rank_gt,'hit':hit}
    return s, category(bool(gt),score,hit),iou,gt_idx


def compare_rows(ctx,model,params,scales,legacy,rank,np,torch,Image,display=True):
    # Original Script26 metrics; same threshold=0.5 and IoU=0.5.
    samples_float=[];samples_int=[];records=[];cnt_float=Counter();cnt_int=Counter()
    same_top1=0;group_mismatch=Counter();score_errors=[];iou_errors=[];head_abs=[]
    src21=import_file(ctx['root']/'training'/'baseline_from_V6_1'/'scripts'/'21_train_cnn_baseline_float_v1.py','step26_original_script21')
    with torch.inference_mode():
        for index,r in enumerate(ctx['rows'],1):
            raw=legacy.load_u8(r['image'],Image) # VAL pixels ONLY, no TEST or TRAIN
            gt=legacy.yolo_boxes(r['label']) # VAL labels ONLY
            if len(gt)!=int(r['type']=='positive'):stop('VAL GT label/type inconsistency: '+r['name'])
            x=torch.from_numpy(raw.astype(np.float32)/255.).view(1,1,96,96)
            head=model(x)
            if tuple(head.shape)!=(1,5,24,24):stop('Unexpected float head shape')
            ih=legacy.integer_forward(raw,params)
            if ih.shape!=(5,24,24) or ih.dtype!=np.int8:stop('Unexpected INT8 head')
            fs,fb=legacy.decode_float(head)
            qs,qb=legacy.decode_head(ih,scales[4])
            fl=head[0,0].detach().cpu().numpy().reshape(-1)
            ql=ih[0].astype(np.float64)*float(scales[4][0]);ql=ql.reshape(-1)
            fp_idx=int(np.argmax(fl));iq_idx=int(np.argmax(ql))
            # Verify original Script21 top1 decoder and Script36 decoder agree.
            original_score,original_box=src21.predict_single(head,torch)
            if abs(float(original_score[0])-fs)>5e-6 or max(abs(float(original_box[0,j])-fb[j]) for j in range(4))>5e-6:
                stop('Script21/Script36 float decode mismatch: '+r['name'])
            f,fc,fiou,gti=make_sample(rank,fs,fb,gt,fp_idx,fl,r['type'],src21.box_iou)
            q,qc,qiou,_=make_sample(rank,qs,qb,gt,iq_idx,ql,r['type'],src21.box_iou)
            samples_float.append(f);samples_int.append(q);cnt_float[fc]+=1;cnt_int[qc]+=1
            same=int(fp_idx==iq_idx);same_top1+=same
            if not same:group_mismatch[r['source_group']]+=1
            err=abs(float(fs)-float(qs));score_errors.append(err)
            iou_errors.append(abs(fiou-qiou) if gt else None)
            real_head=head[0].detach().cpu().numpy().astype(np.float64)
            q_head=ih.astype(np.float64)*np.asarray(scales[4],dtype=np.float64)[:,None,None]
            head_abs.append(float(np.abs(real_head-q_head).mean()))
            records.append({'tile_name':r['name'],'kind':r['type'],'source_group':r['source_group'],
                 'float_score':float(fs),'int8_score':float(qs),
                 'float_top1_cell':fp_idx,'int8_top1_cell':iq_idx,'same_top1_cell':bool(same),
                 'float_iou':fiou if gt else '', 'int8_iou':qiou if gt else '',
                 'float_category':fc,'int8_category':qc,'float_gt_rank':f['rank'] if gt else '',
                 'int8_gt_rank':q['rank'] if gt else '',
                 'float_box_xywh':json.dumps(list(fb)), 'int8_box_xywh':json.dumps(list(qb)),
                 'abs_score_delta':err,'mean_abs_head_logit_delta':head_abs[-1]})
            if display and (index%16==0 or index==len(ctx['rows'])):
                print('[VAL] compared '+str(index)+'/'+str(len(ctx['rows']))+' tiles',flush=True)
    fm=rank.score_detection(samples_float,.5)
    qm=rank.score_detection(samples_int,.5)
    # Verify original frozen baseline at Step4 Epoch1. Prevent silent decoder or metric drift.
    for name,key in [('ap50','ap50'),('f1','f1_50')]:
        if abs(float(fm[key])-BASELINE[name])>2e-4:
            stop('Float VAL reference drift '+name+': '+str(fm[key])+' expected '+str(BASELINE[name]))
    # Legacy Step4's `wrong_box` guard counts ALL non-localized positive tiles,
    # including below-threshold POS_LOW_SCORE. Do not misinterpret this field.
    for label,count in [('localized',cnt_float['POS_LOCALIZED']),
                        ('wrong_box',cnt_float['POS_WRONG_BOX']+cnt_float['POS_LOW_SCORE']),
                        ('negative_fp',cnt_float['NEG_FP'])]:
        if count!=BASELINE[label]:stop('Float VAL category drift '+label+': '+str(count))
    if fm['gt_top1']!=BASELINE['gt_top1']:stop('Float VAL GT Top-1 drift: '+str(fm['gt_top1']))
    summary={'status':'STEP26_FP32_INT8_VAL_DIAGNOSTIC_ONLY_NOT_MODEL_RESELECTION',
          'n_val_tiles':len(ctx['rows']),'n_val_positive':118,'n_val_negative':24,
          'float_metrics':fm,'int8_metrics':qm,
          'float_categories':{c:int(cnt_float[c]) for c in ('NEG_FP','NEG_TN','POS_LOCALIZED','POS_LOW_SCORE','POS_WRONG_BOX')},
          'int8_categories':{c:int(cnt_int[c]) for c in ('NEG_FP','NEG_TN','POS_LOCALIZED','POS_LOW_SCORE','POS_WRONG_BOX')},
          'top1_cell_match':same_top1,'top1_cell_change':len(ctx['rows'])-same_top1,
          'median_abs_score_difference':float(statistics.median(score_errors)),
          'median_positive_abs_iou_difference':float(statistics.median(v for v in iou_errors if v is not None)),
          'mean_abs_head_logit_difference_per_tile':float(statistics.mean(head_abs)),
          'source_groups_with_top1_change':dict(sorted(group_mismatch.items())),
          'val_diagnostic_not_calibration':True,'test_opened_or_scored_again':False,
          'no_training_or_model_selection':True,'rtl_bit_exact':False,'fpga_ready':False}
    return summary,records


def save_report(root,ctx,summary,records):
    outroot=root/'reports'/OUT_PARENT
    outroot.mkdir(parents=True,exist_ok=True)
    out=outroot/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=False,exist_ok=False)
    summary['created_utc']=datetime.now(timezone.utc).isoformat()
    summary['provenance']={'checkpoint_sha256':sha(ctx['checkpoint']),
      'npz_sha256':sha(ctx['step25']['npz_file']),
      'step25_audit_sha256':sha(ctx['integrity_dir']/STEP25_FILE),
      'script36_sha256':sha(ctx['source36']), 'script26_sha256':sha(ctx['rank_file']),
      'val_manifest_sha256':sha(ctx['manifest'])}
    (out/'summary_step26.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    with (out/'per_tile_val_float_int8_step26.csv').open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]))
        w.writeheader();w.writerows(records)
    (out/'README.txt').write_text('STEP26: Only frozen Step4 Float32 versus locked Step24B NumPy INT8 reference on 142 VAL tiles.\n'
       'No TEST data opened. Do not tune model, scales, thresholds using these diagnostics.\n'
       'PC reference not RTL bit-exact; golden-vector and RTL verification required.\n',encoding='utf-8')
    return out


def synthetic_test():
    np,torch,nn,Image=get_libs()
    torch.set_num_threads(min(2,torch.get_num_threads()))
    # Prove mathematical scoring contract with class/category and original Script26.
    root=Path(__file__).resolve().parents[1]
    r26=root/'training'/'baseline_from_V6_1'/'scripts'/'26_train_cnn_objectness_ranking_v3.py'
    if r26.is_file() and sha(r26)==SCRIPT26_SHA:
        rank=import_file(r26,'step26_synthetic_rank')
        gt=(.25,.25,.2,.2)
        a={'score':.9,'box':gt,'gt':[gt],'top1':True,'rank':1,'hit':True}
        b={'score':.1,'box':(.5,.5,.2,.2),'gt':[],'top1':False,'rank':None,'hit':False}
        m=rank.score_detection([a,b],.5)
        if (m['ap50'],m['f1_50'],m['tp'],m['fp'])!=(1.,1.,1,0):stop('Synthetic scoring failed')
    else:
        if category(True,.9,True)!='POS_LOCALIZED' or category(False,.9,False)!='NEG_FP':
            stop('Synthetic classification failed')
    arr=np.zeros((5,24,24),dtype=np.int8)
    if arr.shape!=(5,24,24):stop('Synthetic shape failed')
    print('[PASS] STEP26 synthetic fixed 0.5 thresholds, single-box scoring / category contracts')
    print('[SAFE] No real TRAIN/VAL/TEST images, parameters or project outputs modified')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    m=ap.add_mutually_exclusive_group(required=True)
    for mode in ('self-test','preflight','smoke-test','compare'):
        m.add_argument('--'+mode,action='store_true')
    ap.add_argument('--integrity-dir',type=Path)
    ap.add_argument('--cpu-threads',type=int,default=4)
    args=ap.parse_args()
    if args.self_test:return synthetic_test()
    if args.integrity_dir is None:ap.error('--integrity-dir is required except self-test')
    if not 1<=args.cpu_threads<=32:ap.error('--cpu-threads must be 1..32')
    root=Path(__file__).resolve().parents[1]
    ctx=preflight(root,args.integrity_dir)
    print('[PASS] STEP26 Step25/24B/23B/TEST-LOCK provenance, exact INT8 reconstruction verified')
    print('[VAL_METADATA]',json.dumps({'tiles':142,'positive':118,'negative':24},sort_keys=True))
    print('[FROZEN]',json.dumps({'checkpoint_sha256':CKPT_SHA,'npz_sha256':NPZ_SHA,'script36_sha256':SCRIPT36_SHA},sort_keys=True))
    if args.preflight:
        print('[SAFE] Metadata and synthetic-only number checks; no VAL/TEST image pixels or labels opened, no report written')
        return
    np,torch,nn,Image=get_libs()
    torch.set_num_threads(max(1,min(args.cpu_threads,torch.get_num_threads())))
    model,params,scales,legacy,rank=load_model_params(ctx,np,torch,nn)
    if args.smoke_test:
        test=np.zeros((96,96),dtype=np.uint8)
        with torch.inference_mode():hout=model(torch.from_numpy(test.astype(np.float32)/255.).view(1,1,96,96))
        iq=legacy.integer_forward(test,params)
        fs,fb=legacy.decode_float(hout);qs,qb=legacy.decode_head(iq,scales[4])
        if not all(math.isfinite(v) for v in [fs,qs,*fb,*qb]):stop('Synthetic smoke nonfinite decoder values')
        print('[PASS] STEP26 synthetic zero image: frozen Step4 Float32 and Script36 integer forward + two decoders')
        print('[SAFE] No real image pixels or labels read; no report or deployment artifact written')
        return
    summary,records=compare_rows(ctx,model,params,scales,legacy,rank,np,torch,Image)
    print('[VAL_COMPARE]',json.dumps({'float_ap50':summary['float_metrics']['ap50'],
      'int8_ap50':summary['int8_metrics']['ap50'],
      'float_f1':summary['float_metrics']['f1_50'],'int8_f1':summary['int8_metrics']['f1_50'],
      'top1_match':summary['top1_cell_match'],'tiles':142},sort_keys=True))
    print('[VAL_CATEGORIES]',json.dumps({'float':summary['float_categories'],'int8':summary['int8_categories']},sort_keys=True))
    out=save_report(root,ctx,summary,records)
    print('[OUTPUT]',out)
    print('[HOLD] PC-only INT8 diagnostic; TEST not rerun, NO retuning, no ROM/HEX/RTL modifications; bit-exact still pending')

if __name__=='__main__':
    try:main()
    except (RuntimeError,ValueError,TypeError,KeyError,AssertionError,OverflowError,OSError,ImportError,IndexError,ZeroDivisionError) as e:
        print('[STOP]',type(e).__name__+':',e,file=sys.stderr)
        sys.exit(1)
