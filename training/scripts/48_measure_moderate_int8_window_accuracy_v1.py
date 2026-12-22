#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Script48: Window-level binary Accuracy for frozen Moderate FP32 and INT8/Q24.

Uses the SAME full 142-tile Validation as Script37, same INT8 parameters and
confidence >= 0.5. Accuracy is PRESENCE classification (UAV vs no UAV), NOT
bbox IoU accuracy. Also independently reproduces Script37 detector metrics.

Never trains/recalibrates/opens Test/edits RTL/HEX/checkpoints or earlier reports.
"""
from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SCRIPT37 = Path(__file__).with_name('37_compare_moderate_int8_full_val_v1.py')
DATASET = ROOT/'datasets'/'processed'/'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
CALIB = ROOT/'training'/'reports'/'milestone_D_int8_calibration_36'
RUN = ROOT/'training'/'runs'/'milestone_C_finetune_moderate_20261019_230619'
REPORT37 = ROOT/'training'/'reports'/'milestone_D_int8_full_validation_37'/'full_val_float_vs_int8_D37.json'
CONTRACT38 = ROOT/'training'/'reports'/'milestone_D_candidate_ROM_38'/'candidate_rom_contract_C38.json'
OUT = ROOT/'training'/'reports'/'milestone_D_window_classification_accuracy_48'
THRESHOLD = 0.5


def load_script37():
    if not SCRIPT37.is_file():
        raise ValueError('Script37 missing alongside Script48: '+str(SCRIPT37))
    spec = importlib.util.spec_from_file_location('c48_script37_import', SCRIPT37)
    m=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def classification_metrics(rows, key, threshold=THRESHOLD):
    """Rows contain is_positive and score for key 'float'/'int8'."""
    tp=tn=fp=fn=0
    for row in rows:
        s = float(row[f'{key}_confidence'])
        if not math.isfinite(s) or not (0.0 <= s <= 1.0):
            raise ValueError(f'Non-finite/out-of-range confidence: {s}')
        expected=bool(row['gt_has_uav'])
        predicted=s >= threshold
        if expected and predicted:tp+=1
        elif expected and not predicted:fn+=1
        elif not expected and predicted:fp+=1
        else:tn+=1
    n=tp+tn+fp+fn
    if n != len(rows):raise AssertionError('Confusion total != number of rows')
    def safe_ratio(a,b):return a/b if b else None
    precision=safe_ratio(tp,tp+fp)
    recall=safe_ratio(tp,tp+fn)
    specificity=safe_ratio(tn,tn+fp)
    f1=safe_ratio(2*tp,2*tp+fp+fn)
    balanced=(recall+specificity)/2 if recall is not None and specificity is not None else None
    return dict(accuracy=safe_ratio(tp+tn,n),tp=tp,tn=tn,fp=fp,fn=fn,
                total=n,positive=tp+fn,negative=tn+fp,
                precision=precision,recall=recall,specificity=specificity,
                f1=f1,balanced_accuracy=balanced)


def smoke():
    # A wrong bounding box can be classified as UAV-present correctly:
    # binary Accuracy and detection F1 MUST be reported separately.
    rows=[
      dict(gt_has_uav=True,float_confidence=.7,int8_confidence=.7),
      dict(gt_has_uav=True,float_confidence=.5,int8_confidence=.5),
      dict(gt_has_uav=True,float_confidence=.1,int8_confidence=.1),
      dict(gt_has_uav=False,float_confidence=.9,int8_confidence=.9),
      dict(gt_has_uav=False,float_confidence=.2,int8_confidence=.2),
      dict(gt_has_uav=False,float_confidence=.3,int8_confidence=.3),
    ]
    r=classification_metrics(rows,'int8')
    assert (r['tp'],r['tn'],r['fp'],r['fn'],r['total'])==(2,2,1,1,6)
    assert math.isclose(r['accuracy'],4/6)
    assert math.isclose(r['specificity'],2/3)
    assert math.isclose(r['f1'],2/3)
    r2=classification_metrics(rows,'float')
    assert r2==r
    print('C48 SMOKE-TEST PASS: binary TP/TN/FP/FN, >=0.5 boundary, Accuracy/F1/Specificity/Balanced-Accuracy.')
    print('Synthetic only; not yet a measured Accuracy for the UAV dataset.')


def source_checks(a, s37, digest):
    if not a.d37.is_file():raise ValueError('Missing full Validation report from Script37: '+str(a.d37))
    r37=json.loads(a.d37.read_text(encoding='utf-8-sig'))
    if r37.get('status')!='FULL_VALIDATION_PC_INT8_REFERENCE_NOT_RTL_BIT_EXACT':
        raise ValueError('Script37 source status mismatch')
    if r37.get('checkpoint_sha256')!=digest or r37.get('test_inferred') is not False:
        raise ValueError('Frozen Script37 checkpoint/Test provenance mismatch')
    if r37.get('validation_tiles')!=142 or r37.get('validation_positive_tiles')!=118 or r37.get('validation_negative_tiles')!=24:
        raise ValueError('Frozen Script37 split counts mismatch')
    if r37.get('evaluation_confidence_threshold')!=THRESHOLD or r37.get('evaluation_iou_threshold')!=.5:
        raise ValueError('Frozen Script37 confidence/IoU threshold mismatch')
    if a.c38.is_file():
        c38=json.loads(a.c38.read_text(encoding='utf-8-sig'))
        if c38.get('checkpoint_sha256')!=digest:
            raise ValueError('ROM contract checkpoint does not match frozen Script37')
        h=s37.sha256(a.params)
        if c38.get('source_npz_sha256')!=h:
            raise ValueError('FROZEN INT8 NPZ checksum mismatch vs Script38 contract. STOP.')
        print('  C38 frozen NPZ checksum verified:',h)
    else:
        print('  NOTE: optional C38 ROM contract not found; Script37 NPZ validation still applied.')
    return r37


def check_detection_against_script37(name, current, ref):
    fields=('ap50','f1_50','precision50','recall50','tp','fp','fn','gt','count')
    for k in fields:
        c=current[k];v=ref[k]
        if not math.isclose(float(c),float(v),abs_tol=1e-9,rel_tol=1e-9):
            raise ValueError(f'FAIL: {name} detection {k} mismatch; now={c}, Script37={v}. '
                             'Stop: may be using wrong model/weights/dataset.')
    print(f'  {name} detection crosscheck: AP50={current["ap50"]:.6f} '
          f'F1={current["f1_50"]:.6f}; TP/FP/FN={current["tp"]}/{current["fp"]}/{current["fn"]} PASS')


def perform(a, s37, d, torch, Image, model, params, paths, digest, r37):
    rows=[];float_detection=[];int8_detection=[]
    with torch.no_grad():
        for i,p in enumerate(paths):
            raw=d.load_u8(p,Image)
            x=torch.from_numpy(raw.astype(np.float32)/255.).view(1,1,96,96)
            fl_head=model(x)
            fscore,fbox=d.decode_float(fl_head)
            ihead=d.integer_forward(raw,params)
            iscore,ibox=d.decode_head(ihead,params['head']['scale_out'])
            gt=d.yolo_boxes(a.dataset/'labels'/'val'/(p.stem+'.txt'))
            if len(gt)>1:raise ValueError('Dataset must have <= 1 GT per tile')
            yes=bool(gt)
            float_detection.append(dict(score=fscore,box=fbox,gt=gt))
            int8_detection.append(dict(score=iscore,box=ibox,gt=gt))
            fiou=max((d.iou(fbox,g) for g in gt),default=0.0)
            iiou=max((d.iou(ibox,g) for g in gt),default=0.0)
            rows.append(dict(tile_name=p.stem,gt_has_uav=int(yes),
                             float_confidence=float(fscore),float_pred_has_uav=int(fscore>=THRESHOLD),
                             float_max_iou=float(fiou),float_detection_hit=int(yes and fscore>=THRESHOLD and fiou>=0.5),
                             int8_confidence=float(iscore),int8_pred_has_uav=int(iscore>=THRESHOLD),
                             int8_max_iou=float(iiou),int8_detection_hit=int(yes and iscore>=THRESHOLD and iiou>=0.5)))
            if (i+1)%24==0 or i+1==len(paths):
                print(f'  C48 classify VAL: {i+1}/{len(paths)}',flush=True)
    if len(rows)!=142 or sum(int(r['gt_has_uav']) for r in rows)!=118:
        raise ValueError('Unexpected Validation positive/negative counts')
    fd=d.metrics(float_detection);qd=d.metrics(int8_detection)
    check_detection_against_script37('Float32',fd,r37['float_val'])
    check_detection_against_script37('INT8/Q24',qd,r37['int8_val'])
    fm=classification_metrics(rows,'float');im=classification_metrics(rows,'int8')
    if (fm['positive'],fm['negative'],im['positive'],im['negative'])!=(118,24,118,24):
        raise AssertionError('Binary counts invalid')
    # Classifications can be correct when the bounding box is wrong.
    wrong_loc_int8=sum(bool(r['gt_has_uav']) and bool(r['int8_pred_has_uav']) and not bool(r['int8_detection_hit']) for r in rows)
    wrong_loc_float=sum(bool(r['gt_has_uav']) and bool(r['float_pred_has_uav']) and not bool(r['float_detection_hit']) for r in rows)
    return dict(status='WINDOW_PRESENCE_ACCURACY_VAL_ONLY_NOT_TEST_OR_FPGA',
        definition='Binary has-UAV vs no-UAV per 96x96 tile, accepted iff max-sigmoid-objectness >= 0.5. Ignores bbox IoU.',
        confidence_threshold=THRESHOLD,detection_iou_threshold=0.5,
        checkpoint_sha256=digest,
        source_int8='Frozen Train-only calibrated Script36 NPZ; signed S8 head / 5 per-channel scales',
        validation_tiles=142,validation_positive=118,validation_negative=24,
        test_scored=False,models_retrained=False,rtl_modified=False,
        float32_window_presence=fm,int8_window_presence=im,
        delta_int8_minus_float_accuracy=im['accuracy']-fm['accuracy'],
        additional_diagnostics=dict(
            float_positive_presence_but_bad_localization=wrong_loc_float,
            int8_positive_presence_but_bad_localization=wrong_loc_int8,
            note='Positive score with IoU < 0.5 is binary TP but detection FP+FN. Do not combine confusion matrices.'),
        original_detection_validation=dict(float32=fd,int8=qd),
        note='Validation is provisional; this Accuracy is window classification only, not object detection AP50 or full-frame accuracy.'),rows


def main():
    p=argparse.ArgumentParser(description=__doc__)
    modes=p.add_mutually_exclusive_group(required=True)
    modes.add_argument('--smoke-test',action='store_true')
    modes.add_argument('--preflight',action='store_true')
    modes.add_argument('--analyze',action='store_true')
    p.add_argument('--dataset',type=Path,default=DATASET)
    p.add_argument('--report',type=Path,default=CALIB/'calibration_report_D36.json')
    p.add_argument('--params',type=Path,default=CALIB/'INT8_Q24_PARAMETERS_PC_ONLY_NOT_HEX.npz')
    p.add_argument('--run',type=Path,default=RUN)
    p.add_argument('--d37',type=Path,default=REPORT37)
    p.add_argument('--c38',type=Path,default=CONTRACT38)
    p.add_argument('--out',type=Path,default=OUT)
    a=p.parse_args()
    if a.smoke_test:return smoke()
    if a.out.exists() and a.analyze:
        raise ValueError('Output directory already exists; refusing overwrite: '+str(a.out))
    s37=load_script37()
    d=s37.load_script36()
    torch,nn,_,Image=d.required()
    torch.set_num_threads(min(4,max(1,torch.get_num_threads())))
    rep,model,params,paths,digest=s37.preflight(a,d,torch,nn,Image)
    r37=source_checks(a,s37,digest)
    print('C48 PREFLIGHT PASS: frozen Moderate epoch17 INT8 parameters, 142 Validation tiles (118 positive,24 negative).')
    print('  Only confidence>=0.5 defines window presence. No Test inference; no training/RTL changes.')
    if a.preflight:return
    result,rows=perform(a,s37,d,torch,Image,model,params,paths,digest,r37)
    a.out.mkdir(parents=True,exist_ok=False)
    rp=a.out/'window_presence_accuracy_C48.json'
    cp=a.out/'window_presence_predictions_C48.csv'
    rp.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    with cp.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('C48 WINDOW CLASSIFICATION ACCURACY (not bbox Accuracy):')
    for k in ('float32_window_presence','int8_window_presence'):
        r=result[k]
        print(f'  {k} Accuracy={r["accuracy"]:.6f} ({(r["tp"]+r["tn"])}/{r["total"]})  '
              f'Confusion TP={r["tp"]} TN={r["tn"]} FP={r["fp"]} FN={r["fn"]}; '
              f'Specificity={r["specificity"]:.6f}; Binary F1={r["f1"]:.6f}')
    print('IMPORTANT: binary F1 here differs from bounding-box detection F1=0.753968 for INT8.')
    print('C48 PASS: D37 detection metrics reproduced; Test untouched. SAVED',rp)
    print('SEND: window_presence_accuracy_C48.json. Then return to OV5640 camera.')


if __name__=='__main__':
    try:main()
    except (ValueError,OSError,RuntimeError,KeyError) as e:raise SystemExit('ERROR: '+str(e))
