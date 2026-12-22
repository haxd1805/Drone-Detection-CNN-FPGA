#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Script37: check *all* Roboflow V2 Validation tiles using Script36 FROZEN
integer quantization calibration (Train-only, 64 images) against the chosen
Moderate FP32 checkpoint (epoch 17).

No recalibration, no Test inference, no training, no FPGA-ready HEX, no RTL edits.
All outputs are saved in a NEW report directory; existing calibration/checkpoint
and dataset are read-only. This is NOT RTL bit-exact verification.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
SCRIPT36=Path(__file__).resolve().with_name('36_calibrate_moderate_int8_q24_v1.py')
DATASET=ROOT/'datasets'/'processed'/'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
CALIB=ROOT/'training'/'reports'/'milestone_D_int8_calibration_36'
RUN=ROOT/'training'/'runs'/'milestone_C_finetune_moderate_20261019_230619'
OUTPUT=ROOT/'training'/'reports'/'milestone_D_int8_full_validation_37'
EXPECTED_AP50=0.687171422955004  # from Moderate best Validation checkpoint epoch17
CH=(6,10,14,14)
LAYERS=('conv1','conv2','conv3','conv4','head')
SHAPES={'conv1':(6,1,3,3),'conv2':(10,6,3,3),'conv3':(14,10,3,3),
        'conv4':(14,14,3,3),'head':(5,14,1,1)}


def load_script36():
    if not SCRIPT36.is_file():
        raise ValueError('Missing Script36 beside Script37: '+str(SCRIPT36))
    spec=importlib.util.spec_from_file_location('local_script36_calibration',SCRIPT36)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def sha256(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for piece in iter(lambda:f.read(1024*1024),b''):
            h.update(piece)
    return h.hexdigest()


def scalar_float(arr,label):
    a=np.asarray(arr,dtype=np.float64)
    if a.size!=1 or not np.all(np.isfinite(a)) or np.any(a<=0):
        raise ValueError(f'Invalid positive scalar: {label}')
    return float(a.reshape(-1)[0])


def read_parameters(npz_path,report,d):
    if not npz_path.is_file():
        raise ValueError('Missing Script36 parameters; run Script36 --calibrate first: '+str(npz_path))
    params={}
    with np.load(npz_path,allow_pickle=False) as f:
        for n in LAYERS:
            keys=[f'{n}_{t}' for t in ('weight','bias','mult','weight_scale','output_scale')]
            if not all(k in f.files for k in keys):
                raise ValueError(f'Incomplete Script36 .npz for layer {n}')
            w=f[f'{n}_weight']; b=f[f'{n}_bias']; m=f[f'{n}_mult']
            ws=f[f'{n}_weight_scale']; output_scale=f[f'{n}_output_scale']
            if tuple(w.shape)!=SHAPES[n] or w.dtype!=np.int8:
                raise ValueError(f'Invalid INT8 weight shape/type at {n}: {w.shape} {w.dtype}')
            if b.shape!=(SHAPES[n][0],) or b.dtype!=np.int32:
                raise ValueError(f'Invalid INT32 bias at {n}')
            if m.shape!=(SHAPES[n][0],) or m.dtype!=np.uint32 or not np.all(m>=1):
                raise ValueError(f'Invalid Q24 multiplier at {n}')
            if ws.shape!=(SHAPES[n][0],) or not np.all(np.isfinite(ws)) or not np.all(ws>0):
                raise ValueError(f'Invalid weight scales at {n}')
            stored_scale=report['activation_scales'][n]
            if n=='head':
                if tuple(output_scale.shape)!=(5,) or len(stored_scale)!=5:
                    raise ValueError('Head requires FIVE output scales')
                if not np.allclose(output_scale,stored_scale,rtol=0,atol=1e-12):
                    raise ValueError('Head scale in NPZ differs from report')
            else:
                scalar_float(output_scale,n)
                if not math.isclose(float(output_scale),float(stored_scale),rel_tol=0,abs_tol=1e-12):
                    raise ValueError(f'{n} scale in NPZ differs from report')
            mm=report['q24_multiplier_minmax'][n]
            if [int(m.min()),int(m.max())] != list(mm):
                raise ValueError(f'Multiplier bounds disagree with report at {n}')
            params[n]={'weight':w,'bias':b,'mult':m,'weight_scale':ws,
                       'scale_out':np.asarray(output_scale).copy()}
    return params


def preflight(args, d, torch, nn, Image):
    if not args.report.is_file():raise ValueError('Missing calibration_report_D36.json: '+str(args.report))
    report=json.loads(args.report.read_text(encoding='utf-8-sig'))
    if report.get('status')!='EXPERIMENTAL_INT8_PC_REFERENCE_NOT_RTL_VALIDATED':
        raise ValueError('Calibration provenance/status mismatch')
    if tuple(report.get('channels',[]))!=CH or report.get('test_inferred') is not False:
        raise ValueError('Wrong calibration architecture or Test was touched')
    if report.get('train_calibration_tiles',0)<8:
        raise ValueError('Insufficient reported Train calibration tiles')
    checkpoint=args.run/'model_best_val_ap50.pth'
    if not checkpoint.is_file():raise ValueError('No AP50-best Moderate checkpoint: '+str(checkpoint))
    digest=sha256(checkpoint)
    if digest!=report.get('checkpoint_sha256'):
        raise ValueError('CHECKPOINT SHA256 differs from Script36 calibration report. STOP.')
    model,ck=d.read_checkpoint(checkpoint,torch,nn)
    params=read_parameters(args.params,report,d)
    paths=d.list_tiles(args.dataset,'val',Image)
    if len(paths)!=142:raise ValueError('Expected all 142 Validation tiles; found '+str(len(paths)))
    positives=sum(bool((args.dataset/'labels'/'val'/(p.stem+'.txt')).read_text(encoding='utf-8-sig').strip()) for p in paths)
    if positives!=118:raise ValueError('Expected exactly 118 Positive, 24 Negative in Validation')
    print('SCRIPT37 PREFLIGHT PASS: Moderate epoch17, matching checkpoint SHA256',digest)
    print('Read-only Script36 quantized weights/scale; Train calibration tiles:',report['train_calibration_tiles'])
    print('VAL 142 tiles (118 positive, 24 negative). TEST NOT OPENED.')
    print('RTL legacy-channel mismatch remains; no FPGA HEX will be generated.')
    return report,model,params,paths,digest


def run_full_val(args, d, torch, Image, model,params,paths,report,sha):
    float_preds=[];int_preds=[];agree=0;box_l1=[];score_diff=[];max_head_err=[]
    disagree=[];count_pos=0
    with torch.no_grad():
        for i,p in enumerate(paths):
            raw=d.load_u8(p,Image)
            x=torch.from_numpy(raw.astype(np.float32)/255.).view(1,1,96,96)
            fh=model(x)
            fs,fb=d.decode_float(fh)
            iq=d.integer_forward(raw,params)
            qs,qb=d.decode_head(iq,params['head']['scale_out'])
            label=args.dataset/'labels'/'val'/(p.stem+'.txt')
            gt=d.yolo_boxes(label)
            count_pos+=bool(gt)
            float_preds.append(dict(score=fs,box=fb,gt=gt))
            int_preds.append(dict(score=qs,box=qb,gt=gt))
            fi=int(np.argmax(fh[0,0].detach().cpu().numpy()))
            qi=int(np.argmax(iq[0]))
            if fi==qi:agree+=1
            else:disagree.append({'tile_name':p.stem,'float_idx':fi,'int8_idx':qi})
            box_l1.append(float(np.abs(np.asarray(fb)-np.asarray(qb)).mean()))
            score_diff.append(abs(fs-qs))
            # S8 per-channel output scales, comparing RAW pre-sigmoid head values.
            dequantized_head=iq.astype(np.float64)*params['head']['scale_out'][:,None,None]
            max_head_err.append(float(np.max(np.abs(fh.detach().cpu().numpy()[0]-dequantized_head))))
            if (i+1)%16==0 or i+1==len(paths):
                print(f'  VAL Float32 vs INT8: {i+1}/{len(paths)}',flush=True)
    fm=d.metrics(float_preds);qm=d.metrics(int_preds)
    if fm['count']!=142 or fm['gt']!=118 or qm['count']!=142 or qm['gt']!=118:
        raise ValueError('Unexpected tile or GT totals. STOP.')
    # Recheck baseline benchmark to ensure comparing the EXACT epoch17 model and matching evaluation.
    reference_diff=abs(fm['ap50']-EXPECTED_AP50)
    if reference_diff>1e-6:
        raise ValueError('Float AP50 failed epoch17 reference comparison: '
                         f'computed={fm["ap50"]:.9f}, expected={EXPECTED_AP50:.9f}; STOP before reporting.')
    result={
        'status':'FULL_VALIDATION_PC_INT8_REFERENCE_NOT_RTL_BIT_EXACT',
        'source':'Frozen Script36 INT8_Q24_PARAMETERS_PC_ONLY_NOT_HEX.npz; NO recalibration',
        'moderate_channels':list(CH),'checkpoint_epoch':17,'checkpoint_sha256':sha,
        'calibration_train_tiles':report['train_calibration_tiles'],
        'validation_tiles':len(paths),'validation_positive_tiles':count_pos,
        'validation_negative_tiles':len(paths)-count_pos,
        'test_inferred':False,'rtl_modified':False,'hex_exported':False,
        'evaluation_confidence_threshold':0.5,'evaluation_iou_threshold':0.5,
        'float_val':fm,'int8_val':qm,
        'delta_int8_minus_float':{k:qm[k]-fm[k] for k in ('ap50','f1_50','precision50','recall50','tp','fp','fn')},
        'argmax_top1_agreement':{'count':agree,'total':len(paths),'percentage':100*agree/len(paths)},
        'prediction_differences':{
            'mean_abs_bbox_normalized':float(np.mean(box_l1)),
            'max_abs_confidence':float(np.max(score_diff)),
            'mean_abs_confidence':float(np.mean(score_diff)),
            'max_abs_head_logit':float(np.max(max_head_err))
        },
        'argmax_disagreements_first_20':disagree[:20],
        'float_reference_AP50':EXPECTED_AP50,
        'float_reference_AP50_abs_delta':reference_diff,
        'notes':['All 142 Validation tiles evaluated, no Test inference',
                 'One argmax box per tile, no 4-window full-frame fusion',
                 'The fixed calibration on 64 Train tiles is not recalibrated',
                 'Quantized head needs per-channel signed S8 decoder',
                 'No hardware bit-exact or latency proof; RTL uses legacy channels',
                 'Validation split is provisional and not source-independent certified']
    }
    return result


def smoke_test():
    d=load_script36()
    torch,nn,_,Image=d.required()
    torch.manual_seed(37)
    m=d.make_model(nn).eval()
    scales=[.05,.03,.02,.01,np.ones(5,dtype=np.float64)*.02]
    q=d.build_quant_params(m,scales)
    for n in LAYERS:
        assert q[n]['weight'].shape==SHAPES[n]
    with torch.no_grad():
        zero=np.zeros((96,96),dtype=np.uint8)
        one=np.full((96,96),123,dtype=np.uint8)
        for image in (zero,one):
            h=m(torch.from_numpy(image.astype(np.float32)/255).view(1,1,96,96))
            qi=d.integer_forward(image,q)
            fs,fb=d.decode_float(h)
            qs,qb=d.decode_head(qi,scales[4])
            assert len(fb)==len(qb)==4 and all(math.isfinite(v) for v in [fs,qs,*fb,*qb])
    # Test strict NPZ checks and checksum-based identity without writing to a real project.
    import tempfile
    with tempfile.TemporaryDirectory(prefix='uav_script37_') as temp:
        out=Path(temp)/'pc.npz'
        data={}
        for n in LAYERS:
            for name in ('weight','bias','mult','weight_scale'):
                data[f'{n}_{name}']=q[n][name]
            data[f'{n}_output_scale']=np.asarray(scales[4] if n=='head' else scales[LAYERS.index(n)])
        np.savez_compressed(out,**data)
        rep={'activation_scales':{n:(list(scales[4]) if n=='head' else float(scales[LAYERS.index(n)])) for n in LAYERS},
             'q24_multiplier_minmax':{n:[int(q[n]['mult'].min()),int(q[n]['mult'].max())] for n in LAYERS}}
        r=read_parameters(out,rep,d)
        assert r['head']['weight'].shape==(5,14,1,1)
        damaged=Path(temp)/'bad.npz'
        data['head_weight']=data['head_weight'][:4]
        np.savez_compressed(damaged,**data)
        try:read_parameters(damaged,rep,d)
        except ValueError:pass
        else:raise AssertionError('Corrupt parameter file was not rejected')
    print('SMOKE-TEST PASS: Script36 integer reference, moderate shapes, head scales,')
    print('                  NPZ reload/validation, nonfinite checks, mismatch detection.')
    print('Synthetic only. No real project files changed.')


def main():
    pa=argparse.ArgumentParser(description=__doc__)
    g=pa.add_mutually_exclusive_group(required=True)
    g.add_argument('--smoke-test',action='store_true')
    g.add_argument('--preflight',action='store_true')
    g.add_argument('--analyze',action='store_true')
    pa.add_argument('--dataset',type=Path,default=DATASET)
    pa.add_argument('--report',type=Path,default=CALIB/'calibration_report_D36.json')
    pa.add_argument('--params',type=Path,default=CALIB/'INT8_Q24_PARAMETERS_PC_ONLY_NOT_HEX.npz')
    pa.add_argument('--run',type=Path,default=RUN)
    pa.add_argument('--out',type=Path,default=OUTPUT)
    a=pa.parse_args()
    if a.smoke_test:return smoke_test()
    d=load_script36()
    torch,nn,_,Image=d.required()
    torch.set_num_threads(min(4,torch.get_num_threads()))
    rep,model,params,files,digest=preflight(a,d,torch,nn,Image)
    if a.preflight:return
    if a.out.exists():raise ValueError('Output folder already exists; refusing overwrite: '+str(a.out))
    print('SCRIPT37 FULL VALIDATION - 142 tiles, Train-calibrated INT8; TEST NOT OPENED',flush=True)
    result=run_full_val(a,d,torch,Image,model,params,files,rep,digest)
    a.out.mkdir(parents=True,exist_ok=False)
    result_path=a.out/'full_val_float_vs_int8_D37.json'
    result_path.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print('FULL VALIDATION PC COMPARISON COMPLETE')
    print(f"Float32  AP50={result['float_val']['ap50']:.4f} F1={result['float_val']['f1_50']:.4f} TP={result['float_val']['tp']} FP={result['float_val']['fp']} FN={result['float_val']['fn']}")
    print(f"INT8 Q24 AP50={result['int8_val']['ap50']:.4f} F1={result['int8_val']['f1_50']:.4f} TP={result['int8_val']['tp']} FP={result['int8_val']['fp']} FN={result['int8_val']['fn']}")
    print('INT8-minus-Float AP50:',round(result['delta_int8_minus_float']['ap50'],6))
    print('Argmax agreement:',result['argmax_top1_agreement']['count'],'/',result['argmax_top1_agreement']['total'])
    print('SAVED:',result_path)
    print('NOT RTL bit-exact, not full-frame fusion, NOT FPGA-ready. No Test inference.')


if __name__=='__main__':
    try:main()
    except (ValueError,RuntimeError,OSError,KeyError,AssertionError,OverflowError) as e:
        raise SystemExit('SCRIPT37 ERROR: '+str(e))
