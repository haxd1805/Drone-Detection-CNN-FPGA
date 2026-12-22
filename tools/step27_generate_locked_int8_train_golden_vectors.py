#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STEP27: Immutable C47 INT8/Q24 TRAIN-only layerwise golden-vector export (PC reference).

From C:\\FPGA\\Projects\\UAV_CNN_RETRAIN_V2:
  py tools\\step27_generate_locked_int8_train_golden_vectors.py --self-test
  py tools\\step27_generate_locked_int8_train_golden_vectors.py --preflight --comparison-dir "...\\roboflow_c47_float_vs_int8_val_step26\\<timestamp>"
  py tools\\step27_generate_locked_int8_train_golden_vectors.py --smoke-test --comparison-dir "...\\roboflow_c47_float_vs_int8_val_step26\\<timestamp>"
  py tools\\step27_generate_locked_int8_train_golden_vectors.py --export --comparison-dir "...\\roboflow_c47_float_vs_int8_val_step26\\<timestamp>"

Uses precisely frozen Step24B NPZ and original Script36 integer reference. Exports 8
source-diverse TRAIN images (4 positive, 4 negative), excluding all 8 UNCERTAIN
and all 64 calibration tiles, without reading labels or VAL/TEST pixels.
Stores per-layer signed accumulators, post-ReLU/pool pre-requant values, and
post-Q24 outputs as .npz with a byte-exact U8 input and S8 head .bin file.
NO TEST re-evaluation, NO scale optimization, NO ROM/HEX/RTL modification.
PC NumPy reference is NOT itself evidence of RTL bit-exact compliance.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import importlib.util
import inspect
import json
import math
import os
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')

PROJECT='UAV_CNN_RETRAIN_V2'
STEP26_PARENT='roboflow_c47_float_vs_int8_val_step26'
STEP25_PARENT='roboflow_int8_integrity_step25'
OUT_PARENT='roboflow_int8_train_golden_step27'
STEP26_SUMMARY='summary_step26.json'
STEP26_CSV='per_tile_val_float_int8_step26.csv'
NPZ_SHA='9f86cbbe6b8499a36ad9de5b9937fd9f56dfa138e6e5bd4d66bb738864208444'
CKPT_SHA='e131320a4673d2469108559638d280c2bdc572d96aec7fbce56624781d974960'
SCRIPT36_SHA='5945731795bbdf549135504036bce72b0efc3f08c9cc82d8391cb0d6cf6d5232'
NAMES=('conv1','conv2','conv3','conv4','head')
N_VECTORS=8
STEP27_BUILD='STEP27_FIXED_EXPORT_LOADER_4ARGS_20261028'


def stop(reason):raise RuntimeError(reason)

def digest(p):
    p=Path(p)
    if not p.is_file():stop('File missing: '+str(p))
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def read_json(p):
    try:return json.loads(Path(p).read_text(encoding='utf-8-sig'))
    except (ValueError,OSError,UnicodeError) as e:stop('Invalid JSON '+str(p)+': '+str(e))


def read_csv(p):
    try:
        with Path(p).open('r',encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
    except (OSError,UnicodeError,csv.Error) as e:stop('Invalid CSV '+str(p)+': '+str(e))


def load_py(path,name):
    spec=importlib.util.spec_from_file_location(name,str(path))
    if spec is None or spec.loader is None:stop('Cannot import '+str(path))
    obj=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(obj)
    return obj


def verify_step26_report(root, folder):
    folder=Path(folder).resolve()
    if not folder.is_dir() or folder.parent!=(root/'reports'/STEP26_PARENT).resolve():
        stop('Wrong Step26 result folder: '+str(folder))
    report=read_json(folder/STEP26_SUMMARY)
    if report.get('status')!='STEP26_FP32_INT8_VAL_DIAGNOSTIC_ONLY_NOT_MODEL_RESELECTION':
        stop('Step26 report not finalized')
    if report.get('n_val_tiles')!=142 or report.get('n_val_positive')!=118 or report.get('n_val_negative')!=24:
        stop('Wrong Step26 split counts')
    if report.get('test_opened_or_scored_again') is not False or report.get('no_training_or_model_selection') is not True:
        stop('Step26 violated TEST/model lock')
    if report.get('rtl_bit_exact') is not False or report.get('fpga_ready') is not False:
        stop('Step26 PC-only hold status changed')
    if report.get('top1_cell_match')!=138 or report.get('top1_cell_change')!=4:
        stop('Step26 top-1-match count changed')
    exp={('float_metrics','ap50'):0.699868219428774,
         ('int8_metrics','ap50'):0.6893703948450352,
         ('float_metrics','f1_50'):0.7854251012145749,
         ('int8_metrics','f1_50'):0.7649402390438247}
    for (part,key),want in exp.items():
        if abs(float(report.get(part,{}).get(key,-1))-want)>1e-10:
            stop('Step26 metric drift: '+part+'.'+key)
    fc={'NEG_FP':11,'NEG_TN':13,'POS_LOCALIZED':97,'POS_LOW_SCORE':0,'POS_WRONG_BOX':21}
    ic={'NEG_FP':15,'NEG_TN':9,'POS_LOCALIZED':96,'POS_LOW_SCORE':0,'POS_WRONG_BOX':22}
    if report.get('float_categories')!=fc or report.get('int8_categories')!=ic:
        stop('Step26 category drift')
    p=report.get('provenance',{})
    if p.get('npz_sha256')!=NPZ_SHA or p.get('checkpoint_sha256')!=CKPT_SHA or p.get('script36_sha256')!=SCRIPT36_SHA:
        stop('Step26 source model/quantization SHA changed')
    valrows=read_csv(folder/STEP26_CSV)
    if len(valrows)!=142 or len({r.get('tile_name') for r in valrows})!=142:
        stop('Step26 VAL record missing or duplicate')
    if sum(r['same_top1_cell'].strip().lower()=='true' for r in valrows)!=138:
        stop('Step26 VAL CSV and summary disagree about top-1')
    if ({k:sum(r['float_category']==k for r in valrows) for k in fc}!=fc or
        {k:sum(r['int8_category']==k for r in valrows) for k in ic}!=ic):
        stop('Step26 VAL CSV and summary disagree about categories')
    # Step25 record is located by exactly matching its frozen SHA in the Step26 summary.
    candidates=[q for q in (root/'reports'/STEP25_PARENT).glob('*/int8_parameter_integrity_step25.json')
                if q.is_file() and digest(q)==p.get('step25_audit_sha256')]
    if len(candidates)!=1:stop('Expected one matching Step25 audit, got '+str(len(candidates)))
    integrity=candidates[0].parent
    return folder,report,integrity


def choose_train_vectors(manifest_rows,calibration_names,held_names):
    rows=[]
    seen=set()
    for r in manifest_rows:
        if r.get('split')!='train':continue
        name=r.get('tile_name',''); kind=r.get('tile_type',''); group=r.get('source_group','')
        if not name or name in seen or '/' in name or '\\' in name or '..' in name:
            stop('Duplicate/unsafe TRAIN name: '+name)
        seen.add(name)
        if kind not in ('positive','negative') or not group or len(r.get('source_sha256',''))!=64:
            stop('Invalid TRAIN metadata: '+name)
        if name in calibration_names or name in held_names:continue
        rows.append({'name':name,'kind':kind,'source_group':group,'source_sha256':r['source_sha256']})
    picked=[]; groups=set(); used=set()
    cal_groups={r['source_group'] for r in manifest_rows if r.get('split')=='train' and r.get('tile_name') in calibration_names}
    for kind in ('positive','negative'):
        eligible=[r for r in rows if r['kind']==kind]
        # Prefer source groups not represented in calibration when possible;
        # deterministic within tiers with SHA256, independent of manifest row order.
        eligible.sort(key=lambda r:(r['source_group'] in cal_groups,
                      hashlib.sha256(('STEP27_TRAIN_GOLDEN_2026|'+r['name']).encode()).hexdigest(),r['name']))
        count=0
        for r in eligible:
            if r['name'] in used or r['source_group'] in groups:continue
            picked.append(r); used.add(r['name']);groups.add(r['source_group']);count+=1
            if count==4:break
        if count!=4:stop('Insufficient source-diverse '+kind+' TRAIN samples for golden vectors')
    if len(picked)!=N_VECTORS or Counter(r['kind'] for r in picked)!=Counter({'positive':4,'negative':4}):
        stop('Invalid golden sampling')
    if any(r['name'] in calibration_names or r['name'] in held_names for r in picked):
        stop('TRAIN golden conflicts with held/calibration inputs')
    return picked


def preflight(root,comparison_dir):
    if root.name!=PROJECT or not (root/'tools').is_dir():stop('Wrong project root')
    folder,report,integrity=verify_step26_report(root,comparison_dir)
    script26=root/'tools'/'step26_compare_c47_step4_float_int8_val.py'
    if not script26.is_file():stop('Missing original Step26 script')
    s26=load_py(script26,'step27_locked_step26')
    ctx=s26.preflight(root,integrity)
    if digest(ctx['step25']['npz_file'])!=NPZ_SHA or digest(ctx['checkpoint'])!=CKPT_SHA:
        stop('NPZ/float checkpoint changed')
    if digest(ctx['source36'])!=SCRIPT36_SHA:stop('Arithmetic source changed')
    if digest(ctx['manifest'])!=report['provenance']['val_manifest_sha256']:
        stop('Manifest changed after Step26')
    cal_file=Path(ctx['cal_report']['selection_file']).resolve()  # Step23B JSON plan, not a CSV
    plan_dir=cal_file.parent
    step24b=load_py(root/'tools'/'step24b_calibrate_corrected_train_int8_q24.py','step27_step24b')
    plan=step24b.verified_plan(root,plan_dir)
    if cal_file!=Path(plan['plan_file']).resolve():stop('Step24B plan file reference changed')
    calibration=plan['selection']
    if len(calibration)!=64:stop('Wrong fixed Step24B calibration rows')
    calibration_names={r['name'] for r in calibration}
    if set(calibration_names)!={r['name'] for r in plan['selection']}:
        stop('Step24B calibration selection differs')
    src23b=load_py(root/'tools'/'step23b_replan_excluding_uncertain.py','step27_step23b')
    held=src23b.held_names(step24b.read_csv(plan['step13_file']))
    if len(held)!=8:stop('Wrong held uncertain ledger size')
    manifest_rows=read_csv(ctx['manifest'])
    selected=choose_train_vectors(manifest_rows,calibration_names,held)
    dataset=ctx['dataset']
    for r in selected:
        path=dataset/'images'/'train'/(r['name']+'.png')
        if not path.is_file():stop('Missing selected TRAIN image: '+r['name'])
        r['image']=path
    return {'context':ctx,'comparison_dir':folder,'comparison':report,
            'selected':selected,'held':held,'calibration_names':calibration_names,
            'step26_summary_sha256':digest(folder/STEP26_SUMMARY),
            'step26_csv_sha256':digest(folder/STEP26_CSV)}


def trace_integer(raw,params,legacy,np):
    if raw.shape!=(96,96) or raw.dtype!=np.uint8:stop('Expected grayscale U8 tile 96x96')
    act=raw[np.newaxis,:,:].copy()
    trace={'input_u8':raw.copy()}
    for i,n in enumerate(NAMES):
        acc=legacy.conv_integer(act,params[n],pad=1 if i<4 else 0)
        if acc.dtype!=np.int64:stop('Expected signed int64 accumulator')
        pre=acc.copy()
        if i<4:
            pre=np.maximum(pre,0)
            if i<2:
                oc,h,w=pre.shape
                if h%2 or w%2:stop('Invalid pooling shape')
                pre=pre.reshape(oc,h//2,2,w//2,2).max(axis=(2,4))
        out=legacy.req_q24(pre,params[n]['mult'],signed=(i==4))
        if (i==4 and out.dtype!=np.int8) or (i<4 and out.dtype!=np.uint8):
            stop('Unexpected post-Q24 dtype at '+n)
        trace[n+'_acc_s64']=np.ascontiguousarray(acc)
        trace[n+'_pre_requant_s64']=np.ascontiguousarray(pre)
        trace[n+'_output_'+('s8' if i==4 else 'u8')]=np.ascontiguousarray(out)
        act=out
    final=trace['head_output_s8']
    check=legacy.integer_forward(raw,params)
    if not np.array_equal(final,check):stop('Layerwise trace differs from frozen Script36 integer_forward')
    if final.shape!=(5,24,24):stop('Wrong head dimensions')
    return trace


def synthetic_test(root=None):
    import numpy as np
    import torch
    from torch import nn
    sources=[]
    if root is not None:sources.append(root/'training'/'baseline_from_V6_1'/'scripts'/'36_calibrate_moderate_int8_q24_v1.py')
    sources.append(Path(__file__).parent/'36_calibrate_moderate_int8_q24_v1.py')
    s=next((x for x in sources if x.is_file()),None)
    if s is None:stop('Script36 not found for synthetic self-test')
    legacy=load_py(s,'step27_syn36')
    torch.manual_seed(2727)
    model=legacy.make_model(nn).cpu().eval()
    params=legacy.build_quant_params(model,[.05,.04,.03,.02,np.full(5,.1,dtype=np.float64)])
    raw=np.arange(96*96,dtype=np.uint32).reshape(96,96).astype(np.uint8)
    a=trace_integer(raw,params,legacy,np)
    if len(a)!=1+3*5 or a['head_output_s8'].shape!=(5,24,24):
        stop('Golden synthetic trace wrong key/shape count')
    if a['conv1_output_u8'].shape!=(6,48,48) or a['conv2_output_u8'].shape!=(10,24,24):
        stop('Golden synthetic pooling shapes incorrect')
    fake=[]
    for i in range(16):
        fake.append({'split':'train','tile_name':f't{i}','tile_type':'positive' if i<8 else 'negative',
                     'source_group':f'g{i}','source_sha256':'a'*64})
    chosen=choose_train_vectors(fake,set(),set())
    if Counter(r['kind'] for r in chosen)!={'positive':4,'negative':4}:stop('Golden selection counts mismatch')
    assert chosen==choose_train_vectors(fake[::-1],set(),set())
    print('[PASS] STEP27 synthetic layerwise signed-acc/ReLU/MaxPool/Q24 identical to original Script36 integer_forward')
    print('[PASS] STEP27 4 POS / 4 NEG selection deterministic and source-diverse')
    print('[SAFE] No real TRAIN/VAL/TEST pixels, no checkpoint files or project output written')


def verify_step26_export_call():
    # Prevent regression: independently inspect the *export* call itself, not
    # merely the signature of the imported Step26 function.
    import ast
    tree=ast.parse(Path(__file__).read_text(encoding='utf-8'))
    export=next((n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='export_vectors'),None)
    if export is None:stop('Missing export_vectors() implementation')
    calls=[n for n in ast.walk(export) if isinstance(n,ast.Call) and
           isinstance(n.func,ast.Attribute) and n.func.attr=='load_model_params']
    if len(calls)!=1 or len(calls[0].args)!=4 or calls[0].keywords:
        stop('STEP27 export must invoke Step26 load_model_params with exactly 4 positional arguments')
    print('[PASS] STEP27 export call has exactly 4 positional loader arguments')

def verify_step26_loader_api(s26):
    # Step26 API is (ctx, np, torch, nn); PIL Image is used by legacy.load_u8,
    # not by this parameter loader. Fail clearly on future API drift.
    expected=('ctx','np','torch','nn')
    actual=tuple(inspect.signature(s26.load_model_params).parameters)
    if actual!=expected:
        stop('Step26 load_model_params API drift: expected '+str(expected)+', got '+str(actual))


def check_step26_loader_api(root):
    path=root/'tools'/'step26_compare_c47_step4_float_int8_val.py'
    if not path.is_file():stop('Step26 source not found: '+str(path))
    s26=load_py(path,'step27_step26_api_check')
    verify_step26_loader_api(s26)
    verify_step26_export_call()
    print('[PASS] STEP27 Step26 load_model_params(ctx,np,torch,nn) API verified')


def export_vectors(root,ref,cpu_threads):
    import numpy as np
    import torch
    from PIL import Image
    torch.set_num_threads(max(1,min(cpu_threads,torch.get_num_threads())))
    s26=load_py(root/'tools'/'step26_compare_c47_step4_float_int8_val.py','step27_saved_step26')
    verify_step26_loader_api(s26)
    verify_step26_export_call()
    ctx=ref['context']
    model,params,scales,legacy,rank=s26.load_model_params(ctx,np,torch,torch.nn)
    del model,rank  # This step never uses Float32 inference or ground-truth labels.
    vectors=[]
    print('[TRAIN_GOLDEN] START: 8 TRAIN images, 4 POS / 4 NEG, no calibration or uncertain tiles',flush=True)
    for index,row in enumerate(ref['selected'],1):
        raw=legacy.load_u8(row['image'],Image)
        t=trace_integer(raw,params,legacy,np)
        head=t['head_output_s8']
        score,box=legacy.decode_head(head,scales[4])
        if not (math.isfinite(score) and all(math.isfinite(float(v)) for v in box)):
            stop('Non-finite golden decoder '+row['name'])
        ind=int(np.argmax(head[0]))
        vectors.append({'row':row,'arrays':t,'score':float(score),
                        'box':[float(v) for v in box], 'top1_cell':ind})
        print('[TRAIN] traced '+str(index)+'/'+str(len(ref['selected']))+' golden tiles',flush=True)
    outparent=root/'reports'/OUT_PARENT
    outparent.mkdir(parents=True,exist_ok=True)
    folder=outparent/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=False,exist_ok=False)
    metadata=[]
    for index,item in enumerate(vectors,1):
        row=item['row'];arrays=item['arrays']
        local=folder/'vectors'/f'vector_{index:02d}_{row["name"]}'
        local.mkdir(parents=True,exist_ok=False)
        np.savez_compressed(local/'layerwise_pc_golden.npz',**arrays)
        (local/'input_u8_CHW_raw.bin').write_bytes(np.ascontiguousarray(arrays['input_u8']).tobytes(order='C'))
        (local/'head_s8_CHW_raw.bin').write_bytes(np.ascontiguousarray(arrays['head_output_s8']).tobytes(order='C'))
        rec={'index':index,'tile_name':row['name'],'split':'train','kind':row['kind'],
             'source_group':row['source_group'],'source_sha256':row['source_sha256'],
             'train_image_file_sha256':digest(row['image']),
             'input_bin_sha256':digest(local/'input_u8_CHW_raw.bin'),
             'head_bin_sha256':digest(local/'head_s8_CHW_raw.bin'),
             'npz_sha256':digest(local/'layerwise_pc_golden.npz'),
             'integer_top1_index':item['top1_cell'],
             'integer_top1_xy':{'x':item['top1_cell']%24,'y':item['top1_cell']//24},
             'integer_score_pc_reference':item['score'],
             'integer_bbox_xywh_pc_reference':item['box'],
             'layers':{key:{'shape':list(arr.shape),'dtype':str(arr.dtype)} for key,arr in arrays.items()}}
        (local/'metadata.json').write_text(json.dumps(rec,indent=2)+'\n',encoding='utf-8')
        metadata.append({'tile_name':row['name'],'kind':row['kind'],'source_group':row['source_group'],
                         'vector_directory':str(local),'npz_sha256':rec['npz_sha256'],
                         'head_bin_sha256':rec['head_bin_sha256'],'top1_index':item['top1_cell']})
    report={'status':'STEP27_TRAIN_ONLY_INT8_Q24_PC_GOLDEN_NOT_RTL_CERTIFIED',
            'created_utc':datetime.now(timezone.utc).isoformat(),'vector_count':len(vectors),
            'train_positive':4,'train_negative':4,
            'source_groups':len({r['row']['source_group'] for r in vectors}),
            'uncertain_overlap':0,'calibration_overlap':0,
            'checkpoint_sha256':CKPT_SHA,'npz_sha256':NPZ_SHA,
            'script36_sha256':SCRIPT36_SHA,
            'step26_summary_sha256':ref['step26_summary_sha256'],
            'step26_csv_sha256':ref['step26_csv_sha256'],
            'dataset_manifest_sha256':digest(ctx['manifest']),
            'quantization_reference':'Original Script36 conv_integer -> ReLU -> pooled acc -> signed-magnitude Q24 rounding/clamp',
            'raw_binary_order':'C-contiguous input 96x96 U8; head [5,24,24] S8 channel-major (CHW)',
            'source':'TRAIN non-calibration samples only',
            'test_images_or_labels_opened':False,'val_images_or_labels_opened':False,
            'training_or_parameter_tuning':False,'weights_rom_rtl_hex_modified':False,
            'rtl_bit_exact_verified':False,'fpga_ready':False,
            'vectors':metadata}
    (folder/'summary_step27.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    (folder/'README.txt').write_text(
        'STEP27 locked C47 INT8/Q24 PC NumPy layerwise golden vectors.\n'
        'Each vector contains input_u8 [96,96], accumulator_s64 [CO,H,W],\n'
        'pre_requant_s64 (after ReLU and Conv1/2 MaxPool), output_u8 or head_output_s8.\n'
        'Binary files: input 9216 bytes unsigned U8 HxW in row-major; head 2880 bytes signed S8\n'
        'as [channel,y,x] C-contiguous. This is NOT the packed/word-swizzled ROM format.\n'
        'Only TRAIN (no calibration tiles, no uncertain); no VAL/TEST pixels or labels.\n'
        'PC golden is NOT hardware bit-exact verification; separately compare RTL cycle-accurate outputs.\n',
        encoding='utf-8')
    return folder,report


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    modes=ap.add_mutually_exclusive_group(required=True)
    for opt in ('self-test','preflight','smoke-test','export'):
        modes.add_argument('--'+opt,action='store_true')
    ap.add_argument('--comparison-dir',type=Path)
    ap.add_argument('--cpu-threads',type=int,default=4)
    args=ap.parse_args()
    root=Path(__file__).resolve().parents[1]
    print('[STEP27_BUILD]',STEP27_BUILD,'file='+str(Path(__file__).resolve()),flush=True)
    if args.self_test:
        synthetic_test(root)
        check_step26_loader_api(root)
        return
    if args.comparison_dir is None:ap.error('--comparison-dir required except self-test')
    if not 1<=args.cpu_threads<=32:ap.error('--cpu-threads must be 1..32')
    ref=preflight(root,args.comparison_dir)
    print('[PASS] STEP27 locked Step26/25/24B/23B/Step21 provenance + one-time TEST lock')
    print('[TRAIN_GOLDEN_SELECTION]',json.dumps({
        'tiles':len(ref['selected']),
        'positive':sum(r['kind']=='positive' for r in ref['selected']),
        'negative':sum(r['kind']=='negative' for r in ref['selected']),
        'source_groups':len({r['source_group'] for r in ref['selected']}),
        'calibration_overlap':0,'uncertain_overlap':0,
        'names':[r['name'] for r in ref['selected']]},sort_keys=True))
    print('[FROZEN]',json.dumps({'checkpoint_sha256':CKPT_SHA,'npz_sha256':NPZ_SHA,
         'step26_val_top1_match':138,'rtl_bit_exact':False},sort_keys=True))
    if args.preflight:
        check_step26_loader_api(root)
        print('[SAFE] Metadata only; no TRAIN/VAL/TEST image pixels or label contents read, no new files written')
        return
    if args.smoke_test:
        synthetic_test(root)
        check_step26_loader_api(root)
        print('[PASS] STEP27 synthetic trace equals original integer_forward; TRAIN/VAL/TEST images unopened')
        return
    folder,report=export_vectors(root,ref,args.cpu_threads)
    print('[TRAIN_GOLDEN_RESULT]',json.dumps({'vector_count':report['vector_count'],
        'source_groups':report['source_groups'],'uncertain_overlap':0,'calibration_overlap':0,
        'integer_forward_matched':8},sort_keys=True))
    print('[OUTPUT]',folder)
    print('[HOLD] PC-only golden vectors; NO ROM/HEX/RTL export or FPGA bit-exact certificate; TEST untouched')

if __name__=='__main__':
    try:main()
    except (RuntimeError,ValueError,KeyError,TypeError,IndexError,AssertionError,OSError,OverflowError,ImportError) as e:
        print('[STOP]',type(e).__name__+':',e,file=sys.stderr)
        sys.exit(1)
