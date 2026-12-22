#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STEP24B - Corrected Step23B selection: Step4 Epoch1 TRAIN-only INT8/Q24 calibration (PC reference).

DO NOT run the legacy Script36 --calibrate command: it requires old Moderate
Epoch17 checkpoint. This tool IMPORTS its verified arithmetic ONLY and loads
selected Step4 Epoch1 state_dict strictly into the same 6-10-14-14 model.

--preflight   verifies corrected Step23B selection, Step21 TEST lock, old Script36
              SHA, checkpoint SHA, and excludes all 8 Step13 UNCERTAIN tiles.
              No image pixels loaded or new files written.
--smoke-test  runs synthetic-only Q24/decoder checks, no images or new reports.
--calibrate   reads exactly 64 named TRAIN grayscale tiles, computes new U8/S8
              scales, new INT8 per-OC weights, INT32 biases and Q24 multipliers;
              writes a NEW PC-only NPZ/JSON in reports. NO VAL/TEST inference.

From C:\\FPGA\\Projects\\UAV_CNN_RETRAIN_V2:
  py tools\\step24b_calibrate_corrected_train_int8_q24.py --self-test
  py tools\\step24b_calibrate_corrected_train_int8_q24.py --preflight --plan-dir "...\\roboflow_int8_calibration_plan_step23b\\<timestamp>"
  py tools\\step24b_calibrate_corrected_train_int8_q24.py --smoke-test --plan-dir "..."
  py tools\\step24b_calibrate_corrected_train_int8_q24.py --calibrate --plan-dir "..." --cpu-threads 4

NOT RTL/HEX/ROM/FPGA ready. The new NPZ must be validated against a PC
integer reference and separately proven bit-exact with the hardware.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import importlib.util
import json
import math
import os
import sys
import tempfile
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

# Set before any numpy import to keep CPU-only calibration predictable.
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')

PROJECT='UAV_CNN_RETRAIN_V2'
PLAN_PARENT='roboflow_int8_calibration_plan_step23b'
OUT_PARENT='roboflow_c47_step4_int8_train_calibration_step24b'
STEP23B_SHA='303b56e75309404078f944dff6cd332c9fde4c9b85a66a51420e93e3e870db31'
ORIGINAL_STEP24_SHA='003c543ffde0a420a2106c1e0b172b0812fff7072516099fe0e9875827f5be8c'
SCRIPT36_SHA='5945731795bbdf549135504036bce72b0efc3f08c9cc82d8391cb0d6cf6d5232'
SCRIPT37_SHA='51c29a5bc11d5dffba4bad5fe8a72a90ee59dba29374d98a80e70e545303bca9'
STEP4_SRC_SHA='a473ef0c385ab7d5e93e33eac09a6eb6fe80170e16b2bf3185b83f751478858a'
CKPT_SHA='e131320a4673d2469108559638d280c2bdc572d96aec7fbce56624781d974960'
STEP13_RUN='20261027_145914_253140'
NAMES=('conv1','conv2','conv3','conv4','head')


def stop(msg):raise RuntimeError(msg)


def digest(path):
    path=Path(path)
    if not path.is_file():stop('Missing file: '+str(path))
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1<<20),b''):h.update(block)
    return h.hexdigest()


def read_json(path):
    try:return json.loads(Path(path).read_text(encoding='utf-8-sig'))
    except (ValueError,OSError,UnicodeError) as e:stop('Bad JSON '+str(path)+': '+str(e))


def read_csv(path):
    with Path(path).open('r',encoding='utf-8-sig',newline='') as f:
        c=csv.DictReader(f)
        if not c.fieldnames:stop('Missing CSV header '+str(path))
        return list(c)


def inside(path,parent):
    return Path(path).resolve().is_relative_to(Path(parent).resolve())


def import_py(path,name):
    p=Path(path)
    if not p.is_file():stop('Missing original source '+str(p))
    spec=importlib.util.spec_from_file_location(name,p)
    if not spec or not spec.loader:stop('Cannot import '+str(p))
    m=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def verified_plan(root,folder):
    """Verify corrected Step23B plan against frozen Step23 + Step13 held registry."""
    if root.name!=PROJECT or not (root/'tools').is_dir():
        stop('Run in UAV_CNN_RETRAIN_V2 and place Step24B inside tools/')
    folder=Path(folder).resolve()
    if not folder.is_dir() or folder.parent!=(root/'reports'/'roboflow_int8_calibration_plan_step23b').resolve():
        stop('Wrong Step23B folder: '+str(folder))
    rev_path=root/'tools'/'step23b_replan_excluding_uncertain.py'
    if digest(rev_path)!=STEP23B_SHA:stop('Step23B source SHA drift')
    base24=root/'tools'/'step24_calibrate_c47_step4_train_int8_q24.py'
    if digest(base24)!=ORIGINAL_STEP24_SHA:stop('Original Step24 source SHA drift')
    step23b=import_py(rev_path,'step24b_locked_step23b')
    saved=read_json(folder/'calibration_plan_step23b.json')
    if saved.get('status')!='STEP23B_TRAIN_CALIBRATION_PLAN_ONLY_NOT_CALIBRATED' or saved.get('selected_checkpoint_sha256')!=CKPT_SHA:
        stop('Step23B report status or selected model incorrect')
    if saved.get('calibration_performed') is not False or saved.get('test_image_or_label_opened') is not False:
        stop('Step23B unexpectedly performed TEST/calibration')
    if not inside(saved.get('original_step23_plan_file',''),root/'reports'/'roboflow_int8_calibration_plan_step23'):
        stop('Step23B origin points outside original Step23 plan')
    original_dir=Path(saved['original_step23_plan_file']).resolve().parent
    recalculated=step23b.inspect(root,original_dir)
    for k,v in recalculated.items():
        if saved.get(k)!=v:stop('Step23B plan drift: '+str(k))
    selected=saved['selection']
    if len(selected)!=64 or len({r['name'] for r in selected})!=64:
        stop('Step23B selection must have 64 unique tiles')
    if Counter(r['kind'] for r in selected)!={'positive':48,'negative':16}:
        stop('Step23B class count changed')
    if len({r['source_group'] for r in selected})!=saved['selection_source_groups']:
        stop('Step23B source group count drift')
    csv_rows=read_csv(folder/'train_calibration_selection_step23b.csv')
    if csv_rows!=selected:stop('Step23B JSON/CSV mismatch')
    scripts=(Path(saved['script36_path']).resolve(),Path(saved['script37_path']).resolve())
    if not all(inside(path,root) for path in scripts):stop('Legacy script path outside workspace')
    if digest(scripts[0])!=SCRIPT36_SHA or digest(scripts[1])!=SCRIPT37_SHA:
        stop('Legacy quantization source hash drift')
    src4=root/'tools'/'train_roboflow_c47_step4_pilot.py'
    if digest(src4)!=STEP4_SRC_SHA:stop('Original Step4 source SHA drift')
    readiness=read_json(saved['step22_readiness_file'])
    ckpt=Path(readiness['lock']['selected_checkpoint_path']).resolve()
    if not inside(ckpt,root/'training'/'new_experiments') or digest(ckpt)!=CKPT_SHA:
        stop('Selected Float32 checkpoint changed')
    step21=Path(readiness['lock']['step21_audit_path']).resolve()
    audited=read_json(step21)
    lock19=read_json(audited['step19_protocol_path'])
    ds=Path(lock19['dataset']).resolve()
    if not inside(ds,root/'datasets') or not ds.is_dir():stop('Dataset path invalid')
    manifest=ds/'tile_manifest.csv'
    if digest(manifest)!=saved['manifest_sha256']:stop('TRAIN manifest SHA drift')
    ledger=Path(saved['step13_held_csv']).resolve()
    if not inside(ledger,root/'reports'/'roboflow_sampler_proposal_step13') or digest(ledger)!=saved['step13_held_sha256']:
        stop('Step13 held-tile ledger SHA drift')
    held=step23b.held_names(read_csv(ledger))
    if {r['name'] for r in selected}&held:stop('UNCERTAIN held tile still in calibration plan')
    return {'plan_dir':folder,'plan_file':folder/'calibration_plan_step23b.json',
            'plan':saved,'script36':scripts[0],'script37':scripts[1],
            'checkpoint':ckpt,'dataset':ds,'selection':selected,'step13_file':ledger,
            'step21_audit_file':step21,'manifest_file':manifest}


def get_libs():
    try:
        import numpy as np
        import torch
        from torch import nn
        from PIL import Image
        return np,torch,nn,Image
    except ImportError as ex:stop('Missing numpy/torch/Pillow: '+str(ex))


def smoke_legacy(legacy,np,torch,nn):
    # Check exact legacy signed-magnitude rounding and clamp, including ties.
    inp=np.array([[[3,-3,1,-1,300,-300]]],dtype=np.int64)
    rounded=legacy.req_q24(inp,[legacy.Q//2],signed=True)
    if rounded.tolist()!=[[[2,-2,1,-1,127,-127]]]:
        stop('Legacy signed Q24 rounding/saturation contract violated: '+repr(rounded.tolist()))
    positive=legacy.req_q24(np.array([[[0,2,510]]],dtype=np.int64),[legacy.Q],signed=False)
    if positive.tolist()!=[[[0,2,255]]]:stop('Legacy U8 saturation mismatch')
    model=legacy.make_model(nn).eval()
    synthetic=[.05,.03,.02,.01,np.full(5,.02,dtype=np.float64)]
    params=legacy.build_quant_params(model,synthetic)
    arr=np.zeros((96,96),dtype=np.uint8)
    q=legacy.integer_forward(arr,params)
    if q.shape!=(5,24,24) or q.dtype!=np.int8:stop('Synthetic INT8 output invalid')
    score,box=legacy.decode_head(q,synthetic[4])
    if not (math.isfinite(score) and 0<=score<=1 and len(box)==4 and all(math.isfinite(z) for z in box)):
        stop('Legacy synthetic decoder invalid')
    return True


def load_selected_float(ckpt,legacy,root,torch,nn):
    try:raw=torch.load(str(ckpt),map_location='cpu',weights_only=True)
    except TypeError:stop('PyTorch must support weights_only=True')
    if tuple(raw.get('channels',[]))!=(6,10,14,14) or raw.get('source_data_variant')!='ROBOFLOW_V10_FOURTILE_V2':
        stop('Unexpected selected checkpoint architecture/dataset')
    model=legacy.make_model(nn).cpu().eval()
    model.load_state_dict(raw['model_state_dict'],strict=True)
    if any(not bool(torch.isfinite(p).all()) for p in model.parameters()):
        stop('Non-finite float model parameters')
    # Confirm the legacy module implements exactly the selected Step4 topology.
    step4=import_py(root/'tools'/'train_roboflow_c47_step4_pilot.py','step24_ref_step4')
    model4=step4.make_model(nn).cpu().eval()
    model4.load_state_dict(raw['model_state_dict'],strict=True)
    torch.manual_seed(4024)
    sample=torch.rand((1,1,96,96),dtype=torch.float32)
    with torch.inference_mode():
        a=model(sample);b=model4(sample)
    if tuple(a.shape)!=(1,5,24,24) or not bool(torch.allclose(a,b,rtol=0,atol=1e-5)):
        stop('Script36 model vs Step4 forward mismatch')
    return model


def calibration_run(root,ref,legacy,args):
    np,torch,nn,Image=get_libs()
    torch.set_num_threads(max(1,min(args.cpu_threads,torch.get_num_threads())))
    smoke_legacy(legacy,np,torch,nn)
    model=load_selected_float(ref['checkpoint'],legacy,root,torch,nn)
    paths=[]
    for s in ref['selection']:
        image=ref['dataset']/'images'/'train'/(s['name']+'.png')
        label=ref['dataset']/'labels'/'train'/(s['name']+'.txt')
        if not image.is_file() or not label.is_file():stop('Missing selected TRAIN tile/label '+s['name'])
        value=label.read_text(encoding='utf-8-sig').strip()
        if bool(value)!=(s['kind']=='positive') or len([l for l in value.splitlines() if l.strip()])>1:
            stop('TRAIN calibration tile polarity/GT count disagreement '+s['name'])
        paths.append(image)
    print('[TRAIN_CALIBRATION] START: 64 TRAIN tiles only, 48 POS / 16 NEG; source_groups='+str(ref['plan']['selection_source_groups']),flush=True)
    # EXACT frozen Script36 scale rule: max positive hidden activations (U8),
    # per-channel max(abs(head)) (S8); no VAL or TEST influence.
    scales,maxes=legacy.calibrate(model,paths,torch,Image)
    params=legacy.build_quant_params(model,scales)
    for i,n in enumerate(NAMES):
        p=params[n]
        oc=(6,10,14,14,5)[i]
        if p['weight'].dtype!=np.int8 or p['weight'].shape[0]!=oc:
            stop('Unexpected INT8 weight shape: '+n)
        if p['bias'].dtype!=np.int32 or p['mult'].dtype!=np.uint32 or (p['mult']==0).any():
            stop('Unexpected bias/Q24 multiplier: '+n)
        if not np.isfinite(p['weight_scale']).all() or not np.isfinite(np.asarray(p['scale_out'])).all():
            stop('Non-finite quant scale: '+n)
    # A few TRAIN-only spot checks: these are arithmetic sanity checks, not
    # quality measurements, and do not approve RTL or deployment.
    check_rows=[]
    with torch.inference_mode():
        for p in paths[:4]:
            raw=legacy.load_u8(p,Image)
            h=model(torch.from_numpy(raw.astype(np.float32)/255.0).view(1,1,96,96))
            iq=legacy.integer_forward(raw,params)
            fs,fb=legacy.decode_float(h)
            iscore,ibox=legacy.decode_head(iq,scales[4])
            check_rows.append({'train_tile':p.stem,'float_score':float(fs),'int8_score':float(iscore),
                               'float_vs_int8_same_top_cell':bool(int(h[0,0].flatten().argmax())==int(iq[0].argmax())),
                               'float_box':list(map(float,fb)),'int8_box':list(map(float,ibox))})
    # Create a separate output folder only after all 64 TRAIN inputs have been
    # read and numeric arrays calculated. No existing checkpoint is modified.
    outroot=root/'reports'/OUT_PARENT
    outroot.mkdir(parents=True,exist_ok=True)
    out=outroot/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=False,exist_ok=False)
    arrays={}
    for i,n in enumerate(NAMES):
        for k in ('weight','bias','mult','weight_scale'):
            arrays[n+'_'+k]=params[n][k]
        arrays[n+'_output_scale']=np.asarray(scales[i])
    npz=out/'INT8_Q24_PARAMETERS_STEP24_PC_ONLY_NOT_HEX.npz'
    np.savez_compressed(npz,**arrays)
    report={'status':'STEP24B_TRAIN_ONLY_PC_INT8_Q24_CALIBRATED_NOT_RTL_VERIFIED',
            'created_utc':datetime.now(timezone.utc).isoformat(),
            'selected_checkpoint':str(ref['checkpoint']),'selected_checkpoint_sha256':CKPT_SHA,
            'dataset_split_used_for_quantization':'TRAIN ONLY',
            'selection_positive':48,'selection_negative':16,'selection_source_groups':ref['plan']['selection_source_groups'],
            'plan_revision':'Step23B_EXCLUDES_ALL_8_UNCERTAIN',
            'selection_file':str(ref['plan_file']),'selection_sha256':digest(ref['plan_file']),
            'manifest_sha256':digest(ref['manifest_file']),
            'step13_held_csv_sha256':digest(ref['step13_file']),
            'step21_test_audit_sha256':digest(ref['step21_audit_file']),
            'script36_source_path':str(ref['script36']),'script36_sha256':SCRIPT36_SHA,
            'script37_source_path':str(ref['script37']),'script37_sha256':SCRIPT37_SHA,
            'step4_source_sha256':STEP4_SRC_SHA,
            'step23b_script_sha256':STEP23B_SHA,
            'old_step24_script_sha256':ORIGINAL_STEP24_SHA,
            'quantization':{'input':'U8 raw grayscale /255; zp=0',
              'weights':'S8 symmetric per-output-channel, np.rint, clamp -127..127',
              'bias':'I32 per-output-channel, np.rint',
              'activations':'U8 per-layer common max/255; max ReLU after Conv1-4; two maxpools',
              'head':'S8 per-output-channel max(abs(logit))/127',
              'requant':'Q24 unsigned multiplier, magnitude round half away from zero',
              'output':'5x24x24 signed INT8, per-head-channel output scale'},
            'activation_output_scales':{n:([float(x) for x in scales[4]] if i==4 else float(scales[i])) for i,n in enumerate(NAMES)},
            'multiplier_ranges':{n:[int(params[n]['mult'].min()),int(params[n]['mult'].max())] for n in NAMES},
            'weight_ranges':{n:[int(params[n]['weight'].min()),int(params[n]['weight'].max())] for n in NAMES},
            'integer_train_spot_checks':check_rows,
            'param_file':str(npz),'param_file_sha256':digest(npz),
            'test_scored_or_opened_again':False,'val_scored_or_opened':False,
            'int8_rtl_bit_exact':False,'rom_hex_generated':False,'fpga_deployed':False,
            'warning':'PC NumPy INTEGER REFERENCE ONLY; no VAL/TEST inference; independent golden/RTL verification required.'}
    (out/'calibration_report_step24b.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    with (out/'train_calibration_selection_step24b.csv').open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['name','kind','source_group','source_sha256']);w.writeheader();w.writerows(ref['selection'])
    (out/'README.txt').write_text('STEP24: TRAIN ONLY CALIBRATION; PC REFERENCE NOT BIT-EXACT OR FPGA-READY.\n'
          'DO NOT COPY THE NEW NPZ INTO LEGACY FPGA PROJECT.\n'
          'No TEST or VAL inference was performed. All golden verification is still pending.\n',encoding='utf-8')
    print('[INT8_PARAMS]',json.dumps({'param_sha256':report['param_file_sha256'],
              'head_scale_count':5,'multiplier_ranges':report['multiplier_ranges']},sort_keys=True))
    print('[TRAIN_SPOT_CHECKS]',json.dumps({'tiles':len(check_rows),
              'same_top1':sum(int(x['float_vs_int8_same_top_cell']) for x in check_rows)},sort_keys=True))
    print('[OUTPUT]',out)
    print('[HOLD] PC-only INT8/Q24 calibration; NO HEX, ROM, RTL, bit-exact or FPGA deployment; TEST/VAL untouched')


def self_test():
    import numpy as np
    import torch
    from torch import nn
    here=Path(__file__).resolve().parent
    src36=here/'36_calibrate_moderate_int8_q24_v1.py'
    if not src36.exists():
        # Local synthetic check without assuming where the user's legacy source resides.
        z=np.array([-3,-1,0,1,3],dtype=np.int64)
        m=(np.abs(z)*(1<<23)+(1<<23))>>24
        assert np.array([-2,-1,0,1,2]).tolist()==np.where(z<0,-m,m).tolist()
    else:
        src=import_py(src36,'step24_synthetic_legacy36')
        smoke_legacy(src,np,torch,nn)
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp)/'test.csv'
        p.write_text('a,b\n1,2\n',encoding='utf-8')
        assert read_csv(p)==[{'a':'1','b':'2'}]
    print('[PASS] STEP24B synthetic signed Q24 magnitude rounding + plan table reader')
    print('[SAFE] No real TRAIN/VAL/TEST image or checkpoint read; no project files written')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    for m in ('self-test','preflight','smoke-test','calibrate'):
        group.add_argument('--'+m,action='store_true')
    parser.add_argument('--plan-dir',type=Path)
    parser.add_argument('--cpu-threads',type=int,default=4)
    args=parser.parse_args()
    if args.self_test:return self_test()
    if args.plan_dir is None:parser.error('--plan-dir required except for --self-test')
    if not 1<=args.cpu_threads<=32:parser.error('cpu-threads must be 1..32')
    root=Path(__file__).resolve().parents[1]
    ctx=verified_plan(root,args.plan_dir)
    print('[PASS] STEP24B Step23B/23/22/21 immutable provenance + Step4 SHA verified')
    print('[CALIBRATION_SELECTION]',json.dumps({'train':64,'positive':48,'negative':16,'source_groups':ctx['plan']['selection_source_groups'],'held_uncertain_overlap':0},sort_keys=True))
    print('[ARITHMETIC_SOURCE]',json.dumps({'Script36':SCRIPT36_SHA,'Script37':SCRIPT37_SHA,'Step4':STEP4_SRC_SHA},sort_keys=True))
    if args.preflight:
        print('[SAFE] No image pixels, TRAIN/VAL/TEST labels, parameters or output files written/read')
        return
    legacy=import_py(ctx['script36'],'step24_frozen_script36')
    np,torch,nn,Image=get_libs()
    torch.set_num_threads(max(1,min(args.cpu_threads,torch.get_num_threads())))
    smoke_legacy(legacy,np,torch,nn)
    print('[PASS] STEP24B exact legacy Script36 Q24/INT8 decoder synthetic smoke')
    if args.smoke_test:
        print('[SAFE] No real image pixels, model checkpoint deserialized or output files written')
        return
    calibration_run(root,ctx,legacy,args)


if __name__=='__main__':
    try:main()
    except (RuntimeError,ValueError,KeyError,TypeError,OverflowError,AssertionError,OSError,ImportError) as e:
        print('[STOP]',type(e).__name__+':',e,file=sys.stderr)
        sys.exit(1)
