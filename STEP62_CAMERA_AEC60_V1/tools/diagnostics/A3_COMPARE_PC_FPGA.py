#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A3: freeze/check model provenance, replay UART raw tiles on FP32/INT8 PC,
compare per-tile INT8 candidates with real FPGA Q telemetry. READ ONLY.

Uses existing ORIGINAL numerical modules (STEP44 + Script36), not an invented CNN.
No training, no TEST dataset use, no FPGA programming or source edits.
"""
from __future__ import annotations
import argparse, csv, hashlib, importlib.util, json, math, re, sys
from pathlib import Path

CKPT_SHA='e131320a4673d2469108559638d280c2bdc572d96aec7fbce56624781d974960'
# NPZ provenance is verified against ALL 15 deployed ROM HEX files below; no guessed SHA.
NUMERIC_SHA='5945731795bbdf549135504036bce72b0efc3f08c9cc82d8391cb0d6cf6d5232'
SHAPES={'conv1':(6,1,3,3),'conv2':(10,6,3,3),'conv3':(14,10,3,3),
        'conv4':(14,14,3,3),'head':(5,14,1,1)}
OFFSETS=((0,0),(64,0),(0,24),(64,24))
Q_PATTERN=re.compile(r'^Q=([0-9A-Fa-f]{6}):([0-9A-Fa-f]{44}):([0-9A-Fa-f]{44})$')


def file_sha(p):
    sha=hashlib.sha256()
    with open(p,'rb') as f:
        for part in iter(lambda:f.read(1024*1024),b''): sha.update(part)
    return sha.hexdigest()


def require(v, why):
    if not v:raise RuntimeError(why)


def find_path(explicit, globbing, label):
    if explicit:
        p=Path(explicit).resolve();require(p.is_file(),label+' file missing: '+str(p));return p
    options=[p for p in globbing if p.is_file()]
    unique=sorted(set(p.resolve() for p in options))
    require(len(unique)==1,f'{label} files found: {len(unique)}; supply explicit --{label} PATH')
    return unique[0]


def import_script(p, name):
    spec=importlib.util.spec_from_file_location(name,str(p))
    require(spec and spec.loader,'Cannot load python source: '+str(p))
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    return mod


def parse_q(line):
    m=Q_PATTERN.fullmatch(str(line or ''))
    require(m is not None, 'Malformed or absent Q= diagnostic packet; cannot compare four tiles')
    h,cands,results=m.groups()
    mask,pulses,result_pulses,edges,count,race=[int(i,16) for i in h]
    cand=[];nondetected=[]
    for i in range(4):
        t=cands[11*i:11*(i+1)]
        valid=int(t[0],16)
        b=[int(t[j:j+2],16) for j in (1,3,5,7,9)]
        if valid:cand.append(dict(tile=i,score_q8=b[0],box_frame=b[1:]))
        else:nondetected.append(i)
    kept=[]
    for k in range(min(4,result_pulses)):
        t=results[11*k:11*(k+1)]
        if int(t[1:3],16):
            kept.append(dict(tile=int(t[0],16),score_q8=int(t[1:3],16),
                             box_frame=[int(t[j:j+2],16) for j in (3,5,7,9)]))
    return dict(mask=mask,cand_pulses=pulses,result_pulses=result_pulses,
                result_edges=edges,latched_count=count,race=race,candidates=cand,
                missing_tiles=nondetected,results=kept)


def read_words(path,count):
    vals=path.read_text(encoding='ascii').splitlines()
    require(len(vals)==count,'Wrong HEX word count: '+str(path))
    require(all(re.fullmatch('[0-9a-fA-F]{8}',v) for v in vals),'Wrong HEX format: '+str(path))
    return [int(v,16) for v in vals]


def check_rom(np,params,src):
    # Independent readback according to frozen Step36 packed-output-channel map.
    passed={}
    for name,shape in SHAPES.items():
        oc,ic,kh,kw=shape;taps=kh*kw;n=((oc+3)//4)*ic*taps
        ws=read_words(src/'rom'/f'{name}_weights_i8_packed4.hex',n)
        bs=read_words(src/'rom'/f'{name}_bias_i32.hex',oc)
        ms=read_words(src/'rom'/f'{name}_requant_mult_q24.hex',oc)
        w=params[name]['weight'];b=params[name]['bias'];mult=params[name]['mult']
        require(tuple(w.shape)==shape and w.dtype==np.int8,'Malformed NPZ weight: '+name)
        for o in range(oc):
            for c in range(ic):
                for yy in range(kh):
                    for xx in range(kw):
                        addr=((o//4)*ic+c)*taps+yy*kw+xx
                        actual=(ws[addr]>>(8*(o%4)))&255
                        expected=int(w[o,c,yy,xx])&255
                        require(actual==expected,f'DEPLOYMENT MISMATCH: {name} weights o{o} c{c} y{yy} x{xx}')
        for i in range(oc):
            require(bs[i]==(int(b[i])&0xffffffff),f'DEPLOYMENT MISMATCH: {name} bias{i}')
            require(ms[i]==int(mult[i]),f'DEPLOYMENT MISMATCH: {name} Q24 multiplier{i}')
        if oc%4:
            for c in range(ic):
                for t in range(taps):
                    addr=(((oc-1)//4)*ic+c)*taps+t
                    for lane in range(oc%4,4):
                        require(((ws[addr]>>(8*lane))&255)==0,'Nonzero padding lane '+name)
        passed[name]=dict(weights=int(w.size),packed_words=n,biases=oc,multipliers=oc)
    return passed


def read_luts(src):
    out={}
    for x in ('obj','tx','ty','tw','th'):
        p=src/'lut'/f'sigmoid_{x}.hex'
        words=p.read_text(encoding='ascii').split()
        require(len(words)==256 and all(re.fullmatch('[0-9a-fA-F]{2}',w) for w in words),
                'Invalid FPGA LUT '+str(p))
        out[x]=bytes(int(v,16) for v in words)
    return out


def identify(a,root):
    retrain=root.parent
    require(root.name=='STEP62_CAMERA_AEC60_V1' and root.joinpath('gowin_project').is_dir(),
            'This script must run in STEP62_CAMERA_AEC60_V1')
    top=root/'gowin_project'/'UAV_CNN_PRIMER25K_V2_BOARD_STEP4'/'src'
    require(top.is_dir(),'Gowin src missing')
    npz=find_path(a.npz,(retrain/'reports').glob('roboflow_c47_step4_int8_train_calibration_step24b/*/INT8_Q24_PARAMETERS_STEP24_PC_ONLY_NOT_HEX.npz'),'npz')
    numeric=find_path(a.numeric,[retrain/'training'/'baseline_from_V6_1'/'scripts'/'36_calibrate_moderate_int8_q24_v1.py',
                                 retrain/'tools'/'36_calibrate_moderate_int8_q24_v1.py'],'numeric')
    step44=find_path(a.step44,[retrain/'tools'/'step44_replay_v6_camera_step4_int8_bbox.py'],'step44')
    ckpt=None
    if a.mode=='both':
        paths=list((retrain/'training').glob('**/model_best_val_ap50.pth'))+list((retrain/'reports').glob('**/model_best_val_ap50.pth'))
        if a.checkpoint:
            ckpt=find_path(a.checkpoint,[], 'checkpoint')
        else:
            match=[p for p in paths if p.is_file() and file_sha(p)==CKPT_SHA]
            ckpt=find_path(None,match,'checkpoint')
    for path,sha,name in ((numeric,NUMERIC_SHA,'original Script36'),):
        actual=file_sha(path)
        require(actual==sha,f'{name} SHA mismatch; got={actual}, expected={sha}. HOLD; do not substitute')
    if ckpt:
        actual=file_sha(ckpt)
        require(actual==CKPT_SHA,f'FP32 checkpoint SHA mismatch: {actual}. HOLD')
    return dict(npz=npz,numeric=numeric,step44=step44,checkpoint=ckpt,src=top)


def maybe_environment():
    try:
        import numpy as np
    except ImportError as e:raise RuntimeError('Missing NumPy. Use project Python environment with NumPy: '+str(e))
    return np


def preload(root,a):
    paths=identify(a,root)
    np=maybe_environment()
    orig=import_script(paths['step44'],'diagnostic_original_step44')
    require(hasattr(orig,'load_params') and hasattr(orig,'rtl_candidate'),'Original Step44 lacks required API')
    params,scales=orig.load_params(np,paths['npz'])
    chk=check_rom(np,params,paths['src'])
    luts=read_luts(paths['src'])
    legacy=import_script(paths['numeric'],'diagnostic_original_script36')
    require(hasattr(legacy,'integer_forward'),'Original Script36 lacks integer_forward')
    print('[PASS] INT8 NPZ matches all 15 deployed ROM HEX (weights, bias, Q24 mult)')
    print('[ROM]',json.dumps(chk,sort_keys=True))
    print('[LUT] Loaded five actual 256-byte STEP62 LUT files')
    model=None;torch=None
    if a.mode=='both':
        try:
            import torch
        except ImportError as e:raise RuntimeError('PyTorch missing from this Python; required for FP32 '+str(e))
        from torch import nn
        raw=torch.load(str(paths['checkpoint']),map_location='cpu',weights_only=True)
        require(tuple(raw.get('channels',()))==(6,10,14,14) and
                raw.get('source_data_variant')=='ROBOFLOW_V10_FOURTILE_V2','FP32 model identity mismatch')
        require(hasattr(legacy,'make_model'),'Script36 lacks make_model')
        model=legacy.make_model(nn).cpu().eval()
        model.load_state_dict(raw['model_state_dict'],strict=True)
        torch.set_num_threads(min(4,torch.get_num_threads()))
        print('[PASS] Verified and loaded frozen Step4 Epoch1 FP32 checkpoint')
    return paths,np,orig,params,scales,luts,legacy,model,torch


def compare_frame(path,ctx,limit):
    paths,np,orig,params,scales,luts,legacy,model,torch=ctx
    d=json.loads((path/'board_packet.json').read_text(encoding='utf-8-sig'))
    board=parse_q(d.get('q'))
    require(board['mask']==15 and board['cand_pulses']==4 and board['race']==0,
            'FPGA Q telemetry incomplete/raced: '+str(path))
    raw=(path/'gray160x120.raw').read_bytes()
    require(len(raw)==19200 and sum(raw)==int(d['checksum']), 'Bad RAW checksum '+str(path))
    frame=np.frombuffer(raw,dtype=np.uint8).reshape((120,160))
    candidates=[];float_recs=[];mismatches=[];per_tile=[]
    for i,(xx,yy) in enumerate(OFFSETS):
        tile=frame[yy:yy+96,xx:xx+96].copy()
        saved=(path/f'tile{i}_96x96_u8.raw').read_bytes()
        require(saved==tile.tobytes(),f'A2 saved tile {i} not exact frame crop')
        head=legacy.integer_forward(tile,params)
        require(tuple(head.shape)==(5,24,24) and head.dtype==np.int8,'Wrong PC INT8 head')
        idx=int(np.argmax(head[0].reshape(-1)))
        gy,gx=divmod(idx,24)
        raw5=[int(head[k,gy,gx]) for k in range(5)]
        candidate=orig.rtl_candidate(i,raw5,gx,gy,luts)
        actual=next((x for x in board['candidates'] if x['tile']==i),None)
        pc_hit=bool(candidate['detected']);board_hit=actual is not None
        match=(not pc_hit and not board_hit) or (pc_hit and board_hit and
               int(actual['score_q8'])==int(candidate['score_q8']) and
               actual['box_frame']==candidate['box_frame'])
        if not match:mismatches.append(i)
        entry=dict(tile=i,raw5=raw5,cell=[gx,gy],int8_candidate=candidate,
                   board_candidate=actual,exact_match=match,
                   int8_head_sha256=hashlib.sha256(head.tobytes()).hexdigest())
        if model is not None:
            with torch.inference_mode():
                out=model(torch.from_numpy(tile.astype(np.float32)/255.0).view(1,1,96,96))
                require(tuple(out.shape)==(1,5,24,24),'Wrong FP32 output shape')
                flat=out[0,0].reshape(-1)
                fi=int(flat.argmax().item());fy,fx=divmod(fi,24)
                v=[float(out[0,k,fy,fx].item()) for k in range(5)]
                s=1/(1+math.exp(-max(-70,min(70,v[0]))))
                sig=lambda z:1/(1+math.exp(-max(-70,min(70,z))))
                tx,ty,tw,th=[sig(z) for z in v[1:]]
                xc=4*(fx+tx);yc=4*(fy+ty);ww=96*tw;hh=96*th
                ox,oy=OFFSETS[i]
                bbox=[max(0,xc-ww/2)+ox,max(0,yc-hh/2)+oy,
                      min(95,xc+ww/2)+ox,min(95,yc+hh/2)+oy]
                entry['fp32']=dict(cell=[fx,fy],objectness=s,detected=s>=0.5,
                                   box_frame_continuous=bbox,raw_head_at_top1=v,
                                   same_detection_as_int8=bool(s>=0.5)==pc_hit)
        per_tile.append(entry)
        candidates.append(candidate)
    return dict(name=path.name,frame_sha256=hashlib.sha256(raw).hexdigest(),
                matched_tiles=4-len(mismatches),mismatched_tiles=mismatches,
                board_result=board['results'],board_result_count=board['latched_count'],
                board_Q_valid=True,per_tile=per_tile)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[2])
    ap.add_argument('--inputs',default='reports/diagnostics_a2_v1/inputs')
    ap.add_argument('--out',default='reports/diagnostics_a3_v1')
    ap.add_argument('--mode',choices=['int8','both'],default='both')
    ap.add_argument('--npz',type=Path)
    ap.add_argument('--numeric',type=Path)
    ap.add_argument('--checkpoint',type=Path)
    ap.add_argument('--step44',type=Path)
    ap.add_argument('--preflight',action='store_true')
    ap.add_argument('--limit',type=int,default=2,help='Default smoke-test on two captures; use 0 to run all')
    ap.add_argument('--self-test',action='store_true')
    args=ap.parse_args()
    if args.self_test:
        q='Q=F41110:0040000000018057156C270030000000001800000000:18057156C27000000000000000000000000000000000'
        data=parse_q(q)
        assert data['mask']==15 and data['cand_pulses']==4 and data['latched_count']==1
        assert data['candidates'][0]['tile']==1 and data['candidates'][0]['box_frame']==[87,21,108,39]
        assert data['results'][0]['score_q8']==128
        print('[PASS] A3 SELFTEST real Q packet decoded; no model files opened')
        return
    root=args.root.resolve();input_dir=(root/args.inputs).resolve();out=(root/args.out).resolve()
    require(input_dir.is_dir(),'A2 inputs missing: '+str(input_dir))
    paths=sorted(p for p in input_dir.iterdir() if p.is_dir())
    require(paths,'No A2 inputs')
    ctx=preload(root,args)
    print('[PROVENANCE]',json.dumps({k:str(v) for k,v in ctx[0].items() if k!='src'},indent=2))
    if args.preflight:
        print('[PASS] A3 PREFLIGHT: NPZ vs physical ROM exact; FPGA LUT loaded; numeric implementation hash and FP32 checkpoint hash checked (if both); no inference')
        return
    if args.limit<0:raise RuntimeError('Limit must be nonnegative')
    subset=paths if not args.limit else paths[:args.limit]
    require(not out.exists(),'Output already exists; choose a new --out to preserve previous results')
    report=[]
    for idx,p in enumerate(subset,1):
        item=compare_frame(p,ctx,args.limit)
        report.append(item)
        print(f'[A3 {idx}/{len(subset)}] {p.name} exact tiles={item["matched_tiles"]}/4, mismatches={item["mismatched_tiles"]}',flush=True)
    out.mkdir(parents=True,exist_ok=False)
    result={'build':'A3_PC_FPGA_FROZEN_V1','mode':args.mode,'compared_frames':len(subset),
            'compared_tiles':len(subset)*4,
            'mismatched_tiles':sum(len(x['mismatched_tiles']) for x in report),
            'board_and_PC_candidates_compared':True,
            'fp32_checkpoint_loaded':args.mode=='both',
            'note':'Identical tile inputs. Candidate agreement is before NMS. FP32 predictions are continuous, not RTL bit-exact.',
            'model_files':{k:dict(path=str(v),sha256=file_sha(v)) for k,v in ctx[0].items() if k!='src' and v is not None},
            'details':report}
    (out/'pc_vs_fpga_candidates.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    with (out/'per_tile_compare.csv').open('w',newline='',encoding='utf-8-sig') as fo:
        w=csv.writer(fo);w.writerow(['frame','tile','PC_INT8_detected','PC_INT8_score_q8','PC_INT8_box','FPGA_detected','FPGA_score_q8','FPGA_box','candidate_exact_match','FP32_detected','FP32_objectness','FP32_box_continuous','FP32_vs_INT8_detection_match'])
        for item in report:
            for t in item['per_tile']:
                cand=t['int8_candidate'];board=t['board_candidate']; fp=t.get('fp32',{})
                w.writerow([item['name'],t['tile'],int(bool(cand['detected'])),cand['score_q8'],json.dumps(cand['box_frame']),
                            int(board is not None),board['score_q8'] if board else '',json.dumps(board['box_frame']) if board else '',
                            int(t['exact_match']),int(fp['detected']) if fp else '',round(fp['objectness'],6) if fp else '',
                            json.dumps(fp['box_frame_continuous']) if fp else '',
                            int(fp['same_detection_as_int8']) if fp else ''])
    with (out/'frame_agreement.csv').open('w',newline='',encoding='utf-8-sig') as fo:
        w=csv.writer(fo);w.writerow(['frame','tiles_compared','matching_tiles','mismatched_tiles'])
        for row in report:w.writerow([row['name'],4,row['matched_tiles'],','.join(map(str,row['mismatched_tiles']))])
    print('[OUTPUT]',out)
    if result['mismatched_tiles']:
        print('[HOLD] INT8 PC and FPGA differ in candidate(s). Investigate quant/RTL/path before retraining.')
    else:
        print('[PASS] On selected captures, INT8 PC candidates match FPGA Q before NMS; FP32 result stored if requested.')
    print('[SAFE] No original model, RTL, ROM, Gowin, TEST or capture modified')

if __name__=='__main__':
    try:main()
    except Exception as exc:print('[HOLD] A3:',str(exc),file=sys.stderr);sys.exit(2)
