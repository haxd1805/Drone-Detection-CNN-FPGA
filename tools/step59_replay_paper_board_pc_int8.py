#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""STEP59: exact Step57 paper UAV RAW/tile replay through frozen Step4 INT8 on PC.

Compare all four PC candidate payloads with physical Step57 Q packet and NMS.
This is a read-only diagnostic. It does not change training, ROM, RTL or bitstreams.

Examples (OSS CAD Suite):
  py tools\step59_replay_paper_board_pc_int8.py --self-test
  py tools\step59_replay_paper_board_pc_int8.py --preflight --capture-dir "...\reports\board_hw_trace_step57\capture02"
  py tools\step59_replay_paper_board_pc_int8.py --replay --capture-dir "...\reports\board_hw_trace_step57\capture02"
"""
from __future__ import annotations
import argparse, hashlib, json, sys, importlib.util, csv
from datetime import datetime
from pathlib import Path
import numpy as np

BUILD='STEP59_PAPER_UAV_STEP57_PC_INT8_CANDIDATES_20261030'
FRAME_SHA='6413818dc542af195864573744e7f32c882562bdf7d060dda13d5418f8279587'
FRAME_SUM=3710457
MODEL_SHA='9f86cbbe6b8499a36ad9de5b9937fd9f56dfa138e6e5bd4d66bb738864208444'
SCRIPT36_SHA='5945731795bbdf549135504036bce72b0efc3f08c9cc82d8391cb0d6cf6d5232'
BOARD_Q_BUILD='STEP57_STEP51_HARDWARE_NMS_UART_TRACE_20261030'
DEST='roboflow_c47_paper_board_pc_replay_step59'
OFFSETS=((0,0),(64,0),(0,24),(64,24))
EXPECTED_BOARD=[
 {'tile':0,'detected':True,'score_q8':227,'box_frame':[55,47,85,69]},
 {'tile':1,'detected':True,'score_q8':202,'box_frame':[67,50,97,74]},
 {'tile':2,'detected':True,'score_q8':227,'box_frame':[55,47,85,69]},
 {'tile':3,'detected':True,'score_q8':202,'box_frame':[67,50,97,74]},
]
EXPECTED_BOARD_NMS=[
 {'tile':0,'score_q8':227,'box_frame':[55,47,85,69]},
 {'tile':2,'score_q8':227,'box_frame':[55,47,85,69]},
]
EXPECTED_PC_NMS=[
 {'tile':0,'score_q8':227,'box_frame':[55,47,85,69]},
 {'tile':1,'score_q8':202,'box_frame':[67,50,97,74]},
]
class Stop(RuntimeError):pass

def need(ok,msg):
    if not ok:raise Stop(msg)

def sha(data):return hashlib.sha256(data).hexdigest()
def fsha(p):return sha(Path(p).read_bytes())
def emit(tag,data):print(f'[{tag}]',json.dumps(data,sort_keys=True,ensure_ascii=False),flush=True)

def normalize_candidate(c):
    b=c.get('box_frame',c.get('box'))
    if not c['detected']:
        need(b is None or (isinstance(b,list) and len(b)==4), 'Malformed empty candidate box')
        b=None
    else:
        need(isinstance(b,list) and len(b)==4 and all(type(v)==int for v in b),'Malformed candidate box')
    return {'tile':int(c['tile']),'detected':bool(c['detected']),
            'score_q8':int(c['score_q8']),'box_frame':b}

def normalize_result(c):
    b=c.get('box_frame',c.get('box'))
    need(isinstance(b,list) and len(b)==4 and all(type(v)==int for v in b),'Malformed result box')
    return {'tile':int(c['tile']),'score_q8':int(c['score_q8']),'box_frame':b}

def capture(folder):
    folder=Path(folder).resolve()
    need(folder.is_dir() and not folder.is_symlink(),'Capture dir missing: '+str(folder))
    jf=folder/'step57_board_debug_capture.json'
    need(jf.is_file() and not jf.is_symlink(),'Missing Step57 debug JSON: '+str(jf))
    meta=json.loads(jf.read_text(encoding='utf-8-sig'))
    need(meta.get('build')==BOARD_Q_BUILD and meta.get('fpga_board_debug_capture') is True,
         'Not an actual Step57 board debug capture')
    need(meta.get('capture_sha256')==FRAME_SHA and meta.get('capture_sum32')==FRAME_SUM,
         'Not the paper UAV capture 641381...; STOP rather than mix snapshots')
    fb=(folder/'snapshot_gray160x120.raw').read_bytes()
    need(len(fb)==19200 and sha(fb)==FRAME_SHA and sum(fb)==FRAME_SUM,
         'Physical RAW image hash/size/sum mismatch')
    frame=np.frombuffer(fb,dtype=np.uint8).reshape(120,160)
    rawtiles=[]
    mt=meta.get('tiles')
    need(isinstance(mt,list) and len(mt)==4,'Step57 JSON must contain four tile records')
    for i,(x,y) in enumerate(OFFSETS):
        path=folder/f'tile{i}_input_u8.raw'
        need(path.is_file() and not path.is_symlink(),'Missing original tile '+str(i))
        b=path.read_bytes()
        crop=frame[y:y+96,x:x+96].copy()
        need(len(b)==9216 and b==crop.tobytes(),f'Tile{i} does not exactly match RAW frame crop')
        need(mt[i].get('tile')==i and mt[i].get('sha256')==sha(b) and mt[i].get('sum32')==sum(b),
             f'Tile{i} mismatches original Step57 JSON SHA/sum')
        rawtiles.append(crop)
    q=meta.get('decoded_Q',{})
    need(q.get('mask')==15 and q.get('cand_pulses')==4 and q.get('race')==0,
         'Board Q candidate events incomplete or raced')
    need(q.get('result_pulses')==2 and q.get('result_edges')==2 and q.get('latched_count')==2,
         'Board Q result counters differ from this captured frame')
    need(meta.get('legacy_count')==2 and meta.get('q_latched_count_matches_F') is True,
         'F and Q count mismatch')
    bc=[normalize_candidate(v) for v in q['candidates']]
    bn=[normalize_result(v) for v in q['results'][:q['result_edges']]]
    need(bc==EXPECTED_BOARD and bn==EXPECTED_BOARD_NMS,
         'Board Q is not the frozen Step58 paper capture; do not substitute other frame')
    emit('CAPTURE_PASS',{'frame_sha256':sha(fb),'frame_sum32':sum(fb),'tiles_exact':4,
         'json_sha256':fsha(jf),'board_cand_pulses':4,'board_result_edges':2,'race':0})
    return meta,frame,rawtiles,bc,bn,jf

def reference(root,npzarg,numericarg):
    fn=root/'tools'/'step44_replay_v6_camera_step4_int8_bbox.py'
    need(fn.is_file(),'Missing original Step44 Python in tools: '+str(fn))
    spec=importlib.util.spec_from_file_location('step59_locked_step44',str(fn))
    need(spec and spec.loader,'Cannot import Step44 replay')
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    for nm in ('find_npz','find_numeric_script','load_params','load_legacy','make_luts','rtl_candidate','nms_rtl'):
        need(hasattr(mod,nm),'Step44 missing required reference function '+nm)
    npz=mod.find_npz(root,npzarg)
    numeric=mod.find_numeric_script(root,numericarg)
    need(fsha(npz)==MODEL_SHA and fsha(numeric)==SCRIPT36_SHA,'Locked Step4 NPZ or Script36 SHA differs')
    emit('MODEL_FROZEN_PASS',{'npz_sha256':fsha(npz),'script36_sha256':fsha(numeric),'step44_sha256':fsha(fn)})
    return mod,npz,numeric

def preflight(root,args):
    rp=(root/'reports').resolve()
    need(root.name=='UAV_CNN_RETRAIN_V2' and rp.is_dir(), 'Expected UAV_CNN_RETRAIN_V2 project with reports')
    need(args.capture_dir is not None,'Required --capture-dir with exact Step57 paper capture')
    cd=Path(args.capture_dir).resolve()
    need(cd.is_relative_to(rp),'Capture must be located under project reports')
    inp=capture(cd)
    ref=reference(root,args.npz,args.numeric_script)
    return inp,ref

def replay(root,inp,ref):
    from PIL import Image,ImageDraw
    meta,frame,tiles,board_cands,board_results,jf=inp
    s44,npz,numeric=ref
    params,scales=s44.load_params(np,npz)
    model=s44.load_legacy(numeric)
    luts=s44.make_luts(scales)
    pc=[];rows=[]
    for i,tile in enumerate(tiles):
        head=model.integer_forward(tile,params)
        need(head.shape==(5,24,24) and head.dtype==np.int8,
             'Frozen CNN output bad shape/dtype: tile '+str(i))
        cell=int(np.argmax(head[0].reshape(-1)))
        gy,gx=divmod(cell,24)
        raw5=[int(head[k,gy,gx]) for k in range(5)]
        c=s44.rtl_candidate(i,raw5,gx,gy,luts)
        row=normalize_candidate(c)
        pc.append(row)
        detail={'tile':i,'head_sha256':sha(head.tobytes()),'input_sha256':sha(tile.tobytes()),
                'top1_cell':cell,'gx':gx,'gy':gy,'raw_s8':raw5,
                'pc':row,'board':board_cands[i],'exact_candidate':row==board_cands[i]}
        rows.append(detail)
        emit('PC_BOARD_TILE_COMPARE',detail)
    pc_nms=[normalize_result(x) for x in s44.nms_rtl(pc)]
    # Compare PC NMS against frozen Step58 result and board Q. If PC differs, stop calling CNN 'proven'.
    matched=[x['exact_candidate'] for x in rows]
    report={'build':BUILD,'frame_sha256':FRAME_SHA,'frame_sum32':FRAME_SUM,
            'board_debug_json_sha256':fsha(jf),'npz_sha256':fsha(npz),'numeric_script_sha256':fsha(numeric),
            'candidate_match_mask':matched,'candidate_matches':sum(matched),
            'pc_candidates':pc,'board_candidates':board_cands,
            'pc_nms':pc_nms,'board_nms':board_results,
            'expected_step58_pc_nms':EXPECTED_PC_NMS,
            'pc_nms_matches_step58':pc_nms==EXPECTED_PC_NMS,
            'pc_nms_matches_board':pc_nms==board_results,
            'test_reopened':False,'gowin_modified':False,'rtl_modified':False}
    dest=root/'reports'/DEST/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    dest.mkdir(parents=True,exist_ok=False)
    (dest/'step59_pc_board_candidates.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    with (dest/'step59_per_tile.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=('tile','head_sha256','input_sha256','top1_cell','gx','gy','raw_s8','exact_candidate','pc','board'))
        w.writeheader();w.writerows(rows)
    im=Image.fromarray(frame,'L').convert('RGB');d=ImageDraw.Draw(im)
    for c in pc_nms:
        d.rectangle(tuple(c['box_frame']),outline=(255,0,0),width=2)
        x,y,*_=c['box_frame']
        d.text((x,max(0,y-9)),f"PC T{c['tile']} {c['score_q8']}",fill=(255,0,0))
    im.save(dest/'step59_pc_nms_overlay.png')
    emit('STEP59_COMPARE',{'candidate_matches':sum(matched),'out_of':4,
           'pc_nms':pc_nms,'board_nms':board_results,
           'pc_nms_matches_step58':pc_nms==EXPECTED_PC_NMS,
           'pc_nms_matches_board':pc_nms==board_results})
    print('[OUTPUT]',dest,flush=True)
    if len(pc_nms)!=len(EXPECTED_PC_NMS) or pc_nms!=EXPECTED_PC_NMS:
        print('[HOLD] Frozen PC model does not reproduce Step58 expected candidates/NMS; inspect PC model outputs',flush=True)
    elif sum(matched)==4:
        print('[PASS] STEP59 4/4 frozen PC INT8 candidate payloads match exact Step57 physical board Q',flush=True)
        print('[HOLD] NMS board trace differs despite identical candidate payload values; test integrated NMS signal timing/state next',flush=True)
    else:
        print('[HOLD] Some PC candidate payloads differ from FPGA; investigate CNN/decoder for these tiles BEFORE attributing all errors to NMS',flush=True)
    print('[SAFE] Existing capture, Step4 NPZ, Script36, ROM, RTL, bitstream, TRAIN/VAL/TEST unchanged',flush=True)

def self_test():
    import tempfile
    with tempfile.TemporaryDirectory(prefix='step59_self_') as t:
        folder=Path(t)
        b=bytes((i*31)%256 for i in range(19200))
        frame=np.frombuffer(b,dtype=np.uint8).reshape(120,160)
        (folder/'snapshot_gray160x120.raw').write_bytes(b)
        tiles=[]
        for i,(x,y) in enumerate(OFFSETS):
            tb=frame[y:y+96,x:x+96].tobytes()
            (folder/f'tile{i}_input_u8.raw').write_bytes(tb)
            tiles.append({'tile':i,'sha256':sha(tb),'sum32':sum(tb)})
        obj={'build':BOARD_Q_BUILD,'fpga_board_debug_capture':True,
             'capture_sha256':FRAME_SHA,'capture_sum32':FRAME_SUM,
             'tiles':tiles,'legacy_count':2,'q_latched_count_matches_F':True,
             'decoded_Q':{'cand_pulses':4,'result_pulses':2,'result_edges':2,
                          'latched_count':2,'mask':15,'race':0,
                          'candidates':[dict(x,box=x['box_frame']) for x in EXPECTED_BOARD],
                          'results':[dict(x,box=x['box_frame']) for x in EXPECTED_BOARD_NMS]}}
        (folder/'step57_board_debug_capture.json').write_text(json.dumps(obj),encoding='utf-8')
        try:capture(folder)
        except Stop:pass
        else:raise Stop('Synthetic wrong frame erroneously accepted')
        need([normalize_candidate(dict(x,box=x['box_frame'])) for x in EXPECTED_BOARD]==EXPECTED_BOARD,
             'Board decode mismatch')
        need([normalize_result(dict(x,box=x['box_frame'])) for x in EXPECTED_BOARD_NMS]==EXPECTED_BOARD_NMS,
             'Result decode mismatch')
        need(EXPECTED_BOARD_NMS[0]==EXPECTED_PC_NMS[0] and EXPECTED_BOARD_NMS[1]!=EXPECTED_PC_NMS[1],
             'False agreement with board NMS in self-test')
    print('[PASS] STEP59 SELFTEST: candidate decoder, NMS divergence contract, negative wrong-RAW/manifest check')
    print('[SAFE] Synthetic-only; frozen model and board untouched')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    m=p.add_mutually_exclusive_group(required=True)
    for flag in ('self-test','preflight','replay'):m.add_argument('--'+flag,action='store_true')
    p.add_argument('--capture-dir',type=Path)
    p.add_argument('--npz',type=Path)
    p.add_argument('--numeric-script',type=Path)
    p.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1])
    a=p.parse_args()
    if a.self_test:self_test();return
    root=a.root.resolve()
    inp,ref=preflight(root,a)
    if a.preflight:
        print('[PASS] STEP59 PREFLIGHT exact physical paper RAW+4 tiles and frozen Step4 model verified; NO inference')
        return
    replay(root,inp,ref)

if __name__=='__main__':
    try:main()
    except (Stop,OSError,KeyError,ValueError,ImportError) as e:
        print('[STOP] STEP59 '+str(e),file=sys.stderr)
        sys.exit(2)
