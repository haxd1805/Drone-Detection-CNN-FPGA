#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Script42: decode frozen Moderate S8 Head and estimate sequential 4-tile cycles.

Reads C38 scale contract, C41 golden Head HEX, and frozen C36 PC reference.
Does NOT run Icarus, infer Validation/Test, change any RTL/ROM, or certify FPGA speed.
C41 bit-exact PASS must separately be checked in the user's Icarus console log.
"""
from __future__ import annotations
import argparse
import hashlib
import importlib.util
import json
import math
import re
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
C36=ROOT/'training/reports/milestone_D_int8_calibration_36'
C38=ROOT/'training/reports/milestone_D_candidate_ROM_38'
C39=ROOT/'training/reports/milestone_D_moderate_rtl_39'
C41=ROOT/'training/reports/milestone_D_moderate_full_bitexact_41'
OUT=ROOT/'training/reports/milestone_D_head_decode_cycle_budget_42'
SCRIPT36=ROOT/'training/scripts/36_calibrate_moderate_int8_q24_v1.py'
CK='f81e7b5ee9dafd3ac6b22373633746d98e02ff5f7212c708b6fb3b6a9b1cec63'
NPIX=24*24


def fail(message):raise ValueError(message)
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def load_json(path):
    if not path.is_file():fail('Missing '+str(path))
    return json.loads(path.read_text(encoding='utf-8-sig'))

def read_head_hex(path):
    if not path.is_file():fail('Missing '+str(path))
    lines=path.read_text(encoding='ascii').splitlines()
    if len(lines)!=5*NPIX or any(not re.fullmatch('[0-9a-fA-F]{2}',v) for v in lines):
        fail(f'Invalid Head HEX: expected 2880 bytes, found {len(lines)}')
    arr=np.fromiter((int(t,16) for t in lines),dtype=np.uint8,count=5*NPIX)
    return arr.view(np.int8).reshape(5,24,24)

def sigmoid(z):
    z=float(z)
    return 1.0/(1.0+math.exp(-max(-100.0,min(100.0,z))))

def independent_decode(q,scales):
    """Pure independent S8 channel-major [5,24,24] postprocessing."""
    if q.shape!=(5,24,24) or q.dtype!=np.int8:fail('Expected 5x24x24 signed INT8')
    sc=np.asarray(scales,dtype=np.float64)
    if sc.shape!=(5,) or not np.all(np.isfinite(sc)) or not np.all(sc>0):
        fail('Exactly 5 finite, positive, per-channel Head scales are required')
    # Channel 0 shares one positive scale so signed-int argmax is equivalent to dequantized argmax.
    flat=int(np.argmax(q[0].reshape(-1)))
    gy,gx=divmod(flat,24)
    raw=[int(q[ch,gy,gx]) for ch in range(5)]
    z=np.asarray(raw,dtype=np.float64)*sc
    score=sigmoid(z[0]); tx,ty,tw,th=(sigmoid(v) for v in z[1:])
    xc=(gx+tx)/24.;yc=(gy+ty)/24.
    bbox=[xc,yc,tw,th]
    xyxy=[xc-tw/2,yc-th/2,xc+tw/2,yc+th/2]
    return dict(flat_index=flat,grid_x=gx,grid_y=gy,raw_s8_at_selected_cell=raw,
                dequantized_logits=[float(v) for v in z],confidence=score,
                threshold_0p5_accept=score>=0.5,
                bbox_xywh_normalized=[float(v) for v in bbox],
                bbox_xyxy_normalized_unclipped=[float(v) for v in xyxy],
                bbox_xyxy_tile96_unclipped=[float(v*96) for v in xyxy])

def load_script36():
    if not SCRIPT36.is_file():fail('Missing original Script36 for independent decoder comparison')
    sp=importlib.util.spec_from_file_location('uav_c42_frozen_script36',SCRIPT36)
    obj=importlib.util.module_from_spec(sp)
    sp.loader.exec_module(obj)
    return obj

def validate_source():
    contract38=load_json(C38/'candidate_rom_contract_C38.json')
    contract39=load_json(C39/'rtl_moderate_contract_C39.json')
    contract41=load_json(C41/'rtl_full_bitexact_contract_C41.json')
    if contract38.get('status')!='ISOLATED_CANDIDATE_ROM_NOT_RTL_BIT_EXACT' or \
       contract39.get('status')!='GENERATED_ISOLATED_MODERATE_RTL_NOT_BIT_EXACT' or \
       contract41.get('status')!='GENERATED_NOT_SIMULATED':
        fail('Invalid C38/C39/C41 report statuses; do not infer Icarus simulation status from JSON')
    if any(x.get('checkpoint_sha256')!=CK for x in (contract38,contract39,contract41)):
        fail('Unexpected checkpoint identity')
    if contract41.get('test_inferred') is not False or contract41.get('validation_inferred') is not False:
        fail('C41 provenance invalid')
    if contract41['rom_contract_sha256']!=sha(C38/'candidate_rom_contract_C38.json'):
        fail('Frozen C38 ROM contract mismatched C41')
    rtpath=C39/'uav_cnn_pingpong_4mac_packed_moderate_v1.v'
    if sha(rtpath)!=contract39['generated_rtl_sha256'] or sha(rtpath)!=contract41['moderate_rtl_sha256']:
        fail('RTL checksum changed since C41')
    npz=C36/'INT8_Q24_PARAMETERS_PC_ONLY_NOT_HEX.npz'
    if sha(npz)!=contract38['source_npz_sha256'] or sha(npz)!=contract41['source_npz_sha256']:
        fail('Frozen INT8 parameter file mismatch')
    gold=C41/'gold_head.hex'
    if sha(gold)!=contract41['generated_file_sha256'].get('gold_head.hex'):
        fail('C41 gold Head modified; STOP')
    scales=np.asarray(contract38['head_signed_output_scales'],dtype=np.float64)
    if scales.shape!=(5,) or np.any(scales<=0) or not np.all(np.isfinite(scales)):
        fail('Head scale list invalid')
    with np.load(npz,allow_pickle=False) as data:
        if not np.array_equal(scales, data['head_output_scale']):
            fail('Head scale differs from C36 NPZ')
    head=read_head_hex(gold)
    dec=independent_decode(head,scales)
    d=load_script36()
    ref_score,ref_box=d.decode_head(head,scales)
    if abs(dec['confidence']-ref_score)>1e-12 or not np.allclose(dec['bbox_xywh_normalized'],ref_box,rtol=0,atol=1e-12):
        fail('Independent Head decode differs from C36 decoding')
    if dec['flat_index']!=int(np.argmax(head[0])):fail('Argmax mismatch')
    print('C42 PREFLIGHT PASS: 2880 S8 values, five distinct Head scales, frozen NPZ/RTL/ROM checksums')
    print('  Independent Head decoding agrees with Script36 on C41 Train tile')
    print('  C41 Icarus PASS is proven by your --simulate log, not by pre-simulation JSON')
    return head,scales,dec,contract41

def cycle_budget(cycles,clock_mhz,tiles_per_frame,target_fps):
    clk=clock_mhz*1e6
    tile_sec=cycles/clk
    total=cycles*tiles_per_frame
    return dict(simulated_cycles_including_input_and_output_readback=cycles,
                assumed_fpga_clock_mhz=clock_mhz,assumed_sequential_tiles_per_frame=tiles_per_frame,
                tile_seconds_ideal=tile_sec,
                frame_seconds_ideal=tile_sec*tiles_per_frame,
                max_tile_rate_per_second_ideal=1/tile_sec,
                max_frame_fps_ideal=1/(tile_sec*tiles_per_frame),
                required_clock_mhz_to_reach_target_fps_without_architecture_change=total*target_fps/1e6,
                required_cycle_speedup_at_assumed_clock=total*target_fps/clk,
                target_frame_fps=target_fps,
                warning='This is an extrapolation from Icarus cycles, NOT Gowin timing closure or measured FPS. Four tiles are assumed sequential; scheduling/pipeline/full-frame overhead can differ.')

def smoke():
    scales=np.array([.1,.02,.03,.04,.05])
    q=np.zeros((5,24,24),dtype=np.int8)
    q[0,3,5]=8;q[1,3,5]=-5;q[2,3,5]=4;q[3,3,5]=12;q[4,3,5]=-8
    out=independent_decode(q,scales)
    assert out['flat_index']==3*24+5 and out['grid_x']==5 and out['grid_y']==3
    assert math.isclose(out['confidence'],sigmoid(.8),abs_tol=1e-12)
    assert math.isclose(out['bbox_xywh_normalized'][2],sigmoid(.48),abs_tol=1e-12)
    q[:]=0;q[0,0,0]=-3;q[0,2,2]=-1
    out=independent_decode(q,scales)
    assert out['flat_index']==0*24+1 and out['confidence']==.5 and out['threshold_0p5_accept']
    assert abs(cycle_budget(4603404,50.,4,30.)['max_frame_fps_ideal']-2.715391)<.01
    print('C42 SMOKE-TEST PASS: S8 signs/scales, row-major argmax, sigmoid bbox, threshold tie, cycle budget')
    print('Smoke test uses only synthetic tensors; no FPGA timing certification')

def analyze(args):
    q,sc,decoded,c41=validate_source()
    if OUT.exists():fail('Refusing overwrite existing output folder '+str(OUT))
    OUT.mkdir(parents=True)
    b=cycle_budget(args.cycles,args.clock_mhz,args.tiles_per_frame,args.target_fps)
    report={
        'status':'C42_PC_HEAD_DECODE_PASS_WITH_SEPARATE_C41_RTL_LOG_REQUIRED',
        'provenance':'C41 readback matches gold_head.hex by separate Icarus PASS log supplied by user',
        'checkpoint_sha256':CK,
        'head_hex_sha256':sha(C41/'gold_head.hex'),
        'head_signed_layout':'5 channels x 24 rows x 24 columns, CHW channel-major row-major, 2-complement signed S8',
        'head_scales_obj_tx_ty_tw_th':sc.tolist(),
        'decoded_train_tile':decoded,
        'cycle_budget':b,
        'test_inferred':False,'validation_inferred':False,'rtl_modified':False,
        'limitations':[
            'No actual FPGA measured cycle count/clock or resource/timing closure',
            'Only one TRAIN tile used for the C41 full-path bit-exact demonstration',
            'No 160x120-to-four-tiles hardware input integration or overlapping bbox fusion',
            'No hardware sigmoid or CPU firmware decoder validated',
            'C41 JSON was created before Icarus; bit-exact PASS must be confirmed from actual log',
            'No camera OV5640 integration, no Test score',
        ]}
    path=OUT/'head_decoder_cycle_budget_C42.json'
    path.write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    print('C42 HEAD DECODE REFERENCE PASS (one frozen Train tile; NOT hardware postprocessor)')
    print('  grid cell=({},{}) confidence={:.6f} accepted@0.5={}'.format(decoded['grid_x'],decoded['grid_y'],decoded['confidence'],decoded['threshold_0p5_accept']))
    print('  normalized xywh=',[round(v,6) for v in decoded['bbox_xywh_normalized']])
    print('C42 HYPOTHETICAL {} MHz, {} sequential tiles: {:.3f} FPS (without full-frame overhead)'.format(args.clock_mhz,args.tiles_per_frame,b['max_frame_fps_ideal']))
    print('  {} FPS target would need {:.1f} MHz with identical sequential cycle count'.format(args.target_fps,b['required_clock_mhz_to_reach_target_fps_without_architecture_change']))
    print('SAVED:',path)
    print('Do not add legacy Head postprocessor, HEX, or RTL to Gowin yet')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    m=p.add_mutually_exclusive_group(required=True)
    for name in ('smoke-test','preflight','analyze'):m.add_argument('--'+name,action='store_true')
    p.add_argument('--cycles',type=int,default=4603404,help='Cycle count observed in C41 PASS log, including public output readback')
    p.add_argument('--clock-mhz',type=float,default=50.,help='Assumed achievable board clock, NOT measured Fmax')
    p.add_argument('--tiles-per-frame',type=int,default=4)
    p.add_argument('--target-fps',type=float,default=30.)
    args=p.parse_args()
    if args.cycles<=0 or args.clock_mhz<=0 or args.tiles_per_frame<=0 or args.target_fps<=0 or not all(map(math.isfinite,[args.clock_mhz,args.target_fps])):
        p.error('Cycles, clock, tiles-per-frame and target FPS must be positive and finite')
    if args.smoke_test:smoke()
    elif args.preflight:validate_source()
    else:analyze(args)

if __name__=='__main__':
    try:main()
    except (ValueError,KeyError,AssertionError,ImportError,OSError) as e:raise SystemExit('SCRIPT42 ERROR: '+str(e))
