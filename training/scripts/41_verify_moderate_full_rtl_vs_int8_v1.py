#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Script 41: ONE Train tile, full five-layer, per-write RTL bit-exact vs ROM integer reference.

Safety: reads existing C36/C38/C39/C40 outputs; generates a separate report with
input/expected hex/testbench. No Test/Validation image inference. Never modifies
src/, legacy ROM, checkpoint or any previous report. Icarus is required to simulate.
"""
from __future__ import annotations
import argparse
import hashlib
import importlib.util
import json
import math
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
C36 = ROOT/'training/reports/milestone_D_int8_calibration_36'
C38 = ROOT/'training/reports/milestone_D_candidate_ROM_38'
C39 = ROOT/'training/reports/milestone_D_moderate_rtl_39'
C40 = ROOT/'training/reports/milestone_D_moderate_mac_q24_40'
OUT = ROOT/'training/reports/milestone_D_moderate_full_bitexact_41'
SCRIPT36 = ROOT/'training/scripts/36_calibrate_moderate_int8_q24_v1.py'
TOP = 'uav_cnn_pingpong_4mac_packed_moderate_v1'
RTL = C39/(TOP+'.v')
CK = 'f81e7b5ee9dafd3ac6b22373633746d98e02ff5f7212c708b6fb3b6a9b1cec63'
NPZ = C36/'INT8_Q24_PARAMETERS_PC_ONLY_NOT_HEX.npz'
NAMES = ('conv1','conv2','conv3','conv4','head')
CIN = (1,6,10,14,14)
COUT = (6,10,14,14,5)
SHAPES = ((6,48,48),(10,24,24),(14,24,24),(14,24,24),(5,24,24))
DEPTHS = (18,162,360,504,28)
TOTAL_WRITES = sum(math.prod(t) for t in SHAPES)


def bad(s):raise ValueError(s)
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()

def require(p):
    if not p.is_file():bad('Missing required file: '+str(p))
    return p

def contract(path,status):
    d=json.loads(require(path).read_text(encoding='utf-8-sig'))
    if d.get('status')!=status:bad('Unexpected status in '+str(path))
    if d.get('checkpoint_sha256')!=CK:bad('Checkpoint SHA mismatch in '+str(path))
    return d

def load_words(p,depth):
    ss=require(p).read_text(encoding='ascii').splitlines()
    if len(ss)!=depth or any(re.fullmatch(r'[0-9a-fA-F]{8}',x) is None for x in ss):
        bad(f'Bad 32-bit HEX word count/shape: {p} expected={depth}')
    return [int(x,16) for x in ss]


def unpack_weights(words,cout,cin,k):
    w=np.empty((cout,cin,k,k),dtype=np.int8)
    seen=0
    for g in range((cout+3)//4):
        for ci in range(cin):
            for ky in range(k):
                for kx in range(k):
                    wd=words[seen];seen+=1
                    for lane in range(4):
                        oc=4*g+lane
                        b=(wd>>(8*lane))&255
                        if oc<cout:w[oc,ci,ky,kx]=b if b<128 else b-256
                        elif b!=0:bad('Nonzero packed padding lane')
    if seen!=len(words):bad('Unexpected packed word count')
    return w


def signed32(u):return (u-(1<<32)) if (u&(1<<31)) else u


def read_rom_params():
    params={}
    for n,ci,co,depth in zip(NAMES,CIN,COUT,DEPTHS):
        k=1 if n=='head' else 3
        words=load_words(C38/f'{n}_weights_i8_packed4.hex',depth)
        bias=load_words(C38/f'{n}_bias_i32.hex',co)
        mult=load_words(C38/f'{n}_requant_mult_q24.hex',co)
        if any(x<=0 for x in mult):bad('Zero Q24 multiplier: '+n)
        params[n]={
            'weight':unpack_weights(words,co,ci,k),
            'bias':np.array([signed32(x) for x in bias],dtype=np.int32),
            'mult':np.array(mult,dtype=np.uint32),
        }
    return params


def preflight():
    c38=contract(C38/'candidate_rom_contract_C38.json','ISOLATED_CANDIDATE_ROM_NOT_RTL_BIT_EXACT')
    c39=contract(C39/'rtl_moderate_contract_C39.json','GENERATED_ISOLATED_MODERATE_RTL_NOT_BIT_EXACT')
    c40=contract(C40/'rtl_arithmetic_contract_C40.json','C40_GENERATED_NOT_SIMULATED')
    if c39['source_rom_contract_sha256']!=sha(C38/'candidate_rom_contract_C38.json'):
        bad('C38 contract no longer matches C39')
    if sha(RTL)!=c39['generated_rtl_sha256'] or c40['moderate_rtl_sha256']!=sha(RTL):
        bad('RTL changed since C39/C40')
    if sha(C38/'candidate_rom_contract_C38.json')!=c40['rom_contract_sha256']:
        bad('C40 ROM contract changed')
    if c39.get('baseline_rtl_modified') or c39.get('legacy_rom_modified') or c40.get('test_inferred'):
        bad('Unsafe file status')
    if c38.get('test_inferred') or c38.get('rtl_modified') or c38.get('legacy_rom_modified'):
        bad('Unexpected C38 provenance')
    if c40.get('legacy_rtl_modified') or len(c40.get('vectors',{}))!=3:
        bad('C40 provenance mismatch')
    for fn,wanted in c38['file_sha256'].items():
        if sha(require(C38/fn))!=wanted:bad('HEX checksum mismatch: '+fn)
    if len(c38['file_sha256'])!=15:bad('Wrong number of ROM files')
    for fn,wanted in c40['files_sha256'].items():
        if sha(require(C40/fn))!=wanted:bad('C40 input/testbench changed: '+fn)
    tile=ROOT/c40['source_train_tile']
    trdir=(ROOT/'datasets/processed/roboflow_v10_uav96_4tiles_PROVISIONAL_V2/images/train').resolve()
    if trdir not in tile.resolve().parents:bad('C40 tile is not in Train')
    if sha(require(tile))!=c40['source_train_tile_sha256']:bad('C40 Train tile changed')
    if sha(require(NPZ))!=c38['source_npz_sha256']:bad('C36 NPZ changed since ROM export')
    if c38['source_npz_sha256']!=json.loads(require(C38/'candidate_rom_contract_C38.json').read_text())['source_npz_sha256']:
        bad('NPZ hash mismatch')
    if 'data/uav_v3_s1/' in RTL.read_text(encoding='utf8'):bad('RTL points to legacy ROM; STOP')
    params=read_rom_params()
    with np.load(NPZ,allow_pickle=False) as z:
        for n in NAMES:
            for key in ('weight','bias','mult'):
                npv=z[f'{n}_{key}']
                if not np.array_equal(params[n][key],npv):
                    bad(f'ROM {n} {key} differs from C36 quantized source')
    print('C41 PREFLIGHT PASS: frozen C36/C38/C39/C40, 15 HEXs and Moderate RTL SHA256')
    print('  Train tile:',tile.name,'[no Validation/Test images]')
    print('  Read-only source ROM/NPZ matched. Total expected writes:',TOTAL_WRITES)
    return tile,params


def reference(raw,params):
    """Independent integer reference derived from Script38 packed HEX (NOT float inference)."""
    if raw.dtype!=np.uint8 or raw.shape!=(96,96):bad('Expected 96x96 U8')
    activ=raw[None,:,:]
    stages={}
    for i,n in enumerate(NAMES):
        q=params[n]
        cin,height,width=activ.shape
        weights=q['weight'].astype(np.int64)
        co,ci,k,_=weights.shape
        if ci!=cin:bad('Channel mismatch in reference: '+n)
        if k==3:
            pad=np.pad(activ.astype(np.int64),((0,0),(1,1),(1,1)),mode='constant')
            windows=np.lib.stride_tricks.sliding_window_view(pad,(3,3),axis=(1,2))
            cols=windows.transpose(1,2,0,3,4).reshape(height*width,cin*9)
        else:
            cols=activ.transpose(1,2,0).astype(np.int64).reshape(height*width,cin)
        acc=(cols@weights.reshape(co,-1).T + q['bias'][None,:].astype(np.int64))
        acc=acc.reshape(height,width,co).transpose(2,0,1)
        if i<4:
            acc=np.maximum(acc,0)
            if i<2:
                acc=acc.reshape(co,height//2,2,width//2,2).max(axis=(2,4))
        m=q['mult'].astype(np.int64)[:,None,None]
        if int(np.max(np.abs(acc)))>=(2**62)//int(m.max()):bad('Potential int64 overflow in Python reference')
        rounded=(np.abs(acc)*m+(1<<23))>>24
        if i==4:
            rounded=np.where(acc<0,-rounded,rounded)
            activ=np.clip(rounded,-127,127).astype(np.int8)
        else:
            activ=np.clip(rounded,0,255).astype(np.uint8)
        if activ.shape!=SHAPES[i]:bad('Reference output shape mismatch at '+n)
        stages[n]=activ
    return stages


def generate():
    tile,params=preflight()
    from PIL import Image
    with Image.open(tile) as im:
        if im.size!=(96,96) or im.mode!='L':bad('Train tile is not grayscale 96x96')
        raw=np.array(im,dtype=np.uint8).copy()
    stages=reference(raw,params)
    if not SCRIPT36.is_file():bad('Missing Script36 in training/scripts; required for independent cross-check')
    sp=importlib.util.spec_from_file_location('c41_script36_integer_crosscheck',SCRIPT36)
    m=importlib.util.module_from_spec(sp)
    sp.loader.exec_module(m)
    gold36=m.integer_forward(raw,params)
    if not np.array_equal(gold36,stages['head']):
        bad('ROM-derived integer reference Head differs from Script36! STOP')
    if OUT.exists():bad('Output already exists. Refuse overwrite: '+str(OUT))
    OUT.mkdir(parents=True)
    (OUT/'input_train.hex').write_text(''.join(f'{v:02X}\n' for v in raw.flat),encoding='ascii')
    for n in NAMES:
        a=stages[n].astype(np.uint8) # signed int8 -> two's-complement bytes
        (OUT/f'gold_{n}.hex').write_text(''.join(f'{int(v):02X}\n' for v in a.flat),encoding='ascii')
    (OUT/'tb_uav41_full.v').write_text(make_testbench(),encoding='utf8')
    h={p.name:sha(p) for p in OUT.iterdir() if p.is_file()}
    report={'status':'GENERATED_NOT_SIMULATED','checkpoint_sha256':CK,
            'moderate_rtl_sha256':sha(RTL),
            'rom_contract_sha256':sha(C38/'candidate_rom_contract_C38.json'),
            'script40_contract_sha256':sha(C40/'rtl_arithmetic_contract_C40.json'),
            'source_train_tile':str(tile.relative_to(ROOT).as_posix()),'train_tile_sha256':sha(tile),
            'source_npz_sha256':sha(NPZ),
            'write_counts':dict(zip(NAMES,[int(math.prod(s)) for s in SHAPES])),
            'total_writes':TOTAL_WRITES,
            'script36_head_reference_equal':True,
            'generated_file_sha256':h,
            'test_inferred':False,'validation_inferred':False,'rtl_modified':False,
            'note':'This JSON is created before running Icarus; only simulation log can prove full bit-exact PASS.'}
    (OUT/'rtl_full_bitexact_contract_C41.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')
    print('C41 GENERATE PASS:',OUT)
    print('  One Train tile, reference stage writes:',report['write_counts'])
    print('  Script36 final S8 head cross-check PASS; RTL not simulated yet.')
    print('  Run --simulate from OSS CAD Suite CMD (may take several minutes).')


def make_testbench():
    lines=['`timescale 1ns/1ps','module tb_uav41_full;',
        'reg clk=0; always #5 clk=~clk;',
        'reg rst_n=0,in_we=0,start=0,out_re=0;',
        'reg [13:0] in_addr=0; reg [7:0] in_data=0;',
        'reg [11:0] out_addr=0;',
        'wire busy,done; wire [7:0] out_data;',
        'wire [2:0] debug_layer; wire [3:0] debug_state;',
        TOP+' dut(.clk(clk),.rst_n(rst_n),.in_we(in_we),.in_addr(in_addr),.in_data(in_data),',
        '  .start(start),.busy(busy),.done(done),.out_re(out_re),.out_addr(out_addr),',
        '  .out_data(out_data),.debug_layer(debug_layer),.debug_state(debug_state));',
        'reg [7:0] input_px[0:9215];',
        'integer i, rb_idx, cycles=0, layer_id, index_now;',
        'reg [7:0] value_now;',
        'integer count0=0,count1=0,count2=0,count3=0,count4=0;',
        'reg all_writes_checked=0;',
    ]
    for ix,(name,shape) in enumerate(zip(NAMES,SHAPES)):
        size=math.prod(shape)
        lines += [f'reg [7:0] gold{ix}[0:{size-1}];',f'reg [{size-1}:0] seen{ix}=0;']
    lines += [
        'initial begin',
        ' $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/input_train.hex", input_px);',
    ]
    for ix,name in enumerate(NAMES):
        lines += [f' $readmemh("training/reports/milestone_D_moderate_full_bitexact_41/gold_{name}.hex", gold{ix});']
    lines += [
        ' repeat(4) @(negedge clk); rst_n=1;',
        ' for(i=0;i<9216;i=i+1) begin',
        '  @(negedge clk); in_we=1; in_addr=i; in_data=input_px[i];',
        ' end',
        ' @(negedge clk); in_we=0; in_addr=0; in_data=0; start=1;',
        ' @(negedge clk); start=0;',
        'end',
        'always @(posedge clk) begin',
        ' cycles=cycles+1;',
        ' if ((cycles%1000000)==0) $display("C41 progress cycles=%0d layer=%0d c0=%0d c1=%0d c2=%0d c3=%0d head=%0d",cycles,debug_layer,count0,count1,count2,count3,count4);',
        ' if(cycles>15000000) $fatal(1,"C41 simulation timeout cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);',
        ' if(rst_n && dut.state==4\'d10) begin',
        '  layer_id=dut.layer; index_now=dut.write_addr_comb; value_now=dut.write_value;',
        '  if(layer_id<0 || layer_id>4) $fatal(1,"Unexpected layer=%0d",layer_id);',
        '  if ((layer_id%2)==0) begin',
        '    if(dut.b_we !== 1\'b1) $fatal(1,"Expected write to bank B at layer=%0d",layer_id);',
        '  end else if(dut.a_we !== 1\'b1) $fatal(1,"Expected write to bank A at layer=%0d",layer_id);',
        '  case (layer_id)',
    ]
    for i,name in enumerate(NAMES):
        size=math.prod(SHAPES[i])
        lines += [
            f'   {i}: begin',
            f'      if(index_now<0 || index_now>={size}) $fatal(1,"C41 {name} invalid addr=%0d",index_now);',
            f'      if(seen{i}[index_now]) $fatal(1,"C41 {name} duplicate addr=%0d",index_now);',
            f'      if(value_now !== gold{i}[index_now]) $fatal(1,"C41 {name} MISMATCH addr=%0d actual=%02h expected=%02h cycle=%0d",index_now,value_now,gold{i}[index_now],cycles);',
            f'      seen{i}[index_now]=1\'b1; count{i}=count{i}+1;',
            f'      if(count{i}=={size}) $display("C41 {name} LAYER BIT-EXACT PASS {size}/{size}, cycles=%0d",cycles);',
            '     end'
        ]
    lines += [
        '   default: $fatal(1,"Unexpected layer=%0d",layer_id);',
        '  endcase',
        ' end',
        ' if(rst_n && done && !all_writes_checked) begin',
    ]
    for i,(name,shape) in enumerate(zip(NAMES,SHAPES)):
        size=math.prod(shape)
        lines += [f'   if(count{i} !== {size} || seen{i} !== {{{size}{{1\'b1}}}}) $fatal(1,"C41 {name} missing outputs count=%0d",count{i});']
    lines += [
        f'  $display("C41 ALL LAYER WRITES PASS: {TOTAL_WRITES}/{TOTAL_WRITES}; now checking 2880 public output reads");',
        '  all_writes_checked=1;',
        ' end',
        'end',
        'initial begin',
        ' wait(done===1\'b1);',
        ' wait(all_writes_checked===1\'b1);',
        ' for(rb_idx=0;rb_idx<2880;rb_idx=rb_idx+1) begin',
        '   @(negedge clk); out_re=1; out_addr=rb_idx;',
        '   @(posedge clk); #1;',
        '   if(out_data !== gold4[rb_idx]) $fatal(1,"C41 PUBLIC READBACK MISMATCH addr=%0d actual=%02h exp=%02h",rb_idx,out_data,gold4[rb_idx]);',
        ' end',
        ' @(negedge clk); out_re=0;',
        f' $display("C41 FULL CNN BIT-EXACT PASS: {TOTAL_WRITES}/{TOTAL_WRITES} layer writes + 2880/2880 public S8 Head reads, cycles=%0d",cycles);',
        ' $finish;',
        'end',
        'endmodule',
    ]
    return '\n'.join(lines)+'\n'


def simulate():
    preflight()
    jfile=OUT/'rtl_full_bitexact_contract_C41.json'
    j=json.loads(require(jfile).read_text(encoding='utf8'))
    if j.get('status')!='GENERATED_NOT_SIMULATED' or j.get('checkpoint_sha256')!=CK:
        bad('Unexpected C41 generated status')
    if sha(RTL)!=j['moderate_rtl_sha256'] or sha(NPZ)!=j['source_npz_sha256']:
        bad('RTL/NPZ modified after generation')
    if sha(ROOT/j['source_train_tile'])!=j['train_tile_sha256']:
        bad('Train tile changed after generation')
    if sha(C40/'rtl_arithmetic_contract_C40.json')!=j['script40_contract_sha256']:
        bad('C40 provenance changed')
    for fn,wanted in j['generated_file_sha256'].items():
        if sha(require(OUT/fn))!=wanted:bad('Generated C41 input/gold/testbench changed: '+fn)
    if not shutil.which('iverilog') or not shutil.which('vvp'):
        bad('Missing iverilog/vvp. Run --simulate from OSS CAD Suite CMD.')
    with tempfile.TemporaryDirectory() as tmp:
        exe=Path(tmp)/'c41.vvp'
        cmd=['iverilog','-g2012','-s','tb_uav41_full','-o',str(exe),str(RTL),str(OUT/'tb_uav41_full.v')]
        cp=subprocess.run(cmd,cwd=ROOT,text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=90)
        if cp.returncode:bad('C41 Icarus compile failed:\n'+cp.stdout+'\n'+cp.stderr)
        print('C41 Icarus compile PASS; running full 5-layer CNN, may take several minutes...',flush=True)
        # Live output gives a heartbeat every 1M cycles. Fatal mismatches stop the run.
        try:
            rc=subprocess.run(['vvp',str(exe)],cwd=ROOT,timeout=1800).returncode
        except subprocess.TimeoutExpired:
            bad('C41 simulation exceeded 30 minutes; do not claim bit-exact PASS.')
        if rc:bad('C41 Icarus mismatch/nonzero status. Read the first $fatal above. STOP.')
    print('SCRIPT41 ICARUS END-TO-END EXIT 0. Require FULL CNN BIT-EXACT PASS line above.')
    print('Still NOT FPGA/Gowin timing, full-frame fusion, Test AP50 or Head sigmoid decoder validation.')


def smoke():
    # Independent, tiny sign/padding/rounding tests with no project dependencies.
    assert TOTAL_WRITES==38592
    w=unpack_weights([0x80FF017F],4,1,1)
    assert w[:,0,0,0].tolist()==[127,1,-1,-128]
    assert signed32(0xffffffff)==-1 and signed32(0x80000000)==-2147483648
    z=np.zeros((96,96),dtype=np.uint8)
    p={}
    for name,ci,co in zip(NAMES,CIN,COUT):
        k=1 if name=='head' else 3
        p[name]={'weight':np.zeros((co,ci,k,k),dtype=np.int8),
                 'bias':np.zeros(co,dtype=np.int32),'mult':np.full(co,1<<24,dtype=np.uint32)}
    zref=reference(z,p)
    assert all(not np.any(x) for x in zref.values())
    p['head']['bias'][0]=-3
    p['head']['bias'][1]=3
    zref=reference(z,p)
    assert int(zref['head'][0,0,0])==-3 and int(zref['head'][1,0,0])==3
    src=make_testbench()
    assert 'head MISMATCH' in src and '38592/38592' in src and 'input_px' in src
    print('SCRIPT41 SMOKE-TEST PASS: packed weights, independent integer layer reference, head signed output, full-write testbench')
    print('Does NOT run RTL. Project files unchanged.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group(required=True)
    for x in ('smoke-test','preflight','generate','simulate'):mode.add_argument('--'+x,action='store_true')
    a=p.parse_args()
    if a.smoke_test:smoke()
    elif a.preflight:preflight()
    elif a.generate:generate()
    elif a.simulate:simulate()

if __name__=='__main__':
    try:main()
    except (ValueError,KeyError,AssertionError,ImportError,FileNotFoundError,OSError,subprocess.TimeoutExpired) as e:
        raise SystemExit('SCRIPT41 ERROR: '+str(e))
