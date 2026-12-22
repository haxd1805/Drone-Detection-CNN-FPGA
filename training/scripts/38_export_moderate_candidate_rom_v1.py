#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MILESTONE D Script38: export CHECKED ISOLATED candidate packed4 ROMs.

NOT deployment-ready: this only checks file packing/round-trip; it DOES NOT
prove a Verilog convolution, RTL decoder, whole-frame accuracy, or Gowin timing.
No Test inference or weight recalibration. Never modifies existing RTL/ROM.
"""
import argparse
import hashlib
import json
import math
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CAL_DIR = ROOT / 'training/reports/milestone_D_int8_calibration_36'
NPZ = CAL_DIR / 'INT8_Q24_PARAMETERS_PC_ONLY_NOT_HEX.npz'
CAL = CAL_DIR / 'calibration_report_D36.json'
FULL = ROOT / 'training/reports/milestone_D_int8_full_validation_37/full_val_float_vs_int8_D37.json'
RTL = ROOT / 'src/uav_cnn_pingpong_4mac_packed_v1.v'
OUT = ROOT / 'training/reports/milestone_D_candidate_ROM_38'
NAMES = ('conv1','conv2','conv3','conv4','head')
SIZES = (1,6,10,14,14,5)
EXPECTED_CK_SHA = 'f81e7b5ee9dafd3ac6b22373633746d98e02ff5f7212c708b6fb3b6a9b1cec63'


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()


def _fail(msg):raise ValueError(msg)


def load_params(path):
    if not path.is_file():_fail('Missing Script36 NPZ: '+str(path))
    p={}
    with np.load(path,allow_pickle=False) as z:
        expected={f'{n}_{key}' for n in NAMES for key in ('weight','bias','mult','weight_scale','output_scale')}
        if set(z.files)!=expected:_fail('Unexpected NPZ keys: '+str(set(z.files)^expected))
        for i,n in enumerate(NAMES):
            cin,cout=SIZES[i:i+2]; k=1 if n=='head' else 3
            vals={key:z[f'{n}_{key}'].copy() for key in ('weight','bias','mult','weight_scale','output_scale')}
            if vals['weight'].dtype!=np.int8 or vals['weight'].shape!=(cout,cin,k,k):_fail(f'Bad weight {n}')
            if vals['bias'].dtype!=np.int32 or vals['bias'].shape!=(cout,):_fail(f'Bad bias {n}')
            if vals['mult'].dtype!=np.uint32 or vals['mult'].shape!=(cout,) or np.any(vals['mult']==0):_fail(f'Bad Q24 mult {n}')
            if vals['weight_scale'].shape!=(cout,) or not np.all(np.isfinite(vals['weight_scale'])) or np.any(vals['weight_scale']<=0):_fail(f'Bad weight scales {n}')
            so=vals['output_scale']; es=(cout,) if n=='head' else ()
            if so.shape!=es or not np.all(np.isfinite(so)) or np.any(so<=0):_fail(f'Bad activation scale {n}')
            if np.any(vals['weight']==-128):_fail(f'Out of supported -127..127 weight {n}')
            p[n]=vals
    return p


def preflight(npz,cal,full,rtl,strict=True):
    for path in (cal,full,rtl):
        if not path.is_file():_fail('Missing required verification file: '+str(path))
    c=json.loads(cal.read_text(encoding='utf-8-sig'))
    v=json.loads(full.read_text(encoding='utf-8-sig'))
    if c.get('status')!='EXPERIMENTAL_INT8_PC_REFERENCE_NOT_RTL_VALIDATED':_fail('Unexpected Script36 status')
    if v.get('status')!='FULL_VALIDATION_PC_INT8_REFERENCE_NOT_RTL_BIT_EXACT':_fail('Unexpected Script37 status')
    if tuple(c.get('channels',[]))!=(6,10,14,14) or tuple(v.get('moderate_channels',[]))!=(6,10,14,14):_fail('Not Moderate')
    if c['checkpoint_sha256']!=v['checkpoint_sha256']:_fail('Script36 and 37 checkpoint hashes disagree')
    if strict and v['checkpoint_sha256']!=EXPECTED_CK_SHA:_fail('Wrong verified checkpoint SHA')
    if v.get('calibration_train_tiles')!=c.get('train_calibration_tiles'):_fail('Train calibration sample mismatch')
    if v.get('validation_tiles')!=142 or v.get('test_inferred') or v.get('hex_exported'):_fail('Bad Validation-only provenance')
    if v.get('argmax_top1_agreement',{}).get('total')!=142:_fail('Missing 142-tile agreement check')
    if abs(v['float_val']['ap50']-0.687171422955004)>1e-9:_fail('Float AP50 changed; stop')
    if abs(v['delta_int8_minus_float']['ap50'])>0.05:_fail('INT8 AP50 gap unexpectedly large')
    if v['argmax_top1_agreement']['percentage']<95:_fail('Argmax agreement too low')
    s=rtl.read_text(encoding='utf8')
    checks=('module uav_sync_rom32','selected_weight_word[31:24]',"3'd2: cfg_in_c = 12;",'data/uav_v3_s1/')
    if not all(q in s for q in checks):_fail('Provided legacy RTL layout changed: stop and inspect')
    p=load_params(npz)
    for i,n in enumerate(NAMES):
        scale=np.asarray(c['activation_scales'][n]); actual=np.asarray(p[n]['output_scale'])
        if scale.shape!=actual.shape or not np.allclose(scale,actual,atol=0,rtol=1e-12):_fail('Output scale mismatch: '+n)
        low,high=int(p[n]['mult'].min()),int(p[n]['mult'].max())
        if [low,high]!=c['q24_multiplier_minmax'][n]:_fail('Q24 minmax mismatch: '+n)
    print('C38 PREFLIGHT PASS: Moderate 6-10-14-14, Script36 calibration and full 142-tile Script37 Validation agree')
    print('  Frozen checksum:',v['checkpoint_sha256'])
    print('  INT8 AP50=%.4f FLOAT AP50=%.4f argmax=%d/142'%(v['int8_val']['ap50'],v['float_val']['ap50'],v['argmax_top1_agreement']['count']))
    print('  No Test inference; original legacy RTL/ROM must not be overwritten')
    return p,c,v


def encode_words(weights):
    # PyTorch weight order [out_channel, in_channel, ky, kx].
    # Packed ROM linear address: (oc_group * cin * k*k) + (ci * k*k) + (ky*k+kx)
    # Byte lane 0 is bits [7:0], lane 3 is [31:24]; padded lanes zero.
    cout,cin,k,_=weights.shape
    words=[]
    for group in range((cout+3)//4):
        for ci in range(cin):
            for ky in range(k):
                for kx in range(k):
                    word=0
                    for lane in range(4):
                        oc=group*4+lane
                        wt=int(weights[oc,ci,ky,kx]) if oc<cout else 0
                        word |= (wt & 0xff) << (8*lane)
                    words.append(word)
    return words


def decode_words(words,shape):
    cout,cin,k,_=shape
    out=np.zeros(shape,dtype=np.int8)
    idx=0
    for group in range((cout+3)//4):
        for ci in range(cin):
            for ky in range(k):
                for kx in range(k):
                    word=words[idx];idx+=1
                    for lane in range(4):
                        byte=(word>>(8*lane))&255
                        oc=group*4+lane
                        if oc<cout:out[oc,ci,ky,kx]=byte if byte<128 else byte-256
                        elif byte!=0:_fail('Nonzero padding lane')
    return out


def hex_text(words):return ''.join(f'{int(x)&0xffffffff:08X}\n' for x in words)


def parse_hex(path):
    lines=path.read_text(encoding='ascii').splitlines()
    if any(len(x)!=8 or any(c not in '0123456789ABCDEF' for c in x) for x in lines):_fail('Malformed HEX: '+str(path))
    return [int(x,16) for x in lines]


def write_rom(p,out,meta):
    out.mkdir(parents=True,exist_ok=False)
    file_hashes={}
    for i,n in enumerate(NAMES):
        params=p[n]
        w=params['weight'];b=params['bias'];m=params['mult']
        words=encode_words(w)
        depth=((w.shape[0]+3)//4)*w.shape[1]*w.shape[2]*w.shape[3]
        if len(words)!=depth:_fail('Pack count mismatch '+n)
        items={f'{n}_weights_i8_packed4.hex':words,
               f'{n}_bias_i32.hex':[int(x)&0xffffffff for x in b],
               f'{n}_requant_mult_q24.hex':[int(x) for x in m]}
        for fn,values in items.items():
            path=out/fn
            path.write_text(hex_text(values),encoding='ascii')
            if parse_hex(path)!=values:_fail('HEX hexword round-trip failed: '+fn)
            file_hashes[fn]=sha(path)
        if not np.array_equal(decode_words(parse_hex(out/f'{n}_weights_i8_packed4.hex'),w.shape),w):_fail('Weight roundtrip mismatch: '+n)
        if not np.array_equal(np.array(parse_hex(out/f'{n}_bias_i32.hex'),dtype=np.uint32).view(np.int32),b):_fail('Bias roundtrip mismatch: '+n)
        if not np.array_equal(np.array(parse_hex(out/f'{n}_requant_mult_q24.hex'),dtype=np.uint32),m):_fail('Mult roundtrip mismatch: '+n)
        print(f'  {n}: shape={tuple(w.shape)} depth={depth} packed4 roundtrip PASS')
        meta['layers'][n]=dict(weight_shape=list(w.shape),rom_depth=depth,rom_addr_width=int(math.ceil(math.log2(depth))),
                               bias_depth=w.shape[0],mult_depth=w.shape[0],padding_lanes_zero=True)
    meta['file_sha256']=file_hashes
    meta['head_signed_output_scales']=[float(x) for x in p['head']['output_scale']]
    meta['activation_output_scales']={n:([float(x) for x in p[n]['output_scale']] if n=='head' else float(p[n]['output_scale'])) for n in NAMES}
    (out/'candidate_rom_contract_C38.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    (out/'READ_BEFORE_RTL.txt').write_text(
        'CANDIDATE ROMs FOR VERIFICATION ONLY - NOT FPGA READY\n'
        'Legacy RTL still hard-codes 6-12-18-18 and data/uav_v3_s1/. DO NOT copy files there.\n'
        'Moderate channel sequence input/conv1/conv2/conv3/conv4/head: 1/6/10/14/14/5.\n'
        'Packed ROM depths Conv1/2/3/4/head: 18/162/360/504/28 words x32 bits.\n'
        'Group-major address = floor(oc/4) * (Cin*K*K) + ci*K*K + ky*K+kx.\n'
        'Lane j byte at [8*j+7 : 8*j], signed twos complement INT8.\n'
        'Head uses 5 DIFFERENT signed output scales; legacy postprocessor MUST be revised.\n'
        'Requirements before FPGA: create a NEW RTL Moderate variant with updated channel counts,\n'
        'all feature-map strides/depths and ROM addresses; adapt head decoder; run Icarus/Gowin\n'
        'layer-level bit-exact verification against Script36; then synthesize and check timing.\n'
        'This export checks HEX packing ONLY. Never assume FPGA equivalence from PASS here.\n',encoding='utf-8')
    print('C38 EXPORT PASS: 15 independent HEX files + JSON + warning; all bytes and values round-trip')
    print('SAVED:',out)


def smoke():
    rng=np.random.default_rng(38)
    sample={}
    for i,n in enumerate(NAMES):
        cin,cout=SIZES[i:i+2];k=1 if i==4 else 3
        w=rng.integers(-127,128,size=(cout,cin,k,k),dtype=np.int16).astype(np.int8)
        w[0,0,0,0]=-127
        sample[n]=dict(weight=w,bias=rng.integers(-(2**30),2**30,size=cout,dtype=np.int32),
            mult=rng.integers(1,2**22,size=cout,dtype=np.uint32),
            output_scale=np.array([0.01]*cout,dtype=np.float64) if n=='head' else np.asarray(.02,dtype=np.float64))
    with tempfile.TemporaryDirectory() as d:
        out=Path(d)/'rom'
        meta=dict(status='CANDIDATE_NOT_RTL_BIT_EXACT',layers={})
        write_rom(sample,out,meta)
        assert all((out/f'{n}_weights_i8_packed4.hex').exists() for n in NAMES)
        assert meta['layers']['conv3']['rom_depth']==360
        assert meta['layers']['conv4']['rom_depth']==504
        assert meta['layers']['head']['rom_depth']==28
        # Tested order: [lane3 lane2 lane1 lane0] in text hex, signed neg in lane0.
        assert int(parse_hex(out/'conv1_weights_i8_packed4.hex')[0])&255==129
        try:write_rom(sample,out,dict(layers={}))
        except FileExistsError:pass
        else:_fail('Output overwrite unexpectedly permitted')
        # Corrupted packed data must fail round trip.
        cp=out/'conv1_weights_i8_packed4.hex';orig=cp.read_text()
        cp.write_text('ZZZZZZZZ\n'+orig.split('\n',1)[1],encoding='ascii')
        try:parse_hex(cp)
        except ValueError:pass
        else:_fail('Corrupted HEX not detected')
    print('SMOKE-TEST PASS: synthetic 6-10-14-14, packed4/bias/Q24 exact HEX round-trip, CRC input checks and safe no-overwrite')
    print('Project dataset/RTL/checkpoints/quant params untouched.')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    mode=ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--smoke-test',action='store_true')
    mode.add_argument('--preflight',action='store_true')
    mode.add_argument('--export',action='store_true')
    ap.add_argument('--npz',type=Path,default=NPZ)
    ap.add_argument('--calibration',type=Path,default=CAL)
    ap.add_argument('--validation',type=Path,default=FULL)
    ap.add_argument('--rtl',type=Path,default=RTL)
    ap.add_argument('--out',type=Path,default=OUT)
    args=ap.parse_args()
    if args.smoke_test:smoke();return
    p,c,v=preflight(args.npz,args.calibration,args.validation,args.rtl)
    if args.preflight:
        print('No file created. Next: --export')
        return
    dest=args.out.resolve()
    # Protect legacy source/RTL/ROM and project directories even with custom --out.
    safe=(ROOT/'training'/'reports').resolve()
    if safe!=dest and safe not in dest.parents:_fail('Export must remain under training/reports; never write to legacy data/ or src/')
    if dest.exists():_fail('Output directory already exists; no overwrite: '+str(dest))
    meta=dict(status='ISOLATED_CANDIDATE_ROM_NOT_RTL_BIT_EXACT',
        checkpoint_sha256=c['checkpoint_sha256'],source_npz_sha256=sha(args.npz),
        script36_report_sha256=sha(args.calibration),script37_report_sha256=sha(args.validation),
        architecture='MODERATE 1-6-10-14-14-5, output 5x24x24',
        validation_int8_ap50=v['int8_val']['ap50'],validation_int8_f1=v['int8_val']['f1_50'],
        test_inferred=False,rtl_modified=False,legacy_rom_modified=False,layers={})
    write_rom(p,dest,meta)

if __name__=='__main__':
    try:main()
    except (ValueError,OSError,KeyError,AssertionError,TypeError,OverflowError,FileExistsError) as e:
        raise SystemExit('C38 ERROR: '+str(e))
