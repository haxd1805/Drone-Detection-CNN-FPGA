#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STEP36: Export Step4 frozen C47 INT8/Q24 to NEW HEX + independent readback.

Run from C:\\FPGA\\Projects\\UAV_CNN_RETRAIN_V2:
 py tools\\step36_export_step4_rom_hex_readback.py --self-test
 py tools\\step36_export_step4_rom_hex_readback.py --preflight --step35-dir "<STEP35_OUTPUT>"
 py tools\\step36_export_step4_rom_hex_readback.py --export --step35-dir "<STEP35_OUTPUT>"

Writes ONLY NEW timestamped files under RETRAIN_V2/reports/roboflow_c47_step4_rom_export_step36.
No TEST, image, model modification, original FPGA RTL/ROM/HEX modification, RTL simulation,
Gowin synthesis, or bit-exact certification. Requires unchanged Step34/35 scripts.
"""
from __future__ import annotations
import argparse
import ast
import hashlib
import json
import os
from pathlib import Path
import re
import sys
import tempfile
from datetime import datetime, timezone

BUILD='STEP36_C47_STEP4_ROM_HEX_READBACK_20261028'
SOURCE_SHA='9f86cbbe6b8499a36ad9de5b9937fd9f56dfa138e6e5bd4d66bb738864208444'
CKPT_SHA='e131320a4673d2469108559638d280c2bdc572d96aec7fbce56624781d974960'
RTL_SHA='3d292697cf6f38535f76a478669069772a952a2046170e6cfa735a73ba212c2f'
SHAPES={'conv1':(6,1,3,3),'conv2':(10,6,3,3),'conv3':(14,10,3,3),
        'conv4':(14,14,3,3),'head':(5,14,1,1)}
LAYER_ABBR={'conv1':'conv1','conv2':'conv2','conv3':'conv3','conv4':'conv4','head':'head'}
OUT_PARENT='roboflow_c47_step4_rom_export_step36'
STEP35_PARENT='roboflow_c47_packed_index_semantics_step35'
STEP35_REPORT='packed_weight_index_step35.json'

class Stop(RuntimeError): pass

def sha256(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()

def json_obj(p):
    j=json.loads(Path(p).read_text(encoding='utf-8-sig'))
    if not isinstance(j,dict):raise Stop('JSON report is not an object: '+str(p))
    return j

def safe_int_expr(expr,group_idx,ci,tap_index):
    """Evaluation of ONLY names/integers/+/<< from frozen RTL (no eval)."""
    tree=ast.parse(expr,mode='eval')
    variables={'group_idx':group_idx,'ci':ci,'tap_index':tap_index}
    def walk(n):
        if isinstance(n,ast.Expression):return walk(n.body)
        if isinstance(n,ast.Constant) and type(n.value) is int and 0<=n.value<=65535:return n.value
        if isinstance(n,ast.Name) and n.id in variables:return variables[n.id]
        if isinstance(n,ast.BinOp) and isinstance(n.op,ast.Add):return walk(n.left)+walk(n.right)
        if isinstance(n,ast.BinOp) and isinstance(n.op,ast.LShift):
            a,b=walk(n.left),walk(n.right)
            if b>16:raise Stop('Bad RTL shift count')
            return a<<b
        raise Stop('Unsupported packed_widx syntax: '+expr)
    result=walk(tree)
    if result<0 or result>65535:raise Stop('RTL packed index out of bound')
    return result

def verify_index_equations(assignments):
    """Exhaustive numerical comparison; NOT a complete branch or clock proof."""
    raw=[x['rhs'] for x in assignments if x.get('rhs')!='0']
    if len(raw)!=5:raise Stop('Expect exactly 5 layer-specific packed_widx RHS')
    # The five RTL branches are HEAD, CONV1, CONV2, CONV3, CONV4 in snapshot47.
    # Identify by exhaustive numerical equivalence, not by guessed textual names.
    evidence={}
    unused=set(range(5))
    for layer,(oc,ic,kh,kw) in SHAPES.items():
        groups=(oc+3)//4
        taps=kh*kw
        matches=[]
        for idx in unused:
            expr=raw[idx]
            is_match=True
            for g in range(groups):
                for c in range(ic):
                    for tap in range(taps):
                        ref=(g*ic+c)*taps+tap
                        if safe_int_expr(expr,g,c,tap)!=ref:
                            is_match=False
                            break
                    if not is_match:break
                if not is_match:break
            if is_match:matches.append(idx)
        if len(matches)!=1:raise Stop('Cannot uniquely match RTL index to '+layer+': '+str(matches))
        idx=matches[0]; unused.remove(idx)
        evidence[layer]={'rtl_rhs':raw[idx],'index_match_exhaustive':True,
                         'branch_order':idx,'words':groups*ic*taps}
    if unused:raise Stop('Unassigned RTL packed expression')
    # Freeze the expected branch order of this known SHA to prevent accidental misidentification.
    for layer,branch in {'head':0,'conv1':1,'conv2':2,'conv3':3,'conv4':4}.items():
        if evidence[layer]['branch_order']!=branch:raise Stop('Unexpected RTL branch sequence for '+layer)
    return evidence

def build_rom_words(w):
    import numpy as np
    if w.dtype!=np.dtype('int8') or w.ndim!=4:raise Stop('Expected OIHW int8 weights')
    oc,ic,kh,kw=w.shape
    taps=kh*kw
    nwords=((oc+3)//4)*ic*taps
    words=np.zeros(nwords,dtype=np.uint32)
    seen=set()
    for o in range(oc):
        for c in range(ic):
            for y in range(kh):
                for x in range(kw):
                    addr=((o//4)*ic+c)*taps+y*kw+x
                    lane=o%4
                    if (addr,lane) in seen:raise Stop('Address collision')
                    seen.add((addr,lane))
                    words[addr] |= np.uint32((int(w[o,c,y,x])&255) << (8*lane))
    if len(seen)!=w.size:raise Stop('Weight element coverage mismatch')
    return words

def filenames(layer):
    return {'weights':layer+'_weights_i8_packed4.hex',
            'bias':layer+'_bias_i32.hex',
            'mult':layer+'_requant_mult_q24.hex'}

def text_for_words(words):
    return ''.join(f'{int(w):08X}\n' for w in words)

def read_hex_file(path,num_words):
    import numpy as np
    # Independent parser of actual on-disk text, unlike in-memory roundtrip.
    lines=Path(path).read_text(encoding='ascii').splitlines()
    if len(lines)!=num_words:raise Stop('HEX word count mismatch '+str(path))
    if any(re.fullmatch(r'[0-9A-F]{8}',s) is None for s in lines):
        raise Stop('HEX format mismatch '+str(path))
    return np.array([int(x,16) for x in lines],dtype=np.uint32)

def decode_weight_rom(words,shape):
    import numpy as np
    oc,ic,kh,kw=shape
    out=np.zeros(shape,dtype=np.int8)
    taps=kh*kw
    for o in range(oc):
        for c in range(ic):
            for y in range(kh):
                for x in range(kw):
                    addr=((o//4)*ic+c)*taps+y*kw+x
                    byte=(int(words[addr]) >> (8*(o%4)))&255
                    out[o,c,y,x]=byte if byte<128 else byte-256
    return out

def verify_padding(words,shape):
    oc,ic,kh,kw=shape
    invalid_lanes=range(oc%4,4) if oc%4 else ()
    if not invalid_lanes:return True
    g=(oc-1)//4
    taps=kh*kw
    for c in range(ic):
        for k in range(taps):
            word=int(words[(g*ic+c)*taps+k])
            for lane in invalid_lanes:
                if ((word>>(8*lane))&255)!=0:raise Stop('Nonzero padding lane')
    return True

def signed_i32_readback(w):
    import numpy as np
    return w.astype(np.uint32).view(np.int32)

def encode_all(npz_file,rom_dir):
    """Writes NEW HEX only; caller has validated original NPZ and destination."""
    import numpy as np
    manifest={}
    with np.load(npz_file,allow_pickle=False) as z:
        expect={f'{ly}_{field}' for ly in SHAPES for field in ('weight','bias','mult','weight_scale','output_scale')}
        if set(z.files)!=expect:raise Stop('Unexpected frozen NPZ keys')
        for layer,shape in SHAPES.items():
            oc=shape[0]
            w=z[layer+'_weight'];b=z[layer+'_bias'];m=z[layer+'_mult']
            if w.shape!=shape or w.dtype!=np.int8:raise Stop('Bad weights '+layer)
            if b.shape!=(oc,) or b.dtype!=np.int32:raise Stop('Bad biases '+layer)
            if m.shape!=(oc,) or m.dtype!=np.uint32 or np.any(m==0):raise Stop('Bad multipliers '+layer)
            words=build_rom_words(w)
            biaswords=b.view(np.uint32)
            multwords=m
            names=filenames(layer)
            for k,data in (('weights',words),('bias',biaswords),('mult',multwords)):
                p=rom_dir/names[k]
                with p.open('x',encoding='ascii',newline='\n') as f:f.write(text_for_words(data))
            # Independently re-open the physical HEX files and inspect each address/lane.
            rw=read_hex_file(rom_dir/names['weights'],len(words))
            rb=read_hex_file(rom_dir/names['bias'],oc)
            rm=read_hex_file(rom_dir/names['mult'],oc)
            if not np.array_equal(rw,words):raise Stop('Weight word readback mismatch '+layer)
            if not np.array_equal(decode_weight_rom(rw,shape),w):raise Stop('Signed S8 readback mismatch '+layer)
            if not np.array_equal(signed_i32_readback(rb),b):raise Stop('Signed S32 readback mismatch '+layer)
            if not np.array_equal(rm,m):raise Stop('Q24 U32 readback mismatch '+layer)
            verify_padding(rw,shape)
            manifest[layer]={'weights':int(w.size),'weight_rom_words':len(words),
                 'bias_words':oc,'mult_words':oc,'padding_lanes':4*len(words)-int(w.size),
                 'files':{k:{'name':names[k],'sha256':sha256(rom_dir/names[k]),
                             'lines':{'weights':len(words),'bias':oc,'mult':oc}[k]} for k in names},
                 'readback_exact':True}
    if sum(v['weights'] for v in manifest.values())!=3688:raise Stop('Total weight count')
    if sum(v['weight_rom_words'] for v in manifest.values())!=1072:raise Stop('Total packed word count')
    if sum(v['padding_lanes'] for v in manifest.values())!=600:raise Stop('Total padding count')
    if sum(len(v['files']) for v in manifest.values())!=15:raise Stop('Expected exactly 15 ROM HEX files')
    return manifest

def validate(root,step35_dir):
    import step35_audit_packed_weight_index_semantics as s35
    supplied=Path(step35_dir)
    parent=(root/'reports'/STEP35_PARENT).resolve()
    p=supplied.resolve()
    if supplied.is_symlink() or not p.is_dir() or p.parent!=parent:
        raise Stop('--step35-dir must be an immutable timestamp folder under '+str(parent))
    rep=p/STEP35_REPORT
    if rep.is_symlink():raise Stop('Step35 report symlink forbidden')
    j=json_obj(rep)
    if j.get('status')!='STEP35_READ_ONLY_STATIC_INDEX_EVIDENCE_NOT_CERTIFIED':
        raise Stop('Step35 immutable report status mismatch')
    if j.get('checkpoint_sha256')!=CKPT_SHA or j.get('int8_npz_sha256')!=SOURCE_SHA or j.get('isolated_rtl_sha256')!=RTL_SHA:
        raise Stop('Step35 frozen SHA mismatch')
    for key in ('rtl_address_semantics_certified','packed_oc_lane_ownership_certified','rtl_cycle_simulated',
                'rtl_bit_exact_certified','rom_hex_exported','fpga_baseline_modified','test_reused'):
        if j.get(key) is not False:raise Stop('Step35 safety flag drift: '+key)
    prior=s35.validate(root,j.get('step34_dir',''))
    if j.get('step34_report_sha256')!=prior['step34_sha256']:raise Stop('Step34 report SHA drift')
    if j.get('assignment_rhs')!=prior['analysis']['assignment_rhs'] or j.get('hypothetical_packing')!=prior['analysis']['hypothetical_packing']:
        raise Stop('Step35 source report content mismatch')
    # Confirm all intended new HEX basenames are EXACTLY the legacy RTL's 15 readmemh names.
    # This check NEVER opens any existing legacy HEX file.
    code=prior['rtl'].read_text(encoding='utf-8-sig',errors='replace')
    needed=[name for layer in SHAPES for name in filenames(layer).values()]
    matched=re.findall(r'\"([^\"\r\n]*\.hex)\"',code,re.I)
    matched=[x.replace('\\','/').rsplit('/',1)[-1] for x in matched]
    if sorted(matched)!=sorted(needed):
        raise Stop('15 HEX filenames in frozen RTL differ from exported HEX names')
    # Re-extract actual frozen RTL code, compare its branch formulas exhaustively.
    rhs=prior['analysis']['assignment_rhs'].get('packed_widx',[])
    matches=verify_index_equations(rhs)
    actual=prior['npz']
    if sha256(actual)!=SOURCE_SHA:raise Stop('Actual Step4 NPZ SHA drift')
    if sha256(prior['rtl'])!=RTL_SHA:raise Stop('Isolated RTL SHA drift')
    return {'step35_dir':p,'step35_report_sha256':sha256(rep),
            'step4_npz':actual,'rtl_equations':matches}

def emit(ctx):
    print('[PASS] STEP36 Step35..28 linked reports, frozen Step4 NPZ and isolated RTL SHA verified')
    print('[RTL_ADDRESS_ALGEBRA]',json.dumps({k:{'rhs':x['rtl_rhs'],'words':x['words'],
      'numerically_equal_to_oc_group_reference':x['index_match_exhaustive']} for k,x in ctx['rtl_equations'].items()},sort_keys=True))
    print('[FROZEN]',json.dumps({'checkpoint_sha256':CKPT_SHA,'int8_npz_sha256':SOURCE_SHA,
        'isolated_rtl_sha256':RTL_SHA,'step35_report_sha256':ctx['step35_report_sha256']},sort_keys=True))

def selftest():
    import numpy as np
    rhs=[{'rhs':x} for x in ['0',
        '(group_idx << 3) + (group_idx << 2) + (group_idx << 1) + ci',
        '(group_idx << 3) + group_idx + tap_index',
        '(group_idx << 5) + (group_idx << 4) + (group_idx << 2) + (group_idx << 1) + (ci << 3) + ci + tap_index',
        '(group_idx << 6) + (group_idx << 4) + (group_idx << 3) + (group_idx << 1) + (ci << 3) + ci + tap_index',
        '(group_idx << 6) + (group_idx << 5) + (group_idx << 4) + (group_idx << 3) + (group_idx << 2) + (group_idx << 1) + (ci << 3) + ci + tap_index']]
    matches=verify_index_equations(rhs)
    assert len(matches)==5
    try:
        verify_index_equations([{'rhs':x['rhs'].replace('group_idx << 6','group_idx << 5')} for x in rhs])
    except Stop:pass
    else:raise Stop('Formula mutation not detected')
    rng=np.random.default_rng(36)
    with tempfile.TemporaryDirectory(prefix='step36_') as temp:
        td=Path(temp)
        arrays={}
        for n,shape in SHAPES.items():
            arrays[n+'_weight']=rng.integers(-127,128,size=shape,dtype=np.int16).astype(np.int8)
            arrays[n+'_bias']=rng.integers(-1_000_000,1_000_000,size=shape[0],dtype=np.int32)
            arrays[n+'_mult']=rng.integers(1,2**24,size=shape[0],dtype=np.uint32)
            arrays[n+'_weight_scale']=np.ones((shape[0],),dtype=np.float64)
            arrays[n+'_output_scale']=np.ones((5,),dtype=np.float64) if n=='head' else np.array(1.,dtype=np.float64)
        f=td/'sample.npz';np.savez(f,**arrays)
        rom=td/'rom';rom.mkdir()
        manifest=encode_all(f,rom)
        assert len(list(rom.glob('*.hex')))==15
        assert sum(x['padding_lanes'] for x in manifest.values())==600
        original=rom/'conv1_weights_i8_packed4.hex'
        lines=original.read_text().splitlines();lines[0]='00000000' if lines[0]!='00000000' else 'FFFFFFFF'
        original.write_text('\n'.join(lines)+'\n',encoding='ascii',newline='\n')
        w=read_hex_file(original,18)
        if np.array_equal(decode_weight_rom(w,SHAPES['conv1']),arrays['conv1_weight']):
            raise Stop('Corrupted HEX not detected')
    print('[STEP36_BUILD]',BUILD)
    print('[PASS] STEP36 five frozen RTL packed_widx expressions numerically match 5 C47 layers')
    print('[PASS] STEP36 synthetic 15 HEX write/readback, 3688 signed weights, bias S32, mult Q24 U32 and padding')
    print('[PASS] STEP36 simulated HEX corruption detection')
    print('[SAFE] Temporary files only; original FPGA project, Step4 NPZ, RTL, Golden and TEST untouched')

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ms=ap.add_mutually_exclusive_group(required=True)
    for m in ('self-test','preflight','export'):ms.add_argument('--'+m,action='store_true')
    ap.add_argument('--step35-dir',type=Path)
    a=ap.parse_args()
    if a.self_test:return selftest()
    if a.step35_dir is None:ap.error('--step35-dir required')
    root=Path(__file__).resolve().parents[1]
    if root.name!='UAV_CNN_RETRAIN_V2' or not (root/'tools').is_dir():
        raise Stop('Copy script into C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/tools')
    ctx=validate(root,a.step35_dir)
    emit(ctx)
    if a.preflight:
        print('[SAFE] READ ONLY; no ROM, RTL, TEST or reports modified')
        print('[HOLD] Algebraic address match only. No Verilog branch/lane timing or RTL bit-exact proof')
        return
    parent=root/'reports'/OUT_PARENT
    parent.mkdir(exist_ok=True,parents=True)
    out=parent/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(exist_ok=False)
    rom=out/'rom';rom.mkdir()
    manifest=encode_all(ctx['step4_npz'],rom)
    report={'status':'STEP36_15_HEX_PC_READBACK_PASS_RTL_NOT_CERTIFIED',
       'created_utc':datetime.now(timezone.utc).isoformat(),
       'step35_dir':str(ctx['step35_dir']),'step35_report_sha256':ctx['step35_report_sha256'],
       'checkpoint_sha256':CKPT_SHA,'int8_npz_sha256':SOURCE_SHA,'isolated_rtl_sha256':RTL_SHA,
       'rtl_address_equations':ctx['rtl_equations'],'manifest':manifest,
       'hex_files_written':15,'hex_readback_exact':True,'rtl_cycle_simulated':False,
       'rtl_bit_exact_certified':False,'rom_paths_remapped':False,
       'fpga_baseline_modified':False,'test_reused':False}
    (out/'rom_export_step36.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8',newline='\n')
    txt=['STEP36 STEP4 INT8/Q24 ROM EXPORT - PC READBACK ONLY',
      'Checkpoint SHA256: '+CKPT_SHA,'NPZ SHA256: '+SOURCE_SHA,
      'Isolated RTL SHA256: '+RTL_SHA,'',
      'The RTL index equations were checked algebraically for all valid OC-group, IC and tap combinations.',
      'This is NOT a cycle-simulation or RTL bit-exact certificate.','',
      'ROM data layout: 32-bit uppercase HEX words, lane0 in [7:0], lane3 in [31:24].',
      'Weights are signed 8-bit two-complement; biases signed 32-bit; Q24 multipliers unsigned 32-bit.','',
      'FILES (15):']
    for layer,x in manifest.items():
        txt.append('\n'+layer+': '+str(x['weights'])+' weights / '+str(x['weight_rom_words'])+' ROM words / '+str(x['padding_lanes'])+' padding lanes')
        for kind,f in x['files'].items():txt.append('  '+kind+': rom/'+f['name']+'  sha256='+f['sha256'])
    txt+=['','BLOCKERS REMAIN:','1. No RTL copy remapped to these HEX files.',
          '2. No cycle-accurate ROM lane/handshake test.',
          '3. No 8/8 CNN golden-vector RTL comparison.',
          '4. No FPGA synthesis, timing, or board test.',
          'Never copy ROM files over the frozen UAV_CNN_PRIMER25K project.']
    (out/'rom_export_step36.txt').write_text('\n'.join(txt)+'\n',encoding='utf-8',newline='\n')
    print('[ROM_EXPORT]',json.dumps({'files':15,'weight_elements':3688,'weight_words':1072,
        'padding_lanes':600,'signed_bias_and_unsigned_q24_readback':True,
        'all_15_hex_readback_exact':True},sort_keys=True))
    print('[OUTPUT]',out)
    print('[HOLD] PC HEX readback PASS is NOT RTL simulation, FPGA bit-exact or hardware PASS')
    print('[SAFE] Wrote only NEW Step36 ROM/JSON/TXT, original RTL/ROM/HEX/TEST unchanged')

if __name__=='__main__':
    try:main()
    except (Stop,RuntimeError,ValueError,TypeError,KeyError,IndexError,OSError,ImportError,AssertionError,SyntaxError) as e:
        print('[STOP]',type(e).__name__+':',e,file=sys.stderr)
        sys.exit(1)
