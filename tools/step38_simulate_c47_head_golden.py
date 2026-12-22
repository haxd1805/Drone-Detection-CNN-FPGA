#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STEP38 - C47 Step4 RTL end-to-end head-vs-PC-golden test using Icarus Verilog.

Safety: operate ONLY on the Step37 remapped isolated RTL and previously locked
Step27 TRAIN golden raw BINs. No training, TEST, VAL, checkpoint alteration,
retuning, original FPGA RTL/ROM/HEX modification, or FPGA certification.

From C:\\FPGA\\Projects\\UAV_CNN_RETRAIN_V2:
 py tools\\step38_simulate_c47_head_golden.py --self-test
 py tools\\step38_simulate_c47_head_golden.py --preflight --step37-dir "<Step37 output>"
 py tools\\step38_simulate_c47_head_golden.py --smoke --step37-dir "<Step37 output>"
 py tools\\step38_simulate_c47_head_golden.py --verify --step37-dir "<Step37 output>" --smoke-dir "<Step38 smoke output>"

Step38 smoke and verify are REAL full CNN RTL Icarus simulations, not ROM-only.
A mismatch, X/Z, missing done or simulation timeout is a FAIL/HOLD (not PASS).
Each vector independently resets the CNN; multi-tile seamless re-arm is outside
Step38's claim and requires a separate verification later.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import re
import shutil
import subprocess
import sys
import tempfile
import threading
from datetime import datetime, timezone
from pathlib import Path

BUILD='STEP38_WINDOWS_ASCII_RELATIVE_TB_PATHS_FIXED_20261028'
PROJECT='UAV_CNN_RETRAIN_V2'
CKPT_SHA='e131320a4673d2469108559638d280c2bdc572d96aec7fbce56624781d974960'
NPZ_SHA='9f86cbbe6b8499a36ad9de5b9937fd9f56dfa138e6e5bd4d66bb738864208444'
FROZEN_RTL_SHA='3d292697cf6f38535f76a478669069772a952a2046170e6cfa735a73ba212c2f'
STEP28_REPORT_SHA='8486bc7f26c39908c6c55956969bfddf9b89315139df205bbf2e183f4f4fbb02'
STEP28_REL='roboflow_int8_golden_integrity_step28/20261028_004608_844908/golden_integrity_step28.json'
GOLDEN_REL='roboflow_int8_train_golden_step27/20261028_003648_327530'
STEP37_PARENT='roboflow_c47_step4_rom_rtl_sim_step37'
OUT_PARENT='roboflow_c47_full_rtl_head_step38'
STEP37_JSON='rom_rtl_sim_step37.json'
RTL_NAME='uav_cnn_pingpong_4mac_packed_moderate_v1.v'
TOP='uav_cnn_pingpong_4mac_packed_moderate_v1'
INPUT_COUNT=96*96
HEAD_COUNT=5*24*24
class Stop(RuntimeError):pass

def need(ok,msg):
    if not ok:raise Stop(msg)

def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()

def jread(p):
    p=Path(p)
    need(p.is_file() and not p.is_symlink(),'Missing/unsafe JSON: '+str(p))
    r=json.loads(p.read_text(encoding='utf-8-sig'))
    need(isinstance(r,dict),'JSON object expected '+str(p))
    return r

def safe_child(base,name):
    base=Path(base).resolve()
    need(isinstance(name,str) and re.fullmatch(r'[a-zA-Z0-9_.-]+',name) is not None,'Unsafe filename '+str(name))
    p=base/name
    need(p.is_file() and not p.is_symlink() and p.resolve().parent==base,'Missing/unsafe file '+str(p))
    return p

def validate(root,step37_dir):
    import step37_simulate_step4_rom_in_rtl as s37
    import step28_audit_locked_int8_golden_vectors as s28
    out=Path(step37_dir).resolve()
    need(not Path(step37_dir).is_symlink() and out.is_dir() and out.parent==(root/'reports'/STEP37_PARENT).resolve(),
         '--step37-dir must be a direct timestamp directory under reports/'+STEP37_PARENT)
    rep_path=out/STEP37_JSON; j=jread(rep_path)
    need(j.get('status')=='STEP37_ROM_CYCLE_SIM_PASS_ONLY_CNN_NOT_CERTIFIED','Step37 status changed')
    for k,w in [('checkpoint_sha256',CKPT_SHA),('int8_npz_sha256',NPZ_SHA),
                ('frozen_rtl_sha256',FROZEN_RTL_SHA),('legacy_rom_paths_replaced',15),
                ('hex_readback_exact',True),('rom_only_cycle_simulated',True),
                ('rtl_full_cnn_simulated',False),('rtl_bit_exact_certified',False),
                ('fpga_baseline_modified',False),('test_reused',False)]:
        need(j.get(k)==w,'Step37 report locked field changed '+k)
    need(j.get('simulation',{}).get('returncode')==0 and
         j['simulation'].get('rom_values_match_npz') is True and
         j['simulation'].get('rtl_cycle_simulated') is True,
         'Step37 actual ROM simulation was not PASS')
    need('[TOP_READMEMH_PASS]' in safe_child(out,'simulation_stdout.txt').read_text(encoding='utf-8',errors='replace'),
         'Step37 missing actual Icarus hierarchy PASS')
    need('[STEP37_PASS_ROM_ONLY]' in (out/'simulation_stdout.txt').read_text(encoding='utf-8',errors='replace'),
         'Step37 missing ROM success marker')
    rtl=safe_child(out,RTL_NAME)
    need(sha(rtl)==j.get('remapped_copy_sha256'),'Step37 remapped RTL copy hash changed')
    # Recompute expected isolated RTL/Step4 ROM mapping from Step36+RTL and compare
    # the byte-exact Step37 remapped copy; never use or modify original FPGA RTL.
    old=s37.validate(root,j.get('step36_dir',''))
    need(old['report_sha256']==j.get('step36_report_sha256'),'Step36 provenance drift')
    need(old['remapped'].encode('utf-8')==rtl.read_bytes(),'Step37 copy differs from expected remapping')
    golden=(root/'reports'/GOLDEN_REL).resolve()
    need(golden.is_dir() and golden.parent==(root/'reports'/'roboflow_int8_train_golden_step27').resolve(),
         'Locked Step27 golden directory missing')
    step27=jread(golden/'summary_step27.json')
    for k,w in [('status','STEP27_TRAIN_ONLY_INT8_Q24_PC_GOLDEN_NOT_RTL_CERTIFIED'),
                ('checkpoint_sha256',CKPT_SHA),('npz_sha256',NPZ_SHA),
                ('vector_count',8),('train_positive',4),('train_negative',4),
                ('calibration_overlap',0),('uncertain_overlap',0),
                ('test_images_or_labels_opened',False)]:
        need(step27.get(k)==w,'Step27 golden summary locked field changed '+k)
    audit=root/'reports'/STEP28_REL
    need(sha(audit)==STEP28_REPORT_SHA,'Frozen Step28 independent numerical audit SHA changed')
    aj=jread(audit)
    need(aj.get('status')=='STEP28_GOLDEN_FILE_AND_PC_ARITHMETIC_AUDITED_NOT_RTL_CERTIFIED',
         'Step28 audit status mismatch')
    need(Path(aj.get('step27_result_dir','')).resolve()==golden,
         'Step28 audit does not refer to this Step27 golden set')
    need(aj.get('tensor_arrays_exact')==128 and aj.get('all_8_vector_traces_match_script36_replay') is True,
         'Step28 audit numerical completeness changed')
    vectors=s28.metadata_files_readonly(golden,step27)
    need(len(vectors)==8,'Expected eight immutable TRAIN vectors')
    return {'step37':out,'step37_report_sha256':sha(rep_path),'rtl':rtl,
            'rtl_sha256':sha(rtl),'step36_report_sha256':old['report_sha256'],
            'step27_summary_sha256':sha(golden/'summary_step27.json'),
            'step28_report_sha256':STEP28_REPORT_SHA,'vectors':vectors,'golden':golden}

def write_hex(blob,out):
    out.write_text(''.join(f'{x:02x}\n' for x in blob),encoding='ascii',newline='\n')
    need(out.stat().st_size==len(blob)*3,'Hex export length mismatch')
    lines=out.read_text(encoding='ascii').splitlines()
    need(bytes(int(s,16) for s in lines)==blob,'Temporary TB hex conversion mismatch')


def tb_content(vectors,simdir,max_cycles):
    """Generate interface-level TB without guessing internal CNN RAM names.
    All stimulus and reference come only from Step27 locked TRAIN BINs.
    """
    hdr=[
      '`timescale 1ns/1ps',
      'module step38_tb;',
      '  reg clk=0; always #5 clk=~clk;',
      '  reg rst_n=0, in_we=0, start=0, out_re=0;',
      '  reg [13:0] in_addr=0; reg [7:0] in_data=0;',
      '  reg [11:0] out_addr=0;',
      '  wire busy,done; wire [7:0] out_data;',
      '  wire [2:0] debug_layer; wire [3:0] debug_state;',
      f'  {TOP} dut(.clk(clk), .rst_n(rst_n), .in_we(in_we), .in_addr(in_addr),',
      '   .in_data(in_data), .start(start), .busy(busy), .done(done),',
      '   .out_re(out_re), .out_addr(out_addr), .out_data(out_data),',
      '   .debug_layer(debug_layer), .debug_state(debug_state));',
      f'  reg [7:0] inp[0:{INPUT_COUNT-1}];',
      f'  integer i,cycles,fd;',
      '  reg completed;',
      '  initial begin',
      '    #1;',
    ]
    for n,v in enumerate(vectors,1):
        # Icarus on Windows may corrupt non-ASCII absolute paths under %TEMP%
        # (e.g. a localized Windows user profile) into 0xff bytes in Verilog
        # string literals. Use ONLY ASCII relative paths and run vvp with
        # cwd=simdir. This is also safe for spaces and Unicode in the CWD.
        inhex=f'vector_{n:02d}/input.hex'
        outhex=f'vector_{n:02d}/actual_head.hex'
        name=v['name']
        need(isinstance(name,str) and re.fullmatch(r'[A-Za-z0-9_.-]+',name) is not None,
             'Unsafe synthetic/locked vector name in Verilog TB: '+str(name))
        hdr += [
           f'    $display("[VECTOR_BEGIN] index={n} name={name}");',
           '    @(negedge clk); rst_n=0; in_we=0; start=0; out_re=0; in_addr=0; out_addr=0;',
           '    repeat (6) @(negedge clk);',
           '    rst_n=1;',
           '    repeat (4) @(negedge clk);',
           f'    $readmemh("{inhex}",inp);',
           f'    for(i=0;i<{INPUT_COUNT};i=i+1) begin',
           '      @(negedge clk); in_we=1; in_addr=i; in_data=inp[i];',
           '    end',
           '    @(negedge clk); in_we=0; in_addr=0; in_data=0;',
           '    repeat (3) @(negedge clk);',
           '    start=1;',
           '    @(negedge clk); start=0;',
           '    completed=0; cycles=0;',
           f'    begin: wait_done_{n}',
           f'      for(cycles=0;cycles<{max_cycles};cycles=cycles+1) begin',
           '        @(negedge clk);',
           '        if(done===1\'b1) begin completed=1; disable wait_done_'+str(n)+'; end',
           f'        if(cycles>0 && (cycles%1000000)==0) $display("[RTL_PROGRESS] vector={n} cycles=%0d layer=%0d state=%0d",cycles,debug_layer,debug_state);',
           '      end',
           '    end',
           f'    if(!completed) $fatal(1,"[RTL_TIMEOUT] vector={n} limit={max_cycles} layer=%0d state=%0d",debug_layer,debug_state);',
           f'    $display("[RTL_DONE] vector={n} cycles=%0d",cycles);',
           f'    fd=$fopen("{outhex}","w");',
           f'    if(fd==0) $fatal(1,"[FILE_OPEN_ERROR] vector={n}");',
           f'    for(i=0;i<{HEAD_COUNT};i=i+1) begin',
           '      @(negedge clk); out_re=1; out_addr=i;',
           '      @(posedge clk); #1;',
           f'      if ((^out_data) === 1\'bx) $fatal(1,"[RTL_XZ_HEAD] vector={n} address=%0d",i);',
           '      $fwrite(fd,"%02h\\n",out_data);',
           '    end',
           '    @(negedge clk); out_re=0; out_addr=0;',
           '    $fclose(fd);',
           f'    $display("[RTL_HEAD_CAPTURED] vector={n} bytes={HEAD_COUNT}");',
           ]
    hdr += [
        f'    $display("[STEP38_END_CAPTURE] vectors={len(vectors)}");',
        '    $finish;',
        '  end',
        'endmodule',
    ]
    return '\n'.join(hdr)+'\n'

def compare_outputs(vectors,folder):
    results=[];all_match=True
    for n,v in enumerate(vectors,1):
        name=v['name'];ff=v['files']; reference=ff['head_s8_CHW_raw.bin'].read_bytes()
        gotfile=folder/f'vector_{n:02d}'/'actual_head.hex'
        entry={'index':n,'name':name,'bytes_expected':HEAD_COUNT,'head_ref_sha256':sha(ff['head_s8_CHW_raw.bin']),
               'match':False,'mismatch_count':None,'examples':[]}
        if not gotfile.is_file() or gotfile.is_symlink():
            entry['error']='RTL did not produce head output file'
        else:
            lines=gotfile.read_text(encoding='ascii',errors='replace').splitlines()
            bad=[i for i,s in enumerate(lines) if not re.fullmatch('[0-9a-fA-F]{2}',s)]
            if len(lines)!=HEAD_COUNT or bad:
                entry['error']=f'Malformed / X/Z output: {len(lines)} lines, first bad lines {bad[:5]}'
            else:
                actual=bytes(int(s,16) for s in lines)
                mismatches=[i for i,(a,b) in enumerate(zip(actual,reference)) if a!=b]
                entry['mismatch_count']=len(mismatches)
                entry['match']=not mismatches
                entry['head_actual_sha256']=hashlib.sha256(actual).hexdigest()
                entry['examples']=[{'flat_index':i,'channel':i//576,'y':(i%576)//24,
                                    'x':i%24,'expected_s8':(reference[i] if reference[i]<128 else reference[i]-256),
                                    'rtl_s8':(actual[i] if actual[i]<128 else actual[i]-256)}
                                   for i in mismatches[:12]]
        results.append(entry)
        if not entry['match']:all_match=False
    return all_match,results

def perform(root,ctx,vectors,mode,max_cycles,timeout_sec):
    iv=shutil.which('iverilog');vp=shutil.which('vvp')
    need(iv is not None and vp is not None,'Both iverilog and vvp must be on PATH')
    outparent=root/'reports'/OUT_PARENT
    outparent.mkdir(parents=True,exist_ok=True)
    out=outparent/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(exist_ok=False)
    for n,v in enumerate(vectors,1):
        d=out/f'vector_{n:02d}';d.mkdir()
        blob=v['files']['input_u8_CHW_raw.bin'].read_bytes()
        need(len(blob)==INPUT_COUNT,'Input changed length before conversion')
        need(hashlib.sha256(blob).hexdigest()==v['meta']['input_bin_sha256'],'Input source changed during conversion')
        write_hex(blob,d/'input.hex')
    tb=out/'step38_head_tb.v';tb.write_text(tb_content(vectors,out,max_cycles),encoding='utf-8',newline='\n')
    # Only NEW simulation workspace copy, never edit the frozen Step37 RTL.
    rtl_copy=out/RTL_NAME
    shutil.copyfile(ctx['rtl'],rtl_copy)
    need(sha(rtl_copy)==ctx['rtl_sha256'],'Sim workspace RTL copy SHA differs from Step37')
    exe=out/'step38_head_tb.vvp'
    # All file arguments going into Icarus are ASCII basenames, with cwd=out.
    comp=subprocess.run([iv,'-g2012','-s','step38_tb','-o',exe.name,tb.name,rtl_copy.name],
        cwd=out,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,errors='replace',timeout=120,check=False)
    (out/'compile_stdout.txt').write_text(comp.stdout,encoding='utf-8',newline='\n')
    (out/'compile_stderr.txt').write_text(comp.stderr,encoding='utf-8',newline='\n')
    if comp.returncode!=0:
        (out/'STEP38_FAILED.txt').write_text('Icarus compilation error\n'+comp.stderr[-4000:],encoding='utf-8')
        print('[OUTPUT]',out)
        raise Stop('Step38 RTL testbench compilation failed; see compile_stderr.txt')
    print('[RTL_SIM_START]',json.dumps({'mode':mode,'vectors':len(vectors),'max_cycles_per_vector':max_cycles,'timeout_seconds':timeout_sec}),flush=True)
    # Stream progress to the user while vvp runs. A reader thread prevents a
    # stuck simulator with no output from bypassing the wall-clock timeout.
    sim=subprocess.Popen([vp,exe.name],cwd=out,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
          text=True,errors='replace',bufsize=1,stdin=subprocess.DEVNULL)
    lines=[]
    log_path=out/'simulation_stdout.txt'
    def forward():
        with log_path.open('w',encoding='utf-8',newline='\n') as fp:
            for line in sim.stdout:
                fp.write(line);fp.flush()
                lines.append(line)
                if any(mark in line for mark in ('[VECTOR_BEGIN]','[RTL_PROGRESS]',
                        '[RTL_DONE]','[RTL_HEAD_CAPTURED]','[RTL_TIMEOUT]',
                        '[RTL_XZ_HEAD]','[STEP38_END_CAPTURE]','FATAL:','ERROR:')):
                    print('[VVP]',line.rstrip(),flush=True)
    t=threading.Thread(target=forward,daemon=True)
    t.start()
    timed_out=False
    try:rc=sim.wait(timeout=timeout_sec)
    except subprocess.TimeoutExpired:
        timed_out=True
        sim.kill()
        sim.wait(timeout=30)
        rc=124
    t.join(timeout=30)
    if timed_out:
        timeout_msg='[SIM_WALL_TIMEOUT] exceeded --timeout-sec\n'
        with log_path.open('a',encoding='utf-8',newline='\n') as fp:fp.write(timeout_msg)
        lines.append(timeout_msg)
    stdout=''.join(lines)
    done=re.findall(r'\[RTL_DONE\] vector=(\d+) cycles=(\d+)',stdout)
    captures=re.findall(r'\[RTL_HEAD_CAPTURED\] vector=(\d+) bytes=(\d+)',stdout)
    full=rc==0 and f'[STEP38_END_CAPTURE] vectors={len(vectors)}' in stdout and len(done)==len(vectors) and len(captures)==len(vectors)
    all_match,results=compare_outputs(vectors,out)
    success=full and all_match
    report={'status':('STEP38_'+mode.upper()+'_RTL_HEAD_BYTE_EXACT_PASS' if success else 'STEP38_'+mode.upper()+'_RTL_HEAD_FAIL_OR_INCOMPLETE'),
          'created_utc':datetime.now(timezone.utc).isoformat(),'mode':mode,'vectors_requested':len(vectors),
          'vectors_bit_exact':sum(x['match'] for x in results),'entire_full_cnn_simulation_completed':full,
          'rtl_head_bit_exact':success,'hw_fpga_tested':False,'head_reference_chw_s8':True,
          'checkpoint_sha256':CKPT_SHA,'npz_sha256':NPZ_SHA,'rtl_snapshot47_sha256':FROZEN_RTL_SHA,
          'remapped_rtl_sha256':ctx['rtl_sha256'],'step37_report_sha256':ctx['step37_report_sha256'],
          'step27_summary_sha256':ctx['step27_summary_sha256'],'step28_report_sha256':STEP28_REPORT_SHA,
          'source_originals_modified':False,'test_reused':False,'golden_from_train_only':True,
          'sim_returncode':rc,'sim_wall_timeout':timed_out,'max_cycles_per_vector':max_cycles,
          'testbench_sha256':sha(tb),'sim_workspace_rtl_sha256':sha(rtl_copy),'done_cycles':done,'capture_markers':captures,'vectors':results}
    (out/'rtl_head_result_step38.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8',newline='\n')
    (out/'rtl_head_result_step38.txt').write_text(
       'STEP38 REAL ICARUS FULL CNN RTL -> TRAIN PC GOLDEN HEAD\n'+
       'status: '+report['status']+'\n'+
       'sim return code: '+str(rc)+'\n'+
       'mismatches: '+json.dumps([{'name':x['name'],'error':x.get('error'),
                 'mismatch_count':x['mismatch_count'],'examples':x['examples']} for x in results if not x['match']],indent=2)+'\n'+
       'Source files never modified. This is simulation, NOT FPGA board validation.\n',
       encoding='utf-8',newline='\n')
    for x in results:
        print('[GOLDEN_COMPARE]',json.dumps({'index':x['index'],'name':x['name'],
            'match':x['match'],'mismatch_count':x['mismatch_count'],
            'first_mismatch':(x['examples'][0] if x['examples'] else None),'error':x.get('error')},sort_keys=True),flush=True)
    print('[RTL_SIM]',json.dumps({'returncode':rc,'full_cnn_completed':full,'vectors':len(vectors),
        'head_exact':sum(x['match'] for x in results),'wall_timeout':timed_out,'done':done},sort_keys=True),flush=True)
    print('[OUTPUT]',out,flush=True)
    if not success:
        print('[HOLD] Full CNN RTL head does NOT yet match all requested PC golden vectors. No FPGA certification.',flush=True)
        raise Stop('RTL CNN mismatch, X/Z, timeout or incomplete capture. Inspect Step38 report and simulation_stdout.txt')
    print('[PASS] STEP38 '+mode.upper()+' real full CNN RTL head bytes match TRAIN PC golden exactly',flush=True)
    print('[HOLD] RTL output equivalence only. Multi-tile without reset, postprocess, synthesis, timing and FPGA still unverified',flush=True)
    print('[SAFE] Original checkpoint/RTL/HEX/NPZ/golden/TEST unchanged',flush=True)
    return out

def validate_smoke(root,step37_sha,smoke_dir):
    p=Path(smoke_dir).resolve()
    need(not Path(smoke_dir).is_symlink() and p.is_dir() and p.parent==(root/'reports'/OUT_PARENT).resolve(),
         '--smoke-dir must be a Step38 timestamp folder')
    j=jread(p/'rtl_head_result_step38.json')
    need(j.get('status')=='STEP38_SMOKE_RTL_HEAD_BYTE_EXACT_PASS' and j.get('mode')=='smoke'
         and j.get('vectors_requested')==1 and j.get('vectors_bit_exact')==1 and
         j.get('entire_full_cnn_simulation_completed') is True and j.get('rtl_head_bit_exact') is True,
         'Smoke is not fully PASS')
    need(j.get('step37_report_sha256')==step37_sha and j.get('checkpoint_sha256')==CKPT_SHA
         and j.get('npz_sha256')==NPZ_SHA,'Smoke provenance differs from Step37')
    need(sha(p/'step38_head_tb.v')==j['testbench_sha256'],'Smoke testbench modified after PASS')
    need(len(j.get('vectors',[]))==1 and j['vectors'][0].get('match') is True,
         'Smoke golden comparison incomplete')
    return p

def selftest():
    with tempfile.TemporaryDirectory(prefix='step38_synthetic_') as t:
        p=Path(t)
        orig=bytes((i*37+13)&255 for i in range(INPUT_COUNT))
        data=bytes((i*19+7)&255 for i in range(HEAD_COUNT))
        d=p/'vector_01';d.mkdir()
        write_hex(orig,d/'input.hex')
        got=d/'actual_head.hex';write_hex(data,got)
        fake={'name':'rf_synthetic_t1','meta':{'input_bin_sha256':hashlib.sha256(orig).hexdigest()},
              'files':{'head_s8_CHW_raw.bin':p/'ref.bin'}}
        (p/'ref.bin').write_bytes(data)
        exact,rows=compare_outputs([fake],p)
        need(exact and rows[0]['mismatch_count']==0,'Synthetic exact comparison failed')
        b=bytearray(data);b[579]^=255
        write_hex(b,got)
        exact,rows=compare_outputs([fake],p)
        need(not exact and rows[0]['mismatch_count']==1 and rows[0]['examples'][0]['flat_index']==579,
             'Mutation detection failed')
        write_hex(data,got)
        # Build a synthetic top module with the actual Step37 bus contract and
        # an explicit synchronous output RAM to validate generated TB timing.
        fake_source='''`timescale 1ns/1ps
module uav_cnn_pingpong_4mac_packed_moderate_v1(
 input clk,input rst_n,input in_we,input [13:0] in_addr,input [7:0] in_data,
 input start,output reg busy,output reg done,input out_re,input [11:0] out_addr,
 output reg [7:0] out_data,output [2:0] debug_layer,output [3:0] debug_state);
 assign debug_layer=0; assign debug_state=0;
 reg [7:0] image_mem[0:9215];
 always @(posedge clk) begin
   if(in_we) image_mem[in_addr]<=in_data;
   if(!rst_n) begin busy<=0;done<=0;end
   else if(start) begin busy<=1;done<=0; end
   else if(busy) begin busy<=0;done<=1;end
   if(out_re) out_data <= (out_addr*19+7);
 end
endmodule
'''
        v={'name':'rf_synthetic_t1','files':{'input_u8_CHW_raw.bin':p/'input.bin',
                'head_s8_CHW_raw.bin':p/'ref.bin'}}
        (p/'input.bin').write_bytes(orig)
        tb=tb_content([v],p,100)
        need('$readmemh("vector_01/input.hex",inp);' in tb and
             '$fopen("vector_01/actual_head.hex","w")' in tb,
             'Verilog TB does not use ASCII CWD-relative data file paths')
        need(str(p).replace('\\','/') not in tb,
             'Verilog TB accidentally contains an absolute Windows TEMP path')
        for needle in ('[VECTOR_BEGIN]','[RTL_DONE]','[RTL_HEAD_CAPTURED]',
                       'input.hex','actual_head.hex','@('):need(needle in tb,'Synthetic TB missing '+needle)
        (p/'syn.v').write_text(fake_source,encoding='utf-8')
        (p/'syn_tb.v').write_text(tb,encoding='utf-8')
        iv=shutil.which('iverilog');vp=shutil.which('vvp')
        if iv and vp:
            comp=subprocess.run([iv,'-g2012','-s','step38_tb','-o','syn.vvp','syn_tb.v','syn.v'],
                         cwd=p,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=30)
            need(comp.returncode==0,'Synthetic Icarus compilation failed: '+comp.stderr)
            sim=subprocess.run([vp,'syn.vvp'],cwd=p,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                               text=True,timeout=30)
            need(sim.returncode==0 and '[STEP38_END_CAPTURE] vectors=1' in sim.stdout,
                 'Synthetic Icarus TB failed: '+sim.stdout[-1200:])
            exact,rows=compare_outputs([fake],p)
            need(exact,'Synthetic Icarus head output failed exact compare')
            print('[PASS] STEP38 synthetic Icarus complete RTL input/start/done/head-read timing',flush=True)
        else:
            print('[INFO] Self-test Icarus execution skipped: iverilog/vvp not on this host PATH',flush=True)
    print('[STEP38_BUILD]',BUILD)
    print('[PASS] STEP38 9216 input / 2880 head unsigned byte conversion, CHW compare, mutation and mismatch localization')
    print('[PASS] STEP38 TB reset/input/start/done/synchronous-output capture generated')
    print('[PASS] STEP38 ASCII CWD-relative Verilog file paths and relative Icarus invocation regression')
    print('[SAFE] Synthetic temporary files only; no real FPGA/ROM/HEX/NPZ/golden/TEST accessed')

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    modes=ap.add_mutually_exclusive_group(required=True)
    for m in ('self-test','preflight','smoke','verify'):modes.add_argument('--'+m,action='store_true')
    ap.add_argument('--step37-dir',type=Path)
    ap.add_argument('--smoke-dir',type=Path)
    ap.add_argument('--max-cycles',type=int,default=25000000)
    ap.add_argument('--timeout-sec',type=int,default=2400)
    args=ap.parse_args()
    if args.self_test:return selftest()
    need(args.step37_dir is not None,'--step37-dir required')
    need(100000<=args.max_cycles<=100000000,'--max-cycles must be between 100000 and 100000000')
    need(60<=args.timeout_sec<=14400,'--timeout-sec must be between 60 and 14400 seconds')
    root=Path(__file__).resolve().parents[1]
    need(root.name==PROJECT and (root/'tools').is_dir(),
         'Copy step38 file into C:/FPGA/Projects/UAV_CNN_RETRAIN_V2/tools/')
    ctx=validate(root,args.step37_dir)
    print('[PASS] STEP38 Step37 ROM/Step36 HEX/Step27-28 TRAIN golden locked SHA and provenance verified')
    print('[FROZEN]',json.dumps({'checkpoint_sha256':CKPT_SHA,'int8_npz_sha256':NPZ_SHA,
          'isolated_rtl_snapshot_sha256':FROZEN_RTL_SHA,'step37_report_sha256':ctx['step37_report_sha256'],
          'golden_step27_sha256':ctx['step27_summary_sha256'],'golden_step28_sha256':STEP28_REPORT_SHA},sort_keys=True))
    print('[TB_INTERFACE]',json.dumps({'input_bytes':INPUT_COUNT,'head_bytes':HEAD_COUNT,
            'golden_vectors':8,'head_order':'S8 CHW channel,y,x','input_order':'U8 H,W row-major',
            'full_cnn_simulated':False,'actual_board_tested':False},sort_keys=True))
    if args.preflight:
        print('[SAFE] Preflight READ ONLY. No new copy/HEX/RTL/TEST/golden output written')
        print('[HOLD] Actual full CNN RTL simulation has not started')
        return
    if args.smoke:
        need(args.smoke_dir is None,'--smoke-dir only applies to --verify')
        return perform(root,ctx,ctx['vectors'][:1],'smoke',args.max_cycles,args.timeout_sec)
    need(args.smoke_dir is not None,'--verify requires --smoke-dir pointing to PASS Step38 smoke')
    sm=validate_smoke(root,ctx['step37_report_sha256'],args.smoke_dir)
    print('[SMOKE_PROVENANCE_PASS]',sm)
    return perform(root,ctx,ctx['vectors'],'verify',args.max_cycles,args.timeout_sec)

if __name__=='__main__':
    try:main()
    except (Stop,RuntimeError,ValueError,TypeError,KeyError,IndexError,AssertionError,OSError,
            ImportError,SyntaxError,UnicodeError,subprocess.TimeoutExpired) as exc:
        print('[STOP]',type(exc).__name__+':',exc,file=sys.stderr)
        sys.exit(1)
