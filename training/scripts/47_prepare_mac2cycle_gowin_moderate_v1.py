#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""C47: isolated Gowin synthesis/P&R project for C46 (Moderate 4MAC, Q24 early-exit, 2-cycle MAC).

Only stages the C46 RTL whose full-CNN Icarus result has been recorded, plus
15 frozen C38 ROM files. Original C38-C46 reports and legacy camera remain untouched.
Modes: --smoke-test, --preflight, --prepare, --verify.
No automatic Gowin runs, pin CST, bitstream, Test/Validation access or board programming.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import re
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REPORTS = ROOT / 'training' / 'reports'
C38 = REPORTS / 'milestone_D_candidate_ROM_38'
C44 = REPORTS / 'milestone_D_q24_earlyexit_44'
C46 = REPORTS / 'milestone_D_mac_issue_direct_46'
OUT = REPORTS / 'milestone_D_gowin_mac2cycle_47'
TOP = 'uav_cnn_pingpong_4mac_packed_moderate_v1'
RTL_SOURCE = C46 / 'uav_cnn_pingpong_4mac_packed_moderate_q24_mac2cycle_v1.v'
RTL_TARGET = TOP + '.v'
PROJECT = 'UAV_CNN_MODERATE_MAC2CYCLE_C47.gprj'
CONTRACT = 'gowin_mac2cycle_stage_contract_C47.json'
ROM_PREFIX = 'training/reports/milestone_D_candidate_ROM_38/'
CHECKPOINT_SHA = 'f81e7b5ee9dafd3ac6b22373633746d98e02ff5f7212c708b6fb3b6a9b1cec63'
C46_CYCLES = 2_889_228
C44_CYCLES = 3_942_156
ROM_LAYERS = ('conv1', 'conv2', 'conv3', 'conv4', 'head')
ROM_KINDS = ('weights_i8_packed4', 'bias_i32', 'requant_mult_q24')
ROM_DEPTHS = (18, 162, 360, 504, 28)
COUT = (6, 10, 14, 14, 5)
SDC_CONTENT = 'create_clock -name clk -period 20.000 [get_ports {clk}]\n'


def require(p: Path) -> Path:
    if not p.is_file():
        raise ValueError(f'Missing file: {p}')
    return p


def sha(p: Path) -> str:
    h=hashlib.sha256()
    with require(p).open('rb') as f:
        for data in iter(lambda:f.read(1<<20),b''):
            h.update(data)
    return h.hexdigest()


def readj(p: Path) -> dict:
    return json.loads(require(p).read_text(encoding='utf-8-sig'))


def xml_text() -> str:
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE gowin-fpga-project>
<Project>
    <Template>FPGA</Template>
    <Version>5</Version>
    <Device name="GW5A-25A" pn="GW5A-LV25MG121NC1/I0">gw5a25a-002</Device>
    <FileList>
        <File path="src/{RTL_TARGET}" type="file.verilog" enable="1"/>
        <File path="constraints/cnn_core_50mhz.sdc" type="file.sdc" enable="1"/>
    </FileList>
</Project>
'''


def staged_rtl(original: str, destination: Path) -> str:
    if original.count(ROM_PREFIX) != 15:
        raise ValueError('C46 RTL must contain exactly 15 C38 ROM paths')
    if original.count('module '+TOP+' (') != 1:
        raise ValueError('Unexpected RTL top module')
    if "if (req_multiplier <= 32'd1)" not in original:
        raise ValueError('Missing Q24 early-exit optimization')
    if 'S_MAC_ISSUE: begin' not in original or 'S_MAC_ADDR: begin' in original:
        raise ValueError('Missing 2-cycle MAC scheduling')
    for token in ('internal_raddr_q', 'weight_addr_q'):
        if token in original: raise ValueError('Unexpected registered MAC address: '+token)
    target=(destination/'rom').resolve().as_posix()+'/'
    if any(x in target for x in ('"','\n','\r','\\')):
        raise ValueError('Invalid absolute ROM destination')
    result=original.replace(ROM_PREFIX,target)
    if result.replace(target,ROM_PREFIX)!=original:
        raise ValueError('RTL staged with unexpected changes')
    return result


def preflight(verbose=True):
    contract38=readj(C38/'candidate_rom_contract_C38.json')
    gen46=readj(C46/'mac_issue_direct_contract_C46.json')
    sim46=readj(C46/'mac_issue_direct_simulation_C46.json')
    sim44=readj(C44/'q24_earlyexit_simulation_C44.json')
    if contract38.get('status')!='ISOLATED_CANDIDATE_ROM_NOT_RTL_BIT_EXACT':
        raise ValueError('Wrong C38 source ROM contract')
    if gen46.get('status')!='GENERATED_NOT_SIMULATED' or sim46.get('status')!='C46_FULL_BIT_EXACT_PASS':
        raise ValueError('C46 must have a recorded full-CNN Icarus PASS')
    if contract38.get('checkpoint_sha256')!=CHECKPOINT_SHA or gen46.get('checkpoint_sha256')!=CHECKPOINT_SHA:
        raise ValueError('Checkpoint SHA mismatch')
    if gen46.get('rom_contract_sha256')!=sha(C38/'candidate_rom_contract_C38.json'):
        raise ValueError('C38 ROM contract has changed since C46 generate')
    if gen46.get('C44_simulation_sha256')!=sha(C44/'q24_earlyexit_simulation_C44.json'):
        raise ValueError('C44 simulation provenance changed')
    if sim44.get('status')!='C44_ICARUS_FULL_CNN_BIT_EXACT_PASS' or sim44.get('optimized_cycles')!=C44_CYCLES:
        raise ValueError('C44 baseline simulation not recognized')
    source_sha=sha(RTL_SOURCE)
    if source_sha!=gen46.get('optimized_C46_sha256') or source_sha!=sim46.get('rtl_sha256'):
        raise ValueError('C46 RTL differs from generated + simulated module')
    if sim46.get('cycles')!=C46_CYCLES or sim46.get('saved_cycles')!=C44_CYCLES-C46_CYCLES:
        raise ValueError('Unexpected measured cycles for C46')
    if sim46.get('all_layer_writes')!=38592 or sim46.get('head_readback')!=2880:
        raise ValueError('Insufficient Icarus coverage')
    if gen46.get('predicted_total_cycles')!=C46_CYCLES:
        raise ValueError('C46 predicted/observed cycle mismatch')
    files=contract38.get('file_sha256',{})
    if len(files)!=15:
        raise ValueError('Missing 15 ROM checksum entries')
    for j,layer in enumerate(ROM_LAYERS):
        for kind in ROM_KINDS:
            name=f'{layer}_{kind}.hex'
            p=C38/name
            if sha(p)!=files.get(name):
                raise ValueError('Changed ROM HEX: '+name)
            raw=p.read_text(encoding='ascii').splitlines()
            wanted=ROM_DEPTHS[j] if kind==ROM_KINDS[0] else COUT[j]
            if len(raw)!=wanted or any(re.fullmatch(r'[a-fA-F0-9]{8}',line) is None for line in raw):
                raise ValueError(f'Wrong ROM depth/format: {name}')
    original=RTL_SOURCE.read_text(encoding='utf-8')
    staged_rtl(original,OUT)
    if verbose:
        print('C47 PREFLIGHT PASS: full-CNN C46 Icarus result + RTL/ROM SHA256 verified')
        print('  Moderate channels: 1-6-10-14-14-5; measured cycles/tile:', C46_CYCLES)
        print('  15/15 HEX verified, TEST/VAL untouched; existing Gowin projects unchanged')
    return original, files, sim46


def prepare():
    original,files,sim46=preflight()
    if OUT.exists():
        raise ValueError('C47 destination exists; refusing overwrite: '+str(OUT))
    if REPORTS.resolve() not in OUT.resolve().parents:
        raise ValueError('Unsafe output folder')
    for folder in ('src','rom','constraints'):
        (OUT/folder).mkdir(parents=True,exist_ok=False)
    (OUT/'src'/RTL_TARGET).write_text(staged_rtl(original,OUT),encoding='utf-8')
    (OUT/PROJECT).write_text(xml_text(),encoding='utf-8')
    (OUT/'constraints/cnn_core_50mhz.sdc').write_text(SDC_CONTENT,encoding='ascii')
    for name in sorted(files):
        (OUT/'rom'/name).write_bytes((C38/name).read_bytes())
    staged_paths=[PROJECT,'src/'+RTL_TARGET,'constraints/cnn_core_50mhz.sdc']+['rom/'+name for name in sorted(files)]
    report={
        'status':'C47_GOWIN_PROJECT_STAGED_NOT_YET_SYNTHESIZED',
        'source_C46_RTL_sha256':sha(RTL_SOURCE),
        'staged_RTL_sha256':sha(OUT/'src'/RTL_TARGET),
        'checkpoint_sha256':CHECKPOINT_SHA,
        'device':'GW5A-LV25MG121NC1/I0',
        'clock_target_mhz':50,
        'top':TOP,
        'measured_C46_icarus_cycles_per_tile':sim46['cycles'],
        'full_layer_writes':38592,'head_reads':2880,
        'ideal_four_tile_frame_rate_at_50mhz':50e6/(4*C46_CYCLES),
        'pin_constraints':False,
        'generated_files_sha256':{item:sha(OUT/item) for item in staged_paths},
        'warnings':['No timing claim until Gowin Synthesis + Place & Route on this C47 project.',
                    'No CST pin assignments. Not for board bitstream or flashing.',
                    'Synthesize > Configuration > Global > Constraints > Frequency: set 50 MHz, verify clock report 20.000ns.',
                    'Preserves all C38-C46 assets; staged RTL differs from C46 only in 15 ROM file paths.']}
    (OUT/CONTRACT).write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print('C47 PREPARE PASS: isolated C46 2-cycle-MAC Gowin project, ROM paths staged, 15 HEX SHA256 OK')
    print('Open:',OUT/PROJECT)
    print('Set Gowin Synthesis global Frequency=50MHz; run Synthesis, then Place & Route.')
    print('No CST; NEVER generate or load a bitstream from this isolated timing project.')


def verify():
    original,files,_=preflight(verbose=False)
    report=readj(OUT/CONTRACT)
    if report.get('status')!='C47_GOWIN_PROJECT_STAGED_NOT_YET_SYNTHESIZED':
        raise ValueError('Unexpected C47 staged contract')
    if (OUT/'src'/RTL_TARGET).read_text(encoding='utf-8')!=staged_rtl(original,OUT):
        raise ValueError('Staged RTL differs from C46 beyond ROM file paths')
    if (OUT/'constraints/cnn_core_50mhz.sdc').read_text(encoding='ascii')!=SDC_CONTENT:
        raise ValueError('SDC content differs')
    xml=ET.fromstring((OUT/PROJECT).read_text(encoding='utf-8').replace('<!DOCTYPE gowin-fpga-project>',''))
    if xml.find('Device').get('pn')!='GW5A-LV25MG121NC1/I0':
        raise ValueError('Incorrect Gowin part')
    paths=xml.findall('./FileList/File')
    if len(paths)!=2 or any(x.get('enable')!='1' for x in paths):
        raise ValueError('Project source/constraint list invalid')
    for rel,expected in report['generated_files_sha256'].items():
        if sha(OUT/rel)!=expected:
            raise ValueError('Modified C47 staged file: '+rel)
    print('C47 VERIFY PASS: 15 isolated HEX, staged RTL and 50MHz project/SDC unchanged')
    print('This is not Gowin timing PASS. Still run Synthesis and Place & Route.')


def smoke():
    xml=ET.fromstring(xml_text().replace('<!DOCTYPE gowin-fpga-project>',''))
    assert xml.find('Device').get('pn')=='GW5A-LV25MG121NC1/I0'
    assert len(xml.findall('./FileList/File'))==2
    assert len(ROM_LAYERS)*len(ROM_KINDS)==15
    with tempfile.TemporaryDirectory(prefix='c47_smoke_') as t:
        fake='module '+TOP+''' (input clk);\nS_MAC_ISSUE: begin\nend\nif (req_multiplier <= 32'd1) a=1;\n'''+(ROM_PREFIX+'a.hex\n')*15+'endmodule'
        s=staged_rtl(fake,Path(t))
        assert s.count(Path(t).resolve().as_posix()+'/rom/')==15
        assert s.replace((Path(t)/'rom').resolve().as_posix()+'/',ROM_PREFIX)==fake
        try:
            staged_rtl(fake.replace(ROM_PREFIX,'changed/',1),Path(t))
        except ValueError:
            pass
        else:
            raise AssertionError('Refused to detect malformed ROM list')
    print('C47 SMOKE-TEST PASS: Gowin project XML, isolated staging, all 15 ROM refs, strict checksum path')
    print('No user project files changed.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    group=parser.add_mutually_exclusive_group(required=True)
    for name in ('smoke-test','preflight','prepare','verify'):
        group.add_argument('--'+name,action='store_true')
    args=parser.parse_args()
    if args.smoke_test:smoke()
    elif args.preflight:preflight()
    elif args.prepare:prepare()
    elif args.verify:verify()

if __name__=='__main__':
    try:
        main()
    except (OSError,ValueError,KeyError,RuntimeError,AssertionError,ET.ParseError) as err:
        raise SystemExit('C47 ERROR: '+str(err))
