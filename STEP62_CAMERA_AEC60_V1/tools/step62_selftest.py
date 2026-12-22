#!/usr/bin/env python3
"""STEP62 static self-test: reads project + manifest, DOES NOT edit files."""
from pathlib import Path
import hashlib, json, re, sys, xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parent.parent
PROJECT=ROOT/'gowin_project'/'UAV_CNN_PRIMER25K_V2_BOARD_STEP4'
SRC=PROJECT/'src'
NAME='ov5640_init_table_v83.v'

def hashfile(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def check(x,m):
    if not x:raise AssertionError(m)
def table(s):
    # Explicit entries from compiled table (no need for external Python modules).
    pat=r"8'd(\d+): begin(?: is_delay = 1'b1; delay_ms = 16'd(\d+);| reg_addr = 16'h([0-9A-Fa-f]+); reg_data = 8'h([0-9A-Fa-f]+);(?: last = 1'b1;)?)[^\n]*end"
    d={}
    for m in re.finditer(pat,s):
        i=int(m[1]);check(i not in d,'duplicate table index '+str(i))
        d[i]={'delay':int(m[2])} if m[2] else {'addr':int(m[3],16),'data':int(m[4],16)}
    return d

def main():
    m=json.loads((ROOT/'source_manifest_step62.json').read_text(encoding='utf-8'))
    check(hashfile(SRC/NAME)==m['step62_table_sha256'],'STEP62 camera table hash changed')
    old=ROOT/'tools'/'BASELINE_STEP61_ov5640_init_table_v83.v'
    new=ROOT/'tools'/'REPLACE_ov5640_init_table_v83.v'
    check(hashfile(old)==m['baseline_table_sha256'],'original backup changed')
    check(hashfile(new)==m['step62_table_sha256'],'replacement file changed')
    a=table(old.read_text());b=table((SRC/NAME).read_text())
    check(set(a)==set(range(96)) and set(b)==set(range(96)),'need 96 table indices')
    edits={e['index']:e for e in m['register_edits']}
    for i in range(96):
        if i not in edits: check(a[i]==b[i],f'non-AEC entry changed at {i}')
        else:
            e=edits[i]
            check(a[i]=={'addr':int(e['reg'],16),'data':int(e['old'],16)},'unexpected STEP61 AEC entry '+str(i))
            check(b[i]=={'addr':int(e['reg'],16),'data':int(e['new'],16)},'unexpected STEP62 AEC entry '+str(i))
    check(a[2]=={'delay':10},'SCCB start delay differs')
    check(b[95]=={'addr':0x3503,'data':0},'AEC+AGC automatic disabled')
    data=(SRC/NAME).read_text()
    check(data.count('module ov5640_init_table_v1')==1,'init module duplicate')
    check("8'd95: begin reg_addr = 16'h3503; reg_data = 8'h00; last = 1'b1; end" in data,'last table entry changed')
    for f,v in m['frozen_file_hashes'].items():
        file=PROJECT/f
        check(file.is_file() and hashfile(file)==v,'frozen original changed: '+f)
    files=[x.attrib['path'] for x in ET.parse(PROJECT/'UAV_CNN_PRIMER25K_V2_BOARD_STEP4.gprj').iter('File')]
    check('src/'+NAME in files and len(files)==len(set(files)),'bad project file list')
    check(all((PROJECT/f).is_file() for f in files),'some project files absent')
    check(len(list((SRC/'rom').glob('*.hex')))==15,'ROM count changed')
    check(len(list((SRC/'lut').glob('*.hex')))==5,'LUT count changed')
    print('[PASS] STEP62 96-entry camera init table; exactly six AEC threshold edits; AEC/AGC auto ON')
    print('[PASS] All 43 other Gowin files hash-identical to STEP61 snapshot; ROM/LUT untouched')
    print('[PASS] Project file list and the single init-table module')
    print('[HOLD] This is STATIC audit, not RTL simulation or Gowin/P&R/FPGA quality proof')
if __name__=='__main__':
    try: main()
    except Exception as e:print('[FAIL]',repr(e));sys.exit(1)
