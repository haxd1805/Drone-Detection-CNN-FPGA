#!/usr/bin/env python3
"""Read-only inventory of a real staged STEP57 Gowin project, NOT a patcher.

Produces exact SHA256 hashes and candidate source paths required for designing
repeated-frame re-arm. Does not modify any RTL, GPRJ, CST, bitstream or manifest.
"""
from __future__ import annotations
import argparse,hashlib,json,pathlib,sys
TARGETS=('uav_cam85_c47_core_snapshot_v6.v',
         'uav_cam85_c47_board_stage_v6.v',
         'uart_cam85_frame_diag_tx_v5.v')
KEYWORDS=('OV6SNAP','frame_complete','uart_tx','capture_done',
          'inference_done','snapshot','warmup','rearm','restart','reset')

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--project-dir',required=True,type=pathlib.Path,
                    help='Path of the copied Gowin project, NEVER frozen checkpoint root')
    ap.add_argument('--report',type=pathlib.Path,help='Optional JSON report outside project tree')
    a=ap.parse_args()
    root=a.project_dir.expanduser().resolve()
    if not root.is_dir():ap.error('Project directory not found')
    files=sorted(root.rglob('*.v'))
    if not files: ap.error('No Verilog sources found')
    matched={name:[p for p in files if p.name==name] for name in TARGETS}
    summary={'status':'SOURCE_INVENTORY_ONLY_NOT_RTL_PATCH_NOT_BOARD_PASS',
             'path':str(root),'verilog_count':len(files),
             'target_files':{},'relevant_signals':{},'missing':[]}
    for name,paths in matched.items():
        if len(paths)!=1:
            summary['missing'].append({'name':name,'matches':len(paths)})
        for p in paths:
            data=p.read_bytes();summary['target_files'][name]={
                'relative_path':str(p.relative_to(root)),
                'sha256':hashlib.sha256(data).hexdigest(), 'size':len(data)}
    for p in files:
        if p.stat().st_size>5_000_000:continue
        lines=p.read_text(encoding='utf-8',errors='replace').splitlines()
        hit=[{'line':i,'keyword':k} for i,line in enumerate(lines,1) for k in KEYWORDS if k.lower() in line.lower()]
        if hit:summary['relevant_signals'][str(p.relative_to(root))]=hit[:80]
    if a.report:
        report=a.report.expanduser().resolve()
        if report.is_relative_to(root):ap.error('--report must stay OUTSIDE staged project')
        report.parent.mkdir(parents=True,exist_ok=True)
        report.write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print('[INVENTORY]',json.dumps({k:v for k,v in summary.items() if k!='relevant_signals'},indent=2))
    print('[SAFE] 0 source files changed; manual timing/port review still required')
    return 0 if not summary['missing'] else 2
if __name__=='__main__':sys.exit(main())
