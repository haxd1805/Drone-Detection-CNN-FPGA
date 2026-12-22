#!/usr/bin/env python3
"""Standard-library 160x120 grayscale metrics for comparing STEP61 vs STEP62 saved frames.
No modifications to input or classifier; not a perceptual image quality proof.
Usage: py compare_capture_quality.py old_snapshot.raw new_snapshot.raw
"""
import argparse, json
from pathlib import Path

def metrics(path):
    path=Path(path)
    data=path.read_bytes()
    if len(data)!=160*120: raise ValueError(f'{path}: expected 19200 grayscale bytes, found {len(data)}')
    s=sorted(data)
    mean=sum(data)/len(data)
    # Mean absolute pixel gradient is useful as a coarse detail indicator,
    # but can also increase from noise or scene differences.
    dx=sum(abs(data[y*160+x]-data[y*160+x-1]) for y in range(120) for x in range(1,160)) / (120*159)
    dy=sum(abs(data[y*160+x]-data[(y-1)*160+x]) for y in range(1,120) for x in range(160)) / (119*160)
    return {'file':str(path),'mean':round(mean,2),'p05':s[int(len(s)*0.05)],'p50':s[len(s)//2],
            'p95':s[int(len(s)*0.95)],'dark_le_10_pct':round(100*sum(v<=10 for v in data)/len(data),2),
            'bright_ge_245_pct':round(100*sum(v>=245 for v in data)/len(data),2),
            'mean_adjacent_gradient_x':round(dx,3),'mean_adjacent_gradient_y':round(dy,3),
            'checksum_sum32':sum(data)}
if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('snapshots',nargs='+',type=Path)
    args=ap.parse_args()
    for item in args.snapshots: print(json.dumps(metrics(item),ensure_ascii=False,indent=2))
