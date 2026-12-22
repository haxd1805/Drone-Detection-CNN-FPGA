#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Verify that all migrated artifacts reside in this new root and match the frozen manifest.
No legacy source needed; safe if the original project is offline or deleted.
"""
import csv,hashlib,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
MANIFEST=ROOT/'CHECKSUM_SHA256.csv'
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()
if not MANIFEST.is_file():
    sys.exit('[FAIL] CHECKSUM_SHA256.csv missing at '+str(MANIFEST))
rows=list(csv.DictReader(MANIFEST.open('r',encoding='utf-8-sig',newline='')))
failed=[]
for i,x in enumerate(rows):
    rel=x['path_in_workspace']
    p=(ROOT/rel).resolve()
    if not p.is_relative_to(ROOT.resolve()): failed.append((rel,'ESCAPES_WORKSPACE'));continue
    if not p.is_file(): failed.append((rel,'MISSING'));continue
    if p.is_symlink(): failed.append((rel,'SYMLINK'));continue
    if digest(p)!=x['sha256']:failed.append((rel,'HASH_MISMATCH'))
print('[INFO] Standalone project root:',ROOT)
print('[INFO] Files inspected:',len(rows))
if failed:
    for rel,why in failed[:40]:print('[FAIL]',rel,why)
    sys.exit('[FAIL] '+str(len(failed))+' missing/modified files')
print(f'[PASS] Standalone SHA-256: {len(rows)}/{len(rows)} files; all copied data verified within new root')
print('[PASS] No source access to the old project was needed to verify this workspace')
print('[NOTE] Archived .gprj and old training scripts may contain historical absolute source paths.')
print('[NOTE] Create NEW Gowin and retraining jobs using files inside this root only.')
