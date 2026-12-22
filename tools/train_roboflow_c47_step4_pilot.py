#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STEP4: Roboflow-V10-only C47 float32 fine-tune pilot; NO RTL/INT8 writes.

Commands (from C:\\FPGA\\Projects\\UAV_CNN_RETRAIN_V2):
    py tools\\train_roboflow_c47_step4_pilot.py --preflight
    py tools\\train_roboflow_c47_step4_pilot.py --smoke-test
    py tools\\train_roboflow_c47_step4_pilot.py --train --epochs 8 --batch-size 16 --lr 0.0001

Safeguards: checks frozen model hash, only loads TRAIN/VAL Roboflow tiles,
checks group split, writes a NEW timestamped experiment, no existing files overwritten.
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import importlib.util
import json
import math
import os
import random
import sys
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path

WORKSPACE_NAME = 'UAV_CNN_RETRAIN_V2'
DATASET_NAME = 'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
FROZEN_MODEL_SHA256 = 'f81e7b5ee9dafd3ac6b22373633746d98e02ff5f7212c708b6fb3b6a9b1cec63'
FROZEN_RUN = 'milestone_C_finetune_moderate_20261019_230619'
CHANNELS = (6, 10, 14, 14)
SCRIPT_NAMES = ('21_train_cnn_baseline_float_v1.py', '26_train_cnn_objectness_ranking_v3.py')
SPLIT_COUNTS = {'train':(710,586,124), 'val':(142,118,24)}


def sha256(p):
    h=hashlib.sha256()
    with p.open('rb') as fh:
        for b in iter(lambda: fh.read(1<<20), b''):
            h.update(b)
    return h.hexdigest()


def unique_file(root,name,required_segment=None):
    choices=[p for p in root.rglob(name) if p.is_file() and (required_segment is None or required_segment in p.parts)]
    if len(choices)!=1:
        raise RuntimeError(f'Expected one {name} inside new workspace; found {len(choices)}:\n'+ '\n'.join(str(x) for x in choices[:12]))
    return choices[0]


def unique_dataset(root):
    choices=[p for p in (root/'datasets').rglob(DATASET_NAME) if p.is_dir()]
    if len(choices)!=1:raise RuntimeError(f'Expected one Roboflow {DATASET_NAME}; found {len(choices)}')
    return choices[0]


def import_py(path, mod_name):
    spec=importlib.util.spec_from_file_location(mod_name,path)
    if not spec or not spec.loader:raise RuntimeError('Cannot import '+str(path))
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def required_ml():
    try:
        import torch
        from torch import nn
        from PIL import Image
    except ImportError as e:
        raise RuntimeError('Need PyTorch and Pillow in the selected Python: py -m pip install torch pillow. '+str(e))
    return torch,nn,Image


def make_model(nn):
    class CompactC47(nn.Module):
        def __init__(self):
            super().__init__()
            self.conv1=nn.Conv2d(1,6,3,padding=1,bias=True)
            self.conv2=nn.Conv2d(6,10,3,padding=1,bias=True)
            self.conv3=nn.Conv2d(10,14,3,padding=1,bias=True)
            self.conv4=nn.Conv2d(14,14,3,padding=1,bias=True)
            self.head=nn.Conv2d(14,5,1,bias=True)
            self.relu=nn.ReLU(inplace=False)
            self.pool=nn.MaxPool2d(2,2)
        def forward(self,x):
            x=self.pool(self.relu(self.conv1(x)))
            x=self.pool(self.relu(self.conv2(x)))
            x=self.relu(self.conv3(x))
            x=self.relu(self.conv4(x))
            return self.head(x)
    return CompactC47()


def make_context(root,need_data=True):
    if root.name != WORKSPACE_NAME or not root.is_dir():
        raise RuntimeError(f'Project root must be {WORKSPACE_NAME}, got {root}')
    torch,nn,Image=required_ml()
    scripts=[unique_file(root,s,'baseline_from_V6_1') for s in SCRIPT_NAMES]
    base=import_py(scripts[0],'step4_frozen_script21')
    rank=import_py(scripts[1],'step4_frozen_script26')
    ckpt=unique_file(root,'model_best_val_ap50.pth',FROZEN_RUN)
    digest=sha256(ckpt)
    if digest!=FROZEN_MODEL_SHA256:raise RuntimeError('STOP model checkpoint hash mismatch: '+digest)
    try:raw=torch.load(str(ckpt),map_location='cpu',weights_only=True)
    except TypeError:raise RuntimeError('PyTorch version lacks safe weights_only=True; update torch rather than unsafe load')
    if tuple(raw.get('channels',[]))!=CHANNELS or raw.get('source_data_variant')!='ROBOFLOW_V10_FOURTILE_V2':
        raise RuntimeError('STOP unexpected frozen checkpoint architecture/dataset')
    model=make_model(nn)
    model.load_state_dict(raw['model_state_dict'],strict=True)
    with torch.inference_mode():
        assert tuple(model(torch.zeros(1,1,96,96)).shape)==(1,5,24,24)
    context=dict(torch=torch,nn=nn,Image=Image,base=base,rank=rank,ckpt=ckpt,ckpt_sha=digest,model=model,root=root)
    if not need_data:return context
    ds=unique_dataset(root)
    summary=json.loads((ds/'summary.json').read_text(encoding='utf-8-sig'))
    if summary.get('source_dataset')!='UAV Drone Detection v10 YOLOv8' or summary.get('version')!='ROBOFLOW_V10_FOURTILE_V2' or summary.get('status')!='PROVISIONAL_ROBOFLOW_V10_V2_NOT_FINAL_TEST_APPROVAL':
        raise RuntimeError('STOP unsupported or non-Roboflow dataset')
    if summary.get('crop_origins') != [{'x':0,'y':0},{'x':64,'y':0},{'x':0,'y':24},{'x':64,'y':24}]:
        raise RuntimeError('STOP changed tile layout')
    with (ds/'tile_manifest.csv').open('r',encoding='utf-8-sig',newline='') as fh:
        manifest=list(csv.DictReader(fh))
    items=[]; splitnames=defaultdict(set); splitgroups=defaultdict(set); shas=defaultdict(set)
    for r in manifest:
        if r['split'] not in ('train','val'):continue    # TEST never read or scored
        split=r['split'];name=r['tile_name']
        if not name or any(x in name for x in ('/','\\','..')) or name in splitnames[split]:
            raise RuntimeError('Bad or duplicate tile name: '+name)
        splitnames[split].add(name)
        image=ds/'images'/split/(name+'.png')
        label=ds/'labels'/split/(name+'.txt')
        if not image.is_file() or not label.is_file():raise RuntimeError('Missing tile image/label '+name)
        boxes=base.boxes_from_label(label)
        if len(boxes)>1:raise RuntimeError('Unexpected >1 GT box per tile '+name)
        ispos=bool(boxes)
        if ispos != (r['tile_type']=='positive'):raise RuntimeError('Label mismatch '+name)
        with Image.open(image) as im:
            if im.size!=(96,96) or im.mode!='L':raise RuntimeError('Unexpected pixel format '+name)
            im.verify()
        group=r['source_group'];src=r['source_sha256']
        if not group or len(src)!=64:raise RuntimeError('Missing source provenance '+name)
        splitgroups[group].add(split);shas[src].add(split)
        items.append({'split':split,'name':name,'image':image,'label':label,'boxes':boxes,'source_group':group})
    if any(len(v)>1 for v in list(splitgroups.values())+list(shas.values())):
        raise RuntimeError('STOP Train/Val source-group or hash leakage')
    splitdata={s:[r for r in items if r['split']==s] for s in ('train','val')}
    for s,(n,pos,neg) in SPLIT_COUNTS.items():
        got=(len(splitdata[s]),sum(bool(r['boxes']) for r in splitdata[s]),sum(not bool(r['boxes']) for r in splitdata[s]))
        if got!=(n,pos,neg):raise RuntimeError(f'STOP Unexpected {s} data: {got}; expected {(n,pos,neg)}')
    context.update(dataset=ds,train=splitdata['train'],val=splitdata['val'])
    print('[PASS] Roboflow V10 ONLY; TRAIN=710 (586+124), VAL=142 (118+24); TEST not opened')
    print('[PASS] Frozen C47 float checkpoint hash:',digest)
    print('[PASS] Architecture 6-10-14-14 / output 5x24x24, 96x96 grayscale')
    print('[PASS] Source-group and source-hash TRAIN/VAL disjoint')
    return context


def loss_step4(pred,target,torch,rank):
    """Pilot: preserve original ranking and BCE; emphasize difficult negatives and box regression.
    Original: rank_ce + .75pos + .75hard_neg + 1.0bbox.
    Pilot:    rank_ce + .75pos + 1.4hard_neg + 2.0bbox.
    """
    orig,parts=rank.loss_rank_v3(pred,target,torch)
    loss=orig + 0.65*parts_grad_hard(pred,target,torch) + parts_grad_bbox(pred,target,torch)
    return loss


def parts_grad_hard(pred,target,torch):
    import torch.nn.functional as F
    obj=target[:,0:1]
    per=F.binary_cross_entropy_with_logits(pred[:,0:1],obj,reduction='none')
    valid=(obj<.5).flatten(1)
    return per.flatten(1).masked_fill(~valid,-1.).topk(48,dim=1).values.clamp_min(0).mean()


def parts_grad_bbox(pred,target,torch):
    import torch.nn.functional as F
    obj=target[:,0:1];npos=obj.sum().clamp_min(1.)
    tar=torch.logit(target[:,1:].clamp(.01,.99))
    return (F.smooth_l1_loss(pred[:,1:],tar,beta=1.,reduction='none')*obj).sum()/(npos*4.)


def evaluate_split(ctx,model,rows,device):
    torch=ctx['torch']; base=ctx['base'];rank=ctx['rank'];Image=ctx['Image']
    # Original Script26 evaluates exactly one argmax prediction per tile.
    original=rank.evaluate(model,rows,device,torch,Image,base,.5)
    # Additional category breakdown must use the same model predictions and decoder.
    ds=base.make_dataset(rows,Image,torch)
    dl=torch.utils.data.DataLoader(ds,batch_size=32,shuffle=False,num_workers=0)
    samples=[]
    model.eval()
    with torch.inference_mode():
        for xs,ys,indices in dl:
            out=model(xs.to(device))
            batch_rows=[rows[i] for i in indices.tolist()]
            samples.extend(rank.image_metrics(out,ys.to(device),batch_rows,torch,base,.5))
    counts=Counter()
    for s in samples:
        if s['gt']:
            counts['localized' if s['score']>=.5 and s['hit'] else 'wrong_or_missed']+=1
        else:
            counts['negative_fp' if s['score']>=.5 else 'negative_tn']+=1
    return original,{k:int(counts[k]) for k in ('localized','wrong_or_missed','negative_fp','negative_tn')}


def smoke(ctx):
    torch=ctx['torch'];rank=ctx['rank'];model=ctx['model'];base=ctx['base']
    torch.manual_seed(2026)
    # Ensure single train step on synthetic pixels does not alter loaded model on disk.
    x=torch.randn(2,1,96,96)
    tar=torch.stack([base.encode_targets([(.49,.52,.19,.17)],torch),base.encode_targets([],torch)])
    model.train()
    opt=torch.optim.Adam(model.parameters(),lr=1e-4)
    before=model.conv1.weight.detach().clone()
    out=model(x);loss=loss_step4(out,tar,torch,rank)
    assert bool(torch.isfinite(loss).item())
    loss.backward()
    assert all(p.grad is not None and bool(torch.isfinite(p.grad).all().item()) for p in model.parameters())
    opt.step()
    assert not bool(torch.equal(before,model.conv1.weight.detach()))
    print('[PASS] Step4 synthetic two-tile forward/backward + Adam; gradient finite; 6-10-14-14 unchanged')
    print('[SAFE] Model checkpoint/HEX/RTL/dataset on disk untouched. TEST untouched.')


def do_train(ctx,args):
    torch=ctx['torch'];base=ctx['base'];rank=ctx['rank'];Image=ctx['Image'];model=ctx['model']
    root=ctx['root']
    torch.manual_seed(args.seed);random.seed(args.seed)
    torch.set_num_threads(max(1,min(args.cpu_threads,torch.get_num_threads())))
    device='cuda' if args.device=='auto' and torch.cuda.is_available() else ('cpu' if args.device=='auto' else args.device)
    if device=='cuda' and not torch.cuda.is_available():raise RuntimeError('CUDA not available')
    model=model.to(device)
    tr,val=ctx['train'],ctx['val']
    val0,cat0=evaluate_split(ctx,model,val,device)
    print(f'[BASELINE FLOAT32] VAL AP50={val0["ap50"]:.6f} F1={val0["f1_50"]:.6f} fp_neg={cat0["negative_fp"]} wrong_pos={cat0["wrong_or_missed"]}',flush=True)
    # Validate protocol: epoch-17 float starting point, NOT frozen INT8 numerical metric.
    outroot=root/'training'/'new_experiments'
    if not outroot.is_dir():raise RuntimeError('Missing new_experiments dir; create manually to confirm intended destination: '+str(outroot))
    name='roboflow_v10_c47_step4_hardneg_bbox_'+datetime.now().strftime('%Y%m%d_%H%M%S')
    out=outroot/name
    if out.exists():raise RuntimeError('Refuse overwrite '+str(out))
    out.mkdir(parents=False,exist_ok=False)
    config={'status':'EXPERIMENTAL_FLOAT32_RETRAIN_NOT_INT8_NOT_FPGA',
            'dataset':str(ctx['dataset']),'data_policy':'Roboflow V10 only','original_model_sha256':ctx['ckpt_sha'],
            'arch':'6-10-14-14 5x24x24','preprocessing':'grayscale /255; 96x96',
            'bbox_contract':'24x24 grid offset sigmoid/absolute width-height sigmoid',
            'objective':'Script26 rank_ce + 0.75 pos BCE + 1.40 hardest48 neg BCE + 2.0 positive cell SmoothL1 logit bbox',
            'train_sampling':'65% positive / 35% negative; TRAIN only',
            'epochs':args.epochs,'batch_size':args.batch_size,'lr':args.lr,'seed':args.seed,'device':device,
            'test_evaluated':False,'fpga_deployed':False,
            'validation_selection':'highest VAL AP50; monitor VAL negative FP and positive localization, not deployment approval'}
    (out/'config.json').write_text(json.dumps(config,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    (out/'baseline_validation_float32.json').write_text(json.dumps({'metrics':val0,'categories':cat0},indent=2)+'\n',encoding='utf-8')
    train_ds=base.make_dataset(tr,Image,torch)
    npos=sum(bool(r['boxes']) for r in tr);nneg=len(tr)-npos
    weights=[(.65/npos if r['boxes'] else .35/nneg) for r in tr]
    rng=torch.Generator().manual_seed(args.seed)
    sampler=torch.utils.data.WeightedRandomSampler(weights,num_samples=len(tr),replacement=True,generator=rng)
    dl=torch.utils.data.DataLoader(train_ds,batch_size=args.batch_size,sampler=sampler,num_workers=0)
    optim=torch.optim.Adam(model.parameters(),lr=args.lr,weight_decay=1e-5)
    best=float(val0['ap50']);best_ep=0;history=[]
    def save_ckpt(p,epoch):
        torch.save({'model_state_dict':{k:v.detach().cpu().clone() for k,v in model.state_dict().items()},
                    'architecture':'TinyUAVStructuredPrunedV1_6_10_14_14_5','channels':[6,10,14,14],
                    'source_data_variant':'ROBOFLOW_V10_FOURTILE_V2','epoch_finetune_step4':epoch,
                    'original_checkpoint_sha256':ctx['ckpt_sha'],
                    'training_variant':'Step4 pilot, only Float32; MUST recalibrate INT8 before FPGA deployment',
                    'input':'grayscale 1x96x96 L/255','output':'5x24x24'},p)
    save_ckpt(out/'model_best_val_ap50.pth',0)
    for ep in range(1,args.epochs+1):
        model.train();loss_sum=0.;num=0
        for xs,target,_ in dl:
            xs=xs.to(device);target=target.to(device)
            optim.zero_grad(set_to_none=True)
            loss=loss_step4(model(xs),target,torch,rank)
            if not bool(torch.isfinite(loss).item()):raise RuntimeError(f'Nonfinite loss epoch {ep}')
            loss.backward();torch.nn.utils.clip_grad_norm_(model.parameters(),5.)
            optim.step();n=len(xs);loss_sum+=float(loss.detach())*n;num+=n
        metrics,categories=evaluate_split(ctx,model,val,device)
        row={'epoch':ep,'train_loss':loss_sum/max(1,num),
             'val_ap50':metrics['ap50'],'val_f1_50':metrics['f1_50'],
             'val_precision50':metrics['precision50'],'val_recall50':metrics['recall50'],
             'val_negative_fp':categories['negative_fp'],'val_wrong_positive':categories['wrong_or_missed'],
             'val_correct_localized':categories['localized']}
        history.append(row)
        with (out/'history.csv').open('w',newline='',encoding='utf-8') as fh:
            w=csv.DictWriter(fh,fieldnames=list(row));w.writeheader();w.writerows(history)
        if float(metrics['ap50'])>best+1e-10:
            best=float(metrics['ap50']);best_ep=ep;save_ckpt(out/'model_best_val_ap50.pth',ep)
        print(f'[EPOCH {ep:02d}/{args.epochs:02d}] VAL AP50={metrics["ap50"]:.4f} F1={metrics["f1_50"]:.4f} fp_neg={categories["negative_fp"]} wrong_pos={categories["wrong_or_missed"]}',flush=True)
    save_ckpt(out/'model_last.pth',args.epochs)
    summary={'status':'EXPERIMENTAL_FLOAT32_PILOT_DONE_NOT_FPGA_READY','initial':{'metrics':val0,'categories':cat0},
             'best_ap50':best,'best_epoch':best_ep,'last':history[-1],
             'test_evaluated':False,'dataset':'Roboflow V10 only',
             'next':'Review metrics; compare with baseline; calibrate INT8 + golden before any ROM update'}
    (out/'result_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print('[DONE] New pilot output:',out)
    print('[WARN] FLOAT32 ONLY; V6.1 RTL/HEX untouched; not yet ready for FPGA')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--preflight',action='store_true');g.add_argument('--smoke-test',action='store_true');g.add_argument('--train',action='store_true')
    p.add_argument('--epochs',type=int,default=8);p.add_argument('--batch-size',type=int,default=16)
    p.add_argument('--lr',type=float,default=1e-4);p.add_argument('--device',choices=['auto','cpu','cuda'],default='auto')
    p.add_argument('--cpu-threads',type=int,default=4);p.add_argument('--seed',type=int,default=2026)
    args=p.parse_args()
    if not(1<=args.epochs<=80 and 1<=args.batch_size<=128 and 0<args.lr<.01 and args.cpu_threads>=1):
        p.error('Bad numerical arguments')
    root=Path(__file__).resolve().parents[1]
    ctx=make_context(root,need_data=not args.smoke_test)
    if args.smoke_test:smoke(ctx)
    elif args.preflight: print('[PASS] STEP4 PREFLIGHT; no training and no output written')
    else:do_train(ctx,args)

if __name__=='__main__':
    try:main()
    except (RuntimeError,ValueError,OSError,KeyError,ImportError,AssertionError) as exc:
        print('[STOP]',type(exc).__name__+':',exc,file=sys.stderr)
        sys.exit(1)
