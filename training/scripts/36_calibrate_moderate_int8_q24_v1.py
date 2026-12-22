#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Script36 - MODERATE Float32 -> U8/S8 Q24 quantization feasibility (PC ONLY).

Reads the user-selected, AP50-best Moderate checkpoint and Train tiles for
calibration. Evaluates both FP32 and a NUMPY INTEGER reference on a small
Validation subset. NO TEST inference, NO RTL edits, NO FPGA-ready HEX output.

RTL contract: activations U8 zp=0, per-OC signed INT8 weights, signed INT32
biases, signed INT64 accumulators, unsigned Q24 multipliers, round-half-away-
from-zero on signed head, U8 ReLU activations after pooled Conv1/2, signed S8
head output. The saved parameters are NOT sufficient for FPGA deployment;
RTL dimensions/addressing and postprocessing head scales must be updated.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
import random
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATASET = ROOT/'datasets'/'processed'/'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
RUN = ROOT/'training'/'runs'/'milestone_C_finetune_moderate_20261019_230619'
RTL = ROOT/'src'/'uav_cnn_pingpong_4mac_packed_v1.v'
OUTPUT = ROOT/'training'/'reports'/'milestone_D_int8_calibration_36'
CH = (6,10,14,14)
NAMES = ('conv1','conv2','conv3','conv4','head')
Q = 1 << 24


def required():
    import torch
    from torch import nn
    import torch.nn.functional as F
    from PIL import Image
    return torch,nn,F,Image


def sha256(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):
            h.update(b)
    return h.hexdigest()


def make_model(nn):
    class Model(nn.Module):
        def __init__(self):
            super().__init__()
            ch=(1,6,10,14,14,5)
            for k,n in enumerate(NAMES):
                setattr(self,n,nn.Conv2d(ch[k],ch[k+1],3 if k<4 else 1,
                                          padding=1 if k<4 else 0,bias=True))
            self.pool=nn.MaxPool2d(2,2)
            self.relu=nn.ReLU()
        def forward_activations(self,x):
            a=[]
            for i,name in enumerate(NAMES):
                x=getattr(self,name)(x)
                if i<4:
                    x=self.relu(x)
                    if i<2:x=self.pool(x)
                a.append(x)
            return a
        def forward(self,x):return self.forward_activations(x)[-1]
    return Model()


def read_checkpoint(path,torch,nn):
    if not path.is_file():raise ValueError('Missing Moderate checkpoint: '+str(path))
    ck=torch.load(path,map_location='cpu',weights_only=True)
    if not isinstance(ck,dict) or tuple(ck.get('channels',[]))!=CH:
        raise ValueError('Checkpoint is not structural Moderate 6-10-14-14')
    if ck.get('epoch_finetune')!=17:
        raise ValueError('Expected AP50-best Moderate epoch 17; got '+str(ck.get('epoch_finetune')))
    if ck.get('warning','').find('FLOAT32')==-1:
        raise ValueError('Unexpected checkpoint provenance/warning field')
    model=make_model(nn)
    model.load_state_dict(ck['model_state_dict'],strict=True)
    model.eval()
    if not all(bool(torch.isfinite(p).all()) for p in model.parameters()):
        raise ValueError('Nonfinite trained weights')
    return model,ck


def audit_rtl(path):
    if not path.is_file():raise ValueError('RTL not found: '+str(path))
    s=path.read_text(encoding='utf-8')
    checks={
        'Q24_round_constant': "96'd8388608" in s,
        'signed_head': 'req_signed' in s and 'req_negative' in s,
        'packed4_weights': 'selected_weight_word[31:24]' in s,
        'uses_legacy_data_folder': 'data/uav_v3_s1/' in s,
        'has_fixed_12_input_channels': "3'd2: cfg_in_c = 12;" in s,
        'has_fixed_18_output_channels': "3'd2: cfg_out_c = 18;" in s,
    }
    for key in ('Q24_round_constant','signed_head','packed4_weights'):
        if not checks[key]:raise ValueError('RTL arithmetic/packed ROM contract changed: '+key)
    return checks


def list_tiles(root,split,Image):
    summary=root/'summary.json'
    if not summary.is_file():raise ValueError('Missing dataset summary')
    meta=json.loads(summary.read_text(encoding='utf-8-sig'))
    if meta.get('status')!='PROVISIONAL_ROBOFLOW_V10_V2_NOT_FINAL_TEST_APPROVAL':
        raise ValueError('Unexpected dataset status/source')
    if meta.get('crop_origins')!=[{'x':0,'y':0},{'x':64,'y':0},{'x':0,'y':24},{'x':64,'y':24}]:
        raise ValueError('Unexpected 96x96 tile positions')
    imgs=sorted((root/'images'/split).glob('*.png'))
    if len(imgs)!=sum(meta['counts'][split].values()):raise ValueError('Tile counts mismatch: '+split)
    for p in imgs:
        if not (root/'labels'/split/(p.stem+'.txt')).is_file():raise ValueError('Missing YOLO label: '+str(p))
    return imgs


def sample_tiles(files,labels_root,limit,seed,negative_fraction=0.2):
    pos=[];neg=[]
    for p in files:
        lab=labels_root/(p.stem+'.txt')
        (pos if lab.read_text(encoding='utf-8-sig').strip() else neg).append(p)
    rng=random.Random(seed)
    rng.shuffle(pos);rng.shuffle(neg)
    neg_n=min(len(neg),max(1,round(limit*negative_fraction)))
    select=pos[:max(0,limit-neg_n)]+neg[:neg_n]
    rng.shuffle(select)
    return select


def load_u8(path,Image):
    with Image.open(path) as im:
        if im.size!=(96,96) or im.mode!='L':raise ValueError('Not 96x96 grayscale: '+str(path))
        a=np.array(im,dtype=np.uint8)
    return a.copy()


def yolo_boxes(path):
    boxes=[]
    for line in path.read_text(encoding='utf-8-sig').splitlines():
        if not line.strip():continue
        f=line.split()
        if len(f)!=5 or f[0]!='0':raise ValueError('Unexpected YOLO line: '+str(path))
        box=tuple(map(float,f[1:]))
        if not all(math.isfinite(x) for x in box):raise ValueError('NaN in YOLO')
        boxes.append(box)
    if len(boxes)>1:raise ValueError('Script36 only supports 0 or 1 GT per tile in comparison')
    return boxes


def calibrate(model,paths,torch,Image):
    # Per-feature tensor: max positive for pooled/ReLU tensors; signed per-output
    # max abs for the five head channels. No Validation or Test influences scales.
    maxes=[np.zeros(getattr(model,n).out_channels,dtype=np.float64) for n in NAMES]
    with torch.no_grad():
        for ix,p in enumerate(paths):
            raw=load_u8(p,Image)
            x=torch.from_numpy(raw.astype(np.float32)/255.).view(1,1,96,96)
            a=model.forward_activations(x)
            for j,v in enumerate(a):
                arr=v.detach().cpu().numpy()[0]
                flat=arr.reshape(arr.shape[0],-1)
                m=np.max(np.abs(flat) if j==4 else flat,axis=1)
                maxes[j]=np.maximum(maxes[j],m)
            if (ix+1)%32==0:print(f'  calibration images: {ix+1}/{len(paths)}',flush=True)
    # Avoid a mathematically zero scale on dead channels.
    scales=[maxes[i].max()/255. if i<4 else None for i in range(5)]
    scales[:4]=[max(float(x),1e-7) for x in scales[:4]]
    scales[4]=np.maximum(maxes[4]/127.,1e-7)
    return scales,maxes


def build_quant_params(model,scales):
    # Input grayscale raw U8 corresponds to float raw/255, zero point = 0.
    s_in=1.0/255.0
    p={}
    for i,n in enumerate(NAMES):
        mod=getattr(model,n)
        w=mod.weight.detach().cpu().numpy().astype(np.float64)
        b=mod.bias.detach().cpu().numpy().astype(np.float64)
        sw=np.maximum(np.max(np.abs(w),axis=tuple(range(1,w.ndim)))/127.,1e-9)
        wi=np.rint(w / sw[:,None,None,None]).astype(np.int8)
        wi=np.clip(wi,-127,127).astype(np.int8)
        bq=np.rint(b/(s_in*sw))
        if (not np.all(np.isfinite(bq))) or (np.abs(bq).max()>=2**31):
            raise ValueError('INT32 bias range exceeded at '+n)
        s_out=scales[i] if i<4 else np.asarray(scales[4],dtype=np.float64)
        multiplier=np.rint((s_in*sw/np.asarray(s_out))*Q)
        if (not np.all(np.isfinite(multiplier))) or np.any(multiplier<1) or np.any(multiplier>2**32-1):
            raise ValueError('Q24 multiplier not representable for '+n)
        p[n]=dict(weight=wi,bias=bq.astype(np.int32),mult=multiplier.astype(np.uint32),
                  weight_scale=sw,scale_in=float(s_in),scale_out=np.asarray(s_out).copy())
        s_in=float(scales[i]) if i<4 else None
    return p


def req_q24(acc,mult,signed):
    """Matches Verilog: (abs(acc)*unsigned Q24 + 2^23)>>24; restore sign."""
    v=np.asarray(acc,dtype=np.int64)
    mult=np.asarray(mult,dtype=np.int64).reshape(-1,1,1)
    # A checked int64 subset of the hardware's 96-bit signed-mag arithmetic.
    if np.max(np.abs(v))>=(2**62)//max(1,int(mult.max())):
        raise ValueError('Potential int64 overflow in software integer reference')
    mag=(np.abs(v)*mult+(1<<23))>>24
    if signed:
        z=np.where(v<0,-mag,mag)
        z=np.clip(z,-127,127).astype(np.int8)
    else:
        z=np.clip(mag,0,255).astype(np.uint8)
    return z


def conv_integer(a,p,pad=1):
    w=p['weight'].astype(np.int64)
    cin,h,ww=a.shape
    co=w.shape[0]
    if pad:
        x=np.pad(a.astype(np.int64),((0,0),(pad,pad),(pad,pad)))
        patch=np.lib.stride_tricks.sliding_window_view(x,(3,3),axis=(1,2))
        cols=patch.transpose(1,2,0,3,4).reshape(h*ww,-1)
    else:
        cols=a.astype(np.int64).transpose(1,2,0).reshape(h*ww,cin)
    ws=w.reshape(co,-1)
    acc=cols @ ws.T
    acc+=p['bias'].astype(np.int64)[None,:]
    return acc.reshape(h,ww,co).transpose(2,0,1)


def integer_forward(raw,params):
    if raw.shape!=(96,96):raise ValueError('Raw image not 96x96')
    a=raw[np.newaxis,:,:].astype(np.uint8)
    for i,n in enumerate(NAMES):
        acc=conv_integer(a,params[n],pad=(1 if i<4 else 0))
        if i<4:
            acc=np.maximum(acc,0)
            if i<2:
                # RTL pools after ReLU of accumulator, BEFORE requantizing.
                co,h,w=acc.shape
                acc=acc.reshape(co,h//2,2,w//2,2).max(axis=(2,4))
        a=req_q24(acc,params[n]['mult'],signed=(i==4))
    if a.shape!=(5,24,24) or a.dtype!=np.int8:raise AssertionError('Bad S8 head result')
    return a


def decode_head(a,scales):
    h=a.astype(np.float64)*np.asarray(scales,dtype=np.float64)[:,None,None]
    flat=h[0].reshape(-1)
    idx=int(np.argmax(flat))
    gy,gx=divmod(idx,24)
    def sig(z):return 1./(1.+math.exp(-max(-100,min(100,float(z)))))
    return sig(h[0,gy,gx]),((gx+sig(h[1,gy,gx]))/24,
              (gy+sig(h[2,gy,gx]))/24,sig(h[3,gy,gx]),sig(h[4,gy,gx]))


def decode_float(head):
    h=head.detach().cpu().numpy()[0]
    idx=int(np.argmax(h[0].reshape(-1)));gy,gx=divmod(idx,24)
    def sig(z):return 1./(1.+math.exp(-max(-100,min(100,float(z)))))
    return sig(h[0,gy,gx]),((gx+sig(h[1,gy,gx]))/24,
              (gy+sig(h[2,gy,gx]))/24,sig(h[3,gy,gx]),sig(h[4,gy,gx]))


def iou(a,b):
    def xyxy(t):return(t[0]-t[2]/2,t[1]-t[3]/2,t[0]+t[2]/2,t[1]+t[3]/2)
    u=xyxy(a);v=xyxy(b)
    iw=max(0,min(u[2],v[2])-max(u[0],v[0]))
    ih=max(0,min(u[3],v[3])-max(u[1],v[1]))
    inter=iw*ih;area1=(u[2]-u[0])*(u[3]-u[1]);area2=(v[2]-v[0])*(v[3]-v[1])
    return inter/max(1e-12,area1+area2-inter)


def metrics(preds):
    n_gt=sum(len(x['gt']) for x in preds)
    sorted_preds=sorted(preds,key=lambda r:-r['score'])
    tp=fp=0;prs=[];recs=[];fixed_tp=fixed_fp=0
    for r in sorted_preds:
        good=(max((iou(r['box'],x) for x in r['gt']),default=0.)>=0.5)
        tp+=int(good);fp+=int(not good)
        if r['score']>=.5:
            fixed_tp+=int(good);fixed_fp+=int(not good)
        prs.append(tp/max(1,tp+fp));recs.append(tp/max(1,n_gt))
    rb=[0.]+recs+[1.];pb=[0.]+prs+[0.]
    for i in range(len(pb)-2,-1,-1):pb[i]=max(pb[i],pb[i+1])
    ap=sum((rb[i]-rb[i-1])*pb[i] for i in range(1,len(rb)) if rb[i]>rb[i-1])
    fn=max(0,n_gt-fixed_tp)
    precision=fixed_tp/max(1,fixed_tp+fixed_fp)
    recall=fixed_tp/max(1,n_gt)
    f1=2*precision*recall/max(1e-12,precision+recall)
    return dict(ap50=ap,f1_50=f1,precision50=precision,recall50=recall,
                tp=fixed_tp,fp=fixed_fp,fn=fn,gt=n_gt,count=len(preds))


def smoke():
    torch,nn,_,Image=required()
    torch.manual_seed(36)
    model=make_model(nn).eval()
    with torch.no_grad():
        x=torch.randint(0,255,(1,1,96,96),dtype=torch.uint8)
        assert tuple(model(x.float()/255.).shape)==(1,5,24,24)
    r=np.array([[[-13,13],[-1,1]]],dtype=np.int64)
    z=req_q24(r,[1<<24],signed=True)
    assert z.tolist()==[[[-13,13],[-1,1]]]
    a=np.array([[[1,2],[3,4]]],dtype=np.uint8)
    p=dict(weight=np.array([[[[2]]]],dtype=np.int8),bias=np.array([3],dtype=np.int32))
    assert conv_integer(a,p,0).tolist()==[[[5,7],[9,11]]]
    fake=[np.ones(6)*.05,np.ones(10)*.03,np.ones(14)*.02,np.ones(14)*.01,np.ones(5)*.02]
    scales=[.05,.03,.02,.01,fake[-1]]
    params=build_quant_params(model,scales)
    res=integer_forward(np.zeros((96,96),dtype=np.uint8),params)
    assert res.shape==(5,24,24)
    assert len(decode_head(res,scales[4])[1])==4
    # Independent half-away-from-zero rounding example: 1.5 => 2, -1.5 => -2.
    b=req_q24(np.array([[[3,-3]]],dtype=np.int64),[Q//2],True)
    assert b.tolist()==[[[2,-2]]]
    print('SMOKE-TEST PASS: moderate model shape, Q24 signed rounding, integer conv/pool/requant, head decode.')
    print('No checkpoint, dataset, RTL, FPGA or existing ROM modified.')


def main():
    pa=argparse.ArgumentParser(description=__doc__)
    modes=pa.add_mutually_exclusive_group(required=True)
    modes.add_argument('--smoke-test',action='store_true')
    modes.add_argument('--preflight',action='store_true')
    modes.add_argument('--calibrate',action='store_true')
    pa.add_argument('--run',type=Path,default=RUN)
    pa.add_argument('--dataset',type=Path,default=DATASET)
    pa.add_argument('--rtl',type=Path,default=RTL)
    pa.add_argument('--out',type=Path,default=OUTPUT)
    pa.add_argument('--train-limit',type=int,default=64)
    pa.add_argument('--val-limit',type=int,default=16)
    args=pa.parse_args()
    if args.smoke_test:return smoke()
    if args.train_limit<8 or args.val_limit<2:raise ValueError('Use at least 8 calibration and 2 Validation tiles')
    torch,nn,_,Image=required()
    torch.set_num_threads(min(4,torch.get_num_threads()))
    ckp=args.run/'model_best_val_ap50.pth'
    model,ck=read_checkpoint(ckp,torch,nn)
    checks=audit_rtl(args.rtl)
    train=list_tiles(args.dataset,'train',Image)
    val=list_tiles(args.dataset,'val',Image)
    if len(train)!=710 or len(val)!=142:raise ValueError('Unexpected Roboflow split counts')
    print('SCRIPT36 MODERATE INT8/Q24 PREFLIGHT PASS')
    print('Moderate channels',CH,'Float checkpoint epoch',ck['epoch_finetune'])
    print('Checkpoint SHA256',sha256(ckp))
    print('Train tiles',len(train),'Validation tiles',len(val),'TEST NEVER OPENED')
    print('RTL currently legacy hard-coded channels:',checks['has_fixed_12_input_channels'],checks['has_fixed_18_output_channels'])
    print('Do NOT place quantized weights into old data/uav_v3_s1/.')
    if args.preflight:return
    if args.out.exists():raise ValueError('Refusing overwrite of existing output: '+str(args.out))
    chosen=sample_tiles(train,args.dataset/'labels'/'train',min(args.train_limit,len(train)),3601)
    selected_val=sample_tiles(val,args.dataset/'labels'/'val',min(args.val_limit,len(val)),3602)
    print('CALIBRATING U8 featuremap scales on TRAIN ONLY:',len(chosen),'tiles',flush=True)
    scales,maxes=calibrate(model,chosen,torch,Image)
    p=build_quant_params(model,scales)
    float_preds=[];int_preds=[];matched=0
    with torch.no_grad():
        for ix,path in enumerate(selected_val):
            raw=load_u8(path,Image)
            tensor=torch.from_numpy(raw.astype(np.float32)/255.).view(1,1,96,96)
            head=model(tensor)
            fs,fb=decode_float(head)
            iq=integer_forward(raw,p)
            qs,qb=decode_head(iq,scales[4])
            gt=yolo_boxes(args.dataset/'labels'/'val'/(path.stem+'.txt'))
            float_preds.append(dict(score=fs,box=fb,gt=gt))
            int_preds.append(dict(score=qs,box=qb,gt=gt))
            matched+=int(np.argmax(head[0,0].detach().cpu().numpy())==np.argmax(iq[0]))
            if (ix+1)%4==0:print(f'  val integer vs float: {ix+1}/{len(selected_val)}',flush=True)
    before=metrics(float_preds);after=metrics(int_preds)
    results=dict(status='EXPERIMENTAL_INT8_PC_REFERENCE_NOT_RTL_VALIDATED',
                 input='grayscale U8, scale=1/255, zp=0',channels=list(CH),
                 checkpoint=str(ckp),checkpoint_sha256=sha256(ckp),
                 train_calibration_tiles=len(chosen),val_preview_tiles=len(selected_val),
                 test_inferred=False,preprocessing='96x96 grayscale U8 from existing processed dataset',
                 quantization=dict(weights='signed INT8 per output channel symmetric (-127..127)',
                                   biases='INT32 per output channel',
                                   hidden_activations='U8 zero-point 0; common scale per layer',
                                   head='S8 signed per-channel output scale; output decoder MUST be modified',
                                   requant='unsigned 32-bit Q24; half-away-from-zero (RTL magnitude rounding)'),
                 activation_scales={n:([float(v) for v in scales[4]] if i==4 else float(scales[i])) for i,n in enumerate(NAMES)},
                 q24_multiplier_minmax={n:[int(p[n]['mult'].min()),int(p[n]['mult'].max())] for n in NAMES},
                 float_val_subset=before,int8_val_subset=after,
                 matching_top1_float_int8_count=matched,
                 rtl_static_checks=checks,
                 blockers=['Current RTL channels/ROM strides are for 6-12-18-18, not 6-10-14-14',
                           'RTL head output decoder requires per-channel S8 scales',
                           'Q24 reference NOT verified bit-exact against Icarus / actual FPGA',
                           'Calibration sample is not final; compare full Validation before approval',
                           'Provisional source split; test not used'])
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/'calibration_report_D36.json').write_text(json.dumps(results,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    exported={}
    for name in NAMES:
        for k in ('weight','bias','mult','weight_scale'):
            exported[f'{name}_{k}']=p[name][k]
    for i,n in enumerate(NAMES):
        exported[f'{n}_output_scale']=np.asarray(scales[i])
    np.savez_compressed(args.out/'INT8_Q24_PARAMETERS_PC_ONLY_NOT_HEX.npz',**exported)
    print('INT8 PC reference complete (NOT RTL/FPGA bit-exact).')
    print('Float subset AP50 / F1:',round(before['ap50'],4),round(before['f1_50'],4))
    print('INT8 subset AP50 / F1:',round(after['ap50'],4),round(after['f1_50'],4))
    print('Argmax grid match float vs INT8',matched,'/',len(selected_val))
    print('SAVED',args.out/'calibration_report_D36.json')
    print('Do not deploy or write .hex into the legacy RTL folder.')

if __name__=='__main__':
    try:main()
    except (ValueError,RuntimeError,KeyError,AssertionError,OverflowError,OSError) as ex:
        raise SystemExit('SCRIPT36 ERROR: '+str(ex))
