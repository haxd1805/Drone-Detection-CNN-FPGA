#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Script35 - Fine-tune STRUCTURALLY PRUNED float CNNs from Script34.

Start with light (6,11,16,16). No RTL edits, no TEST inference or model selection.
Runs only on reviewed/provenance-checked Roboflow PROVISIONAL_V2 tiles.

 py training/scripts/35_finetune_structured_pruned_v1.py --smoke-test
 py training/scripts/35_finetune_structured_pruned_v1.py --preflight --preset light
 py training/scripts/35_finetune_structured_pruned_v1.py --train --preset light --epochs 25 --batch-size 16 --lr 0.0003
"""
from __future__ import annotations
import argparse
import csv
import datetime as dt
import hashlib
import importlib.util
import json
import math
import random
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT34 = ROOT/'training'/'scripts'/'34_profile_and_structural_prune_float_v1.py'
DATASET = ROOT/'datasets'/'processed'/'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
ORIGINAL_RUN = ROOT/'training'/'runs'/'roboflow_v10_float_v1_gridrank_20261019_214044'
CANDIDATE_DIR = ROOT/'training'/'runs'/'milestone_C_pruned_raw_candidates_34'
RUNS = ROOT/'training'/'runs'
BASELINE_AP = 0.7276183426955122


def import_34():
    if not SCRIPT34.is_file():
        raise ValueError('Missing Script34: '+str(SCRIPT34))
    spec=importlib.util.spec_from_file_location('uav_script34_for_finetune35',SCRIPT34)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def sha256_file(path):
    h=hashlib.sha256()
    with path.open('rb') as fh:
        for b in iter(lambda:fh.read(1<<20),b''):
            h.update(b)
    return h.hexdigest()


def read_candidate(c34,mod,torch,nn,preset,root,candidate_dir):
    """Strict identity/provenance validation; no eval against TEST."""
    report_path=candidate_dir/'candidate_comparison_C34.json'
    candidate_path=candidate_dir/f'candidate_{preset}_UNFINETUNED.pth'
    baseline_path=root/'model_best_val_ap50.pth'
    for p in (report_path,candidate_path,baseline_path):
        if not p.is_file():raise ValueError('Missing required file: '+str(p))
    cmp=json.loads(report_path.read_text(encoding='utf-8-sig'))
    if cmp.get('status')!='PRE_FINETUNE_CANDIDATES_ONLY_NOT_FPGA_READY' or cmp.get('test_scored') is not False:
        raise ValueError('C34 comparison status/test flags invalid')
    sha=sha256_file(baseline_path)
    if sha!=cmp.get('checkpoint_sha256'):
        raise ValueError('Original baseline checkpoint SHA mismatch (not the checkpoint used by C34)')
    baseline_metrics=cmp.get('baseline',{})
    if abs(float(baseline_metrics.get('ap50',-1))-BASELINE_AP)>0.002:
        raise ValueError('Unexpected baseline AP50 in Script34 report')
    row=cmp.get('candidates',{}).get(preset)
    if row is None:raise ValueError('Missing preset in Script34 comparison: '+preset)
    raw=c34.safe_load(candidate_path,torch)
    ch=tuple(raw.get('channels',[]))
    if ch!=c34.CHANNELS[preset] or list(ch)!=row.get('channels'):
        raise ValueError('Pruned candidate channel counts do not match Script34 report')
    if raw.get('source_data_variant')!=mod.VERSION or raw.get('original_checkpoint_sha256')!=sha:
        raise ValueError('Pruned checkpoint provenance mismatch')
    if raw.get('original_epoch')!=11 or raw.get('pruning_method')!='filter_weight_L1_rank_real_channel_removal':
        raise ValueError('Pruned checkpoint is not expected C34 candidate')
    if raw.get('retained_channel_indices')!=row.get('retained_channels'):
        raise ValueError('Pruned retained-channel indices mismatch')
    model=c34.compact_model(nn,ch)
    model.load_state_dict(raw['model_state_dict'],strict=True)
    actual_params=sum(p.numel() for p in model.parameters())
    ops=c34.calc_ops(ch)
    if actual_params!=ops['parameters'] or actual_params!=row['parameters'] or ops['macs']!=row['macs']:
        raise ValueError('Unexpected structured CNN dimensions, params or MACs')
    for key,value in model.state_dict().items():
        if not bool(torch.isfinite(value).all()):raise ValueError('Nonfinite parameters '+key)
    return model,cmp,raw,sha,candidate_path


def load_data(mod,base,Image,data_path):
    rows,preflight=mod.preflight(data_path,Image,base,verbose=True)
    train=[r for r in rows if r['split']=='train']
    val=[r for r in rows if r['split']=='val']
    if len(train)!=710 or len(val)!=142:
        raise ValueError(f'Unexpected Train/Validation counts: {len(train)}/{len(val)}')
    # TEST files are checked by Script32 preflight but not loaded/inferred by trainer.
    if preflight.get('test_scored') is not False:
        raise ValueError('Bad preflight test status')
    return train,val,preflight


def output_dir(args):
    if args.run_name:
        return RUNS/args.run_name
    return RUNS/('milestone_C_finetune_'+args.preset+'_'+dt.datetime.now().strftime('%Y%m%d_%H%M%S'))


def snapshot(model,epoch,args,sha,raw,mod):
    return {'model_state_dict':{k:v.detach().cpu().clone() for k,v in model.state_dict().items()},
            'architecture':'TinyUAVStructuredPrunedV1_'+('_'.join(map(str,raw['channels'])))+'_5',
            'channels':list(raw['channels']),
            'retained_channel_indices':raw['retained_channel_indices'],
            'epoch_finetune':int(epoch),
            'base_epoch':11,
            'baseline_checkpoint_sha256':sha,
            'source_data_variant':mod.VERSION,
            'pruning_method':raw['pruning_method'],
            'loss_variant':'Script26 V3 grid ranking',
            'input':'grayscale 1x96x96 L/255',
            'output':'5x24x24',
            'warning':'FLOAT32 PROVISIONAL; not INT8 or FPGA RTL-ready; TEST not scored'}


def fit(model,train,val,base,v3,torch,Image,args,out,raw,sha,mod,preflight,
        initial_val=None):
    """Shared real + synthetic training path, always using Train/Val only."""
    if out.exists():raise ValueError('Refusing overwrite output directory: '+str(out))
    out.mkdir(parents=True,exist_ok=False)
    device=('cuda' if torch.cuda.is_available() else 'cpu') if args.device=='auto' else args.device
    if device=='cuda' and not torch.cuda.is_available():raise ValueError('CUDA requested but unavailable')
    if device=='cpu':torch.set_num_threads(min(args.cpu_threads,max(1,torch.get_num_threads())))
    random.seed(args.seed);torch.manual_seed(args.seed)
    model.to(device)
    model.train()
    ds=base.make_dataset(train,Image,torch)
    generator=torch.Generator().manual_seed(args.seed)
    loader=torch.utils.data.DataLoader(ds,batch_size=args.batch_size,shuffle=True,
                                       generator=generator,num_workers=0)
    optim=torch.optim.Adam(model.parameters(),lr=args.lr,weight_decay=1e-5)
    if initial_val is None:
        initial_val=v3.evaluate(model,val,device,torch,Image,base,args.threshold)
    best_ap=float(initial_val['ap50']);best_ap_ep=0
    best_rank=float(initial_val['rank_ce']);best_rank_ep=0
    config={'status':'STRUCTURED_FLOAT32_FINETUNE_ONLY','preset':args.preset,
            'channels':raw['channels'],'epochs':args.epochs,'batch_size':args.batch_size,
            'lr':args.lr,'seed':args.seed,'device':device,'threshold':args.threshold,
            'dataset':str(args.dataset),'original_baseline_sha256':sha,
            'objective':'Script26 V3 grid ranking (same as Roboflow baseline)',
            'checkpoint_selection':'best VAL AP50 (epoch 0 candidate included); best VAL rank CE',
            'test_scored':False,'fpga_deployed':False}
    (out/'config.json').write_text(json.dumps(config,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    (out/'preflight.json').write_text(json.dumps(preflight,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    (out/'initial_validation.json').write_text(json.dumps(initial_val,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    torch.save(snapshot(model,0,args,sha,raw,mod),out/'model_best_val_ap50.pth')
    torch.save(snapshot(model,0,args,sha,raw,mod),out/'model_best_val_rank.pth')
    history=[]
    print(f'FINETUNE C35 {args.preset} channels={raw["channels"]} epochs={args.epochs} '
          f'batch={args.batch_size} lr={args.lr} device={device}; TEST NOT SCORED',flush=True)
    print(f'BEFORE fine-tune: VAL AP50={best_ap:.4f} F1={initial_val["f1_50"]:.4f}',flush=True)
    for epoch in range(1,args.epochs+1):
        model.train();total=0.0;count=0
        for xs,targets,_ in loader:
            xs=xs.to(device);targets=targets.to(device)
            optim.zero_grad(set_to_none=True)
            predictions=model(xs)
            loss,_=v3.loss_rank_v3(predictions,targets,torch)
            if not bool(torch.isfinite(loss)):raise RuntimeError('Nonfinite training loss')
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(),5.0)
            optim.step()
            total+=float(loss.detach())*len(xs);count+=len(xs)
        tr=v3.evaluate(model,train,device,torch,Image,base,args.threshold)
        va=v3.evaluate(model,val,device,torch,Image,base,args.threshold)
        if not math.isfinite(va['ap50']) or not math.isfinite(va['rank_ce']):
            raise RuntimeError('Nonfinite validation metric')
        row={'epoch':epoch,'train_optimization_loss':total/max(1,count),
             **{'train_'+k:v for k,v in tr.items()},
             **{'val_'+k:v for k,v in va.items()}}
        history.append(row)
        # Make progress recoverable after every epoch without changing source files.
        with (out/'history.csv').open('w',newline='',encoding='utf8') as f:
            writer=csv.DictWriter(f,fieldnames=list(history[0]));writer.writeheader();writer.writerows(history)
        if va['ap50']>best_ap+1e-10:
            best_ap=float(va['ap50']);best_ap_ep=epoch
            torch.save(snapshot(model,epoch,args,sha,raw,mod),out/'model_best_val_ap50.pth')
        if va['rank_ce']<best_rank-1e-10:
            best_rank=float(va['rank_ce']);best_rank_ep=epoch
            torch.save(snapshot(model,epoch,args,sha,raw,mod),out/'model_best_val_rank.pth')
        print(f'ep {epoch:03d}/{args.epochs:03d} train_loss={total/count:.3f} '
              f'TRAIN_top1={tr["gt_top1"]}/{tr["positive_tiles"]} '
              f'VAL_top1={va["gt_top1"]}/{va["positive_tiles"]} '
              f'VAL_AP50={va["ap50"]:.4f} VAL_F1={va["f1_50"]:.4f} '
              f'best_AP50={best_ap:.4f}',flush=True)
    torch.save(snapshot(model,args.epochs,args,sha,raw,mod),out/'model_last.pth')
    # MAC and parameter counts reflect compact tensor dimensions, not measured FPGA speed.
    ch=tuple(raw['channels'])
    c1,c2,c3,c4=ch
    reduced_macs=96*96*9*c1 + 48*48*9*c1*c2 + 24*24*9*c2*c3 + 24*24*9*c3*c4 + 24*24*c4*5
    reduced_params=(1*9*c1+c1)+(c1*9*c2+c2)+(c2*9*c3+c3)+(c3*9*c4+c4)+(c4*5+5)
    summary={'status':'STRUCTURED_FLOAT32_FINETUNED_PROVISIONAL_NOT_FPGA_READY',
             'preset':args.preset,'channels':list(raw['channels']),
             'macs_per_tile':reduced_macs,
             'parameters':reduced_params,
             'mac_reduction_pct':100.0*(1.0-reduced_macs/4841856),
             'epochs':args.epochs,'best_val_ap50':best_ap,
             'best_val_ap_epoch':best_ap_ep,'best_val_rank_epoch':best_rank_ep,
             'initial_val_ap50':initial_val['ap50'],
             'best_observed_val_f1':max([initial_val['f1_50']]+[x['val_f1_50'] for x in history]),
             'baseline_val_ap50_reference':BASELINE_AP,
             'gap_to_baseline_ap50':best_ap-BASELINE_AP,
             'train_tiles':len(train),'val_tiles':len(val),'test_scored':False,
             'last':history[-1],
             'notes':['Validation-driven selection only, possible optimism due to multiple epochs',
                      'No full-frame 160x120 fusion metric, no camera/FPGA latency or bit-exact test',
                      'Provisional groups & Roboflow annotations, not final test approval']}
    (out/'result_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    print('FINETUNE FINISHED:',out,flush=True)
    print(f'BEST VAL AP50 {best_ap:.4f} epoch={best_ap_ep}, baseline AP50={BASELINE_AP:.4f}',flush=True)
    print('SEND: history.csv, result_summary.json; NO FPGA DEPLOY; TEST NOT SCORED.',flush=True)
    return summary


def run_real(args,prune34,mod,base,v3,torch,nn,Image):
    model,cmp,raw,sha,path=read_candidate(prune34,mod,torch,nn,args.preset,ORIGINAL_RUN,CANDIDATE_DIR)
    original_conf=ORIGINAL_RUN/'config.json'
    if not original_conf.is_file():raise ValueError('Missing original training config: '+str(original_conf))
    oc=json.loads(original_conf.read_text(encoding='utf-8-sig'))
    if Path(oc['dataset']).resolve()!=args.dataset.resolve():
        raise ValueError('Dataset differs from original baseline training config')
    if abs(args.threshold-float(oc['threshold']))>1e-9:
        raise ValueError('Threshold differs from the original baseline validation protocol')
    train,val,preflight=load_data(mod,base,Image,args.dataset)
    torch.set_num_threads(min(args.cpu_threads,max(1,torch.get_num_threads())))
    device=('cuda' if torch.cuda.is_available() else 'cpu') if args.device=='auto' else args.device
    model.to(device)
    initial=v3.evaluate(model,val,device,torch,Image,base,args.threshold)
    expected=cmp['candidates'][args.preset]['val']
    if abs(initial['ap50']-expected['ap50'])>0.002 or abs(initial['f1_50']-expected['f1_50'])>0.002:
        raise ValueError('Initial pruned metrics mismatch Script34; wrong candidate/dataset/evaluator')
    print(f'C35 PREFLIGHT PASS preset={args.preset} channels={raw["channels"]} '
          f'initial_AP50={initial["ap50"]:.4f} initial_F1={initial["f1_50"]:.4f} '
          f'baseline_AP50={cmp["baseline"]["ap50"]:.4f} TEST NOT SCORED',flush=True)
    if args.preflight:return
    fit(model,train,val,base,v3,torch,Image,args,output_dir(args),raw,sha,mod,preflight,initial_val=initial)


def smoke(prune34,mod,base,v3,torch,nn,Image):
    from types import SimpleNamespace
    torch.manual_seed(3500)
    torch.set_num_threads(min(torch.get_num_threads(),2))
    with tempfile.TemporaryDirectory(prefix='uav_c35_smoke_') as temp:
        d=Path(temp)
        rows=[]
        for split in ('train','val'):
            for kind in ('positive','negative'):
                img=d/f'{split}_{kind}.png'
                im=Image.new('L',(96,96),50)
                if kind=='positive':
                    from PIL import ImageDraw
                    ImageDraw.Draw(im).rectangle((33,35,57,56),fill=210)
                im.save(img)
                rows.append({'split':split,'name':img.stem,'image':img,
                             'boxes':[(.47,.47,.25,.22)] if kind=='positive' else []})
        a=SimpleNamespace(preset='light',dataset=d,device='cpu',epochs=2,
                          batch_size=2,lr=0.0003,threshold=0.5,seed=3500,cpu_threads=2)
        ch=prune34.CHANNELS['light']
        model=prune34.compact_model(nn,ch)
        with torch.no_grad():assert tuple(model(torch.randn(2,1,96,96)).shape)==(2,5,24,24)
        assert sum(p.numel() for p in model.parameters())==prune34.calc_ops(ch)['parameters']
        raw={'channels':list(ch),'retained_channel_indices':{'conv1':list(range(ch[0]))},
             'pruning_method':'filter_weight_L1_rank_real_channel_removal'}
        summary=fit(model,[r for r in rows if r['split']=='train'],
                    [r for r in rows if r['split']=='val'],base,v3,torch,Image,a,d/'out',
                    raw,'synthetic_sha_35',mod,{'status':'SYNTHETIC_ONLY','test_scored':False})
        out=d/'out'
        for name in ('config.json','preflight.json','initial_validation.json','history.csv',
                     'result_summary.json','model_best_val_ap50.pth','model_best_val_rank.pth','model_last.pth'):
            assert (out/name).is_file(),name
        reload=prune34.safe_load(out/'model_best_val_ap50.pth',torch)
        restore=prune34.compact_model(nn,tuple(reload['channels']))
        restore.load_state_dict(reload['model_state_dict'],strict=True)
        assert summary['test_scored'] is False
        assert len(list(csv.DictReader((out/'history.csv').open(encoding='utf8'))))==2
    print('SMOKE-TEST PASS: compact dimensions, train/val V3 loss, forward/backward, AP50 selection, '
          'checkpoint reloading; all synthetic; no user project/model/RTL files changed.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    modes=p.add_mutually_exclusive_group(required=True)
    modes.add_argument('--smoke-test',action='store_true')
    modes.add_argument('--preflight',action='store_true')
    modes.add_argument('--train',action='store_true')
    p.add_argument('--preset',choices=['light','moderate'],default='light')
    p.add_argument('--dataset',type=Path,default=DATASET)
    p.add_argument('--epochs',type=int,default=25)
    p.add_argument('--batch-size',type=int,default=16)
    p.add_argument('--lr',type=float,default=0.0003)
    p.add_argument('--device',choices=['auto','cpu','cuda'],default='auto')
    p.add_argument('--cpu-threads',type=int,default=4)
    p.add_argument('--threshold',type=float,default=0.5)
    p.add_argument('--seed',type=int,default=2026)
    p.add_argument('--run-name',type=str,default='')
    args=p.parse_args()
    if not(1<=args.epochs<=200) or args.batch_size<1 or not 0<args.lr<1 or not 0<args.threshold<1 or args.cpu_threads<1:
        p.error('Bad numerical arguments')
    if args.run_name and (Path(args.run_name).name!=args.run_name or any(c in args.run_name for c in '\\/:')):
        p.error('Unsafe run-name')
    prune34=import_34()
    mod,base,v3,torch,nn,Image=prune34.required()
    if args.smoke_test:smoke(prune34,mod,base,v3,torch,nn,Image)
    else:run_real(args,prune34,mod,base,v3,torch,nn,Image)


if __name__=='__main__':
    try:main()
    except (ValueError,OSError,RuntimeError,KeyError,AssertionError,TypeError) as exc:
        raise SystemExit('ERROR: '+str(exc))
