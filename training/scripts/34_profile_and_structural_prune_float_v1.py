#!/usr/bin/env python3
"""MOC C / Script34: profile & actually compact CNN filters (float32 only).

Modes:
  --smoke-test  : synthetic masked-vs-compact equivalence, no project changes
  --profile     : read checkpoint, report exact MACs/parameters and L1 channel ranks
  --prune       : create TWO compact candidate checkpoints, evaluate VAL only (NO fine-tuning)

Safety: original checkpoint/dataset/RTL untouched; TEST is NEVER inferred on.
"""
import argparse
import copy
import hashlib
import json
import math
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / 'training' / 'scripts'
DEFAULT_RUN = ROOT / 'training' / 'runs' / 'roboflow_v10_float_v1_gridrank_20261019_214044'
DEFAULT_DATASET = ROOT / 'datasets' / 'processed' / 'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
PROFILE_DIR = ROOT / 'training' / 'reports' / 'milestone_C_structural_profile_34'
PRUNE_DIR = ROOT / 'training' / 'runs' / 'milestone_C_pruned_raw_candidates_34'
CHANNELS = {'baseline': (6,12,18,18), 'light': (6,11,16,16), 'moderate': (6,10,14,14)}
EXPECTED_ARCH = 'TinyUAVFloatV1_6_12_18_18_5'


def required():
    import importlib.util
    script = SCRIPTS / '32_train_roboflow_v10_float_v1.py'
    if not script.is_file():
        raise ValueError('Missing Script32 at: '+str(script))
    spec = importlib.util.spec_from_file_location('uav_script32_for_prune34', script)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    base,v3,torch,nn,Image = m.load_dependencies()
    return m,base,v3,torch,nn,Image


def safe_load(path,torch):
    try:
        return torch.load(path,map_location='cpu',weights_only=True)
    except TypeError as exc:
        raise ValueError('This tool requires PyTorch with weights_only=True') from exc


def load_baseline(run,mod,base,torch,nn):
    path = run/'model_best_val_ap50.pth'
    if not path.is_file():raise ValueError('Missing baseline AP50 checkpoint: '+str(path))
    ck = safe_load(path,torch)
    summary = json.loads((run/'result_summary.json').read_text(encoding='utf8'))
    conf = json.loads((run/'config.json').read_text(encoding='utf8'))
    if summary.get('status')!='FLOAT_ROBOFLOW_V10_BASELINE_PROVISIONAL_NO_DEPLOYMENT':
        raise ValueError('Unexpected baseline run status')
    if summary.get('test_scored') is not False:raise ValueError('Baseline already marked TEST scored')
    if conf.get('variant')!='ROBOFLOW_V10_V2_FLOAT_BASELINE':raise ValueError('Incorrect run variant')
    if ck.get('architecture')!=EXPECTED_ARCH or ck.get('data_variant')!=mod.VERSION:
        raise ValueError('Wrong architecture/source in checkpoint')
    if ck.get('epoch')!=summary.get('best_val_ap_epoch') or int(ck.get('epoch',-1))!=11:
        raise ValueError('Checkpoint is not expected AP50-best epoch 11; manual investigation required')
    state=ck.get('model_state_dict')
    if not isinstance(state,dict):raise ValueError('Missing model state')
    model=base.make_model(nn)
    model.load_state_dict(state,strict=True)
    model.eval()
    for module,n in [('conv1',6),('conv2',12),('conv3',18),('conv4',18),('head',5)]:
        if getattr(model,module).out_channels!=n:raise ValueError('Unexpected baseline channels')
    threshold=float(conf.get('threshold',.5))
    if not 0 < threshold < 1:raise ValueError('Bad threshold in original run config')
    return model,ck,conf,summary,threshold,path


def calc_ops(ch):
    c1,c2,c3,c4 = ch
    # stride1 SAME Conv kernels; exactly aligned to Script21 pool order.
    shapes=[('conv1',(96,96),1,c1,3),('conv2',(48,48),c1,c2,3),
            ('conv3',(24,24),c2,c3,3),('conv4',(24,24),c3,c4,3),
            ('head',(24,24),c4,5,1)]
    layers=[]
    for name,(h,w),ic,oc,k in shapes:
        mac=h*w*ic*oc*k*k
        weights=ic*oc*k*k
        layers.append(dict(name=name,resolution=[h,w],in_channels=ic,out_channels=oc,kernel=k,
                           macs=mac,weights=weights,biases=oc,params=weights+oc))
    return dict(channels=list(ch),macs=sum(l['macs'] for l in layers),
                parameters=sum(l['params'] for l in layers),layers=layers,
                mac_definition='multiply-accumulate pairs per one 96x96 inference (single tile); ignores pool/relu/sigmoid/control/memory cost')


def channel_indices(model,counts,torch):
    selected={'input':[0]}
    for name,num in zip(('conv1','conv2','conv3','conv4'),counts):
        w=getattr(model,name).weight.detach().cpu()
        scores=w.abs().sum(dim=(1,2,3)).tolist()
        # Larger raw filter L1 means retained; tie -> lower source channel first.
        retained=sorted(sorted(range(len(scores)),key=lambda i:(-scores[i],i))[:num])
        selected[name]=retained
    selected['head']=[0,1,2,3,4]
    return selected


def compact_model(nn,channels):
    c1,c2,c3,c4=channels
    class CompactUAV(nn.Module):
        def __init__(self):
            super().__init__()
            self.conv1=nn.Conv2d(1,c1,3,padding=1,bias=True)
            self.conv2=nn.Conv2d(c1,c2,3,padding=1,bias=True)
            self.conv3=nn.Conv2d(c2,c3,3,padding=1,bias=True)
            self.conv4=nn.Conv2d(c3,c4,3,padding=1,bias=True)
            self.head=nn.Conv2d(c4,5,1,bias=True)
            self.relu=nn.ReLU(inplace=False)
            self.pool=nn.MaxPool2d(2,2)
        def forward(self,x):
            x=self.pool(self.relu(self.conv1(x)))
            x=self.pool(self.relu(self.conv2(x)))
            x=self.relu(self.conv3(x))
            x=self.relu(self.conv4(x))
            return self.head(x)
    return CompactUAV()


def make_compact(source,counts,nn,torch):
    selected=channel_indices(source,counts,torch)
    target=compact_model(nn,counts)
    names=['conv1','conv2','conv3','conv4','head']
    prev='input'
    with torch.no_grad():
        for name in names:
            orig=getattr(source,name)
            tgt=getattr(target,name)
            chosen_in=torch.tensor(selected[prev],dtype=torch.long)
            chosen_out=torch.tensor(selected[name],dtype=torch.long)
            tgt.weight.copy_(orig.weight.detach().index_select(0,chosen_out).index_select(1,chosen_in))
            tgt.bias.copy_(orig.bias.detach().index_select(0,chosen_out))
            prev=name
    target.eval()
    return target,selected


def masked_equivalent(source,selected):
    """Reference: zero discarded output filters AND biases, preserving original dims."""
    masked=copy.deepcopy(source)
    with __import__('torch').no_grad():
        for name in ('conv1','conv2','conv3','conv4'):
            layer=getattr(masked,name)
            drop=sorted(set(range(layer.out_channels))-set(selected[name]))
            if drop:
                layer.weight[drop,:,:,:]=0
                layer.bias[drop]=0
    masked.eval()
    return masked


def check_equivalence(source,compact,selected,torch):
    torch.manual_seed(3401)
    masked=masked_equivalent(source,selected)
    largest_error=0.0
    with torch.no_grad():
        for inputs in [torch.randn(2,1,96,96),torch.zeros(1,1,96,96),torch.ones(1,1,96,96)]:
            a=masked(inputs);b=compact(inputs)
            if tuple(b.shape)!=(len(inputs),5,24,24):raise AssertionError('Compact output shape changed')
            maxerr=float((a-b).abs().max())
            largest_error=max(largest_error,maxerr)
            if maxerr > 2e-5:raise AssertionError('Channel slicing fails mask-equivalence: '+str(maxerr))
    return largest_error


def save_json(path,obj):
    path.write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n',encoding='utf8')


def smoke(base,torch,nn):
    torch.manual_seed(3217)
    orig=base.make_model(nn).cpu().eval()
    assert calc_ops(CHANNELS['baseline'])['macs']==4841856
    assert calc_ops(CHANNELS['baseline'])['parameters']==5711
    for key in ('light','moderate'):
        smaller,idx=make_compact(orig,CHANNELS[key],nn,torch)
        check_equivalence(orig,smaller,idx,torch)
        assert sum(p.numel() for p in smaller.parameters())==calc_ops(CHANNELS[key])['parameters']
        with tempfile.TemporaryDirectory(prefix='uav34_') as d:
            tmp=Path(d)/'test.pth'
            torch.save({'model_state_dict':smaller.state_dict(),'channels':CHANNELS[key]},tmp)
            loaded=safe_load(tmp,torch)
            restored=compact_model(nn,tuple(loaded['channels']))
            restored.load_state_dict(loaded['model_state_dict'],strict=True)
            with torch.no_grad():
                x=torch.randn(1,1,96,96)
                assert torch.allclose(smaller(x),restored(x),atol=1e-6)
    print('SMOKE-TEST PASS: exact layer MAC/param formula; real channel slicing; mask equivalence;')
    print('compact save/load; unchanged 5x24x24 output; untouched user checkpoint/dataset/RTL.')


def create_profile(model,ck,checkpoint_path,torch):
    orig=calc_ops(CHANNELS['baseline'])
    actual=sum(p.numel() for p in model.parameters())
    if actual!=orig['parameters']:raise ValueError('Parameter mismatch: '+str(actual))
    candidates={}
    for preset in ('light','moderate'):
        c=calc_ops(CHANNELS[preset]);sel=channel_indices(model,CHANNELS[preset],torch)
        candidates[preset]={'structure':c,'mac_reduction_pct':100*(1-c['macs']/orig['macs']),
                            'parameter_reduction_pct':100*(1-c['parameters']/orig['parameters']),
                            'retained_zero_based_channel_indices':{k:v for k,v in sel.items() if k not in ('input','head')}}
    layers={}
    for name in ('conv1','conv2','conv3','conv4'):
        score=getattr(model,name).weight.detach().cpu().abs().sum((1,2,3)).tolist()
        layers[name]={'L1_filter_weight_sum':[round(float(v),8) for v in score],
                      'ranking_best_first_zero_based':sorted(range(len(score)),key=lambda i:(-score[i],i))}
    return {'status':'PROFILING_ONLY_NOT_PRUNING_APPROVAL','source_checkpoint':str(checkpoint_path),
            'epoch':int(ck['epoch']),'baseline':orig,'candidates':candidates,'channel_importance_L1':layers,
            'cautions':['MAC estimate measures CNN mathematical operations, not measured FPGA cycles or fps',
                        'L1 filter ranking is a heuristic, not direct measure of accuracy importance',
                        'Actual channel counts must be reflected in RTL loops/BRAM layout to yield hardware speedup',
                        'No fine-tuning, structured candidate validation or TEST inference implied']}


def profile(run):
    mod,base,v3,torch,nn,Image=required()
    model,ck,conf,summary,threshold,path=load_baseline(run,mod,base,torch,nn)
    data=create_profile(model,ck,path,torch)
    PROFILE_DIR.mkdir(parents=True,exist_ok=True)
    save_json(PROFILE_DIR/'profile_C34.json',data)
    print('MILESTONE C PROFILE -- FLOAT BASELINE AP50 EPOCH',ck['epoch'])
    print('BASELINE CHANNELS:',CHANNELS['baseline'])
    print('BASELINE PARAMS:',data['baseline']['parameters'],'MACS/tile:',data['baseline']['macs'])
    for name,p in data['candidates'].items():
        print(f"{name:8}: channels={p['structure']['channels']} params={p['structure']['parameters']} "
              f"MACs={p['structure']['macs']} saved_MACs={p['mac_reduction_pct']:.2f}% "
              f"saved_params={p['parameter_reduction_pct']:.2f}%")
    print('SAVED:',PROFILE_DIR/'profile_C34.json')
    print('No test inference, no pruning or checkpoint/data/RTL changes.')


def prune(run,dataset,cpu_threads=4):
    mod,base,v3,torch,nn,Image=required()
    torch.set_num_threads(min(max(1,cpu_threads),max(1,torch.get_num_threads())))
    model,ck,conf,summary,threshold,path=load_baseline(run,mod,base,torch,nn)
    if Path(conf['dataset']).resolve()!=dataset.resolve():
        raise ValueError('Dataset path does not match original training run config')
    if PRUNE_DIR.exists():
        raise ValueError('Output directory already exists; refusing overwrite: '+str(PRUNE_DIR))
    items,report=mod.preflight(dataset,Image,base,verbose=True)
    val=[r for r in items if r['split']=='val']
    if len(val)!=142:raise ValueError('Expected 142 Validation tiles, got '+str(len(val)))
    print('BASELINE VAL inference (no TEST)...',flush=True)
    baseline=v3.evaluate(model,val,'cpu',torch,Image,base,threshold)
    expected_ap=float(summary['best_val_ap50'])
    if abs(baseline['ap50']-expected_ap)>0.002 or abs(baseline['f1_50']-.792156862745098)>0.002:
        raise ValueError('VAL baseline metrics mismatch. Check dataset/checkpoint/metric code before pruning.')
    sha=hashlib.sha256(path.read_bytes()).hexdigest()
    profile_data=create_profile(model,ck,path,torch)
    comparison={'status':'PRE_FINETUNE_CANDIDATES_ONLY_NOT_FPGA_READY',
                'checkpoint_sha256':sha,'baseline':{k:baseline[k] for k in ('ap50','f1_50','precision50','recall50','tp','fp','fn','gt_top1','positive_tiles','negative_tiles')},
                'candidates':{},'test_scored':False,
                'warning':'Pruned candidates are NOT accuracy-optimized; fine-tuning plus validation selection is required.'}
    to_save=[]
    for preset in ('light','moderate'):
        small,indices=make_compact(model,CHANNELS[preset],nn,torch)
        maxdiff=check_equivalence(model,small,indices,torch)
        print(f'PRUNED {preset}: forward/structural check PASS; VAL inference...',flush=True)
        vm=v3.evaluate(small,val,'cpu',torch,Image,base,threshold)
        comparison['candidates'][preset]={'channels':list(CHANNELS[preset]),
             'parameters':calc_ops(CHANNELS[preset])['parameters'],'macs':calc_ops(CHANNELS[preset])['macs'],
             'mask_equivalence_max_abs_error':maxdiff,'retained_channels':indices,
             'val':{k:vm[k] for k in ('ap50','f1_50','precision50','recall50','tp','fp','fn','gt_top1')},
             'delta_AP50_vs_baseline':vm['ap50']-baseline['ap50']}
        meta={'model_state_dict':small.state_dict(),'architecture':'TinyUAVStructuredPrunedV1_'+('_'.join(map(str,CHANNELS[preset])))+'_5',
              'channels':list(CHANNELS[preset]),'retained_channel_indices':indices,
              'original_epoch':int(ck['epoch']),'original_checkpoint_sha256':sha,
              'source_data_variant':mod.VERSION,'pruning_method':'filter_weight_L1_rank_real_channel_removal',
              'warning':'UNFINETUNED FLOAT32 CANDIDATE; NOT FPGA-READY; DO NOT DEPLOY'}
        to_save.append((preset,meta))
        print(f"  VAL AP50={vm['ap50']:.4f} F1={vm['f1_50']:.4f}; "
              f"delta_AP50={vm['ap50']-baseline['ap50']:+.4f}",flush=True)
    # Write only after ALL validations pass; never alter original checkpoint or dataset.
    PRUNE_DIR.mkdir(parents=True,exist_ok=False)
    save_json(PRUNE_DIR/'profile_C34.json',profile_data)
    save_json(PRUNE_DIR/'candidate_comparison_C34.json',comparison)
    for preset,meta in to_save:
        torch.save(meta,PRUNE_DIR/('candidate_'+preset+'_UNFINETUNED.pth'))
    print('PRUNE CANDIDATES PASS (structures and VAL-only initial metrics):',PRUNE_DIR)
    print('SEND: candidate_comparison_C34.json. Do NOT program FPGA with these float candidates.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    m=p.add_mutually_exclusive_group(required=True)
    m.add_argument('--smoke-test',action='store_true')
    m.add_argument('--profile',action='store_true')
    m.add_argument('--prune',action='store_true')
    p.add_argument('--run',type=Path,default=DEFAULT_RUN)
    p.add_argument('--dataset',type=Path,default=DEFAULT_DATASET)
    p.add_argument('--cpu-threads',type=int,default=4)
    args=p.parse_args()
    if args.cpu_threads<1:p.error('cpu threads must be >=1')
    mod,base,v3,torch,nn,Image=required()
    if args.smoke_test:smoke(base,torch,nn)
    elif args.profile:profile(args.run.resolve())
    elif args.prune:prune(args.run.resolve(),args.dataset.resolve(),args.cpu_threads)


if __name__=='__main__':
    try:main()
    except (ValueError,OSError,RuntimeError,KeyError,AssertionError,TypeError) as exc:
        raise SystemExit('ERROR: '+str(exc))
