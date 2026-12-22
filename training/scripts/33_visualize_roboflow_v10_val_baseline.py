#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""Script 33: read-only Roboflow V10 FLOAT baseline epoch-AP checkpoint validation.

Uses the exact architecture, decoder and evaluation protocol of Scripts 21/26/32.
Does NOT train, quantize, prune, score TEST, edit labels, or overwrite a prior report.

  py training\scripts\33_visualize_roboflow_v10_val_baseline.py --smoke-test
  py training\scripts\33_visualize_roboflow_v10_val_baseline.py --inspect --run training\runs\roboflow_v10_float_v1_gridrank_20261019_214044
"""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
import math
import tempfile
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
SCRIPT32=ROOT/'training'/'scripts'/'32_train_roboflow_v10_float_v1.py'
DEFAULT_DATASET=ROOT/'datasets'/'processed'/'roboflow_v10_uav96_4tiles_PROVISIONAL_V2'
DEFAULT_RUN=ROOT/'training'/'runs'/'roboflow_v10_float_v1_gridrank_20261019_214044'


def read_json(p):
    return json.loads(Path(p).read_text(encoding='utf-8-sig'))


def read_history(p):
    with Path(p).open(newline='',encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def rect(draw,box,scale=2,color='lime',width=3):
    xc,yc,w,h=box
    x1=(xc-w/2)*96*scale;y1=(yc-h/2)*96*scale
    x2=(xc+w/2)*96*scale;y2=(yc+h/2)*96*scale
    x1=max(0,min(96*scale-1,x1));x2=max(0,min(96*scale-1,x2))
    y1=max(0,min(96*scale-1,y1));y2=max(0,min(96*scale-1,y2))
    if x2>x1 and y2>y1:
        draw.rectangle((x1,y1,x2,y2),outline=color,width=width)


def make_gallery(rows, Image, ImageDraw, caption, path, max_examples=12):
    cols=3
    cell_w=342;cell_h=220; padding=8
    n=max(1,min(max_examples,len(rows)))
    nrows=math.ceil(n/cols)
    sheet=Image.new('RGB',(cols*cell_w,nrows*cell_h+32),'white')
    draw=ImageDraw.Draw(sheet)
    draw.text((8,8),caption,fill='black')
    for i,row in enumerate(rows[:max_examples]):
        cx=(i%cols)*cell_w;cy=(i//cols)*cell_h+32
        with Image.open(row['image']) as src:
            tile=src.convert('RGB').resize((192,192),resample=Image.Resampling.NEAREST)
        dr=ImageDraw.Draw(tile)
        for box in row['gt']:
            rect(dr,box,color='#00e040')
        # Always draw decoded prediction in red, including below-threshold samples.
        rect(dr,row['pred_box'],color='#ff4040',width=2)
        sheet.paste(tile,(cx+4,cy+4))
        group=row['source_group']
        if len(group)>19:group=group[:18]+'~'
        lines=[
            f'{row["kind"]} | {group}',
            f'{row["name"][:21]}',
            f'score={row["score"]:.3f} IoU={row["iou"]:.3f}',
            f'GT_rank={row["gt_rank"] if row["gt_rank"] is not None else "N/A"}',
            'GREEN=GT RED=PRED',
        ]
        for j,line in enumerate(lines):
            draw.text((cx+203,cy+10+j*25),line,fill='#101010')
    if not rows:
        draw.text((20,60),'No examples for this class',fill='black')
    sheet.save(path,quality=92)


def diverse_top(rows,limit,priority):
    # Avoid a preview filled by consecutive crops of the same source group.
    ordered=sorted(rows,key=priority)
    selected=[];used_groups=set();used_images=set()
    for r in ordered:
        if r['source_group'] in used_groups:continue
        selected.append(r);used_groups.add(r['source_group']);used_images.add(r['source_image_path'])
        if len(selected)>=limit:return selected
    for r in ordered:
        if r['source_image_path'] in used_images:continue
        selected.append(r);used_images.add(r['source_image_path'])
        if len(selected)>=limit:return selected
    for r in ordered:
        if r in selected:continue
        selected.append(r)
        if len(selected)>=limit:break
    return selected


def inspect(run,dataset,output,limit=12,expected_ap_epoch=None,verbose=True):
    run=Path(run).resolve();dataset=Path(dataset).resolve()
    if not run.is_dir():raise ValueError(f'Cannot find training run: {run}')
    if not SCRIPT32.is_file():raise ValueError('Script32 missing: '+str(SCRIPT32))
    import importlib.util
    spec=importlib.util.spec_from_file_location('uav_script32_for_33',SCRIPT32)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    base,v3,torch,nn,Image=mod.load_dependencies()
    from PIL import ImageDraw
    torch.set_num_threads(min(4,max(1,torch.get_num_threads())))

    summary=read_json(run/'result_summary.json');history=read_history(run/'history.csv')
    config=read_json(run/'config.json')
    if summary.get('status')!='FLOAT_ROBOFLOW_V10_BASELINE_PROVISIONAL_NO_DEPLOYMENT':
        raise ValueError('Wrong run summary status; expected Script32 Roboflow V10 float baseline')
    if summary.get('test_scored') is not False or not history:
        raise ValueError('Run not marked TEST-unscored or history is empty')
    if config.get('variant')!='ROBOFLOW_V10_V2_FLOAT_BASELINE':
        raise ValueError('Wrong Script32 config variant')
    if Path(config['dataset']).resolve()!=dataset:
        raise ValueError('Dataset does not match the original run config. Pass --dataset original path.')
    threshold=float(config['threshold'])
    if not (0<threshold<1):raise ValueError('Invalid threshold in original run config')
    best_epoch=int(summary['best_val_ap_epoch'])
    if expected_ap_epoch is not None and best_epoch!=expected_ap_epoch:
        raise ValueError(f'Expected AP epoch {expected_ap_epoch}, summary has {best_epoch}')
    epoch_row=next((r for r in history if int(r['epoch'])==best_epoch),None)
    if epoch_row is None:raise ValueError('Missing best AP epoch row from history.csv')
    ckpt_path=run/'model_best_val_ap50.pth'
    if not ckpt_path.is_file():raise ValueError(f'AP50-best checkpoint missing: {ckpt_path}')
    try:
        ckpt=torch.load(ckpt_path,map_location='cpu',weights_only=True)
    except TypeError as e:
        raise ValueError('PyTorch must support safe torch.load(weights_only=True)') from e
    if int(ckpt.get('epoch',-1))!=best_epoch or ckpt.get('data_variant')!=mod.VERSION:
        raise ValueError('Checkpoint epoch/dataset variant does not match best AP in summary')
    if ckpt.get('architecture')!='TinyUAVFloatV1_6_12_18_18_5':
        raise ValueError('Unexpected checkpoint architecture')
    model=base.make_model(nn)
    model.load_state_dict(ckpt['model_state_dict'],strict=True)
    model.eval()
    items,_=mod.preflight(dataset,Image,base,verbose=False)
    val=[x for x in items if x['split']=='val']
    if not val:raise ValueError('No validation tiles')
    # Only Validation goes to the model. Script32 preflight checks other split file structure.
    loader=torch.utils.data.DataLoader(base.make_dataset(val,Image,torch),batch_size=32,shuffle=False,num_workers=0)
    samples=[None]*len(val)
    with torch.inference_mode():
        for x,t,indices in loader:
            pred=model(x)
            if tuple(pred.shape[1:])!=(5,24,24):raise ValueError('Output shape mismatch')
            res=v3.image_metrics(pred,t,[val[i] for i in indices.tolist()],torch,base,threshold)
            for idx,s in zip(indices.tolist(),res):samples[idx]=s
    if any(s is None for s in samples):raise ValueError('Inference did not cover all validation items')
    metrics=v3.score_detection(samples,threshold)
    if metrics['positive_tiles']!=int(epoch_row['val_positive_tiles']) or metrics['negative_tiles']!=int(epoch_row['val_negative_tiles']):
        raise ValueError('Dataset count changed from checkpoint history')
    metric_comparison={}
    deviations=[]
    for key,col in (('ap50','val_ap50'),('f1_50','val_f1_50'),('precision50','val_precision50'),
                    ('recall50','val_recall50')):
        actual=float(metrics[key]);old=float(epoch_row[col]);delta=abs(actual-old)
        metric_comparison[key]={'computed':actual,'history':old,'delta':delta}
        if delta>0.002:deviations.append(f'{key}: {delta:.4f}')
    for key,col in (('tp','val_tp'),('fp','val_fp'),('fn','val_fn'),('gt_top1','val_gt_top1')):
        val_num=int(epoch_row[col]);actual=(sum(s['top1'] for s in samples if s['gt']) if key=='gt_top1' else int(metrics[key]))
        metric_comparison[key]={'computed':actual,'history':val_num,'delta':abs(actual-val_num)}
        if actual!=val_num:deviations.append(f'{key}: {actual} vs {val_num}')

    all_rows=[]
    for it,s in zip(val,samples):
        iou=max((base.box_iou(s['box'],g) for g in s['gt']),default=0.)
        active=s['score']>=threshold;hit=bool(s['gt']) and iou>=.5
        if active and hit:kind='TP'
        elif s['gt'] and active:kind='WRONG_BOX_FP_AND_FN'
        elif s['gt']:kind='FN_LOW_SCORE'
        elif active:kind='FP_ON_NEGATIVE'
        else:kind='TN'
        all_rows.append(dict(name=it['name'],image=it['image'],source_group=it['source_group'],
                             source_image_path=it['source_image_path'],gt=list(s['gt']),pred_box=list(s['box']),
                             score=float(s['score']),iou=float(iou),gt_rank=s['rank'],kind=kind,
                             gt_top1=bool(s['top1'])))
    result={'status':'PASS' if not deviations else 'METRIC_MISMATCH_REVIEW_REQUIRED',
            'model':'FLOAT32, not quantized', 'split_scored':'val', 'test_images_inferred':False,
            'checkpoint':str(ckpt_path),'epoch':best_epoch,'threshold':threshold,
            'dataset':str(dataset),'num_val_tiles':len(val),'metrics':metrics,
            'comparison_to_history':metric_comparison,'metric_deviations':deviations,
            'preview_note':'GREEN is GT, RED is model prediction; red boxes shown even below threshold',
            'cautions':['One prediction per 96x96 tile; not full 160x120 four-tile fusion.',
                        'Provisional group split; not an independently verified final test.',
                        'Roboflow positives spot-checked, not fully human relabeled.']}
    if output is None:output=run/'diagnostics_script33_val'
    output=Path(output).resolve()
    if output.exists():raise ValueError('Refusing to overwrite existing report folder: '+str(output))
    output.mkdir(parents=True)
    (output/'validation_metrics.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    with (output/'validation_predictions.csv').open('w',encoding='utf-8-sig',newline='') as f:
        keys=['tile_name','source_group','source_image_path','type','confidence','best_iou','GT_cell_rank',
              'GT_top1','prediction_xywh','ground_truth_xywh']
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader()
        for r in all_rows:
            w.writerow(dict(tile_name=r['name'],source_group=r['source_group'],
                            source_image_path=r['source_image_path'],type=r['kind'],
                            confidence=f'{r["score"]:.7f}',best_iou=f'{r["iou"]:.7f}',
                            GT_cell_rank=r['gt_rank'] if r['gt_rank'] is not None else '',
                            GT_top1=int(r['gt_top1']),prediction_xywh=json.dumps(r['pred_box']),
                            ground_truth_xywh=json.dumps(r['gt'])))
    groups={k:[r for r in all_rows if r['kind']==k] for k in
            ('TP','WRONG_BOX_FP_AND_FN','FN_LOW_SCORE','FP_ON_NEGATIVE','TN')}
    good=diverse_top(groups['TP'],limit,priority=lambda x:(-x['iou'],-x['score']))
    bad=diverse_top(groups['WRONG_BOX_FP_AND_FN']+groups['FN_LOW_SCORE'],limit,
                    priority=lambda x: (x['kind']!='WRONG_BOX_FP_AND_FN',-x['score']))
    neg=diverse_top(groups['FP_ON_NEGATIVE']+groups['TN'],limit,
                    priority=lambda x:(x['kind']!='FP_ON_NEGATIVE',-x['score']))
    make_gallery(good,Image,ImageDraw,'VAL: MATCHED UAV (GT green / predicted red)',output/'val_true_positive.jpg',limit)
    make_gallery(bad,Image,ImageDraw,'VAL: MISSED OR WRONG BOX (GT green / predicted red)',output/'val_errors.jpg',limit)
    make_gallery(neg,Image,ImageDraw,'VAL: NEGATIVE SOURCE (RED box may be below threshold)',output/'val_negatives.jpg',limit)
    if verbose:
        print('SCRIPT33 - ROBOfLOW FLOAT BASELINE VISUAL CHECK')
        print('Checkpoint: AP50-best epoch',best_epoch, '| dataset:',dataset)
        print('Split evaluated: VAL ONLY | TEST NEVER INFERRED | NO TRAINING')
        print('Validation counts:',len(val),'| positives:',metrics['positive_tiles'],'negatives:',metrics['negative_tiles'])
        print('Recomputed AP50=%.5f F1=%.5f TP=%d FP=%d FN=%d'%
              (metrics['ap50'],metrics['f1_50'],metrics['tp'],metrics['fp'],metrics['fn']))
        print('History comparison:',result['status'], '| deviations:',deviations if deviations else 'none')
        print('Classification counts:',{k:len(v) for k,v in groups.items()})
        print('SAVED:',output)
        print('SEND: validation_metrics.json + val_true_positive.jpg + val_errors.jpg + val_negatives.jpg')
        print('NOT INT8 OR FPGA-READY. TEST not scored.')
    return result,output


def smoke():
    import importlib.util
    if not SCRIPT32.exists():raise ValueError('Script32 not found')
    spec=importlib.util.spec_from_file_location('uav_script32_33_smoke',SCRIPT32)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    base,v3,torch,nn,Image=mod.load_dependencies()
    torch.manual_seed(33);torch.set_num_threads(min(2,max(1,torch.get_num_threads())))
    model=base.make_model(nn).eval()
    with tempfile.TemporaryDirectory(prefix='uav_script33_smoke_') as tmp:
        tmp=Path(tmp);dataset=tmp/'dataset';dataset.mkdir();run=tmp/'run';run.mkdir()
        rows=[]
        for spl in ('train','val','test'):
            for kind in ('positive','negative'):
                name=f'{spl}_{kind}';p=dataset/'images'/spl/(name+'.png');p.parent.mkdir(parents=True,exist_ok=True)
                lab=dataset/'labels'/spl/(name+'.txt');lab.parent.mkdir(parents=True,exist_ok=True)
                Image.new('L',(96,96),210 if kind=='positive' else 40).save(p)
                lab.write_text('0 0.420000 0.550000 0.190000 0.210000\n' if kind=='positive' else '',encoding='utf8')
                prov=mod.POSITIVE_PROVENANCE if kind=='positive' else mod.NEGATIVE_PROVENANCE
                rows.append(dict(split=spl,tile_name=name,
                     source_image_path=f'{spl}/source_{kind}.jpg',
                     source_sha256=hashlib.sha256(f'{spl}-{kind}'.encode()).hexdigest(),
                     source_group=f'group_{spl}',review_decision=prov[0],
                     label_provenance=prov[1],label_count=int(kind=='positive'),tile_type=kind))
        with (dataset/'tile_manifest.csv').open('w',newline='',encoding='utf8') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
        meta=dict(status=mod.STATUS,version=mod.VERSION,source_dataset='UAV Drone Detection v10 YOLOv8',
                  written_tiles=6,negative_source_images_human_confirmed=3,
                  reviewed_has_uav_needs_label_excluded=1,
                  crop_origins=mod.ORIGINS,
                  preprocessing='Pillow grayscale L; BILINEAR resize 160x120; fixed crop 96x96',
                  counts={s:{'positive':1,'negative':1} for s in ('train','val','test')})
        (dataset/'summary.json').write_text(json.dumps(meta),encoding='utf8')
        val_items,_=mod.preflight(dataset,Image,base,verbose=False)
        metrics=v3.evaluate(model,[r for r in val_items if r['split']=='val'],'cpu',torch,Image,base,threshold=.5)
        torch.save(dict(model_state_dict=model.state_dict(),epoch=11,
                        architecture='TinyUAVFloatV1_6_12_18_18_5',data_variant=mod.VERSION),
                   run/'model_best_val_ap50.pth')
        (run/'config.json').write_text(json.dumps({'dataset':str(dataset),'variant':'ROBOFLOW_V10_V2_FLOAT_BASELINE',
                                                    'threshold':.5}),encoding='utf8')
        (run/'result_summary.json').write_text(json.dumps(dict(status='FLOAT_ROBOFLOW_V10_BASELINE_PROVISIONAL_NO_DEPLOYMENT',
                        best_val_ap_epoch=11,test_scored=False)),encoding='utf8')
        h={'epoch':11,'val_positive_tiles':metrics['positive_tiles'],'val_negative_tiles':metrics['negative_tiles'],
           **{'val_'+k:metrics[k] for k in ('ap50','f1_50','precision50','recall50','tp','fp','fn','gt_top1')}}
        with (run/'history.csv').open('w',newline='',encoding='utf8') as f:
            w=csv.DictWriter(f,fieldnames=list(h));w.writeheader();w.writerow(h)
        report,output=inspect(run,dataset,tmp/'smoke_output',limit=3,expected_ap_epoch=11,verbose=False)
        assert report['status']=='PASS' and report['test_images_inferred'] is False
        assert all((output/f).is_file() for f in ('validation_predictions.csv','val_true_positive.jpg',
                          'val_errors.jpg','val_negatives.jpg','validation_metrics.json'))
        try:inspect(run,dataset,output,limit=3,expected_ap_epoch=11,verbose=False)
        except ValueError as e:assert 'overwrite' in str(e)
        else:raise AssertionError('Report folder overwrite not rejected')
        try:inspect(run,dataset,tmp/'bad_epoch',limit=3,expected_ap_epoch=17,verbose=False)
        except ValueError as e:assert 'Expected AP epoch' in str(e)
        else:raise AssertionError('Wrong checkpoint epoch not rejected')
    print('SMOKE-TEST PASS: original model/decoder, safe checkpoint loading, VAL-only inference,')
    print('  recomputed AP/F1/TP/FP/FN, image galleries, source group guard, non-overwrite.')
    print('No real model, dataset, Test image, FPGA or source files modified.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--smoke-test',action='store_true')
    mode.add_argument('--inspect',action='store_true')
    p.add_argument('--run',type=Path,default=DEFAULT_RUN)
    p.add_argument('--dataset',type=Path,default=DEFAULT_DATASET)
    p.add_argument('--output',type=Path)
    p.add_argument('--max-examples',type=int,default=12)
    args=p.parse_args()
    if args.max_examples<1 or args.max_examples>36:p.error('--max-examples must be 1..36')
    if args.smoke_test:smoke()
    else:inspect(args.run,args.dataset,args.output,args.max_examples,expected_ap_epoch=11)

if __name__=='__main__':
    try:main()
    except (ValueError,RuntimeError,OSError,KeyError,AssertionError,TypeError) as e:
        raise SystemExit('ERROR: '+str(e))
