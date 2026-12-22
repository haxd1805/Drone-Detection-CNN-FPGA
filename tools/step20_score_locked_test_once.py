#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""STEP20: One-time locked TEST evaluation of C47 Step4 Epoch1 Float32.

Run from C:\\FPGA\\Projects\\UAV_CNN_RETRAIN_V2.
  py tools\\step20_score_locked_test_once.py --preflight --protocol-dir "...\\roboflow_locked_test_protocol_step19\\20261027_172329_451726"
  py tools\\step20_score_locked_test_once.py --smoke-test --protocol-dir "...\\roboflow_locked_test_protocol_step19\\20261027_172329_451726"
  py tools\\step20_score_locked_test_once.py --score-test --protocol-dir "...\\roboflow_locked_test_protocol_step19\\20261027_172329_451726" --device auto

--preflight and --smoke-test NEVER read TEST labels/images or write project files.
--score-test is IRREVERSIBLE by design: an exclusive claim is saved BEFORE any
TEST labels or pixels are opened, and future --score-test invocations refuse to
re-run, even if the first attempt failed part-way. Requires manual investigation
of an interrupted attempt, not blind reruns.

Only the selected frozen Step4 Epoch1 model is evaluated. Original Script26
per-tile single-argmax AP50/F1 is preserved exactly; NOT full-frame detection mAP.
No VAL/TEST based model tuning; no INT8/RTL/weights/data changes.
"""
from __future__ import annotations
import argparse
import collections
import csv
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys

ROOT_NAME = 'UAV_CNN_RETRAIN_V2'
LOCK_STATUS = 'STEP19_PREPARED_LOCKED_INDEPENDENT_TEST_PROTOCOL_NOT_EVALUATED'
SHA = 'e131320a4673d2469108559638d280c2bdc572d96aec7fbce56624781d974960'
CKPT = Path('training/new_experiments/roboflow_v10_c47_step4_hardneg_bbox_20261026_181523/model_best_val_ap50.pth')
EXACT_TEST = {'tiles':93,'positive':77,'negative':16}
EXACT_DECODER='one 24x24 grid-cell argmax objectness, sigmoid tx ty tw th, no NMS'
RESULT_DIR='roboflow_one_time_test_step20'
CLAIM_FILE='.step20_one_time_test_claim.json'


def stop(message): raise RuntimeError(message)

def sha256(p):
    if not p.is_file():stop('Missing file: '+str(p))
    h=hashlib.sha256()
    with p.open('rb') as fh:
        for chunk in iter(lambda:fh.read(1<<20),b''):h.update(chunk)
    return h.hexdigest()


def import_py(p,n):
    if not p.is_file():stop('Missing required script: '+str(p))
    sp=importlib.util.spec_from_file_location(n,str(p))
    if sp is None or sp.loader is None:stop('Cannot import script '+str(p))
    obj=importlib.util.module_from_spec(sp);sp.loader.exec_module(obj)
    return obj


def json_read(p):
    if not p.is_file():stop('Missing JSON '+str(p))
    return json.loads(p.read_text(encoding='utf-8-sig'))


def csv_read(p):
    if not p.is_file():stop('Missing CSV '+str(p))
    with p.open('r',encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))


def inside(path,parent):
    return path.resolve().is_relative_to(parent.resolve())


def validate_lock(root,protocol_dir):
    if root.name!=ROOT_NAME or not root.is_dir():stop('Run inside exact '+ROOT_NAME+' root')
    parent=root/'reports'/'roboflow_locked_test_protocol_step19'
    if not protocol_dir.is_dir() or not inside(protocol_dir,parent):
        stop('Expected exact Step19 timestamped locked protocol directory')
    lockfile=protocol_dir/'locked_test_protocol_step19.json'
    lock=json_read(lockfile)
    if lock.get('status')!=LOCK_STATUS or lock.get('test_evaluated') is not False:
        stop('Wrong/modified Step19 locked status')
    if not lock.get('locked_at_utc') or not lock.get('step19_script_sha256'):
        stop('Step19 file is not a locked protocol')
    s19_path=root/'tools'/'step19_lock_independent_test_protocol.py'
    if sha256(s19_path)!=lock['step19_script_sha256']:
        stop('STOP Step19 script SHA mismatch since lock creation')
    if sha256(root/CKPT)!=SHA or lock.get('step4_epoch1_sha256')!=SHA:
        stop('STOP Step4 epoch1 checkpoint SHA mismatch')
    ec=lock.get('evaluation_contract',{})
    if (ec.get('single_selected_model')!='Step4 Epoch1 C47 Float32'
        or ec.get('decoder')!=EXACT_DECODER or ec.get('threshold')!=.5
        or ec.get('iou_threshold')!=.5 or ec.get('one_time_locked_test_scoring') is not True
        or ec.get('no_test_based_tuning') is not True):
        stop('STOP evaluation contract unexpectedly changed')
    s19=import_py(s19_path,'step20_locked_step19_verifier')
    src=Path(lock.get('step18_report','')).resolve()
    if not inside(src,root/'reports'/'roboflow_real_gradient_step18'):
        stop('Step19 source report path outside project')
    recomputed=s19.preflight(root,src) # TEST manifest metadata only, NO TEST labels/images
    for key,v in recomputed.items():
        if lock.get(key)!=v:stop('Step19 locked protocol differs from recomputed metadata: '+key)
    if lock['source_split_check']['splits']['test']!=EXACT_TEST:
        stop('STOP unexpected TEST tile count')
    if Path(lock['step4_epoch1_checkpoint']).resolve()!=(root/CKPT).resolve():
        stop('Unexpected source checkpoint path')
    ds=Path(lock['dataset']).resolve()
    if not inside(ds,root/'datasets') or not ds.is_dir():
        stop('Locked dataset points outside datasets')
    manifest=ds/'tile_manifest.csv'
    if sha256(manifest)!=lock.get('manifest_sha256'):
        stop('TEST manifest changed after lock')
    items=[r for r in csv_read(manifest) if r['split']=='test']
    if len(items)!=93 or len({r['tile_name'] for r in items})!=93:
        stop('TEST count/uniqueness mismatch')
    for r in items:
        if r['tile_type'] not in ('positive','negative'):
            stop('Bad TEST label metadata')
        # Safe metadata-only existence checks; do not parse TEST label/pixels.
        if not (ds/'images'/'test'/(r['tile_name']+'.png')).is_file() or not (ds/'labels'/'test'/(r['tile_name']+'.txt')).is_file():
            stop('A TEST tile image/label file is missing')
    print('[PASS] STEP20 locked Step19 provenance, source SHA, TEST manifest metadata verified')
    print('[TEST_METADATA]',json.dumps(EXACT_TEST,sort_keys=True))
    print('[CONTRACT] Frozen Step4 Epoch1 Float32; argmax top1; confidence>=0.5; IoU>=0.5')
    print('[SAFE] TEST image pixels and TEST label contents NOT opened')
    return lock,lockfile,ds,items


def pick_device(torch,s):
    if s=='auto':return 'cuda' if torch.cuda.is_available() else 'cpu'
    if s=='cuda' and not torch.cuda.is_available():stop('CUDA is unavailable')
    return s


def smoke_metrics(root):
    step4=import_py(root/'tools'/'train_roboflow_c47_step4_pilot.py','step20_smoke_step4')
    # This call loads no user data, no saved checkpoints.
    torch,nn,im=step4.required_ml()
    basepath=step4.unique_file(root,'21_train_cnn_baseline_float_v1.py','baseline_from_V6_1')
    rankpath=step4.unique_file(root,'26_train_cnn_objectness_ranking_v3.py','baseline_from_V6_1')
    base=import_py(basepath,'step20_smoke_base21')
    rank=import_py(rankpath,'step20_smoke_rank26')
    import math
    pos=base.encode_targets([(.52,.53,.19,.17)],torch)
    neg=base.encode_targets([],torch)
    logits=torch.full((2,5,24,24),-8.0)
    gy,gx=int(.53*24),int(.52*24)
    logits[0,0,gy,gx]=8.
    logit=lambda x:math.log(x/(1-x))
    logits[0,1,gy,gx]=logit(.52*24-gx)
    logits[0,2,gy,gx]=logit(.53*24-gy)
    logits[0,3,gy,gx]=logit(.19)
    logits[0,4,gy,gx]=logit(.17)
    samples=rank.image_metrics(logits,torch.stack((pos,neg)),[{'boxes':[(.52,.53,.19,.17)]},{'boxes':[]}],torch,base,.5)
    metrics=rank.score_detection(samples,.5)
    if (metrics['tp']!=1 or metrics['fp']!=0 or metrics['fn']!=0 or metrics['gt_top1']!=1
        or abs(metrics['ap50']-1)>1e-8 or abs(metrics['f1_50']-1)>1e-8):
        stop('Original Script21/26 synthetic evaluation contract failed: '+str(metrics))
    print('[PASS] STEP20 synthetic Script21 decoder + Script26 scoring: TP=1 FP=0 AP50=1 F1=1')
    print('[SAFE] Smoke test only; no TEST labels/images or output files touched')


def score_once(root, lock, lockfile, dataset, manifest_rows, device_option, batch_size):
    # Init Step4 model BEFORE claiming one-time TEST; does not open TEST labels/pixels.
    step4=import_py(root/'tools'/'train_roboflow_c47_step4_pilot.py','step20_original_step4')
    ctx=step4.make_context(root,need_data=False)
    torch=ctx['torch'];base=ctx['base'];rank=ctx['rank'];Image=ctx['Image']
    try: raw=torch.load(str(root/CKPT),map_location='cpu',weights_only=True)
    except TypeError as e:stop('PyTorch must support weights_only=True: '+str(e))
    if (raw.get('channels')!=[6,10,14,14] or raw.get('epoch_finetune_step4')!=1
        or raw.get('source_data_variant')!='ROBOFLOW_V10_FOURTILE_V2'):
        stop('Wrong selected Step4 Epoch1 checkpoint metadata')
    ctx['model'].load_state_dict(raw['model_state_dict'],strict=True)
    device=pick_device(torch,device_option)
    if device=='cpu':torch.set_num_threads(max(1,min(torch.get_num_threads(),4)))
    model=ctx['model'].to(device).eval()
    # No real data needed for frozen output-shape validation.
    with torch.inference_mode():
        if tuple(model(torch.zeros(1,1,96,96,device=device)).shape)!=(1,5,24,24):
            stop('Wrong output size')
    print('[PASS] Only selected Step4 Epoch1 model loaded, 5x24x24 checked; no TEST pixels read')
    dest=root/'reports'/RESULT_DIR
    dest.mkdir(parents=True,exist_ok=True)
    claim=dest/CLAIM_FILE
    # Refuse ANY previously attempted or finished scoring; no auto-reset/retry.
    if claim.exists() or any(d.is_dir() for d in dest.iterdir()):
        stop('TEST ALREADY CLAIMED OR SCORED. Never re-run TEST to tune or recover blindly: '+str(dest))
    claim_payload={'status':'ONE_TIME_TEST_SCORING_CLAIMED_BEFORE_LABELS_OR_PIXELS',
                   'claimed_utc':datetime.now(timezone.utc).isoformat(),
                   'step19_locked_protocol_sha256':sha256(lockfile),
                   'selected_step4_checkpoint_sha256':SHA,
                   'manifest_sha256':sha256(dataset/'tile_manifest.csv'),
                   'script_sha256':sha256(Path(__file__).resolve()),
                   'warning':'ONE SHOT: an interrupted attempt must be investigated, not rerun automatically'}
    # Cross-process concurrency guard and durable claim.
    with claim.open('x',encoding='utf-8') as f:
        json.dump(claim_payload,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print('[TEST_CLAIMED] Exclusive one-time claim created; TEST labels/pixels will now be evaluated exactly once',flush=True)
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out=dest/stamp
    out.mkdir(exist_ok=False)
    try:
        items=[]
        for r in manifest_rows:
            name=r['tile_name']
            label=dataset/'labels'/'test'/(name+'.txt')
            boxes=base.boxes_from_label(label)
            if len(boxes)>1:stop('TEST multi-box violates single-box frozen contract: '+name)
            if bool(boxes)!=(r['tile_type']=='positive'):stop('TEST label type mismatch: '+name)
            items.append({'name':name,'split':'test','boxes':boxes,
                         'image':dataset/'images'/'test'/(name+'.png'),
                         'label':label,'source_group':r['source_group']})
        if (sum(bool(x['boxes']) for x in items),sum(not bool(x['boxes']) for x in items))!=(77,16):
            stop('TEST split label content totals do not match frozen manifest')
        # Reuse original Script21 pixel transform L/255 and target encoding.
        ds=base.make_dataset(items,Image,torch)
        dl=torch.utils.data.DataLoader(ds,batch_size=batch_size,shuffle=False,num_workers=0)
        samples=[]
        with torch.inference_mode():
            for inputs,targets,indices in dl:
                pred=model(inputs.to(device))
                selected=[items[k] for k in indices.tolist()]
                samples.extend(rank.image_metrics(pred,targets.to(device),selected,torch,base,.5))
                print('[TEST] scored {}/93 tiles'.format(len(samples)),flush=True)
        if len(samples)!=93 or any(not isinstance(s['score'],float) or not (0<=s['score']<=1) for s in samples):
            stop('Invalid TEST model predictions')
        scored=rank.score_detection(samples,.5)  # EXACT original Script26 metric
        cats=collections.Counter()
        for s in samples:
            if s['gt']:
                cats['POS_LOW_SCORE' if s['score']<.5 else ('POS_LOCALIZED' if s['hit'] else 'POS_WRONG_BOX')]+=1
            else:
                cats['NEG_FP' if s['score']>=.5 else 'NEG_TN']+=1
        if (sum(cats.get(x,0) for x in ('POS_LOW_SCORE','POS_LOCALIZED','POS_WRONG_BOX'))!=77
            or cats['NEG_FP']+cats['NEG_TN']!=16
            or cats['POS_LOCALIZED']!=scored['tp']
            or cats['NEG_FP']+cats['POS_WRONG_BOX']!=scored['fp']):
            # Script26 fixed FP definition also includes low score? It counts fixed_fp
            # only if score>=threshold, so these should match exactly.
            stop('TEST breakdown disagrees with fixed-threshold score metrics')
        if sha256(root/CKPT)!=SHA or sha256(dataset/'tile_manifest.csv')!=lock['manifest_sha256'] or sha256(lockfile)!=claim_payload['step19_locked_protocol_sha256']:
            stop('STOP frozen checkpoint/manifest/protocol hash changed during TEST scoring')
        payload={'status':'STEP20_ONE_TIME_LOCKED_TEST_FLOAT32_EVALUATED',
                 'test_evaluated':True,'rerun_forbidden':True,
                 'test_tiles':93,'positive_tiles':77,'negative_tiles':16,
                 'float32_checkpoint_sha256':SHA,'step19_locked_protocol_sha256':sha256(lockfile),
                 'decoder':EXACT_DECODER,'confidence_threshold':0.5,'iou_threshold':0.5,
                 'split_source_disjoint_per_manifest':True,
                 'metrics_original_script26_single_argmax':scored,
                 'categories_fixed_confidence':{k:cats.get(k,0) for k in ('POS_LOCALIZED','POS_WRONG_BOX','POS_LOW_SCORE','NEG_FP','NEG_TN')},
                 'limitations':['Not full-frame mAP or real-time camera FPS',
                     'Roboflow V10 provisional source-disjoint TEST only',
                     'TEST cannot be used to tune or select another model',
                     'Float32 only; FPGA INT8/RTL bit-exact verification still pending'],
                 'training_performed':False,'int8_or_fpga_deployed':False}
        tmp=out/'test_result_step20.json.tmp'
        tmp.write_text(json.dumps(payload,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
        os.replace(tmp,out/'test_result_step20.json')
        print('[TEST_RESULT]',json.dumps({'ap50':scored['ap50'],'f1':scored['f1_50'],
                'precision':scored['precision50'],'recall':scored['recall50'],
                'gt_top1':scored['gt_top1'],'categories':payload['categories_fixed_confidence']},sort_keys=True),flush=True)
        print('[OUTPUT]',out,flush=True)
        print('[LOCKED] TEST evaluated ONCE; no TEST-driven tuning/reselection; no checkpoint, INT8, RTL/ROM/HEX altered',flush=True)
    except Exception as exc:
        (out/'INCOMPLETE_DO_NOT_RERUN.txt').write_text(
            'One-time TEST scoring attempt failed after exclusive claim. Do not rerun without a methodological audit.\n'
            'Failure type: '+type(exc).__name__+'\n',encoding='utf-8')
        raise


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--preflight',action='store_true')
    mode.add_argument('--smoke-test',action='store_true')
    mode.add_argument('--score-test',action='store_true')
    parser.add_argument('--protocol-dir',type=Path,required=True)
    parser.add_argument('--device',choices=('auto','cpu','cuda'),default='auto')
    parser.add_argument('--batch-size',type=int,default=16)
    args=parser.parse_args()
    if not (1<=args.batch_size<=32):parser.error('--batch-size must be 1..32')
    root=Path(__file__).resolve().parents[1]
    lock,lockfile,ds,rows=validate_lock(root,args.protocol_dir.resolve())
    if args.preflight:return
    smoke_metrics(root)
    if args.smoke_test:return
    score_once(root,lock,lockfile,ds,rows,args.device,args.batch_size)


if __name__=='__main__':
    try: main()
    except (RuntimeError,ValueError,OSError,KeyError,TypeError,AssertionError) as ex:
        print('[STOP]',type(ex).__name__+':',ex,file=sys.stderr);sys.exit(1)
