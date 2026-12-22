import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

SCRIPT=Path(__file__).resolve().parents[1]/'analyze_captures.py'
spec=importlib.util.spec_from_file_location('eval_step62',SCRIPT)
mod=importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

class BaselineEvaluationTest(unittest.TestCase):
    def test_protocol_f_hex(self):
        d=mod.parse_f('F=000A D=1 C=2 T=F S=F0 X1=57 Y1=10 X2=6D Y2=23 E=0 L=0')
        self.assertEqual(d['F'],10)
        self.assertEqual(d['C'],2)
        self.assertEqual(d['S'],240)
        self.assertEqual(d['T'],15)
    def test_run_generates_baseline_without_rtl_mutation(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            for name in ['negative_100','positive_40','sky_negative_10']:
                (root/'reports'/name).mkdir(parents=True)
            samples=[('negative_100',0,[]),
                     ('negative_100',1,[{'tile':1,'score_q8':245,'x1':10,'y1':10,'x2':23,'y2':27}]),
                     ('positive_40',2,[{'tile':0,'score_q8':252,'x1':15,'y1':20,'x2':30,'y2':35}]),
                     ('sky_negative_10',3,[])]
            for group,i,boxes in samples:
                p=root/'reports'/group/f'frame_{i+1:05d}_F{i:04X}.json'
                p.write_text(json.dumps({'frame_id':i,'declared_count':len(boxes),'f':f'F={i:04X} D={int(bool(boxes))} C={len(boxes):X} T=F S=00 E=0 L=0','q':'Q=F40000:','warnings':[],'boxes':boxes}),encoding='utf8')
                p.with_name(p.stem+'_overlay.png').write_bytes(b'PNG-placeholder')
            res=mod.main(['--root',str(root)])
            self.assertEqual(res,0)
            out=root/'reports'/'baseline_eval_v1'
            s=json.loads((out/'baseline_stats.json').read_text())
            self.assertEqual(s['negative_100']['frames'],2)
            self.assertEqual(s['negative_100']['with_detection'],1)
            self.assertEqual(s['negative_100']['box_count'],1)
            self.assertEqual(s['sky_negative_10']['with_detection'],0)
            self.assertEqual(s['positive_40']['with_detection'],1)
            for name in ['REVIEW_FRAMES.html','review_positive.csv','hard_negative_diagnostic.csv','frames_all.csv','baseline_summary.md']:
                self.assertTrue((out/name).is_file(),name)
            self.assertEqual(len(list((root/'reports'/'negative_100').glob('frame_*.json'))),2)

if __name__=='__main__':unittest.main()
