#!/usr/bin/env python3
"""STEP60 UART Live Monitor / STEP57-compatible snapshot viewer.

Serial: read the actual FPGA OV6SNAP! frame, F= telemetry, optional Q= debug.
Replay: demonstrate UI using user-supplied board bytes (never pretends to be live).
For continuous video the FPGA must transmit repeated COMPLETE snapshot packets.
"""
from __future__ import annotations
import argparse,csv,json,queue,sys,threading,time
from collections import deque
from dataclasses import asdict
from pathlib import Path
import numpy as np
from step60_protocol import WIDTH,HEIGHT,Packet,ByteStream,ReceiverStopped,ProtocolError,decode_frame

HERE=Path(__file__).resolve().parent

def require_cv2():
    try:import cv2;return cv2
    except ImportError as e:raise SystemExit('Missing opencv-python. Run: py -m pip install -r requirements.txt') from e

def read_replay(folder: Path)->Packet:
    frame=(folder/'snapshot_gray160x120.raw').read_bytes()
    doc=json.loads((folder/'step57_board_debug_capture.json').read_text(encoding='utf8'))
    return decode_frame(frame,doc['legacy_F'],doc.get('debug_Q'))

def overlay(pkt:Packet,scale:int=4,candidates:bool=False,mode='SERIAL'):
    cv2=require_cv2()
    raw=np.frombuffer(pkt.frame,dtype=np.uint8).reshape(HEIGHT,WIDTH)
    rgb=cv2.cvtColor(raw,cv2.COLOR_GRAY2BGR)
    if candidates:
        for box in pkt.candidates:
            cv2.rectangle(rgb,(box.x1,box.y1),(box.x2,box.y2),(0,170,255),1)
    for b in pkt.boxes:
        cv2.rectangle(rgb,(b.x1,b.y1),(b.x2,b.y2),(0,255,0),2)
    rgb=cv2.resize(rgb,(WIDTH*scale,HEIGHT*scale),interpolation=cv2.INTER_NEAREST)
    info_h=126;canvas=np.zeros((HEIGHT*scale+info_h,WIDTH*scale,3),dtype=np.uint8)
    canvas[:HEIGHT*scale]=rgb
    warn=' | '.join(pkt.warnings) if pkt.warnings else 'No protocol warnings'
    lines=[f'STEP60 UART MONITOR   [{mode}]  F[0:4]=0x{pkt.frame_id:04X}',
           f'CNN/NMS: {pkt.declared_count}  | Display boxes: {len(pkt.boxes)}  | SUM32 OK',
           '  '.join(f'T{b.tile}: S={b.score_q8}/255 [{b.x1},{b.y1},{b.x2},{b.y2}]' for b in pkt.boxes) or 'No detected boxes',
           warn[:90], 'Keys: [S] save PNG  [C] candidates  [Q/ESC] quit']
    for i,s in enumerate(lines):
        color=(0,180,255) if i==3 and pkt.warnings else (210,225,210)
        cv2.putText(canvas,s,(8,HEIGHT*scale+22+i*22),cv2.FONT_HERSHEY_SIMPLEX,.44,color,1,cv2.LINE_AA)
    return canvas

def save_packet(pkt:Packet,save_dir:Path,idx:int):
    cv2=require_cv2()
    save_dir.mkdir(parents=True,exist_ok=True)
    stem=f'frame_{idx:05d}_F{pkt.frame_id:04X}'
    (save_dir/(stem+'.raw')).write_bytes(pkt.frame)
    cv2.imwrite(str(save_dir/(stem+'.png')),np.frombuffer(pkt.frame,dtype=np.uint8).reshape(HEIGHT,WIDTH))
    cv2.imwrite(str(save_dir/(stem+'_overlay.png')),overlay(pkt,scale=3))
    doc=dict(frame_id=pkt.frame_id,declared_count=pkt.declared_count,checksum=pkt.checksum,
             f=pkt.f_line,q=pkt.q_line,warnings=pkt.warnings,boxes=[b.as_dict() for b in pkt.boxes],
             candidates=[b.as_dict() for b in pkt.candidates])
    (save_dir/(stem+'.json')).write_text(json.dumps(doc,indent=2)+'\n',encoding='utf8')

def serial_worker(args,out:queue.Queue,stop:threading.Event):
    try:import serial
    except ImportError:
        out.put(('err','PySerial missing: py -m pip install -r requirements.txt'));return
    try:
        s=serial.Serial(port=None,baudrate=args.baud,timeout=0.15,write_timeout=1,
                        xonxoff=False,rtscts=False,dsrdtr=False)
        s.port=args.port
        # Avoid deliberately toggling modem reset lines on opening.
        s.dtr=False;s.rts=False
        s.open()
    except Exception as e:
        out.put(('err',f'Could not open {args.port}: {e}'));return
    out.put(('msg',f'UART {args.port} at {args.baud} 8N1; start BEFORE FPGA SRAM program/reset'))
    buf=ByteStream(s,should_stop=stop.is_set)
    try:
        while not stop.is_set():
            try:pkt=buf.packet(timeout=args.packet_timeout)
            except ReceiverStopped:break
            except ProtocolError as e:
                out.put(('err',f'Frame discarded: {e}; re-syncing at OV6SNAP!'))
                continue
            out.put(('frame',pkt))
    finally:s.close()

def preview_worker(args,out:queue.Queue,stop:threading.Event):
    try:pkt=read_replay(Path(args.replay))
    except Exception as e:out.put(('err',f'Could not load replay: {e}'));return
    out.put(('msg','REPLAY of actual STEP57 saved frame; NOT an FPGA live stream'))
    while not stop.is_set():
        out.put(('frame',pkt))
        stop.wait(max(0.1,args.demo_interval))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=['serial','replay'],default='replay')
    p.add_argument('--port',default='COM6');p.add_argument('--baud',type=int,default=115200)
    p.add_argument('--replay',default=str(HERE/'sample_board'))
    p.add_argument('--scale',type=int,choices=[2,3,4,5,6],default=4)
    p.add_argument('--packet-timeout',type=float,default=12)
    p.add_argument('--demo-interval',type=float,default=1.5)
    p.add_argument('--save-dir',type=Path,help='Optional: auto-save every received frame')
    p.add_argument('--headless',action='store_true',help='Console test without a display')
    p.add_argument('--max-frames',type=int,default=0,help='Exit after this many complete packets (0=infinite)')
    p.add_argument('--show-candidates',action='store_true')
    p.add_argument('--idle-timeout',type=float,default=0,help='Exit after N seconds without receiving a frame; 0=wait')
    args=p.parse_args()
    if args.baud<9600 or args.packet_timeout<=0: p.error('baud>=9600 and packet-timeout>0 required')
    if args.mode=='replay' and args.demo_interval<=0:p.error('--demo-interval must be >0')
    if args.mode=='serial' and not args.port:p.error('--port is required')
    if not args.headless:require_cv2()
    out=queue.Queue();stop=threading.Event()
    fn=serial_worker if args.mode=='serial' else preview_worker
    worker=threading.Thread(target=fn,args=(args,out,stop),daemon=True);worker.start()
    cv2=None if args.headless else require_cv2()
    count=0;last_recv=time.monotonic();arrivals=deque(maxlen=30)
    last_pkt=None;candidate_mode=args.show_candidates;log_path=None;log_file=None;log_writer=None
    if args.save_dir:
        args.save_dir.mkdir(parents=True,exist_ok=True)
        log_path=args.save_dir/'detections.csv'
        log_file=open(log_path,'a',newline='',encoding='utf8')
        log_writer=csv.writer(log_file)
        if log_file.tell()==0:log_writer.writerow(['local_time','record_num','uart_F0_hex','declared_count','drawn_count','tile','score_q8','x1','y1','x2','y2','sum32','warnings'])
    print('[STEP60] START mode=',args.mode,' serial port=',args.port if args.mode=='serial' else 'none',flush=True)
    try:
        while True:
            try:kind,value=out.get(timeout=.03)
            except queue.Empty:kind=None;value=None
            if kind=='msg':print('[INFO]',value,flush=True)
            if kind=='err':print('[WARN]',value,file=sys.stderr,flush=True)
            if kind=='frame':
                pkt=value;last_pkt=pkt;count+=1;now=time.monotonic();last_recv=now
                arrivals.append(now)
                fps=(len(arrivals)-1)/(arrivals[-1]-arrivals[0]) if len(arrivals)>1 and arrivals[-1]>arrivals[0] else 0
                print(f'[FRAME] recv={count} uart_field_F0=0x{pkt.frame_id:04X} SUM32={pkt.checksum} F.C={pkt.declared_count} drawn={len(pkt.boxes)} FPS={fps:.2f} race={pkt.race} warnings={pkt.warnings}',flush=True)
                if log_writer:
                    for b in pkt.boxes or [None]:
                        log_writer.writerow([time.strftime('%Y-%m-%d %H:%M:%S'),count,f'{pkt.frame_id:04X}',pkt.declared_count,len(pkt.boxes),
                                             b.tile if b else '',b.score_q8 if b else '',b.x1 if b else '',b.y1 if b else '',b.x2 if b else '',b.y2 if b else '',pkt.checksum,';'.join(pkt.warnings)])
                    log_file.flush()
                if args.save_dir:save_packet(pkt,args.save_dir,count)
                if args.max_frames and count>=args.max_frames:break
            if cv2 is not None:
                if last_pkt:
                    frame=overlay(last_pkt,args.scale,candidate_mode,mode='REPLAY (NOT LIVE)' if args.mode=='replay' else 'FPGA UART (LIVE RECEIVER)')
                    age=time.monotonic()-last_recv
                    label=f'Frames: {count}  | Last update: {age:.1f}s ago' + ('  | NO NEW FRAME (STEP57 one-shot?)' if age>5 and args.mode=='serial' else '')
                    cv2.putText(frame,label,(8,frame.shape[0]-5),cv2.FONT_HERSHEY_SIMPLEX,.39,(100,250,100) if age<5 else (0,200,255),1,cv2.LINE_AA)
                else:
                    frame=np.zeros((HEIGHT*args.scale+126,WIDTH*args.scale,3),dtype=np.uint8)
                    cv2.putText(frame,'Waiting for OV6SNAP! ...',(12,60),cv2.FONT_HERSHEY_SIMPLEX,.62,(200,200,200),1,cv2.LINE_AA)
                    cv2.putText(frame,'Program/reset FPGA AFTER opening monitor',(12,88),cv2.FONT_HERSHEY_SIMPLEX,.42,(150,200,255),1,cv2.LINE_AA)
                try:
                    cv2.imshow('STEP60 UAV CNN UART Monitor',frame)
                    key=cv2.waitKey(30)&0xff
                except cv2.error as e:
                    print('OpenCV window unavailable. Run with --headless:',e,file=sys.stderr);break
                if key in (27,ord('q')):break
                if key==ord('c'):candidate_mode=not candidate_mode
                if key==ord('s') and last_pkt:
                    folder=args.save_dir or Path('step60_manual_saves')
                    save_packet(last_pkt,folder,count)
                    print('[SAVED]',folder)
                try:
                    if cv2.getWindowProperty('STEP60 UAV CNN UART Monitor',cv2.WND_PROP_VISIBLE)<1:break
                except cv2.error:break
            if args.idle_timeout and time.monotonic()-last_recv > args.idle_timeout:print('[TIMEOUT] No new frames');break
    except KeyboardInterrupt:pass
    finally:
        stop.set();worker.join(timeout=2)
        if log_file:log_file.close()
        if cv2 is not None:cv2.destroyAllWindows()
    print(f'[END] packets_received={count} mode={args.mode}')
    return 0 if count else 2

if __name__=='__main__':raise SystemExit(main())
