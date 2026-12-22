"""STEP60 PC-side decoder for the **unaltered** STEP57 OV6SNAP UART records.

Wire: OV6SNAP! + <HHI> + grayscale data + <I sum32> + F=...\r\n + Q=...\r\n.
No FPGA packet format change is assumed or needed to use this decoder.
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import BinaryIO, Callable, Optional
import re
import struct
import time

MAGIC = b'OV6SNAP!'
WIDTH, HEIGHT, N_PIXELS = 160, 120, 160*120
F_PATTERN = re.compile(r'^F=([0-9A-F]{4}) D=([01]) C=([0-4]) T=([0-9A-F]) S=([0-9A-F]{2}) X1=([0-9A-F]{2}) Y1=([0-9A-F]{2}) X2=([0-9A-F]{2}) Y2=([0-9A-F]{2}) E=([01]) L=([01])$')
Q_PATTERN = re.compile(r'^Q=([0-9A-F]{6}):([0-9A-F]{44}):([0-9A-F]{44})$')

class ProtocolError(Exception):
    """Packet malformed or interrupted: scanner should re-synchronize."""

class ReceiverStopped(Exception):
    """Clean shutdown."""

@dataclass(frozen=True)
class Box:
    tile: int
    score_q8: int
    x1: int
    y1: int
    x2: int
    y2: int

    def valid(self, width: int = WIDTH, height: int = HEIGHT) -> bool:
        return 0 <= self.x1 < self.x2 < width and 0 <= self.y1 < self.y2 < height

    def as_dict(self) -> dict:
        return dict(tile=self.tile, score_q8=self.score_q8,
                    box=[self.x1,self.y1,self.x2,self.y2])

@dataclass
class Packet:
    frame: bytes
    checksum: int
    f_line: str
    q_line: Optional[str]
    frame_id: int
    detected: bool
    declared_count: int
    boxes: list[Box]
    candidates: list[Box]
    race: Optional[int]
    warnings: list[str]


def parse_f(f: str) -> dict:
    m = F_PATTERN.fullmatch(f)
    if not m:
        raise ProtocolError('Invalid legacy F= line: '+repr(f[:100]))
    p = [int(s,16) for s in m.groups()]
    fid, detected, count, tile, score, x1,y1,x2,y2, fault_e, fault_l = p
    return dict(frame_id=fid,detected=bool(detected),count=count,tile=tile,
                box=Box(tile,score,x1,y1,x2,y2),fault_e=fault_e,fault_l=fault_l)


def parse_q(q: str) -> dict:
    m = Q_PATTERN.fullmatch(q)
    if not m:
        raise ProtocolError('Invalid debug Q= line: '+repr(q[:120]))
    head, cands, results = m.groups()
    mask, cand_pulses, result_pulses, result_edges, latched, race = (int(h,16) for h in head)
    candidates=[]
    for i in range(4):
        t=cands[i*11:(i+1)*11]
        is_detected=int(t[0],16)
        if is_detected:
            candidates.append(Box(i,*[int(t[k:k+2],16) for k in (1,3,5,7,9)]))
    outputs=[]
    for i in range(min(4,result_pulses)):
        t=results[i*11:(i+1)*11]
        tile=int(t[0],16)
        score,x1,y1,x2,y2=[int(t[k:k+2],16) for k in (1,3,5,7,9)]
        if i < result_pulses and score:
            outputs.append(Box(tile,score,x1,y1,x2,y2))
    return dict(mask=mask,cand_pulses=cand_pulses,result_pulses=result_pulses,
                result_edges=result_edges,latched_count=latched,race=race,
                candidates=candidates,results=outputs)


def decode_frame(frame: bytes, f: str, q: Optional[str]=None) -> Packet:
    if len(frame)!=N_PIXELS:
        raise ProtocolError(f'Expected {N_PIXELS} pixel bytes, got {len(frame)}')
    fm=parse_f(f)
    warnings=[]
    if fm['fault_e'] or fm['fault_l']:
        warnings.append(f'FPGA fault flags E={fm["fault_e"]}, L={fm["fault_l"]}')
    boxes = [fm['box']] if fm['detected'] else []
    candidates=[];race=None
    if q is not None:
        qm=parse_q(q)
        boxes=qm['results']
        candidates=qm['candidates']
        race=qm['race']
        if qm['latched_count'] != fm['count']:
            warnings.append('F.C != Q.latched_count')
        if qm['result_pulses'] != len(boxes):
            warnings.append(f'Q.result_pulses={qm["result_pulses"]}, decoded boxes={len(boxes)}')
        if qm['race']:
            warnings.append('Q.race != 0')
    for box in boxes:
        if not box.valid():
            warnings.append('invalid bbox skipped: '+str(box.as_dict()))
    boxes=[b for b in boxes if b.valid()]
    candidates=[b for b in candidates if b.valid()]
    return Packet(frame=frame,checksum=sum(frame)&0xffffffff,f_line=f,q_line=q,
                  frame_id=fm['frame_id'],detected=fm['detected'],declared_count=fm['count'],
                  boxes=boxes,candidates=candidates,race=race,warnings=warnings)


class ByteStream:
    """Read buffered UART bytes without losing next OV6SNAP! when Q is missing."""
    def __init__(self, stream: BinaryIO, should_stop: Callable[[],bool]=lambda:False):
        self.stream=stream; self.pending=bytearray(); self.should_stop=should_stop

    def read_exact(self,n:int,timeout:float)->bytes:
        buf=bytearray(); end=time.monotonic()+timeout
        if self.pending:
            used=min(len(self.pending),n);buf.extend(self.pending[:used]);del self.pending[:used]
        while len(buf)<n:
            if self.should_stop(): raise ReceiverStopped()
            if time.monotonic()>=end: raise ProtocolError(f'timeout reading {n} bytes ({len(buf)} received)')
            data=self.stream.read(n-len(buf))
            if data: buf.extend(data)
        return bytes(buf)

    def unread(self,data:bytes)->None:
        self.pending=bytearray(data)+self.pending

    def scan_magic(self):
        buf=bytearray()
        while True:
            if self.should_stop(): raise ReceiverStopped()
            try: byte=self.read_exact(1,1.0)
            except ProtocolError: continue
            buf.extend(byte)
            if len(buf)>len(MAGIC): del buf[:-len(MAGIC)]
            if bytes(buf)==MAGIC: return

    def line(self, timeout:float=3.0) -> str:
        end=time.monotonic()+timeout;buf=bytearray()
        while time.monotonic()<end:
            if self.should_stop(): raise ReceiverStopped()
            try: b=self.read_exact(1,min(0.25,max(.01,end-time.monotonic())))
            except ProtocolError: continue
            buf.extend(b)
            if len(buf)>256: raise ProtocolError('line longer than 256 bytes')
            if b==b'\n':
                try:return bytes(buf).decode('ascii').strip()
                except UnicodeDecodeError as e:raise ProtocolError('non-ascii F/Q line') from e
        raise ProtocolError('timeout reading line')

    def packet(self,timeout:float=12.0,optional_q_timeout:float=0.35) -> Packet:
        self.scan_magic()
        header=self.read_exact(8,timeout)
        w,h,n=struct.unpack('<HHI',header)
        if (w,h,n)!=(WIDTH,HEIGHT,N_PIXELS):
            raise ProtocolError(f'wrong header {(w,h,n)}')
        frame=self.read_exact(n,timeout)
        board_sum=struct.unpack('<I',self.read_exact(4,timeout))[0]
        if board_sum != (sum(frame)&0xffffffff):
            raise ProtocolError(f'sum32 mismatch: board={board_sum} host={sum(frame)}')
        f=self.line(timeout=timeout)
        # Next record is Q=, or next OV6SNAP!, or no bytes on one-shot firmware.
        try: prefix=self.read_exact(2,optional_q_timeout)
        except ProtocolError: prefix=b''
        q=None
        if prefix==b'Q=':
            self.unread(prefix)
            q=self.line(timeout=timeout)
        else:
            self.unread(prefix)
        pkt=decode_frame(frame,f,q)
        if pkt.checksum!=board_sum: raise ProtocolError('internal checksum mismatch')
        return pkt
