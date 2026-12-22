"""Offline tests. No Gowin or live COM port required."""
from __future__ import annotations
import io, json, pathlib, struct, sys, unittest, hashlib
ROOT=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from step60_protocol import (MAGIC, N_PIXELS, ByteStream, ProtocolError, parse_q,
                             decode_frame, parse_f)
from step60_live_monitor import read_replay, overlay

class Step60PacketTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder=ROOT/'sample_board'
        cls.meta=json.loads((cls.folder/'step57_board_debug_capture.json').read_text())
        cls.frame=(cls.folder/'snapshot_gray160x120.raw').read_bytes()
        assert hashlib.sha256(cls.frame).hexdigest()==cls.meta['capture_sha256']

    def packet_bytes(self, include_q=True, frame=None, checksum=None, f=None):
        frame=self.frame if frame is None else frame
        checksum=sum(frame)&0xffffffff if checksum is None else checksum
        f=self.meta['legacy_F'] if f is None else f
        data=(MAGIC+struct.pack('<HHI',160,120,N_PIXELS)+frame+
              struct.pack('<I',checksum)+(f+'\r\n').encode('ascii'))
        if include_q: data+=(self.meta['debug_Q']+'\r\n').encode('ascii')
        return data

    def test_real_f_q_metadata(self):
        pkt=read_replay(self.folder)
        self.assertEqual(pkt.checksum,3234492)
        self.assertEqual(pkt.declared_count,1)
        self.assertEqual(len(pkt.boxes),1)
        self.assertEqual(pkt.boxes[0].as_dict(),{'tile':0,'score_q8':248,'box':[66,31,82,47]})
        self.assertEqual(len(pkt.candidates),4)
        self.assertEqual(pkt.race,0)
        self.assertFalse(pkt.warnings)

    def test_stream_consecutive_packets(self):
        payload=self.packet_bytes()+self.packet_bytes()
        rx=ByteStream(io.BytesIO(payload))
        a=rx.packet(timeout=0.3)
        b=rx.packet(timeout=0.3)
        self.assertEqual(a.frame,b.frame)
        self.assertEqual(a.boxes,b.boxes)

    def test_noise_before_magic_and_non_q_packet(self):
        payload=b'garbage\x00OV6S'+self.packet_bytes(include_q=False)+self.packet_bytes()
        rx=ByteStream(io.BytesIO(payload))
        first=rx.packet(timeout=0.3, optional_q_timeout=0.01)
        second=rx.packet(timeout=0.3)
        self.assertIsNone(first.q_line)
        self.assertEqual(len(first.boxes),1)
        self.assertIsNotNone(second.q_line)

    def test_corrupted_checksum_is_rejected_and_next_frame_works(self):
        payload=self.packet_bytes(checksum=0)+self.packet_bytes()
        rx=ByteStream(io.BytesIO(payload))
        with self.assertRaisesRegex(ProtocolError,'sum32 mismatch'):rx.packet(timeout=0.3)
        pkt=rx.packet(timeout=0.3)
        self.assertEqual(len(pkt.boxes),1)

    def test_invalid_q_rejected(self):
        with self.assertRaises(ProtocolError):parse_q('Q=000000')
        with self.assertRaises(ProtocolError):parse_f('F=unexpected')

    def test_zero_detections(self):
        empty='F=0000 D=0 C=0 T=0 S=00 X1=00 Y1=00 X2=00 Y2=00 E=0 L=0'
        pkt=decode_frame(bytes(N_PIXELS),empty)
        self.assertEqual(pkt.boxes,[])

    def test_actual_overlay_has_correct_dimensions(self):
        import cv2
        pkt=read_replay(self.folder)
        result=overlay(pkt,scale=3)
        self.assertEqual(result.shape,(120*3+126,160*3,3))
        self.assertEqual(result.dtype.name,'uint8')

if __name__=='__main__': unittest.main()
