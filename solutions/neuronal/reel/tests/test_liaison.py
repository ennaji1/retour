import unittest,sys,tempfile,time,threading
from collections import deque
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from liaison import Link,decode_encoder,PINS
class FakeUSB:
    def __init__(self,*a,**kw):self.tx=[];self.pending=deque();self.closed=False;self.seq=0;self.stamp=time.monotonic()
    @property
    def in_waiting(self):return len(self.pending[0]) if self.pending else 0
    def write(self,b):
        self.tx.append(b.decode().strip())
        if b==b'?\n':self.pending.extend([b'RETOUR_RO',b'BOT_V1\nGEOM:0.515,0.1,8384,8384,100\nPINS:2,3,19,18,4,5,20,21\n'])
        return len(b)
    def read(self,n):
        if self.pending:return self.pending.popleft()
        if time.monotonic()-self.stamp>.1:
            self.stamp=time.monotonic();self.seq+=1;return f'ENC:{self.seq},100,1,2\n'.encode()
        time.sleep(.003);return b''
    def cancel_read(self):pass
    def close(self):self.closed=True
class Tests(unittest.TestCase):
    def test_encoder_dt_and_signs(self):
        g=[.515,.1,8384,8384,100];_,dt,w,c=decode_encoder('ENC:9,200,8384,-8384',g)
        self.assertAlmostEqual(dt,.2);self.assertAlmostEqual(w[0],np.pi);self.assertAlmostEqual(w[1],-np.pi);self.assertAlmostEqual(c[0],0);self.assertLess(c[1],0)
        self.assertIsNone(decode_encoder('ENC:0,0,1,1',g))
    def test_identity_geometry_duplicate(self):
        x=Link.__new__(Link);x.expected=(.515,.1);x.profile='photo';x.geometry=x.pins=None;x.identity=False;x.samples=deque();x.lock=threading.Lock();x.last_seq=None;x.omega_sign=1
        for s in ['RETOUR_ROBOT_V1','GEOM:0.515,0.1,8384,8384,100','PINS:2,3,19,18,4,5,20,21','ENC:3,100,50,60','ENC:3,100,50,60']:x.consume(s,1.)
        self.assertTrue(x.ready);self.assertEqual(len(x.samples),1);self.assertNotEqual(x.samples[0]['v_omega'],[.15,0])
        with self.assertRaises(RuntimeError):x.consume('GEOM:0.4,0.1,8384,8384,100',2.)
    def test_usb_preview_and_watchdog(self):
        import liaison
        previous=liaison.serial.Serial;liaison.serial.Serial=FakeUSB
        try:
            with tempfile.TemporaryDirectory() as d:
                x=Link('fake',Path(d)/'serie.jsonl',.515,.1,False)
                end=time.monotonic()+4
                while not x.ready and time.monotonic()<end:time.sleep(.02)
                self.assertTrue(x.ready,x.failure);x.set_command([.1,.05]);time.sleep(.2);x.close()
                self.assertFalse(any(t.startswith('M') or t=='ARM' for t in x.usb.tx))
                x=Link('fake',Path(d)/'serie2.jsonl',.515,.1,True)
                end=time.monotonic()+4
                while (not x.ready or x.last_encoder==0) and time.monotonic()<end:time.sleep(.02)
                x.set_command([.1,-.05]);time.sleep(.15);self.assertIn('ARM',x.usb.tx)
                self.assertTrue(any(t.startswith('M0.1000000:-0.0500000') for t in x.usb.tx))
                time.sleep(.45);self.assertFalse(x.armed);self.assertIsNone(x.failure);x.close()
        finally:liaison.serial.Serial=previous
if __name__=='__main__':unittest.main()
