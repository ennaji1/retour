"""Protocole Mv:w d'origine, retour quadrature signe et temps reel mesure."""
import json,threading,time
from collections import deque
import numpy as np
import serial

PINS={'verifie':[7,6,21,20,2,3,19,18],'photo':[2,3,19,18,4,5,20,21],'depot':[7,6,2,3,4,5,18,19]}

def decode_encoder(line,geometry):
    seq,ms,g,d=map(float,line.removeprefix('ENC:').split(','))
    if not np.isfinite([seq,ms,g,d]).all() or not 20<=ms<=500:return None
    track,radius,cg,cd,_=geometry
    wheels=np.array([g/cg,d/cd])*2*np.pi*radius/(ms*.001)
    return int(seq),ms*.001,wheels,np.array([wheels.mean(),(wheels[1]-wheels[0])/track])

class Link:
    def __init__(self,port,log,track,radius,execute=False,profile='photo',omega_sign=1):
        self.usb=serial.Serial(port,57600,timeout=.01,write_timeout=.2,exclusive=True)
        self.log=open(log,'w');self.expected=(track,radius);self.profile=profile
        self.execute=execute;self.omega_sign=omega_sign;self.geometry=None;self.pins=None;self.identity=False
        self.rx="";self.ready=False;self.failure=None;self.last_encoder=0.;self.last_seq=None;self.samples=deque();self.command=None
        self.lock=threading.Lock();self.stop=threading.Event();self.armed=False
        self.worker=threading.Thread(target=self.run,daemon=True);self.worker.start()
    def send(self,text):
        data=(text+'\n').encode('ascii')
        if self.usb.write(data)!=len(data):raise RuntimeError('Ecriture serie incomplete')
        self.log.write(json.dumps({'t':time.monotonic(),'tx':text})+'\n');self.log.flush()
    def set_command(self,c):
        c=np.asarray(c,float)
        if c.shape!=(2,) or not np.isfinite(c).all() or abs(c[0])>.251 or abs(c[1])>.201:raise ValueError('Consigne invalide')
        with self.lock:self.command=(time.monotonic(),c*np.array([1,self.omega_sign]))
    def take(self):
        with self.lock:rows=list(self.samples);self.samples.clear()
        return rows
    def consume(self,line,now):
        if line=='RETOUR_ROBOT_V1':raise RuntimeError('Ancien firmware : televerser celui de Retour_Station_Sans_Recul_20261212/reel/arduino_brochage_verifie')
        if line=='RETOUR_ROBOT_SANS_RECUL25_V1':self.identity=True
        elif line.startswith('GEOM:'):
            geom=np.array(list(map(float,line[5:].split(','))))
            if geom.shape!=(5,) or not np.isfinite(geom).all() or not np.allclose(geom[:2],self.expected,atol=1e-6) or np.any(geom[2:4]<=0) or geom[4]!=100:raise RuntimeError('Geometrie firmware incompatible')
            self.geometry=geom
        elif line.startswith('PINS:'):
            self.pins=list(map(int,line[5:].split(',')))
            if self.pins!=PINS[self.profile]:raise RuntimeError('Profil de brochage incompatible : '+str(self.pins))
        elif line.startswith('ENC:') and self.geometry is not None:
            sample=decode_encoder(line,self.geometry)
            if sample is not None:
                seq,dt,wheels,velocity=sample
                if self.last_seq==seq:return
                self.last_seq=seq;velocity[1]*=self.omega_sign;self.last_encoder=now
                with self.lock:self.samples.append({'t':now,'seq':seq,'dt':dt,'roues':wheels.tolist(),'v_omega':velocity.tolist()})
        self.ready=self.identity and self.geometry is not None and self.pins is not None
    def run(self):
        try:
            if self.stop.wait(2):return
            self.send('STOP');start=time.monotonic();query=sent=0.
            while not self.stop.is_set():
                now=time.monotonic()
                if not self.ready and now-query>.5:self.send('?');query=now
                if not self.ready and now-start>10:raise RuntimeError('Televerser le firmware de Retour_Station_Sans_Recul_20261212/reel/arduino_brochage_verifie/arduino_brochage_verifie.ino puis fermer le moniteur serie')
                if self.execute and self.ready and now-sent>=.05:
                    with self.lock:value=self.command
                    fresh=value is not None and now-value[0]<.35 and now-self.last_encoder<.35
                    if not fresh or np.max(np.abs(value[1]))<1e-9:
                        if self.armed:self.send('STOP');self.armed=False
                    else:
                        if not self.armed:self.send('ARM');self.armed=True
                        self.send('M%.7f:%.7f'%tuple(value[1]))
                    sent=now
                chunk=self.usb.read(max(1,self.usb.in_waiting)).decode('ascii',errors='replace')
                self.rx+=chunk
                if len(self.rx)>8192:raise RuntimeError('Trame serie trop longue')
                while '\n' in self.rx:
                    line,self.rx=self.rx.split('\n',1);line=line.strip()
                    if line:
                        self.log.write(json.dumps({'t':now,'rx':line})+'\n');self.log.flush();self.consume(line,now)
        except Exception as e:self.failure=str(e)
        finally:
            try:self.send('STOP')
            except Exception:pass
    def close(self):
        self.stop.set();self.worker.join(timeout=3)
        if self.worker.is_alive():self.usb.cancel_read();self.worker.join(timeout=1)
        self.usb.close();self.log.close()
