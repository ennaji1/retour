"""Une seule observation en attente ; la video ne depend pas du calcul."""
import threading,time
import cv2,numpy as np
from detection_rapide import DetectorRapide
class Calcul:
    def __init__(self,camera,policy,realK,dist,cal_size,K,SIZE,goal):
        self.camera=camera;self.policy=policy;self.realK=realK;self.dist=dist;self.cal_size=cal_size;self.K=K;self.SIZE=SIZE;self.goal=goal
        self.history=np.zeros((10,2));self.result=None;self.failure=None;self.reset=False;self.model_active=True
        self.lock=threading.Lock();self.stop=threading.Event();self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def context(self,h,reset=False,model_active=True):
        with self.lock:self.history=h.copy();self.reset|=reset;self.model_active=model_active
    def read(self):
        if self.failure:raise RuntimeError(self.failure)
        with self.lock:return self.result
    def run(self):
        detector=DetectorRapide();last_seq=-1;last_stamp=None
        try:
            while not self.stop.is_set():
                item=self.camera.read()
                if item is None or item[0]==last_seq:self.stop.wait(.005);continue
                seq,stamp,frame=item;last_seq=seq;begin=time.monotonic()
                with self.lock:h=self.history.copy();reset=self.reset;self.reset=False;model_active=self.model_active
                if reset:self.policy.reset_estimator()
                native=np.diag([frame.shape[1]/self.cal_size[0],frame.shape[0]/self.cal_size[1],1.])@self.realK
                # Localisation a 640 pixels, refinement des coins a 1280 pixels.
                small=cv2.resize(frame,(640,360),interpolation=cv2.INTER_AREA)
                detected=detector.detect(small)
                if detected is not None:
                    detected=(detected*np.array([frame.shape[1]/640,frame.shape[0]/360])).astype(np.float32)
                    gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
                    cv2.cornerSubPix(gray,detected.reshape(4,1,2),(5,5),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,20,.01))
                elif frame.shape[1]>640:detected=detector.detect(frame)
                detection_s=time.monotonic()-begin
                corners=None if detected is None else cv2.undistortPoints(detected.astype(float).reshape(4,1,2),native,self.dist,P=self.K).reshape(4,2)/self.SIZE
                raw=np.zeros(2);pred=np.zeros(2);guard=False;error=None;t=time.monotonic()
                if corners is not None and model_active:
                    self.policy.dt=.1 if last_stamp is None else np.clip(stamp-last_stamp,.01,.5)
                    pred=self.policy.predict(corners,h,self.goal);raw=self.policy.last_raw_command.copy();guard=bool(self.policy.last_guard)
                if corners is not None:
                    error=float(np.linalg.norm((corners-self.goal)*self.SIZE,axis=1).max())
                last_stamp=stamp
                result=dict(seq=seq,stamp=stamp,done=time.monotonic(),corners=corners,detected=detected,raw=raw,pred=np.asarray(pred),guard=guard,error=error,detection_s=detection_s,inference_s=time.monotonic()-t)
                with self.lock:self.result=result
        except Exception as e:self.failure=str(e)
    def close(self):self.stop.set();self.thread.join(timeout=3)
