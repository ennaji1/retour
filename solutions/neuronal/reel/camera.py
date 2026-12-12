import threading,time
import cv2
class Camera:
    def __init__(self,port,width=1920,height=1080,focus=None):
        self.cap=cv2.VideoCapture(port,cv2.CAP_V4L2)
        if not self.cap.isOpened():raise RuntimeError('Camera inaccessible : '+str(port))
        for k,v in [(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG')),(cv2.CAP_PROP_FRAME_WIDTH,width),(cv2.CAP_PROP_FRAME_HEIGHT,height),(cv2.CAP_PROP_FPS,15),(cv2.CAP_PROP_BUFFERSIZE,1)]:self.cap.set(k,v)
        if focus is not None:self.cap.set(cv2.CAP_PROP_AUTOFOCUS,0);self.cap.set(cv2.CAP_PROP_FOCUS,focus)
        self.native_size=(width,height);self.frame=None;self.failure=None;self.lock=threading.Lock();self.stop=threading.Event()
        self.worker=threading.Thread(target=self.run,daemon=True);self.worker.start()
    def run(self):
        try:
            seq=0
            while not self.stop.is_set():
                ok,frame=self.cap.read()
                if not ok:raise RuntimeError('Lecture camera interrompue')
                if frame.shape[1::-1]!=self.native_size:raise RuntimeError('La camera ne fournit pas la resolution calibree 1920x1080')
                # Reduction numerique apres acquisition : meme champ et meme calibration.
                frame=cv2.resize(frame,(1280,720),interpolation=cv2.INTER_AREA)
                seq+=1
                with self.lock:self.frame=(seq,time.monotonic(),frame)
        except Exception as e:self.failure=str(e)
        finally:self.cap.release()
    def read(self):
        if self.failure:raise RuntimeError(self.failure)
        with self.lock:return None if self.frame is None else (self.frame[0],self.frame[1],self.frame[2].copy())
    def close(self):self.stop.set();self.worker.join(timeout=2)
