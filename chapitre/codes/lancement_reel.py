"""Meme HybridPolicy que Gazebo; contexte exclusivement issu des encodeurs."""
import argparse,hashlib,json,sys,time
from datetime import datetime,timezone
from pathlib import Path
import cv2,numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from politique import HybridPolicy
from geometrie import GOAL_CORNERS,SIZE,Ramp
from projection import CFG,K
from detection import Detector
from camera import Camera
from liaison import Link

def auto_port(pattern,folder):
    found=sorted(Path(folder).glob(pattern))
    return str(found[0]) if found else None

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--camera');p.add_argument('--port');p.add_argument('--execute',action='store_true')
    p.add_argument('--duree',type=float,default=120);p.add_argument('--vitesse',type=float,default=.15)
    p.add_argument('--profil',choices=['photo','depot'],default='photo');p.add_argument('--omega-sign',type=int,choices=[-1,1],default=1)
    p.add_argument('--focus',type=float);a=p.parse_args()
    if not 0<a.vitesse<=.15 or a.duree<=0:p.error('Vitesse dans ]0,0.15] m/s et duree positive')
    a.camera=a.camera or auto_port('*C920*video-index0','/dev/v4l/by-id')
    if a.camera is None:raise RuntimeError('Logitech absente ; fournir --camera /dev/video2')
    if a.camera.isdigit():a.camera=int(a.camera)
    a.port=a.port or auto_port('*Arduino*','/dev/serial/by-id') or ('/dev/ttyACM0' if Path('/dev/ttyACM0').exists() else None)
    if a.execute and not a.port:raise RuntimeError('Arduino absent ; fournir --port /dev/ttyACM0')
    selection=json.loads((ROOT/'selection.json').read_text());model=ROOT/selection['modele']
    for name,expected in selection['empreintes'].items():
        if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=expected:raise RuntimeError('Fichier different de la selection Gazebo : '+name)
    policy=HybridPolicy(model);detector=Detector();ramp=Ramp(1)
    calibration=yaml.safe_load((ROOT/'config/calibration.yaml').read_text());realK=np.array(calibration['camera_matrix']);dist=np.array(calibration['dist_coeff']);cal_size=np.array([calibration['image_width'],calibration['image_height']])
    folder=ROOT/'donnees/reel'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');(folder/'images').mkdir(parents=True)
    camera=link=None;log=None;running=False;state='APERCU';history=np.zeros((10,2));hist_time=np.zeros(10);feedback=np.zeros(2)
    last_step=last_frame=last_shot=0.;last_seq=-1;stable_seq=-1;stable=0;start=time.monotonic();last_cmd=np.zeros(2);raw=np.zeros(2);error=None;last_c=None;frame=None
    title='Retour station | R demarrer | Espace pause | Q quitter'
    try:
        camera=Camera(a.camera,focus=a.focus)
        if a.port:link=Link(a.port,folder/'serie.jsonl',CFG['entraxe_m'],CFG['rayon_roue_m'],a.execute,a.profil,a.omega_sign)
        (folder/'configuration.json').write_text(json.dumps({'arguments':vars(a),'modele':selection,'periode_controle_s':.1,'historique':'10 mesures encodeurs a 100 ms; jamais les consignes','firmware':'reel/arduino_retour/arduino_retour.ino','preuve_gazebo':selection['validation'],'source':'essai reel ou apercu, voir execute','started_utc':datetime.now(timezone.utc).isoformat()},indent=2))
        log=(folder/'trace.jsonl').open('w');cv2.namedWindow(title,cv2.WINDOW_NORMAL);cv2.resizeWindow(title,1100,660)
        print('Mesures : '+str(folder),flush=True)
        while time.monotonic()-start<a.duree:
            now=time.monotonic()
            if link:
                if link.failure:raise RuntimeError(link.failure)
                for row in link.take():
                    feedback=np.asarray(row['v_omega']);history=np.vstack([history[1:],feedback]);hist_time=np.r_[hist_time[1:],row['t']]
            item=camera.read()
            if item is not None:
                seq,stamp,current=item
                if seq!=last_seq:
                    last_seq=seq;last_frame=stamp;frame=current
                    size=np.array(frame.shape[1::-1]);scale=size/cal_size
                    if abs(scale[0]-scale[1])>1e-4:raise RuntimeError('Rapport image different de la calibration 16:9')
                    native=np.diag([scale[0],scale[1],1.])@realK
                    detected=detector.detect(frame)
                    last_c=None if detected is None else cv2.undistortPoints(np.asarray(detected,float).reshape(4,1,2),native,dist,P=K).reshape(4,2)/SIZE
                    error=None if last_c is None else float(np.linalg.norm((last_c-GOAL_CORNERS)*SIZE,axis=1).max())
                    display=frame.copy()
                    rays=np.c_[GOAL_CORNERS*SIZE,np.ones(4)]@np.linalg.inv(K).T
                    target=cv2.projectPoints(rays,np.zeros(3),np.zeros(3),native,dist)[0].reshape(4,2)
                    cv2.polylines(display,[target.astype(np.int32)],True,(255,0,255),2)
                    if detected is not None:cv2.polylines(display,[detected.astype(np.int32)],True,(0,255,0),2)
            if now-last_step>=.095 and frame is not None:
                dt=.1 if last_step==0 else min(now-last_step,.3);last_step=now
                fresh_image=now-last_frame<.35 and last_c is not None
                fresh_encoder=link is not None and link.ready and now-link.last_encoder<.35
                raw=np.zeros(2);wanted=np.zeros(2)
                if fresh_image and (not a.execute or fresh_encoder):
                    policy.dt=dt;pred=policy.predict(last_c,history,GOAL_CORNERS);raw=np.asarray(policy.last_raw_command).copy()
                    wanted=np.asarray(pred)*np.array([a.vitesse/.15,1.]);wanted[0]=np.clip(wanted[0],-a.vitesse,a.vitesse)
                    if running:
                        if last_seq!=stable_seq:
                            stable=stable+1 if error<3 else 0;stable_seq=last_seq
                        if stable>=5 and abs(feedback[0])<.012 and abs(feedback[1])<.04:running=False;state='CIBLE';wanted[:]=0
                    if not running:wanted[:]=0
                else:
                    if running:running=False;state='PAUSE'
                    ramp=Ramp(1)
                last_cmd=ramp.step(wanted[None],min(dt,.2))[0] if running else np.zeros(2)
                if link:link.set_command(last_cmd)
                record={'t':now-start,'mode':state,'execute':a.execute,'coins':None if last_c is None else last_c.tolist(),'erreur_max_px':error,'reseau_brut':raw.tolist(),'envoye':last_cmd.tolist(),'encodeurs':feedback.tolist(),'historique_encodeurs':history.tolist(),'horodatages_encodeurs':hist_time.tolist(),'image_age_s':now-last_frame,'encodeurs_age_s':None if link is None else now-link.last_encoder,'correction_image':bool(policy.last_guard)}
                log.write(json.dumps(record)+'\n');log.flush()
                if now-last_shot>=.5 and frame is not None:cv2.imwrite(str(folder/'images'/f'{now-start:09.3f}.jpg'),frame);last_shot=now
            if frame is not None:
                shown=display.copy();cv2.rectangle(shown,(0,0),(shown.shape[1],120),(25,35,25),-1)
                labels=[state+(' | EXECUTION' if a.execute else ' | APERCU'),f'Reseau : v={raw[0]:+.3f} m/s  omega={raw[1]:+.3f} rad/s',f'Envoye : v={last_cmd[0]:+.3f}  omega={last_cmd[1]:+.3f} | Encodeurs : v={feedback[0]:+.3f}  omega={feedback[1]:+.3f}']
                for i,label in enumerate(labels):cv2.putText(shown,label,(14,30+i*33),cv2.FONT_HERSHEY_SIMPLEX,.62,(220,255,220),1)
                cv2.imshow(title,shown)
            key=cv2.waitKey(1)&255
            if key in (27,ord('q'),ord('Q')):break
            if key in (ord('r'),ord('R')):
                if last_c is not None and now-last_frame<.35 and (not a.execute or (link and link.ready and now-link.last_encoder<.35)):
                    running=True;state='ACTIF';stable=0;stable_seq=-1;ramp=Ramp(1);policy.reset_estimator()
            if key==32:
                running=False;state='PAUSE';ramp=Ramp(1)
                if link:link.set_command([0,0])
    finally:
        if link:link.close()
        if camera:camera.close()
        if log:log.close()
        cv2.destroyAllWindows()
if __name__=='__main__':main()
