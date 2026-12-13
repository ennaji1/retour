"""Reseau seul ou chaine hybride ; contexte exclusivement issu des encodeurs."""
import argparse,hashlib,json,sys,time
from datetime import datetime,timezone
from pathlib import Path
import cv2,numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from politique import HybridPolicy
from reseau_seul import ReseauSeul
from geometrie import GOAL_CORNERS,SIZE,Ramp
from projection import CFG,K
from detection_rapide import DetectorRapide as Detector
from camera import Camera
from calcul_asynchrone import Calcul
from liaison import Link
from arret_visuel import FinitionReseau
from symetrie_calibree import SymetrieCalibree

def auto_port(pattern,folder):
    found=sorted(Path(folder).glob(pattern))
    return str(found[0]) if found else None


class Enregistreur:
    def __init__(self):
        import queue,threading
        self.queue=queue.Queue(maxsize=2);self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def submit(self,path,frame):
        import queue
        try:self.queue.put_nowait((path,frame.copy()))
        except queue.Full:pass
    def run(self):
        while True:
            item=self.queue.get()
            if item is None:return
            path,frame=item;cv2.imwrite(str(path),frame,[cv2.IMWRITE_JPEG_QUALITY,80])
    def close(self):
        try:self.queue.put(None,timeout=1)
        except Exception:return
        self.thread.join(timeout=2)

def main():
    cv2.setNumThreads(1)
    p=argparse.ArgumentParser()
    p.add_argument('--camera');p.add_argument('--port');p.add_argument('--execute',action='store_true')
    p.add_argument('--duree',type=float,default=120);p.add_argument('--vitesse',type=float,default=.25)
    p.add_argument('--tolerance-px',type=float,default=20.,help='Ecart maximal par coin dans le repere modele 1280x720')
    p.add_argument('--profil',choices=['verifie','photo','depot'],default='verifie');p.add_argument('--omega-sign',type=int,choices=[-1,1],default=None)
    p.add_argument('--politique',choices=['reseau','hybride'],default='hybride')
    p.add_argument('--sans-recul',action='store_true',default=True,help='Avance et rotations uniquement (actif par defaut)')
    p.add_argument('--autoriser-recul',action='store_false',dest='sans_recul',help='Autoriser explicitement les predictions negatives du reseau')
    p.add_argument('--symetrie',choices=['aucune','positif','negatif'],default='aucune',help='Symetrie calibree experimentale; branche fixe par depart')
    p.add_argument('--vitesse-min',type=float,default=0.,help='Plancher des demandes avance positives, m/s ; 0 pour sorties inchangees')
    p.add_argument('--focus',type=float);a=p.parse_args()
    if not 0<=a.vitesse_min<=a.vitesse:p.error('Vitesse minimale entre 0 et vitesse maximale')
    finition=FinitionReseau(a.tolerance_px,a.vitesse_min)
    if a.omega_sign is None:a.omega_sign=1
    if not np.isfinite(a.tolerance_px) or not 0<a.tolerance_px<=50:p.error('Tolerance dans ]0,50] pixels modele')
    if not 0<a.vitesse<=.25 or a.duree<=0:p.error('Vitesse dans ]0,0.25] m/s et duree positive')
    a.camera=a.camera or auto_port('*C920*video-index0','/dev/v4l/by-id')
    if a.camera is None:raise RuntimeError('Logitech absente ; fournir --camera /dev/video2')
    if a.camera.isdigit():a.camera=int(a.camera)
    a.port=a.port or auto_port('*Arduino*','/dev/serial/by-id') or ('/dev/ttyACM0' if Path('/dev/ttyACM0').exists() else None)
    if a.execute and not a.port:raise RuntimeError('Arduino absent ; fournir --port /dev/ttyACM0')
    selection=json.loads((ROOT/'selection.json').read_text());model=ROOT/selection['modele']
    for name,expected in selection['empreintes'].items():
        if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=expected:raise RuntimeError('Fichier different de la selection Gazebo : '+name)
    print('Version active : '+str(ROOT)+' | '+selection['modele']+' | '+a.politique+' | seuil '+str(a.tolerance_px)+' px',flush=True)
    # Charger les bibliotheques et chauffer le calcul AVANT la camera.
    policy=(ReseauSeul if a.politique=="reseau" else HybridPolicy)(model)
    policy.predict(GOAL_CORNERS,np.zeros((10,2)),GOAL_CORNERS);policy.reset_estimator()
    if a.symetrie!='aucune':
        if a.politique!='reseau':p.error('Symetrie disponible uniquement avec --politique reseau')
        policy=SymetrieCalibree(policy,1 if a.symetrie=='positif' else -1)
    recorder=Enregistreur();ramp=Ramp(1)
    calibration=yaml.safe_load((ROOT/'config/calibration.yaml').read_text());realK=np.array(calibration['camera_matrix']);dist=np.array(calibration['dist_coeff']);cal_size=np.array([calibration['image_width'],calibration['image_height']])
    folder=ROOT/'donnees/reel'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');(folder/'images').mkdir(parents=True)
    camera=link=calc=log=None;running=False;state='APERCU';history=np.zeros((10,2));hist_time=np.zeros(10);feedback=np.zeros(2)
    start=time.monotonic();last_step=start;last_draw=last_shot=0.;draw_seq=-1;stable_seq=-1;stable=0;last_cmd=np.zeros(2);result=None;frame=None
    title='Retour station | '+('RESEAU SEUL' if a.politique=='reseau' else 'HYBRIDE')+(' | SANS RECUL' if a.sans_recul else '')+' | R demarrer | Espace pause | Q quitter'
    try:
        camera=Camera(a.camera,focus=a.focus)
        if a.port:link=Link(a.port,folder/'serie.jsonl',(.52 if a.profil=='verifie' else CFG['entraxe_m']),CFG['rayon_roue_m'],a.execute,a.profil,a.omega_sign)
        calc=Calcul(camera,policy,realK,dist,cal_size,K,SIZE,GOAL_CORNERS)
        (folder/'configuration.json').write_text(json.dumps({'arguments':vars(a),'modele':selection,'politique_active':a.politique,'correction_geometrique_active':a.politique=='hybride','finition':'reseau_sans_pnp','vitesse_min_m_s':a.vitesse_min,'periode_controle_s':.1,'historique':'10 mesures encodeurs a 100 ms','pipeline':'video et calcul separes; derniere observation uniquement','firmware':'reel/arduino_brochage_verifie/arduino_brochage_verifie.ino'},indent=2))
        log=(folder/'trace.jsonl').open('w');cv2.namedWindow(title,cv2.WINDOW_NORMAL|cv2.WINDOW_GUI_NORMAL);cv2.resizeWindow(title,960,600)
        print('Mesures : '+str(folder),flush=True)
        while time.monotonic()-start<a.duree:
            now=time.monotonic()
            if link:
                if link.failure:raise RuntimeError(link.failure)
                for row in link.take():
                    feedback=np.asarray(row['v_omega']);history=np.vstack([history[1:],feedback]);hist_time=np.r_[hist_time[1:],row['t']]
            calc.context(history,model_active=finition.phase=='APPROCHE');result=calc.read();item=camera.read()
            if item is not None:seq,stamp,frame=item
            valid=result is not None and result['corners'] is not None and now-result['stamp']<.35
            enc_valid=link is not None and link.ready and now-link.last_encoder<.35
            if now-last_step>=.095:
                dt=now-last_step;last_step=now;wanted=np.zeros(2)
                if running:
                    if not valid or (a.execute and not enc_valid):
                        running=False;state='PAUSE : '+('ENCODEURS' if valid else 'IMAGE / MARQUEUR');ramp=Ramp(1)
                    else:
                        wanted=result['pred']*np.array([a.vitesse/float(policy.d.get('v_max',.15)),1.]);wanted[0]=np.clip(wanted[0],0. if a.sans_recul else -a.vitesse,a.vitesse)
                        wanted,phase=finition.step(result,wanted);state=phase
                        if phase in ('CIBLE','LIMITE AVANCE PNP'):
                            running=False;ramp=Ramp(1)
                last_cmd=ramp.step(wanted[None],dt)[0] if running else np.zeros(2)
                if link:link.set_command(last_cmd)
                raw=np.zeros(2) if result is None else result['raw']
                record={'t':now-start,'mode':state,'execute':a.execute,'politique':a.politique,'sans_recul':a.sans_recul,'coins':None if result is None or result['corners'] is None else result['corners'].tolist(),'erreur_max_px':None if result is None else result['error'],'reseau_brut':raw.tolist(),'sortie_politique':None if result is None else result['pred'].tolist(),'hybride':None if result is None else result['pred'].tolist(),'envoye':last_cmd.tolist(),'encodeurs':feedback.tolist(),'historique_encodeurs':history.tolist(),'horodatages_encodeurs':hist_time.tolist(),'image_age_s':None if result is None else now-result['stamp'],'video_age_s':None if item is None else now-stamp,'video_seq':None if item is None else seq,'encodeurs_age_s':None if link is None else max(0.,now-link.last_encoder),'detection_s':None if result is None else result['detection_s'],'inference_s':None if result is None else result['inference_s'],'finition':finition.phase,'correction_image':False if result is None else result['guard']}
                log.write(json.dumps(record)+'\n')
            if frame is not None and now-last_draw>=1/30:
                last_draw=now;shown=cv2.resize(frame,(960,540));scale=np.array([960/frame.shape[1],540/frame.shape[0]])
                native=np.diag([frame.shape[1]/cal_size[0],frame.shape[0]/cal_size[1],1.])@realK
                rays=np.c_[GOAL_CORNERS*SIZE,np.ones(4)]@np.linalg.inv(K).T
                target=cv2.projectPoints(rays,np.zeros(3),np.zeros(3),native,dist)[0].reshape(4,2)*scale
                cv2.polylines(shown,[target.astype(np.int32)],True,(255,0,255),1)
                if valid:cv2.polylines(shown,[(result['detected']*scale).astype(np.int32)],True,(0,255,0),1)
                raw=np.zeros(2) if result is None else result['raw'];age=0 if result is None else now-result['stamp']
                labels=[state+(' | EXECUTION' if a.execute else ' | APERCU'),f'Reseau : v={raw[0]:+.3f} omega={raw[1]:+.3f}',f'Corrige : v={(0 if result is None else result["pred"][0]):+.3f} omega={(0 if result is None else result["pred"][1]):+.3f}',f'Envoye : v={last_cmd[0]:+.3f} omega={last_cmd[1]:+.3f} | Encodeurs : {feedback[0]:+.3f} {feedback[1]:+.3f}',f'Age observation : {age*1000:.0f} ms | Tolerance : {a.tolerance_px:g} px']
                cv2.rectangle(shown,(0,0),(960,134),(25,35,25),-1)
                for i,label in enumerate(labels):cv2.putText(shown,label,(10,22+i*26),cv2.FONT_HERSHEY_SIMPLEX,.5,(220,255,220),1)
                cv2.imshow(title,shown)
                if seq!=draw_seq:draw_seq=seq
            # Les images enregistrees sont encodees hors de la boucle video.
            if result is not None and now-last_shot>=.5:
                last_shot=now
                if frame is not None:
                    recorder.submit(folder/'images'/f'{now-start:09.3f}.jpg',frame)
            key=cv2.waitKey(1)&255
            if key in (27,ord('q'),ord('Q')):break
            if key in (ord('r'),ord('R')) and valid and (not a.execute or enc_valid):
                finition.reset();running=True;state='ACTIF';stable=0;stable_seq=-1;ramp=Ramp(1);calc.context(history,reset=True)
            if key==32:
                running=False;state='PAUSE';ramp=Ramp(1)
                if link:link.set_command([0,0])
            time.sleep(.002)
    finally:
        if link:link.close()
        if calc:calc.close()
        if camera:camera.close()
        if log:log.close()
        recorder.close()
        cv2.destroyAllWindows()
if __name__=='__main__':main()
