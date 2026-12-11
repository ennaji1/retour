#!/usr/bin/env python3
"""Photos ArUco + poses PnP, sans modifier la calibration."""
import argparse,csv
from datetime import datetime,timezone
import json
from pathlib import Path
import shutil
import time
import uuid
import cv2
import numpy as np
from vision import load_calibration,detector,detect,estimate

ROOT=Path(__file__).resolve().parent
DEFAULT=ROOT.parent/'donnees/calibration.yaml'


def analyse(folder,config):
    k,d,size,_=load_calibration(folder/'calibration.yaml')
    engine=detector();records=[]
    for path in sorted((folder/'photos').iterdir()):
        if path.suffix.lower() not in ('.png','.jpg','.jpeg','.bmp'):continue
        frame=cv2.imread(str(path));row={'image':path.name}
        try:
            if frame is None:raise ValueError('Image illisible')
            if frame.shape[1::-1]!=size:raise ValueError(f'Resolution {frame.shape[1::-1]} differente de la calibration {size}')
            corners=detect(frame,engine)
            if corners is None:raise ValueError('ArUco ID 23 absent ou non unique')
            row.update(estimate(corners,k,d,config['marker_side_m']))
            row['raw_corners_px']=corners.tolist();row['status']='ok'
        except (ValueError,cv2.error) as exc:
            row.update(status='refuse',reason=str(exc))
        records.append(row)
    (folder/'poses.json').write_text(json.dumps(records,indent=2))
    with (folder/'poses_camera.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['image','status','camera_X_marqueur_m','camera_Y_marqueur_m',
            'camera_Z_marqueur_m','rvec_X','rvec_Y','rvec_Z','tvec_X_m','tvec_Y_m','tvec_Z_m','rms_pnp_px','raison'])
        for row in records:
            if row['status']=='ok':writer.writerow([row['image'],row['status'],*row['camera_position_marker_m'],
                *row['rvec_marker_to_optical'],*row['tvec_marker_to_optical_m'],row['reprojection_rms_px'],''])
            else:writer.writerow([row['image'],row['status'],*(['']*10),row['reason']])
    n=sum(r['status']=='ok' for r in records)
    print(f'Photos : {len(records)} ; poses PnP exploitables : {n}.',flush=True)
    if not n:raise RuntimeError('Aucune pose exploitable ; consulter poses.json')
    return records


def window_closed(name):
    try:return cv2.getWindowProperty(name,cv2.WND_PROP_VISIBLE)<1
    except cv2.error:return True

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--camera')
    p.add_argument('--calibration',type=Path,default=DEFAULT)
    p.add_argument('--photos',type=Path,help='Importer un dossier de photos existantes, sans ouvrir la camera')
    p.add_argument('--session',type=Path,help='Reprendre une session existante')
    p.add_argument('--sortie-fichier',type=Path,required=True)
    p.add_argument('--taille',type=float,default=.1)
    p.add_argument('--focus',type=float,default=None,help='Optionnel : desactive autofocus et impose cette valeur ; sans option, conserve le reglage camera')
    a=p.parse_args()
    if a.taille<=0:p.error('Taille du carre noir strictement positive')
    if a.session:
        folder=a.session.resolve();config=json.loads((folder/'configuration.json').read_text())
        analyse(folder,config);a.sortie_fichier.write_text(str(folder));return
    folder=ROOT.parent/'captures'/('pnp_arbitraire_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:6])
    (folder/'photos').mkdir(parents=True)
    if a.calibration.suffix.lower()=='.json':
        calibration=json.loads(a.calibration.read_text())
        converted={'camera_matrix':calibration['K'],'dist_coeff':calibration['distorsion'],'image_width':calibration['resolution'][0],'image_height':calibration['resolution'][1]}
        (folder/'calibration.yaml').write_text(json.dumps(converted,indent=2))
    else:shutil.copy2(a.calibration,folder/'calibration.yaml')
    k,d,size,sha=load_calibration(folder/'calibration.yaml')
    config={'marker_id':23,'dictionary':'DICT_4X4_100','marker_side_m':a.taille,
            'calibration_source':str(a.calibration.resolve()),'calibration_sha256':sha,
            'resolution':list(size),'frame_marker':'X droite, Y haut, Z sort de la face imprimee',
            'frame_optical':'X droite, Y bas, Z avant',
            'pose_imposee':False,'source':'Photos reelles arbitraires ; pose complete estimee par PnP pour chaque photo',
            'comparaison':'reel rectifie avec P=K contre Gazebo pinhole de meme K',
            'portee':'coherence PnP/rendu ; pas une validation independante de K sans poses mesurees'}
    (folder/'configuration.json').write_text(json.dumps(config,indent=2,ensure_ascii=False))
    a.sortie_fichier.write_text(str(folder.resolve()))
    if a.photos:
        for i,path in enumerate(sorted(a.photos.iterdir())):
            if path.suffix.lower() in ('.jpg','.jpeg','.png','.bmp'):
                shutil.copy2(path,folder/'photos'/f'{i:04d}_{path.name}')
    else:
        camera=a.camera
        if camera is not None and camera.isdigit():camera=int(camera)
        if camera is None:
            found=sorted(Path('/dev/v4l/by-id').glob('*C920*video-index0'))
            if not found:raise RuntimeError('C920 absente ; fournir --camera /dev/video2')
            camera=str(found[0])
        cap=None
        try:
            cap=cv2.VideoCapture(camera,cv2.CAP_V4L2)
            if not cap.isOpened():raise RuntimeError('Camera inaccessible : '+str(camera))
            for prop,value in [(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG')),
                (cv2.CAP_PROP_FRAME_WIDTH,size[0]),(cv2.CAP_PROP_FRAME_HEIGHT,size[1]),
                (cv2.CAP_PROP_FPS,15),(cv2.CAP_PROP_BUFFERSIZE,1)]:cap.set(prop,value)
            if a.focus is not None:cap.set(cv2.CAP_PROP_AUTOFOCUS,0);cap.set(cv2.CAP_PROP_FOCUS,a.focus)
            config['camera']=camera
            config['focus_demande']=a.focus;config['focus_lu']=cap.get(cv2.CAP_PROP_FOCUS)
            config['autofocus_lu']=cap.get(cv2.CAP_PROP_AUTOFOCUS)
            (folder/'configuration.json').write_text(json.dumps(config,indent=2,ensure_ascii=False))
            engine=detector();index=0;last=0;window='Photos PnP | ESPACE photo | Q reproduire dans Gazebo'
            cv2.namedWindow(window,cv2.WINDOW_NORMAL);cv2.resizeWindow(window,1152,648)
            print('ESPACE ou C : photo. Q : terminer puis calculer PnP et reproduire les poses dans Gazebo. Aucune mesure de position a saisir.',flush=True)
            while True:
                ok,frame=cap.read()
                if not ok:raise RuntimeError('Lecture camera impossible')
                if frame.shape[1::-1]!=size:raise RuntimeError('La resolution recue ne correspond pas a la calibration')
                corners=detect(frame,engine);display=frame.copy()
                if corners is not None:
                    cv2.polylines(display,[corners.astype(np.int32)],True,(0,255,0),2)
                    for i,pt in enumerate(corners):cv2.putText(display,str(i),tuple(pt.astype(int)),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,0,255),2)
                label=f'{index} photos | ID 23 '+('DETECTE' if corners is not None else 'ABSENT')+' | ESPACE photo | Q comparer'
                cv2.putText(display,label,(15,40),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,0,0),5)
                cv2.putText(display,label,(15,40),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,255,255),1)
                cv2.imshow(window,display);key=cv2.waitKey(1)&255
                if key in (27,ord('q'),ord('Q')) or window_closed(window):break
                if key in (32,ord('c'),ord('C')) and time.monotonic()-last>.5:
                    if corners is None:
                        print('ArUco 23 entier requis : photo non prise.',flush=True);continue
                    path=folder/'photos'/f'photo_{index+1:03d}.png'
                    if not cv2.imwrite(str(path),frame):raise IOError('Sauvegarde impossible')
                    meta={'horodatage_utc':datetime.now(timezone.utc).isoformat(),'focus':cap.get(cv2.CAP_PROP_FOCUS),'autofocus':cap.get(cv2.CAP_PROP_AUTOFOCUS),'exposure':cap.get(cv2.CAP_PROP_EXPOSURE),'resolution':list(frame.shape[1::-1])}
                    (folder/'photos'/(path.stem+'.json')).write_text(json.dumps(meta,indent=2))
                    index+=1;last=time.monotonic();print('Photo : '+str(path),flush=True)
        finally:
            if cap is not None:cap.release()
            cv2.destroyAllWindows()
    if not any(p.suffix.lower() in ('.png','.jpg','.jpeg','.bmp') for p in (folder/'photos').iterdir()):
        raise RuntimeError('Aucune photo enregistree. ESPACE prend une photo ; Q termine.')
    analyse(folder,config)
    print('Session : '+str(folder),flush=True)

if __name__=='__main__':main()
