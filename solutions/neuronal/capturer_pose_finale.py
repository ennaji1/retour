"""Nouvelle cible : coins observes et rectifies ; aucune commande moteur."""
import json,time,hashlib,argparse
from pathlib import Path
from datetime import datetime,timezone
import cv2,numpy as np
from vision import detect,detector,estimate
ROOT=Path(__file__).resolve().parent

def main():
 p=argparse.ArgumentParser();p.add_argument('--camera',default='/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0');p.add_argument('--images',type=int,default=30);a=p.parse_args()
 if a.images<10:p.error('Au moins dix observations')
 path=ROOT/'config/calibration_originale.json';cfg=json.loads(path.read_text());K=np.array(cfg['K']);d=np.array(cfg['distorsion']);w,h=cfg['resolution'];source=int(a.camera) if a.camera.isdigit() else a.camera
 cap=cv2.VideoCapture(source,cv2.CAP_V4L2);cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'));cap.set(cv2.CAP_PROP_FRAME_WIDTH,w);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,h);cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
 if not cap.isOpened():raise RuntimeError('Logitech inaccessible : fermer les autres fenetres camera.')
 engine=detector();title='Nouvelle pose finale | S enregistrer | Q quitter';cv2.namedWindow(title,cv2.WINDOW_NORMAL);cv2.resizeWindow(title,1100,650);samples=[];collect=False;last=0;message='Aligner le robot dans sa pose finale puis S';cv2.setNumThreads(1)
 try:
  while True:
   ok,image=cap.read()
   if not ok:raise RuntimeError('Image camera absente')
   if image.shape[1::-1]!=(w,h):raise RuntimeError('Resolution differente de la calibration')
   c=detect(image,engine);view=image.copy()
   if c is not None:cv2.polylines(view,[c.astype(np.int32)],True,(0,220,0),2)
   if collect and c is not None and time.monotonic()-last>.08:
    samples.append(c.copy());last=time.monotonic();message=f'Camera immobile : {len(samples)}/{a.images}'
    if len(samples)>=a.images:
     raw=np.array(samples);dispersion=float(raw.std(axis=0).max())
     if dispersion>2:collect=False;samples=[];message='Variation >2 px : immobiliser et recommencer avec S'
     else:
      med=np.median(raw,axis=0);rect=np.array([cv2.undistortPoints(x.reshape(4,1,2),K,d,P=K).reshape(4,2) for x in raw]);target=np.median(rect,axis=0);folder=ROOT/'donnees'/datetime.now(timezone.utc).strftime('cible_%Y%m%dT%H%M%S_%fZ');folder.mkdir(parents=True)
      data={'type':'Pose finale du nouvel apprentissage','timestamp_utc':datetime.now(timezone.utc).isoformat(),'aruco_id':23,'dictionary':'DICT_4X4_100','cote_marqueur_m':.10,'resolution_reelle':[w,h],'nombre_observations':len(samples),'dispersion_max_px':dispersion,'coins_bruts_medians':med.tolist(),'coins_rectifies_1920x1080':target.tolist(),'coins_normalises':(target/[w,h]).tolist(),'coins_rectifies_1280x720':(target*[1280/w,720/h]).tolist(),'K_reel':K.tolist(),'K_1280x720':(np.diag([1280/w,720/h,1])@K).tolist(),'distorsion':d.tolist(),'calibration_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'camera_properties':{'focus':cap.get(cv2.CAP_PROP_FOCUS),'autofocus':cap.get(cv2.CAP_PROP_AUTOFOCUS)},'geometrie_robot':'En attente des nouvelles mesures ; aucune geometrie precedente imposee'}
      try:data['pose_camera_pnp_diagnostic']=estimate(med,K,d,.10)
      except ValueError as e:data['pnp_diagnostic_erreur']=str(e)
      (folder/'pose_finale.json').write_text(json.dumps(data,ensure_ascii=False,indent=2));cv2.imwrite(str(folder/'camera.png'),image);np.savez_compressed(folder/'observations.npz',coins_bruts=raw,coins_rectifies=rect);(ROOT/'config/cible_selectionnee.json').write_text(json.dumps({'capture':str((folder/'pose_finale.json').relative_to(ROOT)),'sha256':hashlib.sha256((folder/'pose_finale.json').read_bytes()).hexdigest()},indent=2));print('CIBLE ENREGISTREE : '+str(folder/'pose_finale.json'),flush=True);return
   cv2.putText(view,message,(20,42),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,200,0),2);cv2.imshow(title,view);key=cv2.waitKey(1)&255
   if key in [ord('q'),27]:return
   if key in [ord('s'),32]:samples=[];collect=True;last=0
 finally:cap.release();cv2.destroyAllWindows()
if __name__=='__main__':main()
