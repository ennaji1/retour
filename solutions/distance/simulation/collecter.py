"""Coins detectes dans Gazebo ; etiquette metrique issue du vrai etat simulateur."""
import argparse,json,sys,time,hashlib
from pathlib import Path
import numpy as np
import cv2,rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo
from gazebo_msgs.srv import SetEntityState
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'));sys.path.insert(0,str(ROOT/'simulation'))
from geometrie import CFG,GOAL,SIZE,project,wrap
from professeur_distance import initial_plan
from evaluer import Sim

def place(sim,s):
 # Collecte d'images stationnaires : pas de reset complet ni d'attente d'un
 # tour d'horloge encodeurs. Attendre une nouvelle image APRES le placement.
 sim.command([0,0]);before=sim.image_stamp
 if not sim.client.wait_for_service(timeout_sec=10):raise RuntimeError('Service placement absent')
 req=SetEntityState.Request();req.state.name='plateforme';req.state.reference_frame='world';req.state.pose.position.x=float(s[0]);req.state.pose.position.y=float(s[1]);req.state.pose.position.z=0.;req.state.pose.orientation.z=float(np.sin(s[2]/2));req.state.pose.orientation.w=float(np.cos(s[2]/2));future=sim.client.call_async(req);rclpy.spin_until_future_complete(sim,future,timeout_sec=5)
 if not future.done() or not future.result().success:raise RuntimeError('Placement refuse')
 start=time.monotonic()
 while time.monotonic()-start<15:
  rclpy.spin_once(sim,timeout_sec=.02)
  if sim.state is not None and np.linalg.norm(sim.state[:2]-s[:2])<.01 and sim.image_stamp>before+.15:return
 raise RuntimeError('Aucune image fraiche apres placement')

def main():
 p=argparse.ArgumentParser();p.add_argument('--samples',type=int,default=160);p.add_argument('--seed',type=int,default=909);p.add_argument('--sortie',default='gazebo');a=p.parse_args()
 rng=np.random.default_rng(a.seed);rclpy.init(signal_handler_options=SignalHandlerOptions.NO);sim=Sim();info=[];sub=sim.create_subscription(CameraInfo,'/simulation/camera_info',lambda m:info.append(np.array(m.k).reshape(3,3)),10)
 out=ROOT/'donnees'/a.sortie;out.mkdir(parents=True,exist_ok=True);records=[];X=[];Y=[];poses=[];sides=[];started=time.monotonic()
 if (out/'apprentissage.npz').exists():
  old=np.load(out/'apprentissage.npz');X=list(old['X']);Y=list(old['Y']);poses=list(old['poses']);sides=list(old['sides']);records=json.loads((out/'observations.json').read_text())
 start_index=len(records)
 try:
  sim.spin(3)
  if not info:raise RuntimeError('Aucune camera_info recue')
  expected=np.array(CFG['K_sim']);metadata=info[-1].copy();metadata[1,1]=expected[1,1]
  if not np.allclose(metadata,expected,atol=.05):raise RuntimeError('K Gazebo differente de K_sim : '+str(info[-1]))
  print('K cible apres rectification',expected,'K camera_info publiee',info[-1],flush=True)
  (out/'configuration.json').write_text(json.dumps(dict(source='coins ArUco23 detectes sur images rendues Gazebo ; labels issus des poses monde, pas PnP',arguments=vars(a),K_camera_info=info[-1].tolist(),note_camera_info='Gazebo rend fy=fx. Les coins natifs K_camera_info sont remappes vers K_sim, avec undistortPoints sans distorsion, P=K_sim.',K_reel=CFG['K_reel'],K_sim=CFG['K_sim'],scene_sha256=hashlib.sha256((ROOT/'simulation/plateforme.world').read_bytes()).hexdigest(),entree='8 coins / largeur,hauteur',sorties=['distance premiere droite (m)','correction cap initial (rad)'],alignement_final_min_m=.45),indent=2))
  for i in range(a.samples):
   side=-1 if i%2==0 else 1
   for attempt in range(600):
    radius=rng.uniform(.65,2.4);angle=side*rng.uniform(0,np.pi/3);s=GOAL.copy();s[:2]+=[radius*np.cos(angle),radius*np.sin(angle)]
    heading=np.arctan2(-s[1],-s[0])-CFG['montage_camera_rpy_rad'][2]
    s[2]=wrap(heading+rng.uniform(-.12,.12));uv=project(s)[0]
    if not np.isfinite(uv).all() or (uv<12).any() or (uv>SIZE-12).any():continue
    try:initial_plan(s,.10);break
    except RuntimeError:pass
   else:raise RuntimeError('Impossible de placer un depart admissible')
   if i<start_index:continue
   place(sim,s);corners=None
   for retry in range(4):
    sim.spin(.15);corners=sim.corners()
    if corners is not None:break
   if corners is None:
    records.append(dict(index=i,side=side,detecte=False,pose_demandee=s.tolist()));print(i,'NON_DETECTE',flush=True);continue
   native=corners.copy()
   corners=cv2.undistortPoints(native.reshape(4,1,2),info[-1],None,P=expected).reshape(4,2)
   actual=sim.state.copy();plan=initial_plan(actual,.10)
   distance=float(np.linalg.norm(np.array(plan['point_rotation_essieu'])-actual[:2]));angle=float(wrap(plan['cap_premiere_droite_rad']-actual[2]))
   X.append((corners/SIZE).ravel());Y.append([distance,angle]);poses.append(actual);sides.append(side)
   error=float(np.sqrt(np.mean((corners-project(actual)[0])**2)))
   records.append(dict(index=i,side=side,detecte=True,coins_bruts_gazebo=native.tolist(),coins=corners.tolist(),pose_verite_simulation=actual.tolist(),distance_m=distance,correction_angle_rad=angle,plan=plan,projection_rms_px=error))
   if i%20==0:cv2.imwrite(str(out/('image_%04d.jpg'%i)),sim.image)
   print(i,'distance %.3f angle %.1f deg erreur projection %.2f px'%(distance,np.degrees(angle),error),flush=True)
 finally:
  if rclpy.ok():sim.command([0,0])
  np.savez_compressed(out/'apprentissage.npz',X=X,Y=Y,poses=poses,sides=sides,groups=np.arange(len(X)))
  (out/'observations.json').write_text(json.dumps(records,indent=2));print('SAUVEGARDE',len(X),'mesures en',round(time.monotonic()-started,1),'s',flush=True)
  sim.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
