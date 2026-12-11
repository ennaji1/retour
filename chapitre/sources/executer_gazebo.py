"""Images et encodeurs Gazebo ; pose monde uniquement pour professeur et evaluation."""
import argparse,json,time,sys,hashlib
from pathlib import Path
from datetime import datetime,timezone
import numpy as np,cv2,rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'src'))
from simulateur import Sim
from geometrie import CFG,GOAL,TARGET,SIZE,features,project
from professeur import Expert,marge_frontale
from politique import Policy
from generer import sample_pair

def main():
 p=argparse.ArgumentParser();p.add_argument('--departs-json');p.add_argument('--professeur',action='store_true');p.add_argument('--synchrone',action='store_true');p.add_argument('--modele',default='modeles/imitation/modele.npz');p.add_argument('--episodes',type=int,default=8);p.add_argument('--seed',type=int,default=1809);p.add_argument('--sortie',default='gazebo');a=p.parse_args()
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);sim=Sim();infos=[]
 sim.create_subscription(CameraInfo,'/simulation/camera_info',lambda m:infos.append(np.array(m.k).reshape(3,3)),10)
 fixed=json.loads((ROOT/a.departs_json).read_text()) if a.departs_json else None
 if fixed is not None:a.episodes=len(fixed)
 rng=np.random.default_rng(a.seed);policy=None if a.professeur else Policy(ROOT/a.modele)
 out=ROOT/'donnees'/a.sortie;out.mkdir(parents=True,exist_ok=True);results=[];allx=[];ally=[];allg=[]
 try:
  sim.physics(False)
  wait_start=time.monotonic()
  while not infos and time.monotonic()-wait_start<30:sim.spin(.2)
  if not infos:raise RuntimeError('camera_info absente')
  native=infos[-1];targetk=np.array(CFG['K_sim'])
  configuration=dict(synchronisation='pas physique de .2 s puis attente image fraiche' if a.synchrone else 'temps continu',source='Images rendues Gazebo, ArUco23 SUBPIX, encodeurs = joints mesures',arguments=vars(a),K_native=native.tolist(),K_apres_rectification=targetk.tolist(),remappage='undistortPoints(coins,K_native,None,P=K_sim)',entrees_reseau='coins rectifies + dix mesures encodeurs ; aucune pose monde',scene_sha256=hashlib.sha256((ROOT/'simulation/plateforme.world').read_bytes()).hexdigest())
  (out/'configuration.json').write_text(json.dumps(configuration,indent=2))
  for ep in range(a.episodes):
   side=-1 if ep%2==0 else 1;attempts=0
   if fixed is None and ep%2==0:
    while True:
     starts=sample_pair(rng);attempts+=1
     if all(Expert(pose).path is not None for pose in starts):break
     if attempts>500:raise RuntimeError('Pas de paire de departs admissibles')
   s=np.array(fixed[ep],dtype=float) if fixed is not None else starts[0 if side<0 else 1]
   if fixed is not None and Expert(s).path is None:raise RuntimeError('Depart fixe non admissible: '+str(ep))
   if a.synchrone:sim.physics(False)
   sim.reset(s)
   if a.synchrone:sim.physics(True)
   teacher=Expert(sim.state.copy());history=np.zeros((10,2));feedback=np.zeros(2);oldq=sim.q.copy();oldt=sim.t;start=sim.t;last=sim.t;wall=time.monotonic();stable=0;lastimage=-1;last_seen=sim.t;rows=[];trace=[];reason='TIMEOUT';success=False;lastcmd=np.zeros(2)
   print('DEPART',ep,side,s.tolist(),flush=True)
   while sim.t-start<65 and time.monotonic()-wall<600:
    if a.synchrone:sim.step(lastcmd,.2)
    else:rclpy.spin_once(sim,timeout_sec=.02)
    if sim.t-last<.2:continue
    last=sim.t;dt=sim.t-oldt
    if sim.q is not None and dt>0:
     wheels=(sim.q-oldq)*CFG['rayon_roue_m']/dt;feedback=np.array([wheels.mean(),(wheels[1]-wheels[0])/CFG['entraxe_m']]);history=np.vstack([history[1:],feedback]);oldq=sim.q.copy();oldt=sim.t
    raw=sim.corners()
    if raw is None or sim.t-sim.image_stamp>.6:
     sim.command([0,0]);lastcmd=np.zeros(2)
     if sim.t-last_seen>.8:reason='MARQUEUR_PERDU' if raw is None else 'IMAGE_ANCIENNE';break
     continue
    last_seen=sim.t;c=cv2.undistortPoints(raw.reshape(4,1,2),native,None,P=targetk).reshape(4,2)
    error=float(np.sqrt(np.mean((c-TARGET)**2)))
    if marge_frontale(sim.state)[0] < -CFG['tolerance_encombrement_m']:reason='ENCOMBREMENT_PLAN_STATION';break
    if abs(sim.roll)>.06 or abs(sim.pitch)>.06:reason='SCENE_INSTABLE';break
    cmd=teacher.command(sim.state,feedback) if a.professeur else policy.command(c,history)
    if error<8:
     cmd=np.zeros(2)
     if sim.image_stamp>lastimage:stable+=1;lastimage=sim.image_stamp
    else:stable=0
    if a.professeur:rows.append((features(c,history),cmd.copy()))
    trace.append(dict(t=sim.t-start,coins=c.tolist(),rms_px=error,commande=cmd.tolist(),encodeurs=feedback.tolist(),pose_evaluation=sim.state.tolist(),marge_plan_evaluation_m=float(marge_frontale(sim.state)[0]),inclinaison_evaluation=[sim.roll,sim.pitch],age_image_s=sim.t-sim.image_stamp))
    sim.command(cmd);lastcmd=cmd
    if stable>=4 and abs(feedback[0])<.015 and abs(feedback[1])<.03:reason='CIBLE';success=True;break
   sim.command([0,0]);record=dict(episode=ep,side=side,depart=s.tolist(),placements=attempts,success=success,reason=reason,trace=trace);results.append(record)
   if success and a.professeur:
    for x,y in rows:allx.append(x);ally.append(y);allg.append(a.seed*10000+ep//2)
   (out/'episodes.json').write_text(json.dumps(results,indent=2))
   if allx:np.savez_compressed(out/'apprentissage.npz',X=allx,Y=ally,groups=allg)
   if sim.image is not None:cv2.imwrite(str(out/('episode_%03d.jpg'%ep)),sim.image)
   print('RESULTAT',ep,success,reason,'image_rms',trace[-1]['rms_px'] if trace else None,'sim_s',sim.t-start,'wall_s',time.monotonic()-wall,flush=True)
 finally:
  if rclpy.ok():sim.command([0,0])
  (out/'episodes.json').write_text(json.dumps(results,indent=2));sim.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
