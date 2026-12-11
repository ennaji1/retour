"""Essais Gazebo documentés ; images réelles du rendu, aucune liaison Arduino."""
import sys,json,time,hashlib,argparse
from pathlib import Path
import numpy as np,cv2,rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo,Image
from rclpy.qos import qos_profile_sensor_data
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT/'src'),str(ROOT/'simulation')]
from simulateur import Sim
from geometrie import CFG,GOAL,TARGET,SIZE,POINTS,MOUNT,OPTICAL,integrate,project,wrap
from professeur import Expert

def pnp(c,reference=None):
 k=np.array(CFG['K_sim']);out=cv2.solvePnPGeneric(POINTS.astype(float),c.astype(float),k,None,flags=cv2.SOLVEPNP_IPPE);candidates=[]
 from scipy.optimize import least_squares
 for rv,tv in zip(out[1],out[2]):
  rcw=cv2.Rodrigues(rv)[0];center=-rcw.T@tv.ravel();body=rcw.T@OPTICAL@MOUNT.T;h=np.arctan2(body[1,0],body[0,0]);s=np.r_[center[:2]-CFG['camera_devant_essieu_m']*np.array([np.cos(h),np.sin(h)]),h]
  fit=least_squares(lambda z:(project(z)[0]-c).ravel(),s,loss='soft_l1',max_nfev=60)
  score=np.sqrt(np.mean((project(fit.x)[0]-c)**2))
  if reference is not None:score+=.3*np.linalg.norm(fit.x[:2]-reference[:2])+.1*abs(wrap(fit.x[2]-reference[2]))
  if np.isfinite(fit.x).all():candidates.append((score,fit.x))
 if not candidates:raise RuntimeError('PnP sans solution')
 return min(candidates,key=lambda t:t[0])[1]

def main():
 p=argparse.ArgumentParser();p.add_argument('--solution',choices=['neuronal','distance'],required=True);p.add_argument('--episodes',type=int,default=6);a=p.parse_args();rclpy.init(signal_handler_options=SignalHandlerOptions.NO);sim=Sim();infos=[];ensemble=[None];sim.create_subscription(CameraInfo,'/simulation/camera_info',lambda m:infos.append(np.array(m.k).reshape(3,3)),10)
 def overview(m):
  arr=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3).copy();ensemble[0]=cv2.cvtColor(arr,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else arr
 sim.create_subscription(Image,'/documentation/ensemble/image_raw',overview,qos_profile_sensor_data)
 if a.solution=='neuronal':
  from politique import Policy
  model=ROOT/'modeles/camera_centre_v2/modele.npz';policy=Policy(model)
  pairs=[(1.2,.1),(2.,.6),(2.94,1.18),(1.5,.30),(2.4,.8)]
  starts=[]
  for x,y in pairs:
   for sign in [-1,1]:starts.append(np.array([x,sign*y,wrap(np.arctan2(-sign*y,-x)-CFG['montage_camera_rpy_rad'][2])]))
 else:
  from predire import ModeleDistance
  from etapes_moteurs import Sequence
  model=ROOT/'modeles/distance_angle/modele.npz';policy=ModeleDistance(model);starts=[]
  for x,y in [(.70,.28),(.9,.4),(1.2,.5)]:
   for sign in [-1,1]:
    s=GOAL.copy();s[:2]+=[x,sign*y];s[2]=wrap(np.arctan2(-s[1],-s[0])-CFG['montage_camera_rpy_rad'][2]);starts.append(s)
 out=ROOT/'donnees/reexecutions'/__import__('datetime').datetime.now(__import__('datetime').timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');out.mkdir(parents=True,exist_ok=True);results=[]
 (out/'identite.json').write_text(json.dumps(dict(solution=a.solution,modele=str(model.relative_to(ROOT)),sha256=hashlib.sha256(model.read_bytes()).hexdigest(),world_sha256=hashlib.sha256((ROOT/'simulation/plateforme.world').read_bytes()).hexdigest(),source='Nouvelles simulations Gazebo du 11 décembre ; images détectées, joints mesurés ; aucun accès matériel',pnp='IPPE sur coins rectifies, puis ajustement plan' if a.solution=='distance' else 'Aucun PnP dans la commande',criteres='RMS coordonnées <8px quatre images et vitesses faibles pour réseau ; critères Sequence pour distance'),indent=2,ensure_ascii=False))
 try:
  sim.physics(False);deadline=time.monotonic()+25
  while (not infos or sim.q is None or sim.state is None) and time.monotonic()<deadline:sim.spin(.2)
  if not infos:raise RuntimeError('camera_info absente')
  native=infos[-1];targetk=np.array(CFG['K_sim']);print('CAMERA PRETE',native.tolist(),flush=True)
  for ep,s in enumerate(starts[:a.episodes]):
   sim.reset(s);sim.spin(.3);history=np.zeros((10,2));feedback=np.zeros(2);oldq=sim.q.copy();oldt=sim.t;start=sim.t;last=sim.t;wall=time.monotonic();stable=0;lastimage=-1;last_seen=sim.t;trace=[];reason='TIMEOUT';sequence=None;estimated=None;lastpnp=-1e9;lastshot=-1e9;shots=0
   episode=out/('episode_%02d'%ep);episode.mkdir(exist_ok=True);print('DEPART',ep,s.tolist(),flush=True)
   while sim.t-start<75 and time.monotonic()-wall<300:
    rclpy.spin_once(sim,timeout_sec=.02)
    if sim.t-last<.2:continue
    last=sim.t;dt=sim.t-oldt;wheels=(sim.q-oldq)*CFG['rayon_roue_m']/dt;feedback=np.array([wheels.mean(),(wheels[1]-wheels[0])/CFG['entraxe_m']]);history=np.vstack([history[1:],feedback]);oldq=sim.q.copy();oldt=sim.t
    if estimated is not None:estimated=integrate(estimated,feedback,dt)
    raw=sim.corners();fresh=raw is not None and sim.t-sim.image_stamp<.6
    if not fresh and (a.solution=='neuronal' or sequence is None):
     sim.command([0,0])
     if sim.t-last_seen>1.:reason='MARQUEUR_PERDU' if raw is None else 'IMAGE_ANCIENNE';break
     continue
    c=None;error=None
    if fresh:
     last_seen=sim.t;c=cv2.undistortPoints(raw.reshape(4,1,2),native,None,P=targetk).reshape(4,2);error=float(np.sqrt(np.mean((c-TARGET)**2)))
    phase='RESEAU'
    if a.solution=='neuronal':
     cmd=policy.command(c,history)
     if error<8:
      cmd=np.zeros(2)
      if sim.image_stamp>lastimage:stable+=1;lastimage=sim.image_stamp
     else:stable=0
     done=stable>=4 and abs(feedback[0])<.015 and abs(feedback[1])<.03
    else:
     if sequence is None:
      estimated=pnp(c);prediction,std=policy.predict((c/SIZE).ravel());sequence=Sequence(estimated,prediction,.15);sequence.observe(estimated,sim.t);print('PREDICTION',prediction.tolist(),flush=True)
     if fresh and sim.t-lastpnp>=.4 and sequence.phase in ['ORIENTATION_INITIALE_PNP','ALIGNEMENT_PNP','AVANCE_FINALE','FIN_AVANCE_ATTENTE_MESURE']:
      try:estimated=pnp(c,estimated);sequence.observe(estimated,sim.t);lastpnp=sim.t
      except RuntimeError:pass
     cmd=sequence.command(estimated,feedback,sim.t);phase=sequence.phase;done=sequence.done
    row=dict(t=sim.t-start,coins=None if c is None else c.tolist(),rms_px=error,commande=cmd.tolist(),encodeurs=feedback.tolist(),pose_evaluation=sim.state.tolist(),pose_pnp=None if estimated is None else estimated.tolist(),phase=phase,age_image_s=sim.t-sim.image_stamp);trace.append(row);sim.command(cmd)
    if shots<20 and (sim.t-start-lastshot>2.5 or done):
     stem='vue_%02d'%shots;cv2.imwrite(str(episode/(stem+'_camera.jpg')),sim.image)
     if ensemble[0] is not None:cv2.imwrite(str(episode/(stem+'_ensemble.jpg')),ensemble[0])
     (episode/(stem+'.json')).write_text(json.dumps(row,indent=2));shots+=1;lastshot=sim.t-start
    if done:reason='CIBLE';break
   sim.command([0,0]);sim.spin(.3)
   if sim.image is not None:cv2.imwrite(str(episode/'finale_camera.jpg'),sim.image)
   if ensemble[0] is not None:cv2.imwrite(str(episode/'finale_ensemble.jpg'),ensemble[0])
   result=dict(episode=ep,depart=s.tolist(),reason=reason,success=reason=='CIBLE',trace=trace);results.append(result);(out/'episodes.json').write_text(json.dumps(results,indent=2));print('RESULTAT',ep,reason,'rms',trace[-1]['rms_px'] if trace else None,'sim_s',sim.t-start,'wall_s',time.monotonic()-wall,flush=True)
 finally:
  if rclpy.ok():sim.command([0,0])
  (out/'episodes.json').write_text(json.dumps(results,indent=2));sim.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
