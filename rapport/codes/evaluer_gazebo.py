"""Gazebo ferme: images rendues + retours joints; pose monde reservee au bilan."""
import sys,json,time,math,argparse,hashlib,csv
from pathlib import Path
from collections import deque
import numpy as np,cv2,rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
from sensor_msgs.msg import Image,CameraInfo,JointState
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from geometrie import starts,world_states,GOAL,GOAL_CORNERS,SIZE,Ramp,wrap,teacher
from projection import CFG,K
from politique import Policy,HybridPolicy,visual_state
sys.path.insert(0,str(ROOT/"reel"))
from detection_rapide import DetectorRapide as Detector
Q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST)
cv2.setNumThreads(1)
class Sim(Node):
 def __init__(self):
  super().__init__('nouveau_modele_evaluation');self.frame=None;self.stamp=-1;self.info=None;self.q=None;self.qt=0;self.state=None;self.t=0;self.seq=0;self.overview=None;self.ovseq=0
  self.create_subscription(Image,'/ensemble/image_raw',self.overview_image,Q)
  self.create_subscription(Image,'/camera/image_raw',self.image,Q);self.create_subscription(CameraInfo,'/camera/camera_info',self.camera,Q)
  self.create_subscription(JointState,'/joint_states',self.joints,Q);self.create_subscription(ModelStates,'/model_states',self.pose,Q)
  self.pub=self.create_publisher(Twist,'/cmd_vel',1);self.client=self.create_client(SetEntityState,'/set_entity_state')
  self.detector=Detector()
 def overview_image(self,m):
  self.ovseq+=1
  a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3).copy();self.overview=cv2.cvtColor(a,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else a
 def camera(self,m):self.info=np.array(m.k).reshape(3,3)
 def image(self,m):
  self.frame=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3).copy()
  if m.encoding=='rgb8':self.frame=cv2.cvtColor(self.frame,cv2.COLOR_RGB2BGR)
  self.stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;self.seq+=1
 def joints(self,m):
  d=dict(zip(m.name,m.position))
  if 'left_wheel_joint' in d:self.q=np.array([d['left_wheel_joint'],d['right_wheel_joint']]);self.qt=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;self.t=self.qt
 def pose(self,m):
  if 'robot_camera_mobile' not in m.name:return
  p=m.pose[m.name.index('robot_camera_mobile')];q=p.orientation
  self.state=np.array([p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
 def spin(self,seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.01)
 def cmd(self,c):
  m=Twist();m.linear.x=float(c[0]);m.angular.z=float(c[1]);self.pub.publish(m)
 def reset(self,s):
  self.cmd([0,0]);self.spin(.3);self.detector.last=None
  req=SetEntityState.Request();req.state.name='robot_camera_mobile';req.state.reference_frame='world';req.state.pose.position.x=float(s[0]);req.state.pose.position.y=float(s[1]);req.state.pose.position.z=.0002;req.state.pose.orientation.z=float(np.sin(s[2]/2));req.state.pose.orientation.w=float(np.cos(s[2]/2))
  f=self.client.call_async(req);rclpy.spin_until_future_complete(self,f,timeout_sec=8)
  if not f.done() or not f.result().success:raise RuntimeError('Placement refuse')
  baseline=self.seq;baselineov=self.ovseq;end=time.monotonic()+60
  while (self.seq<baseline+6 or self.ovseq<baselineov+2) and time.monotonic()<end:self.spin(.1)
  if self.seq<baseline+6:raise RuntimeError('Images fraiches absentes apres placement')
 def corners(self):
  if self.frame is None or self.info is None:return None
  raw=self.detector.detect(cv2.resize(self.frame,(640,360),interpolation=cv2.INTER_AREA))
  if raw is not None:
   raw=(raw*np.array([self.frame.shape[1]/640,self.frame.shape[0]/360])).astype(np.float32)
   cv2.cornerSubPix(cv2.cvtColor(self.frame,cv2.COLOR_BGR2GRAY),raw.reshape(4,1,2),(5,5),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,20,.01))
  if raw is None:return None
  return cv2.undistortPoints(raw.reshape(4,1,2),self.info,None,P=K).reshape(4,2)/SIZE

def main():
 p=argparse.ArgumentParser();p.add_argument('--episodes',type=int,default=30);p.add_argument('--seed',type=int,default=121230);p.add_argument('--modele',default='modeles/base_v1/modele_numpy.npz');p.add_argument('--mode',choices=['reseau','hybride','professeur','cible'],default='reseau');p.add_argument('--tolerance-px',type=float,default=10.);p.add_argument('--angle-max',type=float,default=60.);p.add_argument('--distance-min',type=float,default=.15);p.add_argument('--sortie',default='gazebo_v1');p.add_argument('--indices',default='',help='Sous-ensemble pour diagnostic; vide pour toute la liste');p.add_argument('--timeout',type=float,default=160);a=p.parse_args()
 out=ROOT/'donnees'/a.sortie;out.mkdir(parents=True,exist_ok=False)
 # Tirages avant essais; aucun retrait selon le resultat, aucune paire reflechie.
 rng=np.random.default_rng(a.seed);internal=starts(rng,a.episodes,a.angle_max)
 while np.any(internal[:,0]-GOAL[0]<a.distance_min):
  bad=internal[:,0]-GOAL[0]<a.distance_min;internal[bad]=starts(rng,int(bad.sum()),a.angle_max)
 world=world_states(internal)
 (out/'departs.json').write_text(json.dumps(world.tolist(),indent=2));(out/'departs_internes.json').write_text(json.dumps(internal.tolist(),indent=2))
 policy=None if a.mode in ('professeur','cible') else (HybridPolicy if a.mode=='hybride' else Policy)(ROOT/a.modele)
 rclpy.init();sim=Sim();results=[];streak=0
 try:
  wall=time.monotonic()
  while (sim.info is None or sim.q is None or sim.frame is None) and time.monotonic()-wall<60:sim.spin(.1)
  if sim.info is None or sim.q is None:raise RuntimeError('Camera/joints absents')
  (out/'configuration.json').write_text(json.dumps({'arguments':vars(a),'opencv':cv2.__version__,'K_natif':sim.info.tolist(),'K_compare':K.tolist(),'symetrie':False,'source_entrees':'quatre coins rendus rectifies + dix vitesses issues des joints','pose_monde_entree_controle':a.mode=='professeur','sha256_poids':None if policy is None else hashlib.sha256((ROOT/a.modele).read_bytes()).hexdigest(),'sha256_sources':{str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in [ROOT/'src/geometrie.py',ROOT/'src/politique.py',ROOT/'src/projection.py',ROOT/'src/detection.py',Path(__file__),ROOT/'simulation/robot.world',ROOT/'simulation/interne.sh']}},indent=2))
  if a.mode=='cible':world=np.zeros((1,3))
  indices={int(x) for x in a.indices.split(',') if x.strip()}
  for ep,s in enumerate(world):
   if indices and ep not in indices:continue
   sim.reset(s);history=np.zeros((10,2));ramp=Ramp(1);oldq=sim.q.copy();oldqt=sim.qt;lastt=sim.t;start=sim.t;wall=time.monotonic();stable=0;seen=sim.t;rows=[];reason='TIMEOUT';lastseq=-1;laststamp=sim.stamp;age_max=0
   if policy is not None:policy.reset_estimator() if hasattr(policy,'reset_estimator') else None
   cv2.imwrite(str(out/f'depart_{ep:03d}.png'),sim.frame)
   if sim.overview is not None:cv2.imwrite(str(out/f'ensemble_depart_{ep:03d}.png'),sim.overview)
   print('DEPART',ep,s.tolist(),flush=True)
   if a.mode=='cible':
    c=sim.corners();e=None if c is None else np.linalg.norm((c-CFG['cible_coins_normalises'])*SIZE,axis=1).tolist()
    (out/'verification_cible.json').write_text(json.dumps({'coins':None if c is None else c.tolist(),'erreur_coins_px':e,'pose_evaluation':sim.state.tolist()},indent=2));break
   with (out/f'trace_{ep:03d}.jsonl').open('w') as log:
    while sim.t-start<a.timeout and time.monotonic()-wall<900:
     rclpy.spin_once(sim,timeout_sec=.01)
     if sim.t-lastt<.095 or sim.seq==lastseq:continue
     dt=sim.t-lastt;lastt=sim.t;lastseq=sim.seq
     if sim.qt>oldqt:
      wheels=(sim.q-oldq)*CFG['rayon_roue_m']/(sim.qt-oldqt);feedback=np.array([wheels.mean(),(wheels[1]-wheels[0])/CFG['entraxe_m']]);oldq=sim.q.copy();oldqt=sim.qt;history=np.vstack([history[1:],feedback])
     c=sim.corners();age=sim.t-sim.stamp;age_max=max(age_max,age)
     if c is None or age>.4:
      sim.cmd([0,0])
      if sim.t-seen>1.:reason='MARQUEUR_PERDU' if c is None else 'IMAGE_ANCIENNE';break
      continue
     seen=sim.t;error=float(np.linalg.norm((c-GOAL_CORNERS)*SIZE,axis=1).max())
     if a.mode=='professeur':
      st=sim.state.copy();st[0]=GOAL[0]-st[0];st[1]*=-1;st[2]=wrap(st[2]+np.pi);cmd=teacher(st,history[None],observation=c[None])[0][0]
     else:
      if hasattr(policy,'dt'):policy.dt=min(dt,.3)
      cmd=policy.predict(c,history,GOAL_CORNERS)
     if error<=a.tolerance_px:cmd=np.zeros(2);stable+=1
     else:stable=0
     sent=ramp.step(np.asarray(cmd)[None],dt)[0];sim.cmd(sent)
     row={'t':sim.t-start,'coins':c.tolist(),'erreur_max_px':error,'modele':cmd.tolist(),'envoye':sent.tolist(),'encodeurs':feedback.tolist(),'pose_evaluation':sim.state.tolist(),'age_image_s':age,'correction_image':bool(getattr(policy,'last_guard',False))}
     log.write(json.dumps(row)+'\n');rows.append(row)
     if len(rows)%30==0:cv2.imwrite(str(out/f'episode_{ep:03d}_etape_{len(rows):04d}.jpg'),sim.frame)
     if stable>=5 and abs(feedback[0])<.012 and abs(feedback[1])<.04:reason='CIBLE';break
   sim.cmd([0,0]);success=reason=='CIBLE';streak=streak+1 if success else 0
   result={'episode':ep,'depart':s.tolist(),'success':success,'raison':reason,'serie_consecutive':streak,'duree_sim_s':sim.t-start,'duree_reelle_s':time.monotonic()-wall,'derniere_erreur_max_px':rows[-1]['erreur_max_px'] if rows else None,'pose_finale_evaluation':None if sim.state is None else sim.state.tolist(),'age_image_max_s':age_max,'correction_image_appels':getattr(policy,'guard_count',0),'appels':getattr(policy,'calls',0)}
   if sim.overview is not None:cv2.imwrite(str(out/f'ensemble_arrivee_{ep:03d}.png'),sim.overview)
   results.append(result);(out/'episodes.json').write_text(json.dumps(results,indent=2));cv2.imwrite(str(out/f'arrivee_{ep:03d}_{reason}.png'),sim.frame);print('RESULTAT',json.dumps(result),flush=True)
   if streak>=30:break
  (out/'bilan.json').write_text(json.dumps({'episodes':len(results),'reussites':sum(r['success'] for r in results),'serie_finale':streak,'critere_30_successifs':streak>=30,'mode':a.mode,'symetrie':False},indent=2))
 finally:
  if rclpy.ok():sim.cmd([0,0])
  sim.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
