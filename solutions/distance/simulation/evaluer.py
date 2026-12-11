"""Essais fermes Gazebo. Aucune pose monde donnee a la politique."""
import sys,time,json,argparse,math,hashlib,itertools,fcntl
from vue import draw
from datetime import datetime,timezone
from pathlib import Path
import numpy as np,cv2
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
LATEST=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST)
from sensor_msgs.msg import Image,JointState
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist
from std_srvs.srv import Empty
cv2.setNumThreads(1)
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from geometrie import CFG,GOAL,TARGET,SIZE,wrap,project,features
from professeur import Expert
from politique import Policy
class Sim(Node):
 def __init__(self):
  super().__init__('evaluation_plateforme');self.execution_lock=open(ROOT/'simulation/commande.lock','a')
  try:fcntl.flock(self.execution_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  except BlockingIOError:raise RuntimeError('Un controleur utilise deja cette simulation')
  self.image=None;self.stamp=None;self.q=None;self.state=None;self.t=0;self.image_stamp=0;self.roll=0.;self.pitch=0.;self.detector_parameters=cv2.aruco.DetectorParameters_create();self.detector_parameters.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX;self.detector_parameters.cornerRefinementWinSize=5;self.detector_parameters.cornerRefinementMinAccuracy=.01
  self.pub=self.create_publisher(Twist,'/simulation/cmd_vel',10);self.client=self.create_client(SetEntityState,'/set_entity_state');self.reset_client=self.create_client(Empty,'/reset_world')
  self.create_subscription(Image,'/simulation/image_raw',self.img,qos_profile_sensor_data);self.create_subscription(JointState,'/simulation/joint_states',self.joints,LATEST);self.create_subscription(ModelStates,'/model_states',self.states,LATEST)
 def img(self,m):
  a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3).copy();self.image=cv2.cvtColor(a,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else a;self.image_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 def joints(self,m):
  d=dict(zip(m.name,m.position))
  if 'joint_gauche' in d:self.q=np.array([d['joint_gauche'],d['joint_droite']]);self.t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 def states(self,m):
  if 'plateforme' in m.name:
   p=m.pose[m.name.index('plateforme')];q=p.orientation;self.roll=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y));self.pitch=math.asin(np.clip(2*(q.w*q.y-q.z*q.x),-1,1));self.state=np.array([p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
 def command(self,vw):
  m=Twist();m.linear.x=float(vw[0]);m.angular.z=float(vw[1]);self.pub.publish(m)
 def spin(self,duration):
  end=time.monotonic()+duration
  while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.02)
 def reset(self,s):
  self.command([0,0]);self.spin(.2)
  if not self.reset_client.wait_for_service(timeout_sec=5):raise RuntimeError('Service reset absent')
  reset=self.reset_client.call_async(Empty.Request());rclpy.spin_until_future_complete(self,reset,timeout_sec=5);self.q=None;self.image=None;self.spin(.3)
  if not self.client.wait_for_service(timeout_sec=10):raise RuntimeError('Service pose absent')
  req=SetEntityState.Request();req.state.name='plateforme';req.state.reference_frame='world';req.state.pose.position.x=float(s[0]);req.state.pose.position.y=float(s[1]);req.state.pose.position.z=.001;req.state.pose.orientation.z=float(np.sin(s[2]/2));req.state.pose.orientation.w=float(np.cos(s[2]/2));future=self.client.call_async(req);rclpy.spin_until_future_complete(self,future,timeout_sec=5)
  if not future.done() or not future.result().success:raise RuntimeError('Placement refuse')
  start=self.t;wall=time.monotonic()
  while self.t-start<1.0 and time.monotonic()-wall<25:
   self.command([0,0]);rclpy.spin_once(self,timeout_sec=.02)
  if abs(self.roll)>.03 or abs(self.pitch)>.03:raise RuntimeError(f'Scene instable apres reset : roll={self.roll}, pitch={self.pitch}')
 def corners(self):
  if self.image is None:return None
  c,ids,_=cv2.aruco.detectMarkers(self.image,cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100),parameters=self.detector_parameters)
  return c[list(ids.flatten()).index(23)].reshape(4,2) if ids is not None and 23 in ids.flatten() else None

def main():
 p=argparse.ArgumentParser();p.add_argument('--modele',default='modeles/initial/modele.npz');p.add_argument('--episodes',type=int,default=12);p.add_argument('--expert',action='store_true');p.add_argument('--etiqueter',action='store_true');p.add_argument('--vue',action='store_true');p.add_argument('--seed',type=int,default=601);p.add_argument('--angle-max',type=float,default=60);p.add_argument('--admissible',action='store_true');p.add_argument('--distance-min',type=float,default=.35);p.add_argument('--distance-max',type=float,default=1.5);args=p.parse_args();rclpy.init(signal_handler_options=SignalHandlerOptions.NO);sim=Sim();rng=np.random.default_rng(args.seed);policy=None if args.expert else Policy(ROOT/args.modele);out=ROOT/'donnees'/(('gazebo_expert_' if args.expert else ('gazebo_dagger_' if args.etiqueter else 'gazebo_modele_'))+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S'));out.mkdir(parents=True,exist_ok=True);results=[];X=[];Y=[];G=[];dictionary=None;active=None;trace=[];last_c=None;last_cmd=np.zeros(2);last_fb=np.zeros(2);window_seen=False
 configuration={'arguments':vars(args),'politique':'professeur Bezier' if args.expert else policy.kind,'modele_sha256':None if args.expert else hashlib.sha256((ROOT/args.modele).read_bytes()).hexdigest(),'scene_sha256':hashlib.sha256((ROOT/'simulation/plateforme.world').read_bytes()).hexdigest(),'mesures_historique':'difference des angles joints Gazebo, rayon 0.11 m, entraxe 0.40 m, periode 0.20 s','entrees_reseau':'8 coordonnees relatives normalisees + 10 couples v/omega mesures','pose_monde':'professeur, placement et evaluation uniquement','professeur_sha256':hashlib.sha256((ROOT/'src/professeur.py').read_bytes()).hexdigest(),'detection':'ArUco23 DICT_4X4_100, coins affines SUBPIX','reset':'reset_world, horloge continue','arret_image':{'seuil_rms_pixels':10,'images_stables':4,'commande_nulle_des_entree_dans_le_seuil':True}}
 (out/'configuration.json').write_text(json.dumps(configuration,indent=2))
 if args.vue:
  cv2.namedWindow('Camera et trajectoires | Q quitter',cv2.WINDOW_NORMAL);cv2.resizeWindow('Camera et trajectoires | Q quitter',1280,480)
 try:
  sim.spin(2)
  for ep in (range(args.episodes) if args.episodes>0 else itertools.count()):
   attempts=[]
   for placement in range(1000):
    dist=rng.uniform(args.distance_min,args.distance_max);angle=rng.uniform(-np.radians(args.angle_max),np.radians(args.angle_max));s=GOAL.copy();s[:2]+=[dist*np.cos(angle),dist*np.sin(angle)];s[2]=np.arctan2(-s[1],-s[0]);valid=Expert(s).path is not None;attempts.append({'pose':s.tolist(),'courbe_admissible':valid})
    if not args.admissible or valid:break
   else:raise RuntimeError('Aucun depart admissible dans 1000 placements')
   sim.reset(s);history=np.zeros((10,2));feedback=np.zeros(2);oldq=sim.q.copy() if sim.q is not None else None;oldt=sim.t;start=sim.t;last=sim.t;teacher=Expert(sim.state if sim.state is not None else s);success=False;reason='TIMEOUT';trace=[];stable=0;wall=time.monotonic();lastimage=0;last_seen=sim.t;last_arrival_stamp=-1.
   active={'episode':ep,'politique':configuration['politique'],'success':False,'reason':'INTERRUPTION','start':s.tolist(),'filtre_admissible':args.admissible,'placements':attempts,'trace':trace}
   while sim.t-start<50 and time.monotonic()-wall<180:
    rclpy.spin_once(sim,timeout_sec=.02)
    if sim.t-last<.2:continue
    dt=sim.t-oldt;last=sim.t
    if oldq is not None and sim.q is not None and dt>0:
     wheels=(sim.q-oldq)*CFG['rayon_roue_m']/dt;feedback=np.array([wheels.mean(),(wheels[1]-wheels[0])/CFG['entraxe_m']]);history=np.vstack([history[1:],feedback])
    oldq=sim.q.copy() if sim.q is not None else None;oldt=sim.t
    c=sim.corners()
    if c is None or sim.t-sim.image_stamp>.6:
     sim.command([0,0])
     if sim.t-last_seen>.8:reason='MARQUEUR_PERDU' if c is None else 'IMAGE_ANCIENNE';break
     continue
    last_seen=sim.t
    error=float(np.sqrt(np.mean((c-TARGET)**2)))
    if abs(sim.roll)>.06 or abs(sim.pitch)>.06 or abs(feedback[0])>1.:reason='SCENE_INSTABLE';break
    if error<10:
     if sim.image_stamp>last_arrival_stamp:stable+=1;last_arrival_stamp=sim.image_stamp
    else:stable=0
    prediction=None if args.expert else policy.command(c,history)
    reached=stable>=4
    if error<10:
     cmd=np.zeros(2);control_source='ARRET_IMAGE'
     if args.expert or args.etiqueter:X.append(features(c,history));Y.append(cmd.copy());G.append(ep)
    elif args.expert:
     if teacher.path is None:reason='AUCUNE_COURBE_VISIBLE';break
     cmd=teacher.command(sim.state,feedback);control_source='PROFESSEUR';X.append(features(c,history));Y.append(cmd);G.append(ep)
    else:
     if args.etiqueter:X.append(features(c,history));Y.append(teacher.command(sim.state,feedback));G.append(ep)
     cmd=prediction;control_source='MODELE'
    last_c=c;last_cmd=cmd;last_fb=feedback
    if args.vue:
     canvas=draw(sim.image,c,TARGET,cmd,feedback,results,trace,GOAL,configuration['politique']+' | '+control_source,prediction);cv2.imshow('Camera et trajectoires | Q quitter',canvas)
     if cv2.waitKey(1)&255==ord('q'):raise KeyboardInterrupt
     try:visible=cv2.getWindowProperty('Camera et trajectoires | Q quitter',cv2.WND_PROP_VISIBLE)
     except cv2.error:visible=0
     if visible>=1:window_seen=True
     if window_seen and visible==0:raise KeyboardInterrupt
    sim.command(cmd);trace.append({'t':sim.t-start,'erreur_px':error,'commande':cmd.tolist(),'encodeurs':feedback.tolist(),'pose_evaluation':sim.state.tolist(),'inclinaison_evaluation':[sim.roll,sim.pitch],'coins':c.tolist(),'age_image_s':sim.t-sim.image_stamp,'projection_evaluation':project(sim.state)[0].tolist(),'source_commande':control_source,'prediction_modele':None if prediction is None else prediction.tolist()})
    if reached:success=True;reason='CIBLE';break
   sim.command([0,0]);result={'episode':ep,'politique':'professeur Bezier' if args.expert else policy.kind,'success':success,'reason':reason,'start':s.tolist(),'filtre_admissible':args.admissible,'placements':attempts,'erreur_finale_px':trace[-1]['erreur_px'] if trace else None,'trace':trace};results.append(result);active=None;(out/'episodes.json').write_text(json.dumps(results,indent=2));print(ep,success,reason,'steps',len(trace), 'error',trace[-1]['erreur_px'] if trace else None,flush=True)
   if sim.image is not None:cv2.imwrite(str(out/f'episode_{ep:03d}.png'),sim.image)
 except KeyboardInterrupt:
  pass
 finally:
  if active is not None:results.append(active)
  cv2.imwrite(str(out/'tous_les_trajets.png'),draw(sim.image,last_c,TARGET,last_cmd,last_fb,results,[],GOAL,configuration['politique']))
  if X:np.savez_compressed(out/'apprentissage.npz',X=X,Y=Y,groups=G)
  (out/'episodes.json').write_text(json.dumps(results,indent=2))
  try:
   if rclpy.ok():sim.command([0,0]);sim.spin(.2)
  finally:
   sim.destroy_node()
   if rclpy.ok():rclpy.shutdown()
   cv2.destroyAllWindows()
if __name__=='__main__':main()
