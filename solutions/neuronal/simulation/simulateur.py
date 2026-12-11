"""Essais fermes Gazebo. Aucune pose monde donnee a la politique."""
import sys,time,json,argparse,math,hashlib,itertools,fcntl,subprocess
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
  self.image=None;self.stamp=None;self.q=None;self.state=None;self.t=0;self.image_stamp=0;self.roll=0.;self.pitch=0.;self.detector_parameters=(cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco,'DetectorParameters_create') else cv2.aruco.DetectorParameters());self.detector_parameters.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX;self.detector_parameters.cornerRefinementWinSize=5;self.detector_parameters.cornerRefinementMinAccuracy=.01
  self.pub=self.create_publisher(Twist,'/simulation/cmd_vel',10);self.client=self.create_client(SetEntityState,'/set_entity_state');self.reset_client=self.create_client(Empty,'/reset_world')
  self.create_subscription(Image,'/simulation/image_raw',self.img,LATEST);self.create_subscription(JointState,'/simulation/joint_states',self.joints,LATEST);self.create_subscription(ModelStates,'/model_states',self.states,LATEST)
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
  dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
  if hasattr(cv2.aruco,'detectMarkers'):c,ids,_=cv2.aruco.detectMarkers(self.image,dictionary,parameters=self.detector_parameters)
  else:c,ids,_=cv2.aruco.ArucoDetector(dictionary,self.detector_parameters).detectMarkers(self.image)
  return c[list(ids.flatten()).index(23)].reshape(4,2) if ids is not None and 23 in ids.flatten() else None

 def physics(self,paused):
  name='/pause_physics' if paused else '/unpause_physics'
  if not hasattr(self,'physics_clients'):self.physics_clients={}
  if name not in self.physics_clients:self.physics_clients[name]=self.create_client(Empty,name)
  client=self.physics_clients[name]
  if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Service physique absent : '+name)
  future=client.call_async(Empty.Request());rclpy.spin_until_future_complete(self,future,timeout_sec=5)
  if not future.done():raise RuntimeError('Pause physique sans reponse')
 def step(self,command,duration=.2):
  self.physics(True)
  before_image=self.image_stamp;start=self.t;self.command(command);self.spin(.03)
  # Pas natif : aucune avance de temps pendant le transport ROS ou image.
  count=max(1,int(round(duration/.002)))
  job=subprocess.Popen(['gz','world','-w','plateforme_avant_20261208','-m',str(count)],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
  wall=time.monotonic();last_tick=wall;extra_steps=0
  try:
   while time.monotonic()-wall<20:
    rclpy.spin_once(self,timeout_sec=.01)
    if job.poll() not in (None,0):raise RuntimeError('Pas natif Gazebo refuse')
    if self.t-start>=duration-.005 and self.image_stamp>before_image and self.t-self.image_stamp<.35:return
    if job.poll()==0 and self.t-start>=duration-.005 and time.monotonic()-last_tick>.5 and extra_steps<20:
     # Un tick de 2 ms reveille le rendu differe sans prolonger le mouvement
     # pendant toute l'attente murale de transport.
     job=subprocess.Popen(['gz','world','-w','plateforme_avant_20261208','-m','1'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
     last_tick=time.monotonic();extra_steps+=1
   raise RuntimeError('Pas/image natif absent: t=%s image=%s debut=%s'%(self.t,self.image_stamp,start))
  finally:
   if job.poll() is None:job.terminate();job.wait(timeout=2)
