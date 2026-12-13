"""Vue et enregistrement des images ROS de Gazebo, sans commander le robot."""
import argparse,time
from pathlib import Path
import cv2,numpy as np,rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
p=argparse.ArgumentParser();p.add_argument('--video',required=True);p.add_argument('--duree',type=float,default=300);a=p.parse_args()
Path(a.video).parent.mkdir(parents=True,exist_ok=True)
rclpy.init();node=Node('vue_camera_retour_station');state={'frame':None,'v':0.,'w':0.,'n':0}
def image(m):
 f=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3).copy()
 state['frame']=cv2.cvtColor(f,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else f;state['n']+=1
def cmd(m):state.update(v=m.linear.x,w=m.angular.z)
node.create_subscription(Image,'/camera/image_raw',image,qos_profile_sensor_data);node.create_subscription(Twist,'/cmd_vel',cmd,10)
writer=None;start=time.monotonic();last=-1;title='Gazebo | camera embarquee | Q fermer la vue'
try:
 cv2.namedWindow(title,cv2.WINDOW_NORMAL);cv2.resizeWindow(title,1100,660)
 while rclpy.ok() and time.monotonic()-start<a.duree:
  rclpy.spin_once(node,timeout_sec=.02)
  if state['frame'] is not None and state['n']!=last:
   last=state['n'];f=state['frame'].copy();cv2.rectangle(f,(0,0),(f.shape[1],52),(25,35,25),-1)
   cv2.putText(f,'GAZEBO  |  v = %.3f m/s   omega = %.3f rad/s'%(state['v'],state['w']),(18,34),cv2.FONT_HERSHEY_SIMPLEX,.8,(210,255,210),2)
   if writer is None:writer=cv2.VideoWriter(a.video,cv2.VideoWriter_fourcc(*'mp4v'),15,(f.shape[1],f.shape[0]));print('Vue ouverte ; video : '+a.video,flush=True)
   writer.write(f);cv2.imshow(title,f)
  if cv2.waitKey(1)&255 in (ord('q'),27):break
finally:
 if writer is not None:writer.release()
 cv2.destroyAllWindows();node.destroy_node();rclpy.shutdown()
