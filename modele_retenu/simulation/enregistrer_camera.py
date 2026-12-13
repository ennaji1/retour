"""Enregistre les véritables images reçues de Gazebo, sans modifier le contrôleur."""
import os,sys,cv2,numpy as np
from pathlib import Path
import evaluer as ev
writer=None;active=False;episode=0;command=np.zeros(2)
original_image=ev.Sim.image;original_reset=ev.Sim.reset;original_cmd=ev.Sim.cmd
path=Path(os.environ['VIDEO_GAZEBO']);path.parent.mkdir(parents=True,exist_ok=True)
def image(self,m):
 global writer
 original_image(self,m)
 if not active:return
 frame=cv2.resize(self.frame,(640,360),interpolation=cv2.INTER_AREA)
 if self.info is not None:
  points=np.c_[ev.GOAL_CORNERS*ev.SIZE,np.ones(4)]@np.linalg.inv(ev.K).T@self.info.T
  points=points[:,:2]/points[:,2,None];points*=np.array([640/self.frame.shape[1],360/self.frame.shape[0]])
  cv2.polylines(frame,[points.astype(int)],True,(220,30,220),1)
 cv2.rectangle(frame,(0,0),(640,43),(30,55,35),-1)
 cv2.putText(frame,f'Gazebo | reseau + correction | depart {episode}',(10,17),cv2.FONT_HERSHEY_SIMPLEX,.47,(240,250,240),1)
 cv2.putText(frame,f'v={command[0]:+.3f} m/s   omega={command[1]:+.3f} rad/s',(10,35),cv2.FONT_HERSHEY_SIMPLEX,.45,(240,250,240),1)
 if writer is None:writer=cv2.VideoWriter(str(path),cv2.VideoWriter_fourcc(*'MJPG'),15,(640,360))
 writer.write(frame)
def reset(self,s):
 global active,episode
 active=False;original_reset(self,s);episode+=1;active=True
def cmd(self,c):
 global command
 command=np.array(c);original_cmd(self,c)
ev.Sim.image=image;ev.Sim.reset=reset;ev.Sim.cmd=cmd
try:ev.main()
finally:
 if writer is not None:writer.release()
 print('Video camera :',path,flush=True)
