"""Expert Bezier quartique ; geometrie monde reservee au professeur."""
import math
import numpy as np
from geometrie import CFG,GOAL,SIZE,TARGET,project,wrap

def marge_frontale(states):
 """Distance du rectangle au plan du marqueur ; hypothese obstacle plan."""
 states=np.atleast_2d(states);yaw=states[:,2]
 front=CFG['camera_devant_essieu_m']+CFG['camera_bord_avant_m']
 rear=front-CFG['longueur_chassis_m'];half=CFG['largeur_chassis_m']/2
 minimum=np.minimum(front*np.cos(yaw),rear*np.cos(yaw))-half*np.abs(np.sin(yaw))
 return states[:,0]+minimum-CFG['marqueur_xyz'][0]

def curve(start,goal,a,b,count=100):
 u0=np.array([np.cos(start[2]),np.sin(start[2])]);u1=np.array([np.cos(goal[2]),np.sin(goal[2])]);L=np.linalg.norm(goal[:2]-start[:2]);p=np.array([start[:2],start[:2]+a*L*u0,goal[:2]-2*b*L*u1,goal[:2]-b*L*u1,goal[:2]])
 t=np.linspace(0,1,count)[:,None];q=sum(math.comb(4,i)*(1-t)**(4-i)*t**i*p[i] for i in range(5));dp=4*np.diff(p,axis=0);ddp=3*np.diff(dp,axis=0);dq=sum(math.comb(3,i)*(1-t)**(3-i)*t**i*dp[i] for i in range(4));ddq=sum(math.comb(2,i)*(1-t)**(2-i)*t**i*ddp[i] for i in range(3));speed=np.linalg.norm(dq,axis=1)
 if speed.min()<1e-5:return None
 k=(dq[:,0]*ddq[:,1]-dq[:,1]*ddq[:,0])/speed**3;s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
 return np.c_[q,np.unwrap(np.arctan2(dq[:,1],dq[:,0])),k,s]
class Expert:
 def __init__(self,state):
  self.path=None;self.index=0;self.phase="COURBE";self.controls=None;choices=[];self.longueur_droite_finale=0.
  direction=np.array([np.cos(GOAL[2]),np.sin(GOAL[2])])
  longitudinal=-float((state[:2]-GOAL[:2])@direction)
  maximum=max(.15,min(.50,.65*longitudinal))
  # Preferer le plus long segment final visible admissible. Le repli a 15 cm
  # conserve les departs proches que le professeur precedent savait traiter.
  lengths=sorted(set([maximum]+[d for d in [.50,.40,.30,.20,.15] if d<=maximum]),reverse=True)
  for length in lengths:
   stage=GOAL.copy();stage[:2]-=length*direction
   for a in [.15,.3,.5,.8,1.2]:
    for b in [.08,.15,.25,.4]:
     p=curve(state,stage,a,b)
     if p is None or abs(p[:,3]).max()>8:continue
     if (marge_frontale(p[:,:3]) < -CFG['tolerance_encombrement_m']).any():continue
     uv=project(p[::3,:3])
     if not np.isfinite(uv).all() or (uv<8).any() or (uv>SIZE-8).any():continue
     t=np.linspace(0,1,35);xy=stage[:2]+t[:,None]*length*direction;tail=np.c_[xy,np.full(35,GOAL[2]),np.zeros(35),p[-1,4]+t*length];p=np.vstack([p,tail[1:]])
     choices.append((p[-1,4]+.005*np.mean(p[:,3]**2),p,a,b))
   if choices:self.longueur_droite_finale=length;break
  if choices:
   _,self.path,a,b=min(choices,key=lambda x:x[0]);L=np.linalg.norm(stage[:2]-state[:2]);u0=np.array([np.cos(state[2]),np.sin(state[2])]);u1=direction
   self.controls=np.array([state[:2],state[:2]+a*L*u0,stage[:2]-2*b*L*u1,stage[:2]-b*L*u1,stage[:2]])
 def command(self,state,feedback):
  direction=np.array([np.cos(GOAL[2]),np.sin(GOAL[2])]);normal=np.array([-direction[1],direction[0]]);delta=state[:2]-GOAL[:2];longitudinal=-float(delta@direction);lateral=float(delta@normal);uv=project(state)[0]
  if np.sqrt(np.mean((uv-TARGET)**2))<6:return np.zeros(2)
  if np.linalg.norm(delta)<.32:
   # Asservissement visuel terminal du professeur ; aucune pose en entree du reseau.
   h=state[2];eps=.0001;states=np.tile(state,(3,1));states[1,:2]+=eps*np.array([np.cos(h),np.sin(h)]);states[2,2]+=eps
   pixels=project(states);J=np.c_[((pixels[1]-pixels[0])/eps).ravel(),((pixels[2]-pixels[0])/eps).ravel()]
   cmd=np.linalg.lstsq(J,-.8*(uv-TARGET).ravel(),rcond=None)[0]
   cmd[0]=max(0.,cmd[0]);return np.clip(cmd,[0,-.22],[.08,.22])
  if self.path is None:return np.zeros(2)
  p=self.path;indices=np.arange(self.index,min(self.index+20,len(p)));self.index=int(indices[np.argmin(np.linalg.norm(p[indices,:2]-state[:2],axis=1))]);remain=p[-1,4]-p[self.index,4];j=min(np.searchsorted(p[:,4],p[self.index,4]+.04),len(p)-1);ref=p[j];dx,dy=ref[:2]-state[:2];h=state[2];ex=np.cos(h)*dx+np.sin(h)*dy;ey=-np.sin(h)*dx+np.cos(h)*dy;eh=wrap(ref[2]-h)
  vref=min(.15,np.sqrt(max(0,2*.08*remain)),.18/max(abs(ref[3]),1e-4));v=np.clip(vref*np.cos(eh)+.6*ex,0,.15);w=np.clip(vref*ref[3]+1.1*eh+(2.5+1.8*vref)*ey,-.25,.25)
  return np.array([v,w])
