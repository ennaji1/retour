"""Politique neuve : quatre coins relatifs a la cible et dix commandes passees."""
import numpy as np
SCALE=np.array([.20,.20],np.float32);HISTORY_SCALE=np.array([.30,.30],np.float32)
def features(corners,goal,history):
 p=np.asarray(corners);g=np.asarray(goal);h=np.asarray(history);single=p.ndim==2
 if single:p=p[None];h=h[None]
 z=np.concatenate((((p-g)/np.maximum(np.ptp(g,axis=-2),.01)).reshape(len(p),8),(h[:,::-1]/HISTORY_SCALE).reshape(len(p),20)),axis=1).astype(np.float32)
 return z[0] if single else z
def expand(x,pose=False):
 x=np.atleast_2d(x);p=x[:,:8].reshape(-1,4,2)+np.array([[-.5,-.5],[.5,-.5],[.5,.5],[-.5,.5]])
 left=np.linalg.norm(p[:,3]-p[:,0],axis=1);right=np.linalg.norm(p[:,2]-p[:,1],axis=1);width=np.linalg.norm(p[:,1]-p[:,0],axis=1)
 basic=np.c_[x,p.mean(1),np.log(np.maximum((left+right)/2,.02)),(right-left)/np.maximum(right+left,.01)/np.maximum(width,.015)].astype(np.float32)
 if not pose:return basic
 from geometrie import GOAL_CORNERS,GOAL,PX,F,PP,SIZE,BX
 # Pose VISUELLE derivee des quatre coins dans la camera canonique calibree.
 # Ni position monde mesuree ni etat de Gazebo ne sont lus ici.
 pc=x[:,:8].reshape(-1,4,2)*np.ptp(GOAL_CORNERS,axis=0)+GOAL_CORNERS
 state=visual_state(pc);xx,yy,hh=state.T;r=np.hypot(xx-PX,yy);phi=np.arctan2(yy,xx-PX);delta=np.arctan2(np.sin(np.arctan2(-yy,PX-xx)-hh),np.cos(np.arctan2(-yy,PX-xx)-hh));psi=np.arctan2(np.sin(hh-np.pi),np.cos(hh-np.pi));D=xx-GOAL[0];beta=np.arctan2(abs(yy),np.maximum(D,1e-5));g=np.minimum(np.deg2rad(23),np.deg2rad(31.5)-np.arctan2(.075,np.maximum(r-BX,.05))-np.deg2rad(4));g=np.maximum(g,np.deg2rad(8));required=np.arctan2(abs(phi),np.maximum(np.log(np.maximum(r/.75,1.001)),.001))
 physical=np.c_[D,yy,psi,np.log(np.maximum(r,.05)),phi,delta,required,g,beta,(required-g),np.sign(yy)]
 return np.nan_to_num(np.c_[basic,np.clip(physical,-20,20)],nan=0.,posinf=20.,neginf=-20.).astype(np.float32)
def visual_state(pc):
 from geometrie import PX,F,FY,PP,SIZE,BX
 from projection import RBC,A,CFG
 p=np.asarray(pc);single=p.ndim==2
 if single:p=p[None]
 # Des rayons optiques calibres vers une camera virtuelle horizontale, au meme centre.
 q=np.concatenate(((p*SIZE-PP)/np.array([F,FY]),np.ones((*p.shape[:2],1))),axis=2)
 q=q@(A@RBC@A.T).T
 u=q[:,:,:2]/q[:,:,2:3]
 zl=.1/np.maximum(u[:,3,1]-u[:,0,1],1e-5);zr=.1/np.maximum(u[:,2,1]-u[:,1,1],1e-5)
 ll=-u[:,[0,3],0].mean(1)*zl;lr=-u[:,[1,2],0].mean(1)*zr
 heading=np.pi/2-np.arctan2(lr-ll,zr-zl);forward=(zl+zr)/2+BX;left=(ll+lr)/2
 tag_y=-CFG['marqueur_position_m'][1]
 state=np.c_[PX-np.cos(heading)*forward+np.sin(heading)*left,tag_y-np.sin(heading)*forward-np.cos(heading)*left,np.arctan2(np.sin(heading),np.cos(heading))]
 return state[0] if single else state
class Policy:
 def __init__(self,path):
  d=np.load(path,allow_pickle=False);self.d={k:d[k] for k in d.files};self.last_raw_command=None
 def branch(self,z,prefix):
  h=np.clip((z-self.d[prefix+'mean'])/self.d[prefix+'std'],-12,12)
  for i in range(4 if prefix=='base_' else 3):
   h=h@self.d[prefix+f'w{i}'].T+self.d[prefix+f'b{i}']
   if i<(3 if prefix=='base_' else 2):h=np.tanh(h)
  return h*SCALE
 def raw(self,x):
  a=np.atleast_2d(x)
  if 'phase_mean' in self.d:
   out=phase_outputs(self.d,a)
   if bool(self.d.get('forward_only',False)):
    mode=out[:,[0,1,3]].argmax(1);v=float(self.d.get('v_max',.15))/(1+np.exp(-np.clip(out[:,4],-30,30)));w=np.clip(out[:,5]*.2,-.20,.20)
    return np.c_[np.where(mode==2,v,0.),np.where(mode==0,0.,w)]
   return decode_phase(out)
  z=expand(a,pose=bool(self.d.get('feature_version',1)==2));cmd=self.branch(z,'base_')
  if 'delta_mean' in self.d:cmd+=self.branch(np.c_[z,cmd/SCALE],'delta_')
  return np.clip(cmd,[-.18,-.20],[.20,.20])
 def predict(self,corners,history,goal):
  cmd=self.raw(features(corners,goal,history))[0];self.last_raw_command=cmd.copy();return cmd


class HybridPolicy(Policy):
 """Reseau et supervision geometrique issue des coins; aucune symetrie."""
 def __init__(self,path):super().__init__(path);self.reset_estimator()
 def reset_estimator(self):self.guard_count=0;self.calls=0;self.last_guard=False;self.filtered_state=None;self.dt=.1
 def guarded(self,corners,history,goal):
  from geometrie import teacher
  p=np.asarray(corners);single=p.ndim==2
  if single:p=p[None];history=np.asarray(history)[None]
  raw=self.raw(features(p,goal,history));state=visual_state(p)
  # En mode unitaire (camera Gazebo/reelle), regulariser la pose par la
  # propagation encodeurs, puis ajuster les huit pixels avec le montage connu.
  # En evaluation numerique vectorisee sans bruit, l'inverse exact suffit.
  if single:
   from scipy.optimize import least_squares
   from geometrie import integrate,project,wrap,SIZE
   previous=None if self.filtered_state is None else integrate(self.filtered_state,history[:,-1,0],history[:,-1,1],self.dt)[0]
   initial=state[0] if previous is None else previous
   height=float(np.ptp(p[0,:,1])*SIZE[1]);prior_sigma=np.clip(.03*(height/100)**2,.008,.15)
   def residual(s):
    pixels=((project(s)[0][0]-p[0])*SIZE).ravel()
    return pixels if previous is None else np.r_[pixels,wrap(s[2]-previous[2])/prior_sigma]
   fit=least_squares(residual,initial,loss='soft_l1',f_scale=1.,max_nfev=20)
   state=fit.x[None];self.filtered_state=state.copy()
  reference,_=teacher(state,history,observation=p,target=goal)
  if bool(self.d.get("forward_only",False)) and np.any(reference[:,0]<0):raise RuntimeError("Correcteur incompatible : recul interdit")
  from geometrie import SIZE
  error=np.linalg.norm((p-goal)*SIZE,axis=2).max(1);margin=np.minimum(p[:,:,0].min(1),1-p[:,:,0].max(1))
  guard=np.any(abs(raw-reference)>np.array([.006,.008]),axis=1)|(error<30)|(margin<.18)
  self.last_guard=bool(guard[0]) if single else guard;self.calls+=len(p);self.guard_count+=int(guard.sum());self.last_raw_command=raw[0] if single else raw
  out=np.where(guard[:,None],reference,raw)
  return out[0] if single else out
 def predict(self,corners,history,goal):return self.guarded(corners,history,goal)

def phase_outputs(data,x):
 """Logits de manoeuvre et commandes : base puis correction apprise."""
 z=expand(x,pose=True);h=np.clip((z-data['phase_mean'])/data['phase_std'],-12,12)
 for i in range(4):
  h=h@data[f'phase_w{i}'].T+data[f'phase_b{i}']
  if i<3:h=np.tanh(h)
 if 'phase_delta_mean' in data:
  zz=np.c_[z,h];v=np.clip((zz-data['phase_delta_mean'])/data['phase_delta_std'],-12,12)
  for i in range(3):
   v=v@data[f'phase_delta_w{i}'].T+data[f'phase_delta_b{i}']
   if i<2:v=np.tanh(v)
  h+=v
 return h

def decode_phase(outputs):
 mode=outputs[:,:4].argmax(1);v=outputs[:,4]*.2;w=outputs[:,5]*.2
 v=np.where(mode<2,0.,np.where(mode==2,-np.clip(abs(v),.006,.18),np.clip(abs(v),.006,.20)))
 w=np.where(mode==0,0.,np.clip(w,-.20,.20));return np.c_[v,w]

