"""Geometrie plane, projection et loi de reference. Source de pose explicite dans les appelants."""
import numpy as np
from projection import CFG, project as project_world
BX=.17;TRACK=.515;SIZE=np.array(CFG['resolution'],float);F=CFG['K'][0][0];FY=CFG['K'][1][1];PP=np.array([CFG['K'][0][2],CFG['K'][1][2]])
PX=0.;GOAL=np.array([CFG['marqueur_position_m'][0],0.,np.pi])
def wrap(x):return np.arctan2(np.sin(x),np.cos(x))
def world_states(states):
 s=np.atleast_2d(states).copy();s[:,0]=GOAL[0]-s[:,0];s[:,1]*=-1;s[:,2]=wrap(s[:,2]-np.pi);return s
def project(states):return project_world(world_states(states))
def integrate(s,v,w,dt=.1):
 s=np.atleast_2d(s).copy();a=s[:,2];b=a+w*dt;small=np.abs(w)<1e-7;safe=np.where(small,1.,w);s[:,0]+=np.where(small,v*dt*np.cos(a),v/safe*(np.sin(b)-np.sin(a)));s[:,1]+=np.where(small,v*dt*np.sin(a),v/safe*(np.cos(a)-np.cos(b)));s[:,2]=wrap(b);return s
GOAL_CORNERS=project(GOAL)[0][0]
def teacher(states,history,goal=GOAL,observation=None,target=None):
 """Loi de reference : pose vraie pour etiquetage, pose visuelle pour supervision."""
 s=np.atleast_2d(states);h=np.asarray(history);x,y,heading=s.T;D=x-goal[0];beta=np.arctan2(abs(y),np.maximum(D,1e-5));bearing=np.arctan2(-y,PX-x);delta=wrap(bearing-heading);r=np.hypot(x-PX,y)
 # Spirale a angle de visee constant, avec recul prealable si la visee
 # necessaire depasse le champ. L'enseignant utilise la pose pour les etiquettes.
 phi=np.arctan2(y,x-PX);rg=.75
 g=np.minimum(np.deg2rad(21),np.deg2rad(31.5)-np.arctan2(.075,np.maximum(r-BX,.05))-np.deg2rad(4));g=np.maximum(g,np.deg2rad(8))
 required=np.arctan2(abs(phi),np.maximum(np.log(np.maximum(r/rg,1.001)),.001))
 back=(required>g-np.deg2rad(1))|((h[:,-1,0]<-.01)&(required>g-np.deg2rad(5)))
 near=(abs(D)<.12)&(abs(y)<.008)
 back &= ~near
 wanted=np.sign(y)*np.where(back,g,-required)
 v=np.where(back,-.16,np.clip(.5*(r-rg),.008,.18))
 v=np.where(abs(wrap(delta-wanted))>.10,0.,v)
 w=v/np.maximum(r,.1)*np.sin(delta)+1.2*wrap(delta-wanted)
 # Dans le cone favorable : professeur cubique de la premiere chaine.
 cubic=((beta<np.deg2rad(18))|((h[:,-1,0]>.001)&(beta<np.deg2rad(30))))&(D>.06)
 psi=wrap(heading-goal[2]);slope=np.tan(np.clip(psi,-.65,.65));safeD=np.maximum(D,.04);curv=(6*y/safeD**2-4*slope/safeD)/(1+slope*slope)**1.5
 cubic &= ((abs(curv)<4.)|(abs(y)<.003))&(abs(psi)<.65)
 # Verifier toute la cubique, pas seulement sa courbure a l'origine.
 # Cette verification utilise la pose de l'appelant : vraie pour l'etiquetage,
 # estimee exclusivement depuis les coins pour la supervision image.
 ids=np.flatnonzero(cubic)
 if len(ids):
  dd=D[ids,None];q=np.linspace(0,1,33)[None,:];xi=dd*q;mm=slope[ids,None];yy=y[ids,None]
  aa=(2*yy-mm*dd)/dd**3;bb=(2*mm*dd-3*yy)/dd**2
  path_y=yy-mm*xi+bb*xi**2+aa*xi**3;dy=-mm+2*bb*xi+3*aa*xi**2;ddy=2*bb+6*aa*xi
  path_x=x[ids,None]-xi;path_h=np.arctan2(dy,-np.ones_like(dy))
  ppv,zzv=project(np.stack((path_x,path_y,path_h),axis=-1).reshape(-1,3));ppv=ppv.reshape(len(ids),33,4,2);zzv=zzv.reshape(len(ids),33,4)
  margin=np.full(len(ids),.015)
  accepted=(ppv.min((1,2,3))>margin)&(ppv.max((1,2,3))<1-margin)&(zzv.min((1,2))>.03)&(abs(ddy/(1+dy*dy)**1.5).max(1)<4.)
  cubic[ids]=accepted
 vf=np.minimum(.12,np.minimum(np.maximum(.008,.5*D),.12/np.maximum(abs(curv),.001)));wf=np.clip(vf*curv,-.12,.12)
 v=np.where(cubic,vf,v);w=np.where(cubic,wf,w)
 # Ralentissement longitudinal valable dans TOUTES les phases avant.
 # Anticiper le freinage meme si les seuils de transition Bezier fluctuent.
 v=np.where(v>0,np.minimum(v,np.clip(.5*np.maximum(D,0),.006,.15)),np.maximum(v,-.12))
 # Terminal PBVS depuis la pose du professeur (sera imite depuis les coins).
 near=(abs(D)<.12)&(abs(y)<.008)&~back
 # linearise le robot a la cible : lateral stabilise par cap et distance.
 pp,zz=project(s);pp=pp if observation is None else np.asarray(observation);target=GOAL_CORNERS if target is None else np.asarray(target);xx=(pp[:,:,0]*SIZE[0]-PP[0])/F;yy=(pp[:,:,1]*SIZE[1]-PP[1])/F;zz=np.maximum(zz,.05)
 eps=1e-5
 forward=s.copy();forward[:,:2]+=eps*np.c_[np.cos(s[:,2]),np.sin(s[:,2])]
 turned=s.copy();turned[:,2]+=eps
 J=np.stack((((project(forward)[0]-project(s)[0])*SIZE/eps).reshape(-1,8),((project(turned)[0]-project(s)[0])*SIZE/eps).reshape(-1,8)),axis=2)
 err=((pp-target)*SIZE).reshape(-1,8);jt=J.transpose(0,2,1);normal=jt@J+np.eye(2)*1e-5;sol=np.linalg.solve(normal,(-.7*(jt@err[:,:,None])))[:,:,0]
 vn=np.clip(sol[:,0],-.04,.06);wn=np.clip(sol[:,1],-.22,.22)
 v=np.where(near,vn,v);v=np.where(v>0,np.minimum(v,np.clip(.5*np.maximum(D,0),.006,.15)),v);w=np.where(near,wn,w)
 p,z=project(s);p=p if observation is None else np.asarray(observation);error=np.linalg.norm((p-target)*SIZE,axis=2).max(1)
 v=np.where((abs(v)>.0001)&(abs(v)<.006),np.sign(v)*.006,v)
 at=error<2.;v=np.where(at,0,v);w=np.where(at,0,w)
 return np.stack((v,np.clip(w,-.20,.20)),1),back
class Ramp:
 def __init__(self,n):self.wheels=np.zeros((n,2))
 def step(self,cmd,dt=.1):
  target=cmd[:,[0]]+cmd[:,[1]]*np.array([[-TRACK/2,TRACK/2]])
  reversing=np.any((target*self.wheels<0)&(abs(self.wheels)>1e-6),axis=1)
  target[reversing]=0.
  limit=np.where(abs(target)>abs(self.wheels),.12,.08)*dt;diff=target-self.wheels
  alpha=np.minimum(1.,np.min(limit/np.maximum(abs(diff),1e-12),axis=1))
  self.wheels+=alpha[:,None]*diff;self.wheels[abs(self.wheels)<1e-7]=0.
  return np.c_[self.wheels.mean(1),(self.wheels[:,1]-self.wheels[:,0])/TRACK]

def starts(rng,n,angle_max=60.):
    out=[]
    while len(out)<n:
        D=rng.uniform(.15,3.-GOAL[0]);beta=rng.uniform(-np.deg2rad(angle_max),np.deg2rad(angle_max));y=D*np.tan(beta)
        if abs(y)>2.:continue
        h=wrap(np.arctan2(-y,-(GOAL[0]+D))+rng.uniform(-.06,.06))
        state=[GOAL[0]+D,y,h];p,z=project(state)
        if p.min()>.015 and p.max()<.985 and z.min()>.03:out.append(state)
    return np.array(out)
