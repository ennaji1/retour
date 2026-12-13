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
 """Professeur cubique, avance et rotation uniquement, sans repli de recul."""
 s=np.atleast_2d(states);x,y,heading=s.T;D=x-goal[0];psi=wrap(heading-goal[2]);dd=np.maximum(D,.04)
 slope=np.tan(np.clip(psi,-1.,1.));curv=(6*y/dd**2-4*slope/dd)/(1+slope*slope)**1.5
 v=np.minimum(.25,np.minimum(.28*np.maximum(D,0),.18/np.maximum(abs(curv),.001)))
 w=v*curv
 # Aligner le cap final pendant l'approche asymptotique, sans reculer.
 terminal=(D<.025)&(abs(y)<.01)
 w=np.where(terminal,-.9*psi,w)
 # Pour une orientation initiale incompatible, se reorienter sans translation.
 desired=wrap(np.pi+np.arctan2(y,np.maximum(D,.03)))
 errheading=wrap(desired-heading);rotate=(abs(errheading)>.35)&(D>.15) # tourner seulement si le cap vers le trajet est incompatible
 v=np.where(rotate,0.,v);w=np.where(rotate,1.2*errheading,w)
 p,z=project(s);p=p if observation is None else np.asarray(observation);target=GOAL_CORNERS if target is None else np.asarray(target)
 error=np.linalg.norm((p-target)*SIZE,axis=2).max(1)
 # Correction de visibilite progressive, sans phase de recul : ralentir
 # AVANT le bord, orienter vers l'interieur, puis rendre progressivement
 # la main a la cubique. Les coins observes restent la seule mesure image.
 left=p[:,:,0].min(1);right=p[:,:,0].max(1)
 rl=np.clip((.22-left)/.12,0.,1.);rr=np.clip((right-.78)/.12,0.,1.)
 risk=np.maximum(rl,rr)
 # Correction visuelle finale : annuler les erreurs des huit pixels, pas
 # imposer yaw=0 a une pose qui garde un decalage lateral. Jacobien numerique
 # de la meme projection calibree ; aucune pose monde mesuree au deploiement.
 eps=.001
 pv,_=project(integrate(s,np.ones(len(s)),np.zeros(len(s)),eps))
 pw,_=project(integrate(s,np.zeros(len(s)),np.ones(len(s)),eps))
 nominal,_=project(s)
 J=np.stack([((pv-nominal)*SIZE/eps).reshape(len(s),8),((pw-nominal)*SIZE/eps).reshape(len(s),8)],axis=2)
 e=((p-target)*SIZE).reshape(len(s),8)
 servo=-.8*np.einsum('nij,nj->ni',np.linalg.pinv(J),e)
 near=(D<.18)&(error<400)
 v=np.where(near,np.minimum(v,np.clip(servo[:,0],0,.12)),v)
 w=np.where(near,np.clip(servo[:,1],-.2,.2),w)
 v=np.where(v>0,np.maximum(v,np.where(near,.02,.03)),0.) # correction finale apprise distincte de la croisiere
 # Anticiper le freinage avant la cible. La rampe limite la deceleration
 # a 0.08 m/s² : une demande finale a 0.12 m/s peut parcourir 9 cm avant
 # l'arret. Borner la vitesse par la distance restante, avec 0.2 s de
 # reaction et 8 mm de marge, AVANT d'entrer dans la zone d'arret visuelle.
 # Resoudre v*tau + v²/(2*a) <= distance disponible.
 a_brake=.08;tau=.2;available=np.maximum(D-.008,0.)
 brake_speed=np.sqrt((a_brake*tau)**2+2*a_brake*available)-a_brake*tau
 v=np.where(D<.30,np.minimum(v,brake_speed),v)
 # La preservation du champ passe apres tout plancher et apres le servo.
 v=v*(1-risk)
 w=(1-risk)*w+.20*(rl-rr)
 at=error<=20.;v=np.where(at,0.,v);w=np.where(at,0.,w)
 return np.c_[np.clip(v,0.,.25),np.clip(w,-.20,.20)],np.zeros(len(s),bool)
class Ramp:
 def __init__(self,n):self.wheels=np.zeros((n,2))
 def step(self,cmd,dt=.1):
  target=cmd[:,[0]]+cmd[:,[1]]*np.array([[-TRACK/2,TRACK/2]])
  reversing=(target*self.wheels<0)&(abs(self.wheels)>1e-6)
  target=np.where(reversing,0.,target)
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
