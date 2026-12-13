from pathlib import Path
import sys,json,argparse,hashlib
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import *
from politique import Policy,HybridPolicy,features
p=argparse.ArgumentParser();p.add_argument('modele',type=Path);p.add_argument('--seed',type=int,default=817331);p.add_argument('--n',type=int,default=200);p.add_argument('--guard-v',type=float,default=.006);p.add_argument('--guard-w',type=float,default=.008);p.add_argument('--hybride',action='store_true');p.add_argument('--dagger',action='store_true');p.add_argument('--tolerance-px',type=float,default=20.);p.add_argument('--angle-max',type=float,default=30.);p.add_argument('--distance-min',type=float,default=1.);a=p.parse_args();rng=np.random.default_rng(a.seed);n=a.n;policy=(HybridPolicy if a.hybride else Policy)(a.modele);s=starts(rng,n,a.angle_max);
while np.any(s[:,0]-GOAL[0]<a.distance_min):
 bad=s[:,0]-GOAL[0]<a.distance_min;s[bad]=starts(rng,int(bad.sum()),a.angle_max)
initial=s.copy();
if a.hybride:policy.guard_tolerance=np.array([a.guard_v,a.guard_w])
h=np.zeros((n,10,2));r=Ramp(n);done=np.zeros(n,bool);reason=np.full(n,'timeout',dtype='U30');stable=np.zeros(n,int);X=[];Y=[];groups=[];finish=np.zeros(n);firstbad=np.full(n,-1);vmin=0.;vmax=0.;maxR=np.linalg.norm(s[:,:2],axis=1)
for step in range(1800):
 corners,z=project(s);error=np.linalg.norm((corners-GOAL_CORNERS)*SIZE,axis=2).max(1);stable=np.where(error<=a.tolerance_px,stable+1,0);arrive=(stable>=5)&~done;reason[arrive]='arrivee';finish[arrive]=step*.1;done|=arrive
 visible=(corners.min((1,2))>0)&(corners.max((1,2))<1)&(z.min(1)>.02);bad=~visible&~done;firstbad[(firstbad<0)&bad]=step;reason[bad]='sortie_projection';done|=bad
 obs=features(corners,GOAL_CORNERS,h);cmd=policy.guarded(corners,h,GOAL_CORNERS) if a.hybride else policy.raw(obs);cmd[error<=a.tolerance_px]=0
 if a.dagger and step%2==0:
  ids=np.flatnonzero(~done);expert,_=teacher(s,h);X.append(obs[ids]);Y.append(expert[ids].astype(np.float32));groups.append(ids.copy())
 vmin=min(vmin,float(cmd[:,0].min()));vmax=max(vmax,float(cmd[:,0].max()));assert vmin>=0 and vmax<=.250001
 cmd[done]=0;sent=r.step(cmd);sent[done]=0;s=integrate(s,sent[:,0],sent[:,1]);h=np.concatenate((h[:,1:],sent[:,None]),axis=1);maxR=np.maximum(maxR,np.linalg.norm(s[:,:2],axis=1))
 if step%300==0:print('evaluation',step,'termines',int(done.sum()),'arrives',int((reason=='arrivee').sum()),flush=True)
 if done.all():break
out=a.modele.parent/('evaluation_hybride' if a.hybride else 'evaluation_cinematique');out.mkdir(exist_ok=True);res=[{'episode':i,'initial':initial[i].tolist(),'reason':reason[i],'final':s[i].tolist(),'error_px':float(error[i]),'time_s':float(finish[i]),'max_radius':float(maxR[i])} for i in range(n)];(out/f'episodes_{a.seed}.json').write_text(json.dumps(res,indent=2));summary={'model_sha256':hashlib.sha256(a.modele.read_bytes()).hexdigest(),'policy_sha256':hashlib.sha256((ROOT/'src/politique.py').read_bytes()).hexdigest(),'geometry_sha256':hashlib.sha256((ROOT/'src/geometrie.py').read_bytes()).hexdigest(),'guard_tolerance':[a.guard_v,a.guard_w],'angle_max_depart_deg':a.angle_max,'tolerance_px':a.tolerance_px,'distance_min_longitudinale_m':a.distance_min,'seed':a.seed,'n':n,'raisons':{k:int((reason==k).sum()) for k in np.unique(reason)},'hybride':a.hybride,'proportion_supervision':policy.guard_count/max(policy.calls,1) if a.hybride else None,'v_min_commandee':vmin,'v_max_commandee':vmax,'correction_geometrique':a.hybride,'source':'cinematique et projection numerique, pas Gazebo'};(out/f'synthese_{a.seed}.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)
if a.dagger:np.savez_compressed(out/'dagger.npz',X=np.concatenate(X),Y=np.concatenate(Y),groups=np.concatenate(groups))
