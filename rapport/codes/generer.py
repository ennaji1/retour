from pathlib import Path
import sys,json,argparse,time
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import *
from politique import features
p=argparse.ArgumentParser();p.add_argument('--episodes',type=int,default=512);p.add_argument('--sortie',type=Path,default=ROOT/'donnees/campagne_60');p.add_argument('--angle-max',type=float,default=30.);p.add_argument('--distance-min',type=float,default=1.);p.add_argument('--seed',type=int,default=114811);a=p.parse_args();rng=np.random.default_rng(a.seed)
n=a.episodes;s=starts(rng,n,a.angle_max)
while np.any(s[:,0]-GOAL[0]<a.distance_min):
 bad=s[:,0]-GOAL[0]<a.distance_min;s[bad]=starts(rng,int(bad.sum()),a.angle_max)
initial=s.copy();history=np.zeros((n,10,2));r=Ramp(n);done=np.zeros(n,bool);success=np.zeros(n,bool);loss=np.zeros(n,bool);X=[];Y=[];groups=[];states=[];lastfinish=np.zeros(n,int);maxR=np.linalg.norm(s[:,:2],axis=1);start=time.monotonic()
for step in range(2200):
 corners,depth=project(s);error=np.linalg.norm((corners-GOAL_CORNERS)*SIZE,axis=2).max(1);new=(error<=20)&~done;success|=new;lastfinish[new]=step;done|=new
 visible=(corners.min((1,2))>.002)&(corners.max((1,2))<.998)&(depth.min(1)>.02);loss|=~visible&~done
 cmd,_=teacher(s,history);cmd[done]=0
 ids=np.flatnonzero(~done&visible)
 if step%2==0 and len(ids):
  noisy=corners[ids]+rng.normal(0,.12,corners[ids].shape)/SIZE
  X.append(features(noisy,GOAL_CORNERS,history[ids]));Y.append(cmd[ids].astype(np.float32));groups.append(ids.copy());states.append(s[ids].astype(np.float32))
 sent=r.step(cmd);sent[done]=0;s=integrate(s,sent[:,0],sent[:,1]);history=np.concatenate((history[:,1:],sent[:,None]),axis=1);maxR=np.maximum(maxR,np.linalg.norm(s[:,:2],axis=1))
 if step%200==0:print('Pas',step,'arrivees',int(success.sum()),flush=True)
 if done.all():break
x=np.concatenate(X);y=np.concatenate(Y);g=np.concatenate(groups);st=np.concatenate(states)
# Ancrer le comportement dans le voisinage de l'objectif sans charger aucun poids.
m=12000;near=np.c_[rng.uniform(GOAL[0],GOAL[0]+.17,m),rng.normal(0,.003,m),np.pi+rng.normal(0,.015,m)];hist=rng.normal(0,.02,(m,10,2));pc,z=project(near);target,_=teacher(near,hist)
x=np.r_[x,features(pc,GOAL_CORNERS,hist)];y=np.r_[y,target.astype(np.float32)];g=np.r_[g,np.arange(m)//20+n];st=np.r_[st,near.astype(np.float32)]
# Ancrages exacts de la cible avec divers historiques, comme dans la premiere chaine.
anchor=5000;hist=rng.normal(0,.04,(anchor,10,2));pc=np.broadcast_to(GOAL_CORNERS,(anchor,4,2));x=np.r_[x,features(pc,GOAL_CORNERS,hist)];y=np.r_[y,np.zeros((anchor,2),np.float32)];g=np.r_[g,np.arange(anchor)//20+n+10000];st=np.r_[st,np.broadcast_to(GOAL,(anchor,3))]
folder=a.sortie;folder.mkdir(parents=True,exist_ok=True);np.savez_compressed(folder/'demonstrations.npz',X=x,Y=y,groups=g,states=st,goal=GOAL_CORNERS)
results=[{'episode':i,'initial':initial[i].tolist(),'arrivee':bool(success[i]),'sortie_projection':bool(loss[i]),'temps_sim_s':float(lastfinish[i]*.1),'distance_origine_max_m':float(maxR[i])} for i in range(n)]
(folder/'episodes_cinematiques.json').write_text(json.dumps(results,indent=2));meta={'source':'projections numeriques et cinematique; pas des images Gazebo','seed':a.seed,'episodes':n,'arrivees':int(success.sum()),'episodes_sortie_projection':int(loss.sum()),'seuil_arret_px':20,'v_professeur_max_m_s':.25,'v_professeur_min_avance_m_s':.03,'v_max_m_s':float(y[:,0].max()),'v_min_m_s':float(y[:,0].min()),'distance_longitudinale_depart_m':[a.distance_min,3.-GOAL[0]],'lateral_max_m':2.,'definition_distance':'meme tirage que le modele de reference','rows':len(x),'angle_initial_max_deg':a.angle_max,'definition_angle':'position robot vers point alignement par rapport a la normale; pas angle camera-marqueur','history':'dix commandes envoyees; plus ancien vers plus recent','labels':'commandes demandees avant rampe coordonnee','temps_calcul_s':time.monotonic()-start,'poids_anciens_utilises':False,'groupes':'un groupe par depart independant; aucune symetrie'};(folder/'demonstrations.json').write_text(json.dumps(meta,indent=2));print(json.dumps(meta),flush=True)
