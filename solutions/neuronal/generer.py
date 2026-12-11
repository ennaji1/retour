"""Donnees de professeur : projection analytique calibree et dynamique numerique.
Ces trajectoires ne sont pas des images Gazebo. Les jeux Gazebo sont separes.
"""
import argparse,json,sys,time,hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import CFG,GOAL,TARGET,SIZE,project,features,integrate,wheel_feedback,wrap
from professeur import Expert,marge_frontale

def sample_pair(rng):
 x=rng.uniform(.75,3.);y=rng.uniform(0,1.5);jitter=rng.uniform(-.14,.14)
 result=[]
 for sign in [-1,1]:
  s=np.array([x,sign*y,0.]);s[2]=wrap(np.arctan2(-s[1],-s[0])-CFG['montage_camera_rpy_rad'][2]+sign*jitter);result.append(s)
 return result

def main():
 p=argparse.ArgumentParser();p.add_argument('--episodes',type=int,default=400);p.add_argument('--seed',type=int,default=912);p.add_argument('--sortie',default='professeur');p.add_argument('--augmentations',type=int,default=3);a=p.parse_args();rng=np.random.default_rng(a.seed)
 X=[];Y=[];groups=[];episodes=[];rejected=[];attempts=0;started=time.monotonic()
 while len(episodes)<a.episodes and attempts<a.episodes*10:
  attempts+=1
  for side,s in zip([-1,1],sample_pair(rng)):
   uv=project(s)[0]
   if not np.isfinite(uv).all() or (uv<10).any() or (uv>SIZE-10).any():rejected.append(dict(pair=attempts,side=side,reason='DEPART_HORS_IMAGE',pose=s.tolist()));continue
   teacher=Expert(s)
   if teacher.path is None:rejected.append(dict(pair=attempts,side=side,reason='PAS_DE_BEZIER_VISIBLE',pose=s.tolist()));continue
   initial=s.copy();feedback=np.zeros(2) if rng.random()<.5 else np.array([rng.uniform(.01,.10),rng.uniform(-.04,.04)])
   history=np.tile(feedback,(10,1));rows=[];stable=0;reason='TIMEOUT';trace=[]
   for step in range(500):
    if marge_frontale(s)[0] < -CFG['tolerance_encombrement_m']:
     reason='ENCOMBREMENT_PLAN_STATION';break
    uv=project(s)[0]
    if not np.isfinite(uv).all() or (uv<0).any() or (uv>SIZE).any():reason='HORS_IMAGE';break
    error=float(np.sqrt(np.mean((uv-TARGET)**2)));cmd=teacher.command(s,feedback);rows.append((features(uv,history),cmd.copy()))
    index=teacher.index;phase=teacher.phase
    for k in range(a.augmentations):
     q=s+np.r_[rng.normal(0,.008,2),rng.normal(0,.025)];v=project(q)[0]
     if not np.isfinite(v).all() or (v<3).any() or (v>SIZE-3).any():continue
     teacher.index=index;teacher.phase=phase;label=teacher.command(q,feedback);rows.append((features(v,history),label))
    teacher.index=index;teacher.phase=phase
    if step%5==0:trace.append(dict(pose=s.tolist(),commande=cmd.tolist(),rms_px=error))
    feedback=wheel_feedback(feedback,cmd,.2);s=integrate(s,feedback,.2);history=np.vstack([history[1:],feedback])
    stable=stable+1 if error<6 and abs(feedback[0])<.012 and abs(feedback[1])<.025 else 0
    if stable>=4:reason='CIBLE';break
   record=dict(episode=len(episodes),pair=attempts,side=side,depart=initial.tolist(),reason=reason,success=reason=='CIBLE',steps=step+1,erreur_finale_px=error if rows else None,points_controle=teacher.controls.tolist(),longueur_droite_finale_m=teacher.longueur_droite_finale,trace=trace)
   episodes.append(record)
   if reason=='CIBLE':
    for xx,yy in rows:X.append(xx);Y.append(yy);groups.append(attempts)
   if len(episodes)%20==0:print('Episodes',len(episodes),'reussites',sum(e['success'] for e in episodes),'lignes',len(X),'temps',round(time.monotonic()-started),flush=True)
   if len(episodes)>=a.episodes:break
 out=ROOT/'donnees'/a.sortie;out.mkdir(parents=True,exist_ok=True)
 pairs={}
 for ep in episodes:
  if ep['success']:pairs.setdefault(ep['pair'],set()).add(ep['side'])
 complete=[g for g,sides in pairs.items() if sides=={-1,1}]
 mask=np.isin(groups,complete)
 np.savez_compressed(out/'apprentissage.npz',X=np.array(X)[mask],Y=np.array(Y)[mask],groups=np.array(groups)[mask])
 (out/'episodes.json').write_text(json.dumps(dict(source='Projection analytique avec nouvelle K, dynamique numerique ; PAS Gazebo',professeur_sha256=hashlib.sha256((ROOT/'src/professeur.py').read_bytes()).hexdigest(),ordre_bezier=len(episodes[0]['points_controle'])-1 if episodes else None,paires_completes_retenues=len(complete),episodes_retenus=2*len(complete),lignes_retenues=int(mask.sum()),seed=a.seed,zone=CFG['zone_depart_essieu_m'],essais=episodes,refus=rejected,criteres='4 mesures stables, RMS cible <6 pixels, vitesses proches de zero',lignes=len(X)),indent=2))
 print('TERMINE',len(episodes),sum(e['success'] for e in episodes),len(X),flush=True)
if __name__=='__main__':main()
