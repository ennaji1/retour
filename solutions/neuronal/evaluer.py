"""Boucle fermee numerique et collecte de corrections supervisees, hors Gazebo."""
import argparse,json,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import *
from professeur import Expert,marge_frontale
from politique import Policy
from generer import sample_pair

def main():
 p=argparse.ArgumentParser();p.add_argument('--modele',default='modeles/imitation/modele.npz');p.add_argument('--episodes',type=int,default=120);p.add_argument('--seed',type=int,default=107);p.add_argument('--sans-residuel',action='store_true');p.add_argument('--professeur',action='store_true');p.add_argument('--etiqueter',action='store_true');p.add_argument('--sortie',default='evaluation');a=p.parse_args()
 rng=np.random.default_rng(a.seed);policy=None if a.professeur else Policy(ROOT/a.modele)
 if policy is not None and a.sans_residuel:policy.d={k:v for k,v in policy.d.items() if not k.startswith('residual_')}
 results=[];X=[];Y=[];G=[];starts=[]
 while len(starts)<a.episodes:starts.extend(sample_pair(rng))
 for ep,initial in enumerate(starts[:a.episodes]):
  s=initial.copy();expert=Expert(s);admissible=expert.path is not None;history=np.zeros((10,2));feedback=np.zeros(2);stable=0;trace=[];success=False;reason='TIMEOUT';last_error=None
  for step in range(450):
   if marge_frontale(s)[0] < -CFG['tolerance_encombrement_m']:reason='ENCOMBREMENT_PLAN_STATION';break
   c=project(s)[0]
   if not np.isfinite(c).all() or (c<0).any() or (c>SIZE).any():reason='HORS_IMAGE';break
   error=float(np.sqrt(np.mean((c-TARGET)**2)));last_error=error
   if a.professeur and not admissible:reason='AUCUNE_COURBE';break
   cmd=expert.command(s,feedback) if a.professeur else policy.command(c,history)
   if a.etiqueter and admissible:
    index=expert.index;phase=expert.phase;label=expert.command(s,feedback)
    X.append(features(c,history));Y.append(label);G.append(a.seed*10000+ep//2)
    # Corrections le long des visites du modele ; labels et actions restent distincts.
    if np.linalg.norm(expert.path[index,:2]-s[:2])>.08:cmd=.5*cmd+.5*label
   if error<8:cmd=np.zeros(2)
   trace.append(dict(pose=s.tolist(),coins=c.tolist(),commande=cmd.tolist(),encodeurs=feedback.tolist(),rms_px=error))
   feedback=wheel_feedback(feedback,cmd,.2);s=integrate(s,feedback,.2);history=np.vstack([history[1:],feedback])
   stable=stable+1 if error<8 and abs(feedback[0])<.012 and abs(feedback[1])<.025 else 0
   if stable>=4:success=True;reason='CIBLE';break
  results.append(dict(episode=ep,side=-1 if ep%2==0 else 1,depart=initial.tolist(),success=success,reason=reason,expert_admissible=admissible,erreur_finale_px=last_error,trace=trace))
  if ep%20==19:print(ep+1,'/',a.episodes,'reussites',sum(r['success'] for r in results),flush=True)
 out=ROOT/'donnees'/a.sortie;out.mkdir(parents=True,exist_ok=True);valid=[r for r in results if r['expert_admissible']]
 summary=dict(source='Projection analytique et dynamique numerique ; PAS Gazebo',modele=a.modele if policy else 'professeur',seed=a.seed,sans_residuel=a.sans_residuel,episodes=len(results),success=sum(r['success'] for r in results),admissible=len(valid),success_admissible=sum(r['success'] for r in valid),left=dict(total=len(results[::2]),success=sum(r['success'] for r in results[::2])),right=dict(total=len(results[1::2]),success=sum(r['success'] for r in results[1::2])),arret='supervision externe RMS image<8px, aucune correction de direction au modele evalue',resultats=results)
 (out/'resultats.json').write_text(json.dumps(summary,indent=2));print({k:v for k,v in summary.items() if k!='resultats'},flush=True)
 if X:np.savez_compressed(out/'apprentissage.npz',X=np.array(X),Y=np.array(Y),groups=np.array(G))
if __name__=='__main__':main()
