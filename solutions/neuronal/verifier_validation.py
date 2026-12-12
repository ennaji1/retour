"""Controle independant de la serie Gazebo, des images et des empreintes."""
from pathlib import Path
import argparse,json,hashlib
ROOT=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('dossier',type=Path);a=p.parse_args();folder=a.dossier
rows=json.loads((folder/'episodes.json').read_text());cfg=json.loads((folder/'configuration.json').read_text());issues=[]
last=rows[-30:]
if len(last)!=30 or not all(r['success'] and r['raison']=='CIBLE' for r in last):issues.append('Pas encore 30 reussites consecutives')
if len(last)>1 and any(b['episode']!=a['episode']+1 for a,b in zip(last,last[1:])):issues.append('Serie non contigue')
if cfg['pose_monde_entree_controle']:issues.append('Controle utilisant pose monde')
for name,digest in cfg['sha256_sources'].items():
 f=ROOT/name
 if hashlib.sha256(f.read_bytes()).hexdigest()!=digest:issues.append('Source modifiee: '+name)
model=ROOT/cfg['arguments']['modele']
if hashlib.sha256(model.read_bytes()).hexdigest()!=cfg['sha256_poids']:issues.append('Poids modifies')
images={}
for r in last:
 ep=r['episode']
 for name in [f'depart_{ep:03d}.png',f'ensemble_depart_{ep:03d}.png',f'arrivee_{ep:03d}_CIBLE.png',f'ensemble_arrivee_{ep:03d}.png']:
  f=folder/name
  if not f.exists():issues.append('Image absente: '+name)
  else:images[name]=hashlib.sha256(f.read_bytes()).hexdigest()
 trace=[json.loads(l) for l in (folder/f'trace_{ep:03d}.jsonl').read_text().splitlines()]
 if len(trace)<5 or not all(v['erreur_max_px']<3 for v in trace[-5:]):issues.append('Critere image non tenu: '+str(ep))
 if trace and (abs(trace[-1]['encodeurs'][0])>=.012 or abs(trace[-1]['encodeurs'][1])>=.04):issues.append('Critere vitesse non tenu: '+str(ep))
report={'valide':not issues,'nombre_essais_total':len(rows),'premier_episode_serie':last[0]['episode'] if last else None,'dernier_episode_serie':last[-1]['episode'] if last else None,'consecutifs':30 if not issues else None,'issues':issues,'sha256_modele':cfg['sha256_poids'],'sha256_images':images,'symetrie':False}
(folder/'verification_independante.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k!='sha256_images'},indent=2))
raise SystemExit(bool(issues))
