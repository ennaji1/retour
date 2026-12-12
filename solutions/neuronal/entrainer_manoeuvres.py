"""Base neuve avec choix de manoeuvre, puis residuel appris sur ses erreurs."""
from pathlib import Path
import argparse,sys,json,time,hashlib
import numpy as np
import torch
from torch import nn
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from politique import expand,phase_outputs,decode_phase,Policy
p=argparse.ArgumentParser();p.add_argument('--dataset',type=Path,default=ROOT/'donnees/campagne_60/demonstrations.npz');p.add_argument('--extra',type=Path);p.add_argument('--source',type=Path);p.add_argument('--epochs',type=int,default=260);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
torch.set_num_threads(2);torch.manual_seed(606011);rng=np.random.default_rng(606011);start=time.monotonic();d=np.load(a.dataset);x=d['X'];y=d['Y'];groups=d['groups'];goal=d['goal']
if a.extra:
 q=np.load(a.extra);x=np.r_[x,q['X']];y=np.r_[y,q['Y']];groups=np.r_[groups,q['groups']+100000]
ug=np.unique(groups);rng.shuffle(ug);val=np.isin(groups,ug[:max(1,len(ug)//8)]);tr=np.flatnonzero(~val);vi=np.flatnonzero(val);source=Policy(a.source) if a.source else None
z=expand(x,pose=True);mz=z.copy()
if source:
 b=phase_outputs(source.d,x);mb=b.copy();z=np.c_[z,b];mz=np.c_[mz,mb]
else:b=np.zeros((len(x),6),np.float32);mb=b.copy()
mean=np.r_[z[tr],mz[tr]].mean(0);std=np.maximum(np.r_[z[tr],mz[tr]].std(0),.01)
shape=[len(mean),128,64,6] if source else [len(mean),128,128,64,6];layers=nn.ModuleList([nn.Linear(u,v) for u,v in zip(shape[:-1],shape[1:])])
if source:nn.init.zeros_(layers[-1].weight);nn.init.zeros_(layers[-1].bias)
xt=torch.tensor(np.clip((z-mean)/std,-12,12),dtype=torch.float32);mt=torch.tensor(np.clip((mz-mean)/std,-12,12),dtype=torch.float32);bt=torch.tensor(b,dtype=torch.float32);mbt=torch.tensor(mb,dtype=torch.float32);yt=torch.tensor(y/.2,dtype=torch.float32)
mode=np.where(y[:,0]<-.0001,2,np.where(y[:,0]>.0001,3,np.where(abs(y[:,1])>.0001,1,0)));ct=torch.tensor(mode,dtype=torch.long)
def branch(v):
 for i,l in enumerate(layers):
  v=l(v)
  if i<len(layers)-1:v=torch.tanh(v)
 return v
sign=torch.tensor([1.,1.,1.,1.,1.,-1.])
def pred(ids):return branch(xt[ids])+bt[ids]
opt=torch.optim.AdamW(layers.parameters(),lr=.0007 if not source else .0004,weight_decay=1e-6);best=1e9;saved=None;bad=0;curve=[]
# Echantillonnage equilibre des manoeuvres, sans enlever les instants difficiles.
bins=[tr[mode[tr]==i] for i in range(4)]
for epoch in range(a.epochs):
 for step in range(80):
  ids=np.concatenate([rng.choice(tr,256)]+[rng.choice(v,32) for v in bins if len(v)]);o=pred(ids);ce=nn.functional.cross_entropy(o[:,:4],ct[ids]);reg=((o[:,4:]-yt[ids]).square()*torch.tensor([1.,2.])).mean();loss=ce+3*reg;opt.zero_grad();loss.backward();nn.utils.clip_grad_norm_(layers.parameters(),2.);opt.step()
 with torch.no_grad():
  ids=vi if len(vi)<30000 else rng.choice(vi,30000,replace=False);o=pred(ids);ce=float(nn.functional.cross_entropy(o[:,:4],ct[ids]));reg=float((o[:,4:]-yt[ids]).square().mean());score=ce+3*reg;acc=float((o[:,:4].argmax(1)==ct[ids]).float().mean())
 curve.append({'epoch':epoch,'score_validation':score,'accuracy_manoeuvre':acc,'mse_commandes':reg})
 if score<best-1e-6:best=score;saved={k:v.clone() for k,v in layers.state_dict().items()};bad=0
 else:bad+=1
 if epoch%20==0:print('phase_residuel' if source else 'phase_base',epoch,'score',round(score,5),'manoeuvre',round(acc,4),flush=True)
 if bad>=50:break
layers.load_state_dict(saved);arrays={} if not source else {k:v for k,v in source.d.items() if k.startswith('phase_') and not k.startswith('phase_delta')};prefix='phase_delta_' if source else 'phase_';arrays[prefix+'mean']=mean;arrays[prefix+'std']=std;arrays['goal_sim']=goal;arrays['feature_version']=np.array(2)
for i,l in enumerate(layers):arrays[prefix+f'w{i}']=l.weight.detach().numpy();arrays[prefix+f'b{i}']=l.bias.detach().numpy()
a.output.mkdir(parents=True,exist_ok=True);np.savez_compressed(a.output/'modele_numpy.npz',**arrays);torch.save({'layers':layers.state_dict(),'shape':shape,'mean':torch.tensor(mean),'std':torch.tensor(std)},a.output/'modele.pt')
policy=Policy(a.output/'modele_numpy.npz');ids=vi[:500]
with torch.no_grad():parity=float(np.max(abs(policy.raw(x[ids])-decode_phase(pred(ids).numpy()))))
config={'source':str(a.source) if a.source else None,'poids_anciens_utilises':False,'architecture':shape,'entrees':28,'features':'43 valeurs derivees des coins, calibration canonique et historique','symetrie':False,'sorties':'logits arret/rotation/recul/avance et deux commandes','dataset_sha256':hashlib.sha256(a.dataset.read_bytes()).hexdigest(),'extra':str(a.extra) if a.extra else None,'rows':len(x),'epochs':len(curve),'score_validation':best,'numpy_torch_difference':parity,'temps_s':time.monotonic()-start,'statut':'candidat a evaluer, pas un modele valide','validation_groups':ug[:max(1,len(ug)//8)].tolist(),'separation':'groupes complets; departs independants sans reflet'}
(a.output/'configuration.json').write_text(json.dumps(config,indent=2));(a.output/'courbe.json').write_text(json.dumps(curve,indent=2));print(json.dumps(config),flush=True)
