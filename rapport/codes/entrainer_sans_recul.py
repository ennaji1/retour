"""Meme MLP 43-128-128-64-6 ; apprentissage arret/rotation/avance uniquement."""
from pathlib import Path
import argparse,sys,time,json,hashlib
import numpy as np
import torch
from torch import nn
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from politique import expand,Policy
p=argparse.ArgumentParser();p.add_argument('--dataset',type=Path,required=True);p.add_argument('--extra',type=Path);p.add_argument('--initial',type=Path,required=True);p.add_argument('--epochs',type=int,default=180);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
torch.set_num_threads(2);torch.manual_seed(121262);rng=np.random.default_rng(121262);start=time.monotonic()
d=np.load(a.dataset);x=d['X'];y=d['Y'];groups=d['groups']
if a.extra:
 q=np.load(a.extra);x=np.r_[x,q['X']];y=np.r_[y,q['Y']];groups=np.r_[groups,q['groups']+100000]
assert np.isfinite(x).all() and np.isfinite(y).all() and y[:,0].min()>=0 and y[:,0].max()<=.250001
original=Policy(a.initial);z=expand(x,pose=True);mean=original.d['phase_mean'];std=original.d['phase_std'];shape=[43,128,128,64,6]
layers=nn.ModuleList([nn.Linear(u,v) for u,v in zip(shape[:-1],shape[1:])])
with torch.no_grad():
 for i,l in enumerate(layers):l.weight.copy_(torch.tensor(original.d[f'phase_w{i}']));l.bias.copy_(torch.tensor(original.d[f'phase_b{i}']))
 # Le logit longitudinal devient une vitesse positive bornee, entrainee comme telle.
 if not bool(original.d.get("forward_only",False)):
  layers[-1].weight[4].zero_();layers[-1].bias[4].zero_()
 layers[-1].weight[2].zero_();layers[-1].bias[2]=-30
ug=np.unique(groups);rng.shuffle(ug);vg=ug[:max(1,len(ug)//8)];val=np.isin(groups,vg);tr=np.flatnonzero(~val);vi=np.flatnonzero(val)
xt=torch.tensor(np.clip((z-mean)/std,-12,12),dtype=torch.float32);yt=torch.tensor(y,dtype=torch.float32)
mode=np.where(y[:,0]>.0001,2,np.where(abs(y[:,1])>.0001,1,0));ct=torch.tensor(mode,dtype=torch.long)
def branch(v):
 for i,l in enumerate(layers):v=l(v);v=torch.tanh(v) if i<3 else v
 return v
bins=[tr[mode[tr]==i] for i in range(3)];opt=torch.optim.AdamW(layers.parameters(),lr=.00025,weight_decay=1e-6);curve=[];best=1e9;saved=None;bad=0
for epoch in range(a.epochs):
 for j in range(100):
  ids=np.concatenate([rng.choice(tr,256)]+[rng.choice(b,48) for b in bins if len(b)]);o=branch(xt[ids]);ce=nn.functional.cross_entropy(o[:,[0,1,3]],ct[ids]);vf=.25*torch.sigmoid(o[:,4]);wm=o[:,5]*.2
  mask=ct[ids]==2;v_loss=((vf[mask]-yt[ids,0][mask])/.25).square().mean() if mask.any() else vf.sum()*0
  w_loss=((wm-yt[ids,1])/.2).square().mean();loss=ce+3*v_loss+6*w_loss
  opt.zero_grad();loss.backward();nn.utils.clip_grad_norm_(layers.parameters(),2.);opt.step()
 with torch.no_grad():
  ids=vi if len(vi)<25000 else rng.choice(vi,25000,replace=False);o=branch(xt[ids]);ce=nn.functional.cross_entropy(o[:,[0,1,3]],ct[ids]);mask=ct[ids]==2
  v_loss=((.25*torch.sigmoid(o[mask,4])-yt[ids,0][mask])/.25).square().mean();w_loss=((o[:,5]*.2-yt[ids,1])/.2).square().mean();score=float(ce+3*v_loss+6*w_loss);acc=float((o[:,[0,1,3]].argmax(1)==ct[ids]).float().mean())
 curve.append({'epoch':epoch,'validation':score,'accuracy':acc,'v_mse_normalise':float(v_loss),'w_mse_normalise':float(w_loss)})
 if score<best-1e-6:best=score;saved={k:v.detach().clone() for k,v in layers.state_dict().items()};bad=0
 else:bad+=1
 if epoch%20==0:print('epoch',epoch,'validation',round(score,5),'accuracy',round(acc,4),flush=True)
 if bad>=45:break
layers.load_state_dict(saved);out=a.output;out.mkdir(parents=True,exist_ok=True)
arrays={'phase_mean':mean,'phase_std':std,'feature_version':np.array(2),'forward_only':np.array(True),'v_max':np.array(.25),'goal_sim':d['goal']}
for i,l in enumerate(layers):arrays[f'phase_w{i}']=l.weight.detach().numpy();arrays[f'phase_b{i}']=l.bias.detach().numpy()
np.savez_compressed(out/'modele_numpy.npz',**arrays);torch.save({'layers':layers.state_dict(),'shape':shape,'mean':torch.tensor(mean),'std':torch.tensor(std),'forward_only':True},out/'modele.pt')
policy=Policy(out/'modele_numpy.npz');pred=policy.raw(x[vi]);assert pred[:,0].min()>=0 and pred[:,0].max()<=.250001
with torch.no_grad():
 o=branch(xt[vi[:1000]]).numpy();m=o[:,[0,1,3]].argmax(1);expected=np.c_[np.where(m==2,.25/(1+np.exp(-np.clip(o[:,4],-30,30))),0.),np.where(m==0,0.,np.clip(o[:,5]*.2,-.2,.2))];parity=float(np.max(abs(expected-policy.raw(x[vi[:1000]]))))
info={'architecture':shape,'entrees_externes':28,'initialisation':str(a.initial),'initial_sha256':hashlib.sha256(a.initial.read_bytes()).hexdigest(),'sorties':'arret/rotation/avance; v=0 ou 0.25*sigmoid(logit_v), omega borne a 0.2 rad/s','recul':'absent des etiquettes et de l espace des actions; pas un ecretage du modele precedent','correction_geometrique_execution':False,'symetrie':False,'rows':len(x),'epochs':len(curve),'best_validation':best,'validation_mae_v_omega':np.abs(pred-y[vi]).mean(0).tolist(),'parite_numpy_torch_max':parity,'v_min':float(pred[:,0].min()),'v_max':float(pred[:,0].max()),'dataset_sha256':hashlib.sha256(a.dataset.read_bytes()).hexdigest(),'extra':str(a.extra) if a.extra else None,'validation_groups':vg.tolist(),'temps_s':time.monotonic()-start,'statut':'nouveau candidat entraine; evaluation fermee requise'}
(out/'configuration.json').write_text(json.dumps(info,indent=2));(out/'courbe.json').write_text(json.dumps(curve,indent=2));print(json.dumps(info),flush=True)
