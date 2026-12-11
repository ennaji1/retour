"""Imitation puis residuel optionnel ; validation par paires physiques de departs."""
import argparse,json,hashlib,time
from pathlib import Path
import numpy as np,torch
from torch import nn
ROOT=Path(__file__).resolve().parent

def main():
 p=argparse.ArgumentParser();p.add_argument('--dataset',default='donnees/professeur/apprentissage.npz');p.add_argument('--epochs',type=int,default=110);p.add_argument('--sortie',default='imitation');p.add_argument('--residuel',action='store_true');p.add_argument('--bruit-pixel',type=float,default=.5);p.add_argument('--poids-omega',type=float,default=2.);p.add_argument('--reprendre');a=p.parse_args()
 torch.set_num_threads(2);torch.manual_seed(412);rng=np.random.default_rng(412);started=time.monotonic()
 data=np.load(ROOT/a.dataset);x=data['X'].astype('float32');y=(data['Y']/[.15,.25]).astype('float32');g=data['groups'];groups=np.unique(g);rng.shuffle(groups)
 # Les rares photos reelles pseudo-etiquetees servent uniquement a l'ajustement.
 # Un seul essai reel ne constitue pas une validation materielle independante.
 eligible=groups[groups<90000000]
 valid_groups=eligible[:max(1,len(eligible)//5)];valid=np.isin(g,valid_groups);train=~valid;ti=np.flatnonzero(train);vi=np.flatnonzero(valid)
 basis=np.eye(28,dtype='float32');basis[:8,:8]=np.kron(np.array([[1,1,1,1],[-1,1,1,-1],[-1,-1,1,1],[1,-1,1,-1]],dtype='float32')/4,np.eye(2,dtype='float32'))
 z=x@basis.T;mean=z[train].mean(0);std=np.maximum(z[train].std(0),np.r_[np.full(8,.0001),np.full(20,.03)]).astype('float32');scale=np.r_[np.ones(8),np.full(20,.10)].astype('float32')
 tx=torch.from_numpy(((z-mean)/std*scale).astype('float32'));ty=torch.from_numpy(y)
 base=nn.Sequential(nn.Linear(28,128),nn.Tanh(),nn.Linear(128,128),nn.Tanh(),nn.Linear(128,64),nn.Tanh(),nn.Linear(64,2))
 residual=nn.Sequential(nn.Linear(30,64),nn.Tanh(),nn.Linear(64,32),nn.Tanh(),nn.Linear(32,2))
 if a.reprendre:
  ck=torch.load(ROOT/a.reprendre,map_location='cpu',weights_only=False);base.load_state_dict(ck['base'])
  # Changement affine de normalisation conserve la fonction du modele repris.
  oldscale=ck['input_scale'];factor=std/ck['std']*oldscale/scale;offset=(mean-ck['mean'])/ck['std']*oldscale
  with torch.no_grad():W=base[0].weight.clone();base[0].weight.mul_(torch.tensor(factor));base[0].bias.add_(W@torch.tensor(offset))
 pixel_transform=torch.tensor((basis[:8,:8]@np.diag(np.tile([a.bruit_pixel/1280,a.bruit_pixel/720],4))/std[:8,None]).astype('float32'))
 hist_noise=torch.tensor((np.tile([.004/.15,.012/.25],10)/std[8:]*scale[8:]).astype('float32'))
 def fit(net,inputs,targets,epochs,lr):
  optimizer=torch.optim.AdamW(net.parameters(),lr=lr,weight_decay=.0001);best=float('inf');chosen=None;stale=0
  for ep in range(epochs):
   for indices in np.array_split(rng.permutation(ti),max(1,int(np.ceil(len(ti)/1024)))):
    xx=inputs[indices].clone();xx[:,:8]+=torch.randn_like(xx[:,:8])@pixel_transform.T;xx[:,8:28]+=torch.randn_like(xx[:,8:28])*hist_noise
    optimizer.zero_grad();err=net(xx)-targets[indices];loss=(err.square()*torch.tensor([1.,a.poids_omega])).mean();loss.backward();torch.nn.utils.clip_grad_norm_(net.parameters(),3.);optimizer.step()
   with torch.no_grad():score=(net(inputs[vi])-targets[vi]).square().mean().item()
   if score<best:best=score;chosen={k:v.detach().clone() for k,v in net.state_dict().items()};stale=0
   else:stale+=1
   if ep%20==0:print('epoch',ep,'validation',round(score,6),'best',round(best,6),'temps_s',round(time.monotonic()-started),flush=True)
   if stale>=30:break
  net.load_state_dict(chosen);return best
 base_score=fit(base,tx,ty,a.epochs,.00035 if a.reprendre else .001)
 with torch.no_grad():b=base(tx)
 residual_score=None
 if a.residuel:
  inputs=torch.cat([tx,b],1);residual_score=fit(residual,inputs,ty-b,max(35,a.epochs//2),.0007)
  with torch.no_grad():prediction=b+residual(inputs)
 else:prediction=b
 out=ROOT/'modeles'/a.sortie;out.mkdir(parents=True,exist_ok=True)
 ck=dict(base=base.state_dict(),mean=mean,std=std,basis=basis,input_scale=scale,geometrie=json.loads((ROOT/'config/geometrie.json').read_text()))
 if a.residuel:ck['residual']=residual.state_dict()
 torch.save(ck,out/'modele.pt')
 weights=dict(mean=mean,std=std,basis=basis,input_scale=scale,geometrie_sha256=np.array(hashlib.sha256((ROOT/'config/geometrie.json').read_bytes()).hexdigest()))
 for name,net in [('base',base)]+([('residual',residual)] if a.residuel else []):
  for key,value in net.state_dict().items():weights[name+'_'+key.replace('.','_')]=value.numpy()
 np.savez_compressed(out/'modele.npz',**weights)
 with torch.no_grad():error=(prediction[vi]-ty[vi]).numpy()*[.15,.25]
 result=dict(bruit_pixel=a.bruit_pixel,poids_omega=a.poids_omega,dataset=a.dataset,training_rows=int(train.sum()),validation_rows=int(valid.sum()),training_groups=groups[~np.isin(groups,valid_groups)].tolist(),validation_groups=valid_groups.tolist(),base_validation_mse=base_score,residual_validation_mse=residual_score,rmse_v_omega=np.sqrt(np.mean(error**2,axis=0)).tolist(),duration_s=time.monotonic()-started,inputs='8 coordonnees coins rectifies + 10 couples de vitesses mesurees',sorties='v m/s, omega rad/s',type='residuel' if a.residuel else 'imitation',checkpoint='choisi sur validation ; evaluation fermee independante separee')
 (out/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
if __name__=='__main__':main()
