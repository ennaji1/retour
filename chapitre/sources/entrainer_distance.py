"""Petit ensemble MLP, uniquement huit coordonnees image ; distances/angles Gazebo."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
import torch
from torch import nn
ROOT=Path(__file__).resolve().parent

def main():
 p=argparse.ArgumentParser();p.add_argument('--epochs',type=int,default=1400);a=p.parse_args();torch.set_num_threads(2)
 d=np.load(ROOT/'donnees/gazebo/apprentissage.npz');x=d['X'].astype('float32');y=d['Y'].astype('float32');rng=np.random.default_rng(71);indices=rng.permutation(len(x));nv=max(12,len(x)//5);val=indices[:nv];train=indices[nv:]
 if len(train)<40:raise RuntimeError('Au moins 52 poses Gazebo valides requises')
 basis=np.kron(np.array([[1,1,1,1],[-1,1,1,-1],[-1,-1,1,1],[1,-1,1,-1]],dtype='float32')/4,np.eye(2,dtype='float32'))
 x=x@basis.T
 mean=x[train].mean(0);std=np.maximum(x[train].std(0),.00002);ym=y[train].mean(0);ys=np.maximum(y[train].std(0),[.1,.1]).astype('float32')
 tx=torch.from_numpy((x-mean)/std);ty=torch.from_numpy((y-ym)/ys)
 out=ROOT/'modeles/distance_angle';out.mkdir(parents=True,exist_ok=True);weights=dict(mean=mean,std=std,label_mean=ym,label_std=ys,resolution=np.array([1280,720]),geometry_sha256=np.array(hashlib.sha256((ROOT/'config/geometrie.json').read_bytes()).hexdigest()))
 weights['basis']=basis;predictions=[];checkpoints=[]
 for number in range(3):
  torch.manual_seed(98+number);net=nn.Sequential(nn.Linear(8,64),nn.Tanh(),nn.Linear(64,64),nn.Tanh(),nn.Linear(64,32),nn.Tanh(),nn.Linear(32,2));opt=torch.optim.AdamW(net.parameters(),lr=.002,weight_decay=.0002);best=float('inf');state=None
  for epoch in range(a.epochs):
   noise=torch.randn_like(tx[train])*torch.from_numpy((.3/np.tile([1280,720],4)).astype('float32'))
   z=tx[train]+(noise@torch.from_numpy(basis.T))/torch.from_numpy(std)
   opt.zero_grad();loss=(net(z)-ty[train]).square().mean();loss.backward();opt.step()
   if epoch%5==0:
    with torch.no_grad():score=(net(tx[val])-ty[val]).square().mean().item()
    if score<best:best=score;state={k:v.detach().clone() for k,v in net.state_dict().items()}
   if epoch%400==0:print(number,epoch,'validation',round(best,6),flush=True)
  net.load_state_dict(state)
  with torch.no_grad():predictions.append(net(tx).numpy()*ys+ym)
  checkpoints.append(state)
  for key,value in state.items():weights[f'm{number}_'+key.replace('.','_')]=value.numpy()
 predicted=np.mean(predictions,0);error=predicted[val]-y[val]
 poses=d['poses'][val];expected=d['Y'][val];angles=poses[:,2]+predicted[val,1];trueangles=poses[:,2]+expected[:,1]
 endpoint=predicted[val,0,None]*np.c_[np.cos(angles),np.sin(angles)]-expected[:,0,None]*np.c_[np.cos(trueangles),np.sin(trueangles)]
 result=dict(source='poses Gazebo de validation non utilisees pour ajuster les poids ; selection du checkpoint sur cette validation',train_poses=len(train),validation_poses=len(val),entrees='4 coins normalises = 8 nombres',sorties=['distance_m','correction_angle_rad'],distance_rmse_m=float(np.sqrt(np.mean(error[:,0]**2))),distance_mae_m=float(np.mean(abs(error[:,0]))),distance_max_m=float(abs(error[:,0]).max()),angle_rmse_deg=float(np.degrees(np.sqrt(np.mean(error[:,1]**2)))),point_rotation_rmse_m=float(np.sqrt(np.mean(np.sum(endpoint**2,axis=1)))),validation_indices=val.tolist())
 np.savez_compressed(out/'modele.npz',**weights);torch.save(dict(models=checkpoints,mean=mean,std=std,basis=basis,label_mean=ym,label_std=ys),out/'modele.pt');(out/'validation.json').write_text(json.dumps(result,indent=2));np.savez(out/'validation_predictions.npz',true=y[val],prediction=predicted[val],std=np.std(predictions,0)[val],endpoint_error=endpoint)
 print(result,flush=True)
if __name__=='__main__':main()
