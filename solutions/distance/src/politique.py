"""Inference numpy : seulement coins image et historique des vitesses mesurees."""
import numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
from geometrie import features
class Policy:
 def __init__(self,path):
  with np.load(path) as archive:self.d={key:archive[key] for key in archive.files}
  self.tree=None;self.kind='MLP + residuel neuronal + RBF terminal' if 'terminal_centres' in self.d else 'MLP + residuel neuronal'
  local=Path(path).with_name('residuel_local.npz')
  if local.exists():
   data=np.load(local);self.tree=cKDTree(data['centres']);self.corrections=data['corrections'];self.targets=data['targets'] if 'targets' in data else None;self.scale=data['scale'] if 'scale' in data else np.ones(28);self.kind='memoire supervisee k=8' if self.targets is not None else 'MLP + residuel local'
 def net(self,name,x,layers):
  for i,key in enumerate(layers):
   x=self.d[f'{name}_{key}_weight']@x+self.d[f'{name}_{key}_bias']
   if i<len(layers)-1:x=np.tanh(x)
  return x
 def command(self,corners,history):
  raw=features(corners,history);prepared=self.d['basis']@raw if 'basis' in self.d else raw;x=(prepared-self.d['mean'])/self.d['std'];x*=self.d['input_scale'] if 'input_scale' in self.d else 1.;b=self.net('base',x,[0,2,4,6]);r=self.net('residual',np.r_[x,b],[0,2,4]);prediction=b+r
  if self.tree is not None:
   distance,index=self.tree.query(x*self.scale,k=8);weights=1/np.maximum(distance,.02)**2;weights/=weights.sum();prediction=np.sum(self.targets[index]*weights[:,None],axis=0) if self.targets is not None else prediction+np.sum(self.corrections[index]*weights[:,None],axis=0)
  if 'terminal_centres' in self.d:
   prediction=np.clip(prediction,[0,-1],[1,1])
   z=(raw[:8]-self.d['terminal_mean'])/self.d['terminal_std'];k=np.exp(-np.sum((self.d['terminal_centres']-z)**2,axis=1)/(2*float(self.d['terminal_width'])**2));prediction+=k@self.d['terminal_coefficients']
  return np.clip(prediction*[.15,.25],[0,-.25],[.15,.25])
