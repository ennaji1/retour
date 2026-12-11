"""Inference pure NumPy : quatre coins rectifies et dix vitesses mesurees."""
import hashlib
from pathlib import Path
import numpy as np
from geometrie import CFG,features,ROOT
class Policy:
 def __init__(self,path):
  with np.load(path) as a:self.d={k:a[k] for k in a.files}
  if str(self.d['geometrie_sha256'])!=hashlib.sha256((ROOT/'config/geometrie.json').read_bytes()).hexdigest():raise RuntimeError('Calibration/geometrie incompatible avec les poids')
  self.kind='MLP imitation'+(' + residuel neuronal' if 'residual_0_weight' in self.d else '')
 def net(self,name,x,layers):
  for i,key in enumerate(layers):
   x=self.d[f'{name}_{key}_weight']@x+self.d[f'{name}_{key}_bias']
   if i<len(layers)-1:x=np.tanh(x)
  return x
 def command(self,corners,history):
  raw=features(corners,history);x=(self.d['basis']@raw-self.d['mean'])/self.d['std'];x*=self.d['input_scale']
  b=self.net('base',x,[0,2,4,6]);p=b
  if 'residual_0_weight' in self.d:p=p+self.net('residual',np.r_[x,b],[0,2,4])
  return np.clip(p*[.15,.25],[0,-.25],[.15,.25])
