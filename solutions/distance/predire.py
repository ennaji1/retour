"""Inference CPU NumPy ; aucune pose PnP ni valeur Gazebo en entree."""
from pathlib import Path
import json,hashlib,numpy as np,cv2
ROOT=Path(__file__).resolve().parent
class ModeleDistance:
 def __init__(self,path=None):
  with np.load(path or ROOT/'modeles/distance_angle/modele.npz') as archive:self.d={k:archive[k] for k in archive.files}
  self.cfg=json.loads((ROOT/'config/geometrie.json').read_text())
  if str(self.d['geometry_sha256'])!=hashlib.sha256((ROOT/'config/geometrie.json').read_bytes()).hexdigest():raise RuntimeError('Geometrie/calibration differente de celle du modele')
 def predict(self,coins_normalises):
  raw=np.asarray(coins_normalises).reshape(8)
  if not np.isfinite(raw).all():raise ValueError('Coins non finis')
  prepared=self.d['basis']@raw if 'basis' in self.d else raw
  x=(prepared-self.d['mean'])/self.d['std'];pred=[]
  for n in range(3):
   z=x.copy()
   for i,layer in enumerate([0,2,4,6]):
    z=self.d[f'm{n}_{layer}_weight']@z+self.d[f'm{n}_{layer}_bias']
    if i<3:z=np.tanh(z)
   pred.append(z*self.d['label_std']+self.d['label_mean'])
  return np.mean(pred,0),np.std(pred,0)
 def from_pixels(self,coins,resolution):
  k=np.array(self.cfg['K_reel']);scale=np.asarray(resolution)/self.cfg['taille_image_reelle'];k[0]*=scale[0];k[1]*=scale[1]
  rect=cv2.undistortPoints(np.asarray(coins,dtype=float).reshape(4,1,2),k,np.array(self.cfg['dist_reel']),P=np.array(self.cfg['K_sim'])).reshape(4,2)
  return self.predict(rect/np.array(self.cfg['resolution_simulation']))
