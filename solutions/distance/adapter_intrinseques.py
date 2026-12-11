"""Reprojection des coins Gazebo vers K_sim, comme la rectification reelle.
Gazebo Classic rend des pixels carres (fy=fx). L'affinite calibrée appliquee
aux coins conserve les images detectees et permet fx != fy de la vraie K.
"""
import json,sys
from pathlib import Path
import numpy as np,cv2
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import project
def main():
 for name in ['gazebo','gazebo_test']:
  folder=ROOT/'donnees'/name;meta=json.loads((folder/'configuration.json').read_text());records=json.loads((folder/'observations.json').read_text());old=np.load(folder/'apprentissage.npz');data={k:old[k] for k in old.files};inputs=[];native_inputs=[]
  for row in records:
   if not row['detecte']:continue
   native=np.array(row.get('coins_bruts_gazebo',row['coins']))
   rect=cv2.undistortPoints(native.reshape(4,1,2),np.array(meta['K_camera_info']),None,P=np.array(meta['K_sim'])).reshape(4,2)
   row['coins_bruts_gazebo']=native.tolist();row['coins']=rect.tolist();row['projection_rms_px']=float(np.sqrt(np.mean((rect-project(row['pose_verite_simulation'])[0])**2)))
   inputs.append((rect/[1280,720]).ravel());native_inputs.append((native/[1280,720]).ravel())
  data['X']=np.array(inputs);data['X_bruts_gazebo']=np.array(native_inputs);np.savez_compressed(folder/'apprentissage.npz',**data);(folder/'observations.json').write_text(json.dumps(records,indent=2));meta['reprojection_intrinseques']='coins natifs Gazebo K_camera_info -> undistortPoints sans distorsion, P=K_sim ; reel K_reel+dist_reel -> P=K_sim';meta['note_camera_info']='Gazebo impose fy=fx au rendu ; les coins detectes sont remappes vers le K_sim exact de la calibration reelle.';(folder/'configuration.json').write_text(json.dumps(meta,indent=2));print(name,len(inputs),'poses rectifiees')
if __name__=='__main__':main()
