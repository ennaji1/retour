"""Montage des vues camera effectivement rendues pendant les 30 essais."""
from pathlib import Path
import json,cv2
root=Path(__file__).resolve().parents[1];data=root/'donnees/gazebo_validation_30_vision410';out=root/'medias';out.mkdir(exist_ok=True)
w=cv2.VideoWriter(str(out/'montage_30_camera.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),15,(1280,720))
episodes=json.loads((data/'episodes.json').read_text())
for ep in episodes:
 i=ep['episode'];paths=[data/f'depart_{i:03d}.png']+sorted(data.glob(f'episode_{i:03d}_etape_*.jpg'))+[data/f'arrivee_{i:03d}_CIBLE.png']
 for j,p in enumerate(paths):
  f=cv2.imread(str(p));f=cv2.resize(f,(1280,720));cv2.rectangle(f,(0,0),(1280,88),(25,45,30),-1)
  label=f"Essai {i+1}/30 | "+('DEPART' if j==0 else 'CIBLE' if j==len(paths)-1 else 'APPROCHE')
  cv2.putText(f,label,(20,34),cv2.FONT_HERSHEY_SIMPLEX,.85,(220,255,220),2)
  cv2.putText(f,'Images camera Gazebo archivees | montage accelere',(20,68),cv2.FONT_HERSHEY_SIMPLEX,.65,(235,235,235),1)
  for _ in range(12 if j in (0,len(paths)-1) else 3):w.write(f)
w.release();print(out/'montage_30_camera.mp4')
