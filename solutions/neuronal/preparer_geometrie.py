"""Fige les mesures confirmees et les extrinseques de la capture, sans moteur."""
from pathlib import Path
import json, hashlib
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parent
selection=json.loads((ROOT/'config/cible_selectionnee.json').read_text())
p=ROOT/selection['capture'];raw=p.read_bytes()
assert hashlib.sha256(raw).hexdigest()==selection['sha256']
t=json.loads(raw);pose=t['pose_camera_pnp_diagnostic']
# Repere monde: X avance finale, Y gauche, Z haut. Marqueur face vers -X.
M=np.array([[0,0,-1],[-1,0,0],[0,1,0.]])
C=np.array(pose['camera_position_marker_m']);R=M@np.array(pose['camera_gazebo_rotation'])
camera=np.array([.17,0,.31]);marker=camera-M@C
cfg={'repere':'origine essieu final; X avant, Y gauche, Z haut; angles positifs antihoraires',
 'entraxe_m':.515,'rayon_roue_m':.10,'largeur_plateau_m':.42,'longueur_plateau_m':.45,
 'bord_avant_x_m':.15,'bord_arriere_x_m':-.30,'camera_xyz_essieu_m':camera.tolist(),
 'roue_folle':'arriere','camera_centree_lateralement':True,
 'camera_rotation_locale':R.tolist(),'camera_rpy_rad':Rotation.from_matrix(R).as_euler('xyz').tolist(),
 'marqueur_position_m':marker.tolist(),'marqueur_rotation_locale':M.tolist(),
 'marqueur_cote_m':.1,'aruco_id':23,'dictionnaire':'DICT_4X4_100',
 'K':t['K_1280x720'],'resolution':[1280,720], 'distorsion_rendu':[0,0,0,0,0],
 'cible_capture':selection,'cible_coins_normalises':t['coins_normalises'],
 'hypothese_orientation':'Chassis final perpendiculaire a la station. Rotation PnP attribuee au montage camera; a distinguer dune mesure mecanique independante.',
 'hauteur_marqueur_provenance':'Inferree de PnP et de la hauteur camera mesuree de 31 cm',
 'masse_et_inertie':'Non mesurees', 'position_roue_folle':'Arriere; position exacte non mesuree',
 'periode_controle_s':.1,'historique_mesures':10,
 'statut':'Geometrie optique preparee; entrainement et Gazebo non encore executes'}
(ROOT/'config/geometrie.json').write_text(json.dumps(cfg,indent=2,ensure_ascii=False)+'\n')
print(json.dumps({'camera_rpy_deg':np.rad2deg(cfg['camera_rpy_rad']).tolist(),'marqueur_position_m':marker.tolist()},indent=2))
