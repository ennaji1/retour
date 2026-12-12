"""Projection complete calibree, avec pitch/roll/yaw et decalage de camera."""
import json
from pathlib import Path
import numpy as np
CFG=json.loads((Path(__file__).resolve().parents[1]/'config/geometrie.json').read_text())
K=np.array(CFG['K']);SIZE=np.array(CFG['resolution']);RBC=np.array(CFG['camera_rotation_locale'])
# Coordonnees optiques OpenCV a partir du repere camera Gazebo (avant,gauche,haut).
A=np.array([[0,-1,0],[0,0,-1],[1,0,0.]])
a=CFG['marqueur_cote_m']/2
TAG=np.array([[-a,a,0],[a,a,0],[a,-a,0],[-a,-a,0]])@np.array(CFG['marqueur_rotation_locale']).T+CFG['marqueur_position_m']
def project(states):
 s=np.atleast_2d(states);c=np.cos(s[:,2]);q=np.sin(s[:,2]);R=np.zeros((len(s),3,3));R[:,0,0]=c;R[:,0,1]=-q;R[:,1,0]=q;R[:,1,1]=c;R[:,2,2]=1
 C=np.c_[s[:,:2],np.zeros(len(s))]+np.einsum('nij,j->ni',R,CFG['camera_xyz_essieu_m'])
 RC=R@RBC
 optical=np.einsum('ij,nkj,nlk->nli',A,RC,TAG[None]-C[:,None])
 homogeneous=optical@K.T
 return homogeneous[:,:,:2]/homogeneous[:,:,2:3]/SIZE,optical[:,:,2]
