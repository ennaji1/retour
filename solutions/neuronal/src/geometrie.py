"""Projection pinhole et cinematique de la nouvelle plateforme, sans ancien modele."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1]
CFG=json.loads((ROOT/'config/geometrie.json').read_text())
GOAL=np.array(CFG['pose_cible_essieu_xy_yaw'])
TARGET=np.array(CFG['cible_pixels_rectifies'])
SIZE=np.array(CFG['resolution_simulation'])
K=np.array(CFG['K_sim']);MOUNT=Rotation.from_euler('xyz',CFG['montage_camera_rpy_rad']).as_matrix()
OPTICAL=np.array([[0,-1,0],[0,0,-1],[1,0,0]])
h=CFG['marqueur_cote_m']/2
POINTS=np.array([[.002,-h,CFG['hauteur_centre_marqueur_m']+h],[.002,h,CFG['hauteur_centre_marqueur_m']+h],[.002,h,CFG['hauteur_centre_marqueur_m']-h],[.002,-h,CFG['hauteur_centre_marqueur_m']-h]])
def wrap(a):return (a+np.pi)%(2*np.pi)-np.pi
def project(states):
 s=np.atleast_2d(states);yaw=s[:,2];c=np.cos(yaw);sn=np.sin(yaw)
 R=np.zeros((len(s),3,3));R[:,0,0]=c;R[:,0,1]=-sn;R[:,1,0]=sn;R[:,1,1]=c;R[:,2,2]=1
 C=np.c_[s[:,:2]+CFG['camera_devant_essieu_m']*np.c_[c,sn],np.full(len(s),CFG['hauteur_camera_m'])]
 camera=np.einsum('ij,nkj->nik',OPTICAL,np.einsum('nij,jk->nik',R,MOUNT))
 p=np.einsum('nij,nkj->nki',camera,POINTS[None]-C[:,None])
 uv=np.einsum('ij,nkj->nki',K,p);uv=uv[:,:,:2]/uv[:,:,2:3]
 uv[p[:,:,2]<=.01]=np.nan
 return uv

def features(corners,history):
 return np.r_[((corners-TARGET)/SIZE).ravel(),(np.asarray(history)/[.15,.25]).ravel()].astype(np.float32)
def integrate(state,velocity,dt=.2):
 v,w=velocity;mid=state[2]+w*dt/2
 return np.array([state[0]+v*dt*np.cos(mid),state[1]+v*dt*np.sin(mid),wrap(state[2]+w*dt)])
def wheel_feedback(previous,command,dt=.2):
 """Modele numerique declare : rampe roue .30 m/s2, sans pretendre mesurer Gazebo."""
 track=CFG['entraxe_m'];old=np.array([previous[0]-track*previous[1]/2,previous[0]+track*previous[1]/2]);new=np.array([command[0]-track*command[1]/2,command[0]+track*command[1]/2]);wheels=old+np.clip(new-old,-.30*dt,.30*dt)
 return np.array([wheels.mean(),(wheels[1]-wheels[0])/track])
