"""Replanification 0.4 s, cap de tangente et courbure ; sans rappel transversal a l'ancienne courbe."""
import argparse,json,sys,time,math,os
from pathlib import Path
from datetime import datetime,timezone
import cv2
import numpy as np
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
ROOT=Path(__file__).resolve().parent
BASE=ROOT.parent/'Retour_Station_Gazebo_20261208'
sys.path[:0]=[str(BASE/'src'),str(BASE/'reel')]
from geometrie import CFG,GOAL,POINTS,OPTICAL,MOUNT,wrap,integrate
from professeur import curve
from liaison import Liaison
from camera_fraiche import CameraFraiche
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
ACTIVE_GEOMETRY=ROOT/'config/geometrie.json'
if ACTIVE_GEOMETRY.exists():
    CFG=json.loads(ACTIVE_GEOMETRY.read_text())
    GOAL=np.asarray(CFG['pose_cible_essieu_xy_yaw'],float)
    MOUNT=Rotation.from_euler('xyz',CFG['montage_camera_rpy_rad']).as_matrix()
cv2.setNumThreads(1)

def project_raw(state,size):
    k=np.array(CFG['K_reel'],float);scale=np.asarray(size)/CFG['taille_image_reelle'];k[0]*=scale[0];k[1]*=scale[1]
    body=Rotation.from_euler('z',state[2]).as_matrix()
    rcw=OPTICAL@MOUNT.T@body.T
    center=np.r_[state[:2]+CFG['camera_devant_essieu_m']*np.array([np.cos(state[2]),np.sin(state[2])]),CFG['hauteur_camera_m']]
    return cv2.projectPoints(POINTS,cv2.Rodrigues(rcw)[0],-rcw@center,k,np.array(CFG['dist_reel']))[0].reshape(4,2)

def pose_unique(raw,size,reference=None):
    k=np.array(CFG['K_reel'],float);scale=np.array(size)/CFG['taille_image_reelle'];k[0]*=scale[0];k[1]*=scale[1]
    result=cv2.solvePnPGeneric(POINTS.astype(float),np.asarray(raw,float),k,np.array(CFG['dist_reel']),flags=cv2.SOLVEPNP_IPPE)
    candidates=[]
    for r,t in zip(result[1],result[2]):
        rcw=cv2.Rodrigues(r)[0];camera=-rcw.T@t.ravel();body=rcw.T@OPTICAL@MOUNT.T
        yaw=np.arctan2(body[1,0],body[0,0]);axle=camera[:2]-CFG['camera_devant_essieu_m']*np.array([np.cos(yaw),np.sin(yaw)])
        reproj=cv2.projectPoints(POINTS,r,t,k,np.array(CFG['dist_reel']))[0].reshape(4,2)
        rms=float(np.sqrt(np.mean((reproj-raw)**2)))
        cost=abs(camera[2]-CFG['hauteur_camera_m'])+np.linalg.norm(body[:,2]-[0,0,1])
        if reference is not None:
            cost+=np.linalg.norm(axle-reference[:2])/.15+abs(wrap(yaw-reference[2]))/.20
        candidates.append((cost,np.r_[axle,yaw],camera.tolist(),rms))
    if not candidates:raise RuntimeError('PnP sans solution')
    seeds=[x[1] for x in candidates]
    if reference is not None:seeds.append(reference.copy())
    fitted=[]
    for seed in seeds:
        def residual(z):
            pixel=(project_raw(z,size)-raw).ravel()
            if reference is None:return pixel
            return np.r_[pixel,(z[:2]-reference[:2])/.04,wrap(z[2]-reference[2])/.06]
        fit=least_squares(residual,seed,loss='soft_l1',f_scale=1.,max_nfev=60)
        state=fit.x;state[2]=wrap(state[2]);rms=float(np.sqrt(np.mean((project_raw(state,size)-raw)**2)))
        score=rms
        if reference is not None:score+=.5*np.linalg.norm(state[:2]-reference[:2])/.15+.5*abs(wrap(state[2]-reference[2]))/.2
        fitted.append((score,state,rms))
    _,state,rms=min(fitted,key=lambda x:x[0])
    mode='PnP puis ajustement plan x,y,theta avec hauteur et montage camera connus'
    # Ne pas imposer une hauteur ou une inclinaison incompatibles avec
    # l'image reelle : revenir a la solution PnP complete et le journaliser.
    if rms>4:
        _,state,camera,rms=min(candidates,key=lambda x:x[0])
        mode='PnP complet ; montage plan incompatible avec cette observation'
    camera=np.r_[state[:2]+CFG['camera_devant_essieu_m']*np.array([np.cos(state[2]),np.sin(state[2])]),CFG['hauteur_camera_m']].tolist()
    if rms>4:raise RuntimeError('Reprojection camera/chassis incoherente (>4 px)')
    if reference is not None and (np.linalg.norm(state[:2]-reference[:2])>.08 or abs(wrap(state[2]-reference[2]))>.15):
        raise RuntimeError('Saut PnP incompatible avec la prediction encodeurs ; derniere courbe conservee')
    if not np.isfinite(state).all() or state[0]<GOAL[0]-.05:raise RuntimeError('Pose initiale incoherente devant la station')
    return state,dict(camera_xyz=camera,reprojection_rms_px=rms,coins=raw.tolist(),cap_chassis_rad=float(state[2]),cap_optique_xy_rad=float(wrap(state[2]+CFG['montage_camera_rpy_rad'][2])),mode=mode)
