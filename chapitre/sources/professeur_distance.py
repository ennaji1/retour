"""Plan initial rotation-droite-rotation-droite, sans Bezier ni reseau."""
import numpy as np
from geometrie import CFG,MOUNT,wrap,integrate
OFFSET=float(CFG['camera_devant_essieu_m'])
MOUNT_YAW=float(np.arctan2(MOUNT[1,0],MOUNT[0,0]))
FINAL_HEADING=wrap(np.pi-MOUNT_YAW)
FINAL_DIRECTION=np.array([np.cos(FINAL_HEADING),np.sin(FINAL_HEADING)])
CAMERA_GOAL=np.array(CFG['camera_cible_position_monde'])[:2]
BODY_GOAL=CAMERA_GOAL-OFFSET*FINAL_DIRECTION

def camera_xy(state):return state[:2]+OFFSET*np.array([np.cos(state[2]),np.sin(state[2])])
def yaw_error(state):return wrap(np.pi-(state[2]+MOUNT_YAW))

def initial_plan(state,speed):
    choices=[]
    for distance in np.linspace(.45,.9,46):
        stage=BODY_GOAL-distance*FINAL_DIRECTION
        delta=stage-state[:2];length=np.linalg.norm(delta)
        if delta@FINAL_DIRECTION<.06 or length<.08:continue
        heading=float(np.arctan2(delta[1],delta[0]));turn=abs(wrap(FINAL_HEADING-heading))
        if turn>np.deg2rad(80):continue
        # Pendant la rotation sur place, la camera decrit un arc de rayon
        # OFFSET. Sa distance minimale au plan de la station reste positive.
        headings=heading+np.linspace(0,1,100)*wrap(FINAL_HEADING-heading)
        arc=stage+OFFSET*np.c_[np.cos(headings),np.sin(headings)]
        if arc[:,0].min()<CAMERA_GOAL[0]+.08:continue
        cost=(length+distance)/speed+(abs(wrap(heading-state[2]))+turn)/.20
        choices.append((cost,stage,heading,distance,arc))
    if not choices:raise RuntimeError('Aucun segment initial vers un point de rotation devant la cible ; replacer le robot plus loin')
    _,stage,heading,distance,arc=min(choices,key=lambda x:x[0])
    return dict(initial=state.tolist(),point_rotation_essieu=stage.tolist(),cap_premiere_droite_rad=heading,cap_final_chassis_rad=FINAL_HEADING,camera_yaw_final_rad=np.pi,cible_camera=CAMERA_GOAL.tolist(),cible_essieu=BODY_GOAL.tolist(),distance_derniere_droite_m=float(distance),arc_camera_rotation=arc.tolist(),offset_camera_m=OFFSET)
