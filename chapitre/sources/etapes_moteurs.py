"""Distance et angle appris, suivi encodeurs, puis alignement PnP."""
import numpy as np
from pose_camera import CFG,MOUNT,wrap,integrate
OFFSET=float(CFG['camera_devant_essieu_m'])
MOUNT_YAW=float(np.arctan2(MOUNT[1,0],MOUNT[0,0]))
FINAL_HEADING=wrap(np.pi-MOUNT_YAW)
FINAL_DIRECTION=np.array([np.cos(FINAL_HEADING),np.sin(FINAL_HEADING)])
CAMERA_GOAL=np.array(CFG['camera_cible_position_monde'])[:2]
BODY_GOAL=CAMERA_GOAL-OFFSET*FINAL_DIRECTION

def camera_xy(state):return state[:2]+OFFSET*np.array([np.cos(state[2]),np.sin(state[2])])
def yaw_error(state):return wrap(np.pi-(state[2]+MOUNT_YAW))

def plan_reseau(state,prediction):
    distance,angle=map(float,prediction)
    if not np.isfinite([distance,angle]).all() or not .05<distance<3 or abs(angle)>1.5:
        raise RuntimeError('Prediction hors domaine : distance %.3f m, angle %.3f rad'%(distance,angle))
    heading=wrap(state[2]+angle)
    stage=state[:2]+distance*np.array([np.cos(heading),np.sin(heading)])
    return dict(source='reseau_distance_angle',distance_reseau_m=distance,angle_reseau_rad=angle,
                initial=state.tolist(),point_rotation_essieu=stage.tolist(),
                cap_premiere_droite_rad=heading,cible_essieu=BODY_GOAL.tolist(),
                cible_camera=CAMERA_GOAL.tolist(),cap_final_chassis_rad=FINAL_HEADING)

class Sequence:
    def __init__(self,state,prediction,speed=.05):
        self.plan=plan_reseau(state,prediction);self.speed=speed;self.phase='ORIENTATION_DEPART';self.stage=np.array(self.plan['point_rotation_essieu']);self.heading=self.plan['cap_premiere_droite_rad'];self.last_camera=-1e9;self.previous_yaw=None;self.aligned=0;self.camera_pose=None;self.done=False
    def observe(self,state,stamp):
        self.last_camera=stamp;self.camera_pose=state.copy()
        if self.phase=='FIN_AVANCE_ATTENTE_MESURE':self.phase='AVANCE_FINALE'
        if self.phase=='ALIGNEMENT_PNP':
            error=yaw_error(state)
            crossing=self.previous_yaw is not None and error*self.previous_yaw<0 and abs(error)<.06
            self.aligned=self.aligned+1 if abs(error)<.025 or crossing else 0
            self.previous_yaw=error
    def command(self,state,feedback,now):
        phase=self.phase
        if phase=='ORIENTATION_DEPART':
            error=wrap(self.heading-state[2])
            if abs(error)<.018 and abs(feedback[1])<.04:self.phase='DROITE_ENCODEURS';return np.zeros(2)
            return np.array([0.,np.clip(1.3*error-.15*feedback[1],-.22,.22)])
        if phase=='DROITE_ENCODEURS':
            direction=np.array([np.cos(self.heading),np.sin(self.heading)])
            remaining=float((self.stage-state[:2])@direction)
            if remaining<.012 and feedback[0]<.018:
                self.phase='ALIGNEMENT_PNP';self.aligned=0;self.previous_yaw=None;return np.zeros(2)
            speed=min(self.speed,.75*max(remaining,0.))
            angle=wrap(self.heading-state[2])
            return np.array([speed,np.clip(1.4*angle-.15*feedback[1],-.18,.18)])
        if phase=='ALIGNEMENT_PNP':
            error=yaw_error(state)
            if now-self.last_camera<.7 and self.aligned>=2 and abs(feedback[1])<.04:
                self.phase='AVANCE_FINALE';return np.zeros(2)
            return np.array([0.,np.clip(1.2*error-.20*feedback[1],-.20,.20)])
        if phase=='AVANCE_FINALE':
            delta=CAMERA_GOAL-camera_xy(state);remaining=float(delta@FINAL_DIRECTION)
            lateral=float(delta@np.array([-FINAL_DIRECTION[1],FINAL_DIRECTION[0]]))
            if remaining<=.012:
                if abs(lateral)<.025 and now-self.last_camera<.7:
                    self.done=True;self.phase='CIBLE'
                else:self.phase='FIN_AVANCE_ATTENTE_MESURE'
                return np.zeros(2)
            if abs(yaw_error(state))>.12:
                self.phase='ALIGNEMENT_PNP';self.aligned=0;return np.zeros(2)
            return np.array([min(self.speed,.65*remaining),np.clip(1.2*yaw_error(state)-.15*feedback[1],-.12,.12)])
        return np.zeros(2)
