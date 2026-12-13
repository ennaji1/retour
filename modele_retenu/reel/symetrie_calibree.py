"""Symetrie geometrique experimentale ; pas de solvePnP ni retournement brut d'image."""
import numpy as np
from politique import features,visual_state
from geometrie import project,wrap
from projection import CFG
class SymetrieCalibree:
    def __init__(self,policy,cote=1):
        self.policy=policy;self.d=policy.d;self.cote=cote;self.reset_estimator()
    def reset_estimator(self):
        self.policy.reset_estimator();self.last_guard=False;self.last_raw_command=np.zeros(2);self.branche=None
    def predict(self,corners,history,goal):
        state=visual_state(corners);axis=-CFG['marqueur_position_m'][1]
        # Choix fixe pour un depart : aucun changement de branche pres de l'axe.
        if self.branche is None:self.branche=bool(self.cote*(state[1]-axis)<0)
        if not self.branche:
            cmd=self.policy.predict(corners,history,goal)
        else:
            reflected=state.copy();reflected[1]=2*axis-reflected[1];reflected[2]=wrap(-reflected[2])
            virtual=project(reflected)[0][0]
            h=np.asarray(history).copy();h[:,1]*=-1
            cmd=self.policy.predict(virtual,h,goal).copy();cmd[1]*=-1
        self.last_raw_command=np.asarray(cmd).copy();self.last_guard=False
        return cmd
