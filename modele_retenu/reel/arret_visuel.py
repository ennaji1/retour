"""Arret visuel et plancher de vitesse ; aucun calcul PnP."""
import numpy as np

class FinitionReseau:
    """Conserver v/omega du reseau ; plancher uniquement pour une avance demandee."""
    def __init__(self,tolerance=20,vitesse_min=.04):
        self.tolerance=tolerance;self.vitesse_min=vitesse_min;self.reset()
    def reset(self):self.phase='APPROCHE';self.seq=-1;self.stable=0
    def step(self,result,pred):
        if result['seq']!=self.seq:
            self.seq=result['seq']
            self.stable=self.stable+1 if result['error']<=self.tolerance else 0
        if self.stable>=3:self.phase='CIBLE'
        if self.phase=='CIBLE':return np.zeros(2),self.phase
        cmd=np.asarray(pred,dtype=float).copy()
        if cmd[0]>0:cmd[0]=max(cmd[0],self.vitesse_min)
        return cmd,self.phase
