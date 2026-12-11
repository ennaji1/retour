"""Profil du professeur uniquement ; jamais appele par la commande reelle.

Les petits mouvements terminaux sont appris avec un plancher pour eviter
des consignes largement inferieures a un compte encodeur par periode.
L'arret image reste prioritaire. Les valeurs sont des parametres d'essai.
"""
import numpy as np
def profil_terminal(command,error_px):
    u=np.asarray(command,dtype=float).copy()
    if error_px<8:return np.zeros(2)
    if error_px<60:
        if .0001<u[0]<.012:u[0]=.012
        if .002<abs(u[1])<.03:u[1]=np.copysign(.03,u[1])
    return u
