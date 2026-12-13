"""Detection temps reel : aucune recherche sur image agrandie 4 fois."""
import cv2
import numpy as np
class DetectorRapide:
    def __init__(self):
        d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        p=cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector=cv2.aruco.ArucoDetector(d,p)
    def detect(self,frame):
        gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        corners,ids,_=self.detector.detectMarkers(gray)
        if ids is None:return None
        matches=np.flatnonzero(ids.ravel()==23)
        return None if not len(matches) else corners[int(matches[0])].reshape(4,2)
