"""Detection ArUco multi-echelle; tous les coins proviennent des pixels courants."""
import cv2,numpy as np
class Detector:
 def __init__(self):
  self.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
  self.params=cv2.aruco.DetectorParameters_create() if not hasattr(cv2.aruco,'ArucoDetector') else cv2.aruco.DetectorParameters()
  self.params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX;self.params.cornerRefinementMinAccuracy=.01
  self.last=None
 def native(self,g):
  return cv2.aruco.ArucoDetector(self.dictionary,self.params).detectMarkers(g) if hasattr(cv2.aruco,'ArucoDetector') else cv2.aruco.detectMarkers(g,self.dictionary,parameters=self.params)
 def one(self,g):
  c,ids,_=self.native(g)
  return None if ids is None or 23 not in ids.flatten() else np.array(c[list(ids.flatten()).index(23)]).reshape(4,2)
 def detect(self,frame):
  g=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY) if frame.ndim==3 else frame
  found=self.one(g)
  if found is not None and (hasattr(cv2.aruco,'ArucoDetector') or np.ptp(found,axis=0).max()>70):self.last=found.copy();return found
  region=found if found is not None else self.last
  crops=[]
  if region is not None:
   margin=max(60,float(np.ptp(region,axis=0).max())*2)
   lo=np.maximum(0,np.floor(region.min(0)-margin).astype(int));hi=np.minimum([g.shape[1],g.shape[0]],np.ceil(region.max(0)+margin).astype(int))
   if np.all(hi>lo):crops.append((g[lo[1]:hi[1],lo[0]:hi[0]],lo))
  crops.append((g,np.zeros(2)))
  for crop,offset in crops:
   for scale in (2,3,4):
    c=self.one(cv2.resize(crop,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC))
    if c is not None:self.last=c/scale+offset;return self.last.copy()
   # Si le natif est valide, ne pas agrandir toute l'image apres un crop rate.
   if found is not None:break
  if found is not None:self.last=found.copy()
  return found
