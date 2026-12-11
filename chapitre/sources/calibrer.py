"""Damier plan : initialisation de Zhang puis ajustement OpenCV des intrinseques et de la distorsion."""
import argparse,json,os,time
from pathlib import Path
from datetime import datetime,timezone
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
import cv2
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parent
PATTERN=(7,8)  # coins INTERIEURS ; impression : 8 x 9 carreaux
SQUARE=.020   # metres ; mesurer la feuille imprimee avant utilisation
cv2.setNumThreads(1)

def detect(image):
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY
    ok,corners=cv2.findChessboardCornersSB(gray,PATTERN,flags=flags)
    return corners.astype(np.float32) if ok else None

def capture(args):
    args.images.mkdir(parents=True,exist_ok=True)
    source=int(args.camera) if args.camera.isdigit() else args.camera
    cap=cv2.VideoCapture(source,cv2.CAP_V4L2)
    if not cap.isOpened():raise RuntimeError('Camera non ouverte : '+args.camera)
    cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,args.largeur);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,args.hauteur)
    cap.set(cv2.CAP_PROP_FPS,15);cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
    cap.set(cv2.CAP_PROP_AUTOFOCUS,0);cap.set(cv2.CAP_PROP_FOCUS,args.focus)
    print('ESPACE : enregistrer et detecter le damier ; Q : quitter. Viser 25 a 40 vues variees.',flush=True)
    count=0;message='';meta={'camera':args.camera,'resolution_demandee':[args.largeur,args.hauteur],'focus_demande':args.focus,'pattern_coins_interieurs':PATTERN,'carreau_m':args.carreau}
    name='Calibration Zhang | ESPACE capture | Q quitter'
    try:
        while True:
            ok,frame=cap.read()
            if not ok:raise RuntimeError('Lecture camera impossible')
            view=frame.copy();h,w=frame.shape[:2]
            cv2.putText(view,f'{w}x{h} | {count} images | '+message,(20,35),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,200,0),2)
            cv2.imshow(name,cv2.resize(view,(min(w,1280),round(h*min(w,1280)/w))))
            key=cv2.waitKey(1)&255
            if key in (ord('q'),27):break
            if key in (32,ord('c')):
                corners=detect(frame)
                if corners is None:message='Damier incomplet ou non detecte';continue
                stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
                path=args.images/('vue_'+stamp+'.png')
                if not cv2.imwrite(str(path),frame):raise RuntimeError('Ecriture image impossible')
                meta.update(resolution_reelle=[w,h],focus_lu=cap.get(cv2.CAP_PROP_FOCUS),autofocus_lu=cap.get(cv2.CAP_PROP_AUTOFOCUS))
                path.with_suffix('.json').write_text(json.dumps(meta,indent=2))
                count+=1;message='Enregistree : varier position, angle et distance'
                print(path,flush=True)
            try:
                if cv2.getWindowProperty(name,cv2.WND_PROP_VISIBLE)<1:break
            except cv2.error:break
    finally:cap.release();cv2.destroyAllWindows()

def calibrate(args):
    paths=sorted(p for p in args.images.rglob('*') if p.suffix.lower() in ('.png','.jpg','.jpeg','.bmp'))
    obj=np.zeros((PATTERN[0]*PATTERN[1],3),np.float32)
    obj[:,:2]=np.mgrid[0:PATTERN[0],0:PATTERN[1]].T.reshape(-1,2)*args.carreau
    objects=[];pixels=[];accepted=[];rejected=[];size=None
    for path in paths:
        image=cv2.imread(str(path))
        if image is None:rejected.append(str(path));continue
        current=(image.shape[1],image.shape[0])
        if size is None:size=current
        if current!=size:raise RuntimeError(f'Resolutions melangees : {path} = {current}, attendu {size}. Calibrer une seule resolution.')
        corners=detect(image)
        if corners is None:rejected.append(str(path));continue
        objects.append(obj.copy());pixels.append(corners);accepted.append(path)
        print('Detecte',len(accepted),path.name,flush=True)
    if len(accepted)<12:raise RuntimeError(f'{len(accepted)} vues valides : au moins 12 requises, 25 a 40 recommandees, bien reparties et inclinees.')
    criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,100,1e-10)
    # Sans intrinseques fournies : initialisation planaire puis optimisation
    # conjointe K, k1,k2,p1,p2,k3 et pose de chaque vue.
    rms,k,d,rvecs,tvecs,std_k,std_ext,per_view=cv2.calibrateCameraExtended(objects,pixels,size,None,None,flags=0,criteria=criteria)
    folder=args.sortie/datetime.now(timezone.utc).strftime('calibration_%Y%m%dT%H%M%S_%fZ');folder.mkdir(parents=True)
    views=[]
    for path,uv,rv,tv in zip(accepted,pixels,rvecs,tvecs):
        projected=cv2.projectPoints(obj,rv,tv,k,d)[0]
        error=np.linalg.norm((projected-uv).reshape(-1,2),axis=1)
        views.append(dict(image=str(path),rms_px=float(np.sqrt(np.mean(error**2))),max_px=float(error.max()),rotation_rodrigues=rv.ravel().tolist(),translation_m=tv.ravel().tolist()))
    report=dict(methode='Zhang : initialisation planaire et ajustement non lineaire OpenCV',coins_interieurs=list(PATTERN),carreau_m=args.carreau,resolution=list(size),K=k.tolist(),distorsion_ordre=['k1','k2','p1','p2','k3'],distorsion=d.ravel().tolist(),rms_reprojection_px=float(rms),ecarts_types_intrinseques=std_k.ravel().tolist(),vues=views,images_refusees=rejected,opencv=cv2.__version__,note='Les erreurs de reprojection sont mesurees sur les vues de calibration ; verifier ensuite avec de nouvelles images independantes.')
    (folder/'calibration.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
    def matrix(rows,cols,data):return dict(rows=rows,cols=cols,data=np.asarray(data).ravel().tolist())
    ros=dict(image_width=size[0],image_height=size[1],camera_name='logitech_c920',camera_matrix=matrix(3,3,k),distortion_model='plumb_bob',distortion_coefficients=matrix(1,5,d),rectification_matrix=matrix(3,3,np.eye(3)),projection_matrix=matrix(3,4,np.c_[k,np.zeros(3)]))
    (folder/'camera.yaml').write_text(yaml.safe_dump(ros,sort_keys=False))
    np.savez(folder/'parametres.npz',K=k,dist=d,resolution=size,carreau_m=args.carreau,coins_interieurs=PATTERN)
    with (folder/'erreurs_par_vue.csv').open('w') as f:
        f.write('image,rms_px,max_px\n')
        for view in views:f.write(f'"{view["image"]}",{view["rms_px"]},{view["max_px"]}\n')
    first=cv2.imread(str(accepted[0]));cv2.imwrite(str(folder/'exemple_corrige.png'),cv2.undistort(first,k,d,None,k))
    overview=np.full((size[1],size[0],3),255,np.uint8)
    for i,uv in enumerate(pixels):
        color=tuple(int(x) for x in np.random.default_rng(i).integers(30,220,3))
        for x,y in uv.reshape(-1,2):cv2.circle(overview,(round(float(x)),round(float(y))),3,color,-1)
    cv2.imwrite(str(folder/'repartition_des_coins.png'),overview)
    print(f'\n{len(accepted)} vues ; RMS {rms:.4f} px\nK =\n{k}\nDistorsion = {d.ravel()}\nResultats : {folder}',flush=True)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=['capture','calibrer']);p.add_argument('--camera',default='/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0');p.add_argument('--largeur',type=int,default=1920);p.add_argument('--hauteur',type=int,default=1080);p.add_argument('--focus',type=int,default=0);p.add_argument('--images',type=Path,default=ROOT/'images');p.add_argument('--sortie',type=Path,default=ROOT/'resultats');p.add_argument('--carreau',type=float,default=SQUARE,help='Cote reel mesure en metres ; PDF fourni : .020')
    args=p.parse_args()
    if args.carreau<=0:p.error('Carreau strictement positif')
    capture(args) if args.action=='capture' else calibrate(args)
if __name__=='__main__':main()
