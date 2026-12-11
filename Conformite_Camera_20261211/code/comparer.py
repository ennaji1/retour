#!/usr/bin/env python3
"""Comparaison des detections reelles rectifiees aux detections du rendu Gazebo."""
import argparse,csv,json,os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/matplotlib_verification_calibration')
import cv2
import numpy as np
cv2.setNumThreads(1)
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from vision import load_calibration


def compare(folder):
    folder=Path(folder);k,d,(w,h),_=load_calibration(folder/'calibration.yaml')
    config=json.loads((folder/'configuration.json').read_text())
    imposed=config.get('pose_imposee',False)
    poses={p['image']:p for p in json.loads((folder/'poses.json').read_text())}
    renders=json.loads((folder/'rendus.json').read_text())
    output=folder/'comparaisons';output.mkdir(exist_ok=True)
    rows=[];views=[];reals=[];simulations=[];planche=[]
    # Pour produire une image simulee redistordue dans les pixels de la camera brute.
    yy,xx=np.mgrid[0:h,0:w].astype(np.float32)
    rays=cv2.undistortPoints(np.stack((xx,yy),axis=-1).reshape(-1,1,2),k,d,P=k).reshape(h,w,2)
    for render in renders:
        if render['status']!='ok':continue
        p=poses[render['image']];real=np.array(p['rectified_corners_px']);sim=np.array(render['corners_gazebo_px']);delta=sim-real;norm=np.linalg.norm(delta,axis=1)
        reals.append(real);simulations.append(sim)
        views.append({'image':render['image'],'rms_gazebo_rectifie_px':float(np.sqrt(np.mean(norm**2))),
                      'max_gazebo_rectifie_px':float(norm.max()),'rms_pnp_brut_px':p.get('reprojection_rms_px'),
                      'camera_position_marker_m':p['camera_position_marker_m']})
        for i in range(4):rows.append([render['image'],i,*p['raw_corners_px'][i],*real[i],*sim[i],*delta[i],norm[i]])
        image_real=cv2.imread(str(folder/'photos'/render['image']))
        image_sim=cv2.imread(str(folder/'gazebo'/render['gazebo_image']))
        corrected=cv2.undistort(image_real,k,d,None,k)
        cv2.imwrite(str(output/(Path(render['image']).stem+'_reel_rectifie.png')),corrected)
        raw_sim=cv2.remap(image_sim,rays[:,:,0],rays[:,:,1],cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
        cv2.imwrite(str(output/(Path(render['image']).stem+'_gazebo_redistordu.png')),raw_sim)
        for image,points,label in [(corrected,real,'REEL RECTIFIE'),(image_sim,sim,'GAZEBO RENDU')]:
            cv2.polylines(image,[points.astype(np.int32)],True,(0,255,0),2)
            for i,point in enumerate(points):cv2.putText(image,str(i),tuple(point.astype(int)),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,0,255),2)
            cv2.putText(image,label,(20,40),cv2.FONT_HERSHEY_SIMPLEX,1,(0,0,0),4)
            cv2.putText(image,label,(20,40),cv2.FONT_HERSHEY_SIMPLEX,1,(0,255,255),1)
        pair=cv2.resize(np.hstack((corrected,image_sim)),(1600,round(h/w*800)))
        cv2.imwrite(str(output/(Path(render['image']).stem+'_comparaison.jpg')),pair)
        planche.append(cv2.resize(pair,(800,round(h/w*400))))
    with (folder/'erreurs_coins.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['image','coin','u_reel_brut','v_reel_brut','u_reel_rectifie','v_reel_rectifie','u_gazebo','v_gazebo','delta_u','delta_v','erreur_px']);writer.writerows(rows)
    if not views:raise RuntimeError('Aucun marqueur detecte dans les rendus ; voir images gazebo/ et rendus.json')
    real=np.asarray(reals);sim=np.asarray(simulations)
    plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.2,'figure.dpi':140})
    fig,axes=plt.subplots(2,2,figsize=(12,9))
    x=np.arange(1,len(views)+1);axes[0,0].plot(x,[v['rms_gazebo_rectifie_px'] for v in views],'o-',label='Reel rectifie / Gazebo')
    if not imposed:
        axes[0,0].plot(x,[v['rms_pnp_brut_px'] for v in views],'s--',label='Reprojection PnP brute')
    axes[0,0].set(xlabel='Numero de photo comparee',ylabel='RMS des 4 coins (pixels)');axes[0,0].legend()
    for ax,component,label,bound in [(axes[0,1],0,'u',w),(axes[1,0],1,'v',h)]:
        ax.scatter(real[:,:,component],sim[:,:,component],s=16)
        ax.plot([0,bound],[0,bound],'k--',lw=1)
        ax.set(xlabel=f'{label} reel rectifie (px)',ylabel=f'{label} Gazebo (px)',xlim=(0,bound),ylim=(0,bound))
    delta=sim-real
    gain=min(10.,100./max(float(np.linalg.norm(delta,axis=2).max()),1e-6))
    axes[1,1].quiver(real[:,:,0],real[:,:,1],delta[:,:,0]*gain,delta[:,:,1]*gain,angles='xy',scale_units='xy',scale=1,color='tab:red')
    axes[1,1].scatter(real[:,:,0],real[:,:,1],s=8,color='black')
    axes[1,1].set(xlim=(-120,w+120),ylim=(h+120,-120),xlabel='u reel rectifie (px)',ylabel='v reel rectifie (px)',title=f'Ecarts Gazebo - reel, fleches x{gain:.2f}')
    synthetic='syntheti' in config.get('source','').lower()
    fig.suptitle(('TEST SUR PHOTOS SYNTHETIQUES | ' if synthetic else '')+('Correspondance : translations mesurees et inclinaison fixe / Gazebo' if imposed else 'Correspondance camera : poses estimees par PnP'))
    fig.tight_layout();fig.savefig(folder/'graphiques_correspondance.png');fig.savefig(folder/'graphiques_correspondance.pdf');plt.close(fig)
    stacked=np.vstack(planche);cv2.imwrite(str(folder/'planche_comparaison.jpg'),stacked)
    positions=np.array([v['camera_position_marker_m'] for v in views])
    fig,ax=plt.subplots(figsize=(7,5))
    scatter=ax.scatter(positions[:,0],positions[:,2],c=np.arange(len(views)),cmap='viridis',s=45)
    for i,position in enumerate(positions):ax.annotate(str(i+1),(position[0],position[2]),xytext=(4,4),textcoords='offset points')
    ax.plot([-.05,.05],[0,0],'k-',lw=4,label='Marqueur')
    ax.set(xlabel='Decalage lateral Y saisi : droite (m)',ylabel='Distance normale X saisie (m)',title=('Pose imposee : projection dans le plan XZ' if imposed else 'Positions estimees PnP : projection dans le plan XZ'))
    ax.axis('equal');ax.legend();fig.tight_layout();fig.savefig(folder/'poses_estimees.png');plt.close(fig)
    summary={'photos_soumises':len(poses),'poses_pnp_valides':sum(p['status']=='ok' for p in poses.values()),
             'photos_rendues':len(renders),'photos_comparees':len(views),
             'rms_global_rectifie_px':float(np.sqrt(np.mean((sim-real)**2)*2)),
             'erreur_max_rectifie_px':float(np.linalg.norm(sim-real,axis=2).max()),'par_photo':views,
             'interpretation':'Test de coherence conditionne par K : les poses PnP sont estimees avec ce meme K. Une validation independante demande des poses physiques mesurees.',
             'gazebo_distorsion':'Rendu pinhole, meme K ; comparaison principale aux coins reels rectifies. Image redistordue generee separement avec OpenCV.'}
    checks=[r['projection_rendu_max_px'] for r in renders if 'projection_rendu_max_px' in r]
    if imposed:
        summary.pop('poses_pnp_valides')
        summary['poses_imposees']=len(poses)
        summary['interpretation']='Comparaison aux translations mesurees au metre et a l inclinaison fixe estimee precedemment par PnP ; yaw et roulis imposes nuls. Les ecarts incluent les incertitudes de placement, orientation, dimensions et planeite du marqueur.'
    summary['photos_non_comparees']=[{'image':r['image'],'raison':r['status']} for r in renders if r['status']!='ok']
    summary['source_images']=config.get('source','Photos camera fournies par utilisateur')
    summary['projection_rendu_max_px']=max(checks) if checks else None
    summary['reproduction_projection_sous_5px']=bool(checks and max(checks)<5)
    (folder/'synthese.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False))
    print(json.dumps({k:v for k,v in summary.items() if k!='par_photo'},indent=2,ensure_ascii=False),flush=True)
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('session',type=Path);a=p.parse_args();compare(a.session)
