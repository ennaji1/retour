from pathlib import Path
import json,csv
import numpy as np,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch,FancyArrowPatch
O=Path(__file__).resolve().parents[1]
rows=list(csv.DictReader((O/'donnees/erreurs_coins.csv').open()));summary=json.loads((O/'donnees/synthese.json').read_text());poses=json.loads((O/'donnees/poses_pnp.json').read_text());renders=json.loads((O/'donnees/coins_gazebo.json').read_text());E=np.array([float(r['erreur_px']) for r in rows]);du=np.array([float(r['delta_u']) for r in rows]);dv=np.array([float(r['delta_v']) for r in rows]);photo=summary['par_photo'];number=np.arange(1,27);rms=np.array([v['rms_gazebo_rectifie_px'] for v in photo]);maximum=np.array([v['max_gazebo_rectifie_px'] for v in photo]);pnp=np.array([v['rms_pnp_brut_px'] for v in photo]);native=np.array([v['projection_rendu_max_px'] for v in renders]);P=np.array([v['camera_position_marker_m'] for v in poses])
assert len(rows)==104 and len(poses)==26 and np.isclose(np.sqrt(np.mean(E**2)),summary['rms_global_rectifie_px'])
stats={'photos':26,'coins':104,'rms_euclidien_px':float(np.sqrt(np.mean(E**2))),'erreur_mediane_px':float(np.median(E)),'percentile_95_px':float(np.quantile(E,.95)),'erreur_max_px':float(E.max()),'coins_sous_1px':int((E<=1).sum()),'coins_sous_2px':int((E<=2).sum()),'biais_u_px':float(du.mean()),'biais_v_px':float(dv.mean()),'rms_reprojection_pnp_mediane_px':float(np.median(pnp)),'ecart_rendu_projection_max_px':float(native.max()),'distance_normale_pnp_min_m':float(P[:,2].min()),'distance_normale_pnp_max_m':float(P[:,2].max()),'precision_metrique':'Non mesuree dans cette campagne : les poses proviennent du meme K et des memes pixels.'}
(O/'donnees/statistiques.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2))
G='#13522E';V='#1F774A';D='#212B33';A='#8A6A42';plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,'text.color':D,'axes.labelcolor':D,'axes.titleweight':'bold','figure.dpi':160})
def save(fig,name):
 fig.savefig(O/'figures'/(name+'.png'),dpi=170,bbox_inches='tight');fig.savefig(O/'figures'/(name+'.pdf'),bbox_inches='tight');plt.close(fig)
# Workflow: real image / generated image branches converge only at comparison.
def box(ax,xy,text,width=.25,height=.12,fill='#EDF5EF'):
 x,y=xy;patch=FancyBboxPatch((x-width/2,y-height/2),width,height,boxstyle='round,pad=0.012,rounding_size=0.015',facecolor=fill,edgecolor=G,lw=1.4);ax.add_patch(patch);ax.text(x,y,text,ha='center',va='center',fontsize=10,color=D);return xy

def arrow(ax,a,b,label=None):
 ax.add_patch(FancyArrowPatch(a,b,arrowstyle='-|>',mutation_scale=15,color=G,lw=1.5,connectionstyle='arc3,rad=0'))
 if label:ax.text((a[0]+b[0])/2,(a[1]+b[1])/2,label,fontsize=8,ha='center',va='bottom',color=D,bbox=dict(facecolor='white',edgecolor='none',pad=1))
fig,ax=plt.subplots(figsize=(11,8));ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off');ax.set_title('De la photographie réelle à sa reproduction dans Gazebo',fontsize=15,pad=18)
box(ax,(.17,.86),'26 photos réelles\n1920 × 1080');box(ax,(.50,.86),'Détection ArUco 23\n4 coins ordonnés');box(ax,(.83,.86),'Calibration Zhang\nK et distorsion',fill='#F4F1EB');arrow(ax,(.30,.86),(.36,.86));arrow(ax,(.76,.79),(.61,.70),'K et distorsion');arrow(ax,(.83,.79),(.83,.47),'intrinsèques')
box(ax,(.50,.63),'Estimation PnP\nrotation R et translation t');arrow(ax,(.50,.79),(.50,.70),'coins + carré de 10 cm')
box(ax,(.17,.40),'Coins réels rectifiés\navec K et distorsion');box(ax,(.50,.40),'Pose de la caméra\nC = −Rᵀt\nconversion des axes');arrow(ax,(.50,.56),(.50,.47));arrow(ax,(.17,.79),(.17,.47),'branche réelle')
box(ax,(.83,.40),'Rendu Gazebo\nimage + camera_info');arrow(ax,(.64,.40),(.69,.40))
box(ax,(.83,.19),'Coins simulés détectés\nconvertis vers le même K');arrow(ax,(.83,.33),(.83,.26))
box(ax,(.40,.08),'Écarts des 104 coins\nimages comparées, tableaux et courbes',width=.40,height=.10);arrow(ax,(.17,.33),(.17,.08));arrow(ax,(.17,.08),(.18,.08));arrow(ax,(.69,.19),(.61,.08));ax.text(.01,-.025,'La pose Gazebo est estimée depuis les photos par PnP. Les deux images sont comparées dans un même repère pixel.',fontsize=9)
save(fig,'01_deroulement_methode')
# Optical conventions and mapping.
fig,ax=plt.subplots(figsize=(11,5));ax.axis('off');ax.set(xlim=(0,1),ylim=(0,1));ax.set_title('Passage de la pose PnP à la caméra Gazebo',fontsize=14,pad=20)
box(ax,(.18,.66),'Marqueur\n4 points 3D connus\ncôté 10 cm',width=.25,height=.22);box(ax,(.53,.66),'PnP : Popt = R Pmarq + t\n\nCmarq = −Rᵀt',width=.31,height=.22);box(ax,(.86,.66),'Caméra virtuelle\nposition C\norientation complète',width=.24,height=.22);arrow(ax,(.32,.66),(.36,.66),'4 pixels + K');arrow(ax,(.70,.66),(.73,.66))
ax.text(.05,.31,'Repère optique : droite, bas, avant.\nRepère caméra Gazebo : avant, gauche, haut.',fontsize=11,va='top');ax.text(.53,.31,'Rcaméra→marqueur = Rᵀ A\n\nA = [[0, −1, 0], [0, 0, −1], [1, 0, 0]]',fontsize=11,va='top');ax.text(.05,.02,'La translation t de PnP n’est pas directement la position de la caméra. Le test porte sur une caméra libre, sans châssis.',fontsize=10);save(fig,'02_pose_camera')
# Errors per image: all 26 (no sample selection for statistics).
fig,axs=plt.subplots(2,1,figsize=(11,6),sharex=True);axs[0].plot(number,rms,'o-',color=V,label='RMS des 4 coins');axs[0].plot(number,maximum,'s--',color=D,ms=4,label='Coin le plus éloigné');axs[0].axhline(stats['rms_euclidien_px'],ls=':',color=A,label=f"RMS global = {stats['rms_euclidien_px']:.3f} px");axs[0].set(ylabel='Écart réel rectifié / Gazebo (px)',title='Correspondance sur les 26 photographies');axs[0].legend(ncol=3,fontsize=9)
axs[1].plot(number,pnp,'o-',color=V,label='Ajustement PnP aux pixels réels');axs[1].plot(number,native,'s--',color=D,ms=4,label='Rendu Gazebo / projection idéale de la pose');axs[1].set(xlabel='Photo',ylabel='Résidu (px)',xticks=number);axs[1].legend(fontsize=9)
for a in axs:a.grid(alpha=.18)
fig.tight_layout();save(fig,'03_erreurs_par_photo')
fig,axs=plt.subplots(1,2,figsize=(10.5,4));axs[0].hist(E,bins=np.linspace(0,2,13),color=V,edgecolor='white');axs[0].axvline(stats['erreur_mediane_px'],ls='--',color=D,label=f"Médiane : {stats['erreur_mediane_px']:.3f} px");axs[0].set(xlabel='Distance euclidienne d’un coin (px)',ylabel='Nombre de coins',title='Distribution des 104 écarts');axs[0].legend()
ordered=np.sort(E);axs[1].step(ordered,np.arange(1,105)/104*100,where='post',color=V,lw=2);axs[1].axvline(1,ls=':',color=D);axs[1].axhline(95,ls=':',color=A);axs[1].set(xlabel='Seuil d’erreur (px)',ylabel='Coins sous ce seuil (%)',ylim=(0,103),xlim=(0,2),title='Répartition cumulée');axs[1].text(.05,.88,f"104/104 coins sous 2 px\nP95 : {stats['percentile_95_px']:.3f} px",transform=axs[1].transAxes,bbox=dict(facecolor='white',edgecolor='none'))
for a in axs:a.grid(alpha=.18)
fig.tight_layout();save(fig,'04_distribution_erreurs')
fig,axs=plt.subplots(1,3,figsize=(13,4));
for ax,key_real,key_sim,title,limit in [(axs[0],'u_reel_rectifie','u_gazebo','Coordonnée horizontale u',1920),(axs[1],'v_reel_rectifie','v_gazebo','Coordonnée verticale v',1080)]:
 real=np.array([float(r[key_real]) for r in rows]);sim=np.array([float(r[key_sim]) for r in rows]);ax.scatter(real,sim,s=12,color=V,alpha=.8);ax.plot([0,limit],[0,limit],'--',color=D,lw=1);ax.set(xlabel='Réel rectifié (px)',ylabel='Gazebo (px)',title=title);ax.set_aspect('equal',adjustable='box')
axs[2].scatter(du,dv,s=17,color=V,alpha=.7);axs[2].axhline(0,color=D,lw=1);axs[2].axvline(0,color=D,lw=1);axs[2].set(xlabel='Δu (px)',ylabel='Δv (px)',title='Résidus signés : Gazebo − réel');axs[2].set_aspect('equal',adjustable='box');fig.tight_layout();save(fig,'05_correspondance_pixels')
fig,axs=plt.subplots(1,2,figsize=(10.5,4.5));sc=axs[0].scatter(P[:,0],P[:,2],c=number,cmap='viridis',s=45);axs[0].plot([-.05,.05],[0,0],lw=4,color=D);axs[0].set(xlabel='Position latérale (m)',ylabel='Distance normale au marqueur (m)',title='Positions PnP dans le plan horizontal');axs[0].set_aspect('equal',adjustable='datalim');fig.colorbar(sc,ax=axs[0],label='Photo');axs[1].scatter(P[:,2],rms,color=V);axs[1].set(xlabel='Distance normale PnP (m)',ylabel='RMS réel rectifié / Gazebo (px)',title='Écart en fonction de la distance estimée');
for a in axs:a.grid(alpha=.18)
fig.tight_layout();save(fig,'06_positions_observees')

print('Figures 01 a 06 regenerees.')
