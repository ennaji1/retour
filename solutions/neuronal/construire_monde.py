"""Adapte une copie du robot historique aux mesures confirmees le 12/12/2026."""
from pathlib import Path
import xml.etree.ElementTree as E
import json,math,shutil,hashlib
ROOT=Path(__file__).resolve().parent
C=json.loads((ROOT/'config/geometrie.json').read_text())
SOURCE=ROOT/'provenance/modele_source.world'
def pose(n):return list(map(float,n.findtext('pose','0 0 0 0 0 0').split()))
def put(n,tag,value):
 q=n.find(tag)
 if q is None:q=E.SubElement(n,tag)
 q.text=str(value);return q
def setpose(n,p):put(n,'pose',' '.join(map(str,p)))
def main():
 out=ROOT/'simulation';out.mkdir(exist_ok=True);mesh=out/'models/robot_maquette/meshes';mesh.mkdir(parents=True,exist_ok=True)
 if not (mesh/'plateau.stl').exists():raise FileNotFoundError('Maillage livre manquant: '+str(mesh/'plateau.stl'))
 tree=E.parse(SOURCE);world=tree.find('world');world.set('name','nouvel_apprentissage_20261212')
 put(world.find('physics'),'max_step_size',.002);put(world.find('physics'),'real_time_update_rate',500)
 pl=E.SubElement(world,'plugin',name='etat_evaluation',filename='libgazebo_ros_state.so');put(pl,'update_rate',50)
 robot=world.find("model[@name='robot_camera_mobile']");setpose(robot,[-1,0,.0002,0,0,0])
 base=robot.find("link[@name='base_link']")
 # Plateaux centre a -7.5 cm: face avant +15 cm, arriere -30 cm.
 for n in list(base):
  if n.tag not in ('visual','collision'):continue
  p=pose(n);p[0]-=.075;setpose(n,p)
  name=n.get('name','')
  if name.startswith('plateau'):
   if n.find('geometry/box/size') is not None:put(n.find('geometry/box'),'size','.45 .42 .018')
   if n.find('geometry/mesh') is not None:put(n.find('geometry/mesh'),'scale','1 .9882352941176471 1')
  if name=='support_camera':setpose(n,[.145,0,.218,0,0,0]);put(n.find('geometry/box'),'size','.012 .025 .15')
  if name=='boitier_camera':
   # Boitier derriere le centre optique dans le repere propre incline de la camera.
   import numpy as np
   pos=np.array(C['camera_xyz_essieu_m'])-np.array(C['camera_rotation_locale'])[:,0]*.018
   setpose(n,pos.tolist()+C['camera_rpy_rad']);put(n.find('geometry/box'),'size','.035 .07 .035')
  if name.startswith('contact_robot_') or name.startswith('vis_contact_'):
   i=int(name.split('_')[2]);p=pose(n);p[0]=.156 if n.find('geometry/box') is not None else .1592;p[1]=(-1 if i==0 else 1)*.05;p[2]=.20;setpose(n,p)
  if name.startswith('support_contacts'):setpose(n,[.15,0,.20,0,0,0]);put(n.find('geometry/box'),'size','.012 .18 .05')
 for n in robot.findall('link'):
  if n is base:continue
  p=pose(n);p[0]-=.1
  if n.get('name')=='left_wheel':p[1]=C['entraxe_m']/2
  if n.get('name')=='right_wheel':p[1]=-C['entraxe_m']/2
  setpose(n,p)
 sensor=base.find("sensor[@name='camera']");setpose(sensor,C['camera_xyz_essieu_m']+C['camera_rpy_rad']);put(sensor,'update_rate',15)
 camera=sensor.find('camera');w,h=C['resolution'];K=C['K'];put(camera,'horizontal_fov',2*math.atan(w/(2*K[0][0])))
 put(camera.find('image'),'width',w);put(camera.find('image'),'height',h);put(camera.find('clip'),'near',.005)
 lens=put(camera,'lens','');intr=E.SubElement(lens,'intrinsics')
 for k,v in [('fx',K[0][0]),('fy',K[1][1]),('cx',K[0][2]),('cy',K[1][2]),('s',0)]:put(intr,k,v)
 plugin=sensor.find('plugin')
 for n in list(plugin):
  if n.tag in ('cx','cy','focal_length','P_fx','P_fy','P_cx','P_cy'):plugin.remove(n)
 for k,v in [('cx',K[0][2]),('cy',K[1][2]),('focal_length',K[0][0]),('P_fx',K[0][0]),('P_fy',K[1][1]),('P_cx',K[0][2]),('P_cy',K[1][2])]:put(plugin,k,v)
 put(robot.find("plugin[@name='drive']"),'wheel_separation',C['entraxe_m']);put(robot.find("plugin[@name='drive']"),'max_wheel_acceleration',.3)
 station=world.find("model[@name='station_fixe']");setpose(station,[C['marqueur_position_m'][0]+.00455+.025,C['marqueur_position_m'][1],0,0,0,math.pi])
 for n in station.findall('.//visual')+station.findall('.//collision'):
  name=n.get('name','');p=pose(n)
  if name.startswith('aruco') or name.startswith('panneau_blanc'):p[0]+=.025;p[2]+=C['marqueur_position_m'][2]-.5;setpose(n,p)
  if name.startswith(('contact_station_','isolant_contact_','vis_')):
   nums=[int(a) for a in name.split('_') if a.isdigit()];i=nums[0] if nums else 0;p[1]=(-1 if i==0 else 1)*.05;p[2]=.20;setpose(n,p)
 for uri in tree.findall('.//mesh/uri'):uri.text='model://robot_maquette/meshes/plateau.stl'
 # Vue d'ensemble rendue, independante des entrees de commande.
 overview=E.SubElement(world,'model',name='vue_ensemble');put(overview,'static','true');setpose(overview,[-1.1,0,4.5,0,math.pi/2,0])
 link=E.SubElement(overview,'link',name='vue');sensor2=E.SubElement(link,'sensor',name='camera_ensemble',type='camera');put(sensor2,'always_on','true');put(sensor2,'update_rate',2)
 cam=E.SubElement(sensor2,'camera');put(cam,'horizontal_fov',1.35);im=E.SubElement(cam,'image');put(im,'width',1024);put(im,'height',768);put(im,'format','R8G8B8');clip=E.SubElement(cam,'clip');put(clip,'near',.01);put(clip,'far',30)
 plugin2=E.SubElement(sensor2,'plugin',name='ensemble_ros',filename='libgazebo_ros_camera.so');ros=E.SubElement(plugin2,'ros');put(ros,'namespace','/');E.SubElement(ros,'remapping').text='camera_ensemble/image_raw:=/ensemble/image_raw';E.SubElement(ros,'remapping').text='camera_ensemble/camera_info:=/ensemble/camera_info';put(plugin2,'camera_name','camera_ensemble');put(plugin2,'frame_name','ensemble')
 E.indent(tree);tree.write(out/'robot.world',encoding='utf-8',xml_declaration=True)
 (out/'provenance.json').write_text(json.dumps({'source':str(SOURCE),'sha256_source':hashlib.sha256(SOURCE.read_bytes()).hexdigest(),'support_camera':'forme indicative derriere le centre optique','masse_inertie_frottement':'hypotheses heritees du robot historique; dimensions mesurees remplacees','geometrie':C},indent=2))
if __name__=='__main__':main()
