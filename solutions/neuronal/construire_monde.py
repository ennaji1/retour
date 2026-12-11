"""Gazebo Classic : chassis 60 cm, entraxe 40 cm, roue folle AVANT."""
import json,math
from pathlib import Path
import xml.etree.ElementTree as E
import cv2,numpy as np
ROOT=Path(__file__).resolve().parent

def node(p,tag,value=None,**attrs):
    n=E.SubElement(p,tag,**attrs)
    if value is not None:n.text=str(value)
    return n

def shape(link,name,position,size,color,collision=True,kind='box',rotation='0 0 0'):
    for tag in (['visual','collision'] if collision else ['visual']):
        v=node(link,tag,name=name+('_collision' if tag=='collision' else ''));node(v,'pose',' '.join(map(str,position))+' '+rotation)
        g=node(v,'geometry');s=node(g,kind)
        if kind=='box':node(s,'size',' '.join(map(str,size)))
        elif kind=='sphere':node(s,'radius',size[0])
        else:node(s,'radius',size[0]);node(s,'length',size[1])
        if tag=='visual':
            mat=node(v,'material')
            for param in ['ambient','diffuse']:node(mat,param,color)
            node(v,'cast_shadows','false')
        else:
            friction=node(node(v,'surface'),'friction');ode=node(friction,'ode');node(ode,'mu',.01 if kind=='sphere' else 1);node(ode,'mu2',.01 if kind=='sphere' else 1)

def mass(link,value,inertia):
    i=node(link,'inertial');node(i,'mass',value);ii=node(i,'inertia')
    for key,val in zip(['ixx','iyy','izz'],inertia):node(ii,key,val)

def build(configuration=None, output=None):
    c=json.loads((ROOT/'config/geometrie.json').read_text()) if configuration is None else configuration
    K=np.array(c['K_sim']);w,h=c['resolution_simulation']
    sdf=E.Element('sdf',version='1.7');world=node(sdf,'world',name='plateforme_avant_20261208');node(world,'gravity','0 0 -9.81')
    physics=node(world,'physics',name='ode',type='ode');node(physics,'max_step_size',.002);node(physics,'real_time_update_rate',100);ode=node(physics,'ode');solver=node(ode,'solver');node(solver,'iters',60)
    scene=node(world,'scene');node(scene,'ambient','.8 .8 .8 1');node(scene,'background','.65 .7 .75 1');node(scene,'shadows','false')
    light=node(world,'light',name='sun',type='directional');node(light,'pose','0 0 5 0 0 0');node(light,'diffuse','.8 .8 .8 1');node(light,'direction','0 0 -1')
    ground=node(world,'model',name='sol');node(ground,'static','true');ground_link=node(ground,'link',name='sol');shape(ground_link,'plan',[0,0,-.025],[20,20,.05],'.65 .65 .65 1')
    state=node(world,'plugin',name='etat',filename='libgazebo_ros_state.so');node(state,'update_rate',50)
    station=node(world,'model',name='station');node(station,'static','true');link=node(station,'link',name='station_link')
    height=c['hauteur_centre_marqueur_m'];shape(link,'colonne',[-.06,0,height/2],[.06,.12,height],'.3 .3 .3 1');shape(link,'socle',[-.12,0,.02],[.22,.32,.04],'.3 .3 .3 1')
    # Deux contacts cote a cote, sous le marqueur ; aucune nouvelle forme en U.
    for i,y in enumerate([-.07,.07]):shape(link,f'contact_{i}',[-.005,y,.18],[.02,.05,.025],'.6 .35 .1 1')
    side=c['marqueur_cote_m'];shape(link,'fond_blanc',[0,0,height],[.002,side*1.45,side*1.45],'1 1 1 1')
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    pixels=cv2.aruco.generateImageMarker(dictionary,c['aruco_id'],6) if hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.drawMarker(dictionary,c['aruco_id'],6)
    for r in range(6):
        for col in range(6):
            value=float(pixels[r,col])/255.;color=f'{value} {value} {value} 1'
            shape(link,f'aruco_{r}_{col}',[c['marqueur_xyz'][0]-.00025,(col+.5-3)*side/6,height+(3-r-.5)*side/6],[.0005,side/6,side/6],color,False)
    model=node(world,'model',name='plateforme');goal=c['pose_cible_essieu_xy_yaw'];node(model,'pose',f'{goal[0]} {goal[1]} .001 0 0 {goal[2]}')
    body=node(model,'link',name='base_link');mass(body,c['masse_simulation_kg'],[.2,.4,.5]);node(body.find('inertial'),'pose',' '.join(map(str,c['centre_masse_simulation_xyz_m']))+' 0 0 0');shape(body,'chassis',[c.get('centre_chassis_x_m',0),0,.19],[c['longueur_chassis_m'],c['largeur_chassis_m'],.08],'.65 .55 .35 1')
    shape(body,'boitier_camera',[c['camera_devant_essieu_m']-.025,0,c['hauteur_camera_m']],[.05,.08,.04],'.08 .08 .08 1',False)
    # Sphere de contact rigide sur le chassis : evite la flexion numerique d'un joint fixe tres leger.
    shape(body,'roue_folle_avant',[c['roue_folle_x_m'],0,.04],[.04],'.1 .1 .1 1',True,'sphere')
    radius=c['rayon_roue_m']
    for name,y in [('gauche',c['entraxe_m']/2),('droite',-c['entraxe_m']/2)]:
        wheel=node(model,'link',name='roue_'+name);node(wheel,'pose',f'0 {y} {radius} 0 0 0');mass(wheel,.5,[.002,.003,.002]);shape(wheel,'pneu',[0,0,0],[radius,.035],'.08 .08 .08 1',True,'cylinder',rotation=f'{math.pi/2} 0 0')
        joint=node(model,'joint',name='joint_'+name,type='revolute');node(joint,'parent','base_link');node(joint,'child','roue_'+name);axis=node(joint,'axis');node(axis,'xyz','0 1 0');limits=node(axis,'limit');node(limits,'lower',-1e16);node(limits,'upper',1e16)
    drive=node(model,'plugin',name='differentiel',filename='libgazebo_ros_diff_drive.so');ros=node(drive,'ros');node(ros,'namespace','/');node(ros,'remapping','cmd_vel:=/simulation/cmd_vel');node(ros,'remapping','odom:=/simulation/odom')
    for key,value in [('update_rate',50),('left_joint','joint_gauche'),('right_joint','joint_droite'),('wheel_separation',c['entraxe_m']),('wheel_diameter',2*radius),('max_wheel_torque',c['couple_roue_simulation_nm']),('max_wheel_acceleration',c['acceleration_roue_m_s2']),('publish_odom','true'),('publish_odom_tf','false'),('publish_wheel_tf','false'),('odometry_frame','odom'),('robot_base_frame','base_link')]:node(drive,key,value)
    js=node(model,'plugin',name='encodeurs',filename='libgazebo_ros_joint_state_publisher.so');ros=node(js,'ros');node(ros,'namespace','/');node(ros,'remapping','joint_states:=/simulation/joint_states');node(js,'update_rate',50);node(js,'joint_name','joint_gauche');node(js,'joint_name','joint_droite')
    sensor=node(body,'sensor',name='camera',type='camera');roll,pitch,yaw=c['montage_camera_rpy_rad'];node(sensor,'pose',f"{c['camera_devant_essieu_m']} 0 {c['hauteur_camera_m']} {roll} {pitch} {yaw}");node(sensor,'always_on','true');node(sensor,'update_rate',c.get('camera_hz_gazebo',10))
    camera=node(sensor,'camera',name='camera');node(camera,'horizontal_fov',2*math.atan(w/(2*K[0,0])));image=node(camera,'image');node(image,'width',w);node(image,'height',h);node(image,'format','R8G8B8');clip=node(camera,'clip');node(clip,'near',.01);node(clip,'far',20)
    intrinsic=node(node(camera,'lens'),'intrinsics')
    for key,value in [('fx',K[0,0]),('fy',K[1,1]),('cx',K[0,2]),('cy',K[1,2]),('s',0)]:node(intrinsic,key,value)
    camplugin=node(sensor,'plugin',name='camera_ros',filename='libgazebo_ros_camera.so');ros=node(camplugin,'ros');node(ros,'namespace','/');node(ros,'remapping','camera/image_raw:=/simulation/image_raw');node(ros,'remapping','camera/camera_info:=/simulation/camera_info');node(camplugin,'camera_name','camera');node(camplugin,'frame_name','camera_optical_frame')
    for key,value in [('cx',K[0,2]),('cy',K[1,2]),('focal_length',K[0,0]),('P_fx',K[0,0]),('P_fy',K[1,1]),('P_cx',K[0,2]),('P_cy',K[1,2])]:node(camplugin,key,value)
    destination=Path(output) if output is not None else ROOT/'simulation/plateforme.world'
    destination.parent.mkdir(parents=True,exist_ok=True)
    E.indent(sdf);E.ElementTree(sdf).write(destination,encoding='utf-8',xml_declaration=True)
    print(destination)
if __name__=='__main__':build()
