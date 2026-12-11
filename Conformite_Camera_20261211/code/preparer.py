"""Scene de mesure independante : mire ArUco et camera libre, aucun robot."""
import json,math
from pathlib import Path
import xml.etree.ElementTree as E
import cv2
import numpy as np
from vision import load_calibration


def node(parent,tag,text=None,**attrs):
    n=E.SubElement(parent,tag,**attrs)
    if text is not None:n.text=str(text)
    return n


def tile(link,name,x,y,size,value,depth=0.,width=None):
    v=node(link,'visual',name=name)
    node(v,'pose',f'{x} {y} {depth-.0005} 0 0 0')
    box=node(node(v,'geometry'),'box');node(box,'size',f'{size} {size if width is None else width} .001')
    m=node(v,'material');c=f'{value} {value} {value} 1'
    for prop in ('ambient','diffuse','emissive'):node(m,prop,c)
    node(v,'cast_shadows','false')


def build(folder):
    folder=Path(folder);k,d,(w,h),_=load_calibration(folder/'calibration.yaml')
    config=json.loads((folder/'configuration.json').read_text());side=config['marker_side_m']
    poses=json.loads((folder/'poses.json').read_text());first=next(r for r in poses if r['status']=='ok')
    sdf=E.Element('sdf',version='1.7');world=node(sdf,'world',name='verification_camera')
    node(world,'gravity','0 0 0')
    physics=node(world,'physics',name='default',type='ode');node(physics,'max_step_size',.01);node(physics,'real_time_update_rate',100)
    scene=node(world,'scene');node(scene,'ambient','1 1 1 1');node(scene,'background','.65 .65 .65 1');node(scene,'shadows','false')
    plugin=node(world,'plugin',name='state',filename='libgazebo_ros_state.so');node(plugin,'update_rate',30)
    marker=node(world,'model',name='aruco_23');node(marker,'static','true');link=node(marker,'link',name='marker')
    tile(link,'fond_blanc',0,0,side*1.6,1.,depth=-.0011)
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    if hasattr(cv2.aruco,'generateImageMarker'):pixels=cv2.aruco.generateImageMarker(dictionary,23,6)
    else:pixels=cv2.aruco.drawMarker(dictionary,23,6)
    for row in range(6):
        for col in range(6):
            tile(link,f'case_{row}_{col}',(col+.5-3)*side/6,(3-row-.5)*side/6,side/6,float(pixels[row,col])/255)
    model=node(world,'model',name='camera_verification')
    pos=first['camera_position_marker_m'];rpy=first['camera_gazebo_rpy_rad']
    node(model,'pose',' '.join(map(str,pos+rpy)))
    link=node(model,'link',name='camera_link');node(link,'gravity','false')
    inert=node(link,'inertial');node(inert,'mass',1)
    inertia=node(inert,'inertia')
    for name in ('ixx','iyy','izz'):node(inertia,name,.01)
    sensor=node(link,'sensor',name='camera',type='camera');node(sensor,'always_on','true');node(sensor,'update_rate',10)
    camera=node(sensor,'camera',name='camera');node(camera,'horizontal_fov',2*math.atan(w/(2*k[0,0])))
    image=node(camera,'image');node(image,'width',w);node(image,'height',h);node(image,'format','R8G8B8')
    clip=node(camera,'clip');node(clip,'near',.005);node(clip,'far',30)
    lens=node(camera,'lens');intrinsics=node(lens,'intrinsics')
    for key,value in [('fx',k[0,0]),('fy',k[1,1]),('cx',k[0,2]),('cy',k[1,2]),('s',0)]:node(intrinsics,key,value)
    plugin=node(sensor,'plugin',name='camera_ros',filename='libgazebo_ros_camera.so')
    ros=node(plugin,'ros');node(ros,'namespace','/');node(ros,'remapping','camera/image_raw:=/verification/image_raw');node(ros,'remapping','camera/camera_info:=/verification/camera_info')
    node(plugin,'camera_name','camera');node(plugin,'frame_name','camera_optical_frame')
    # Le plugin ROS2 annonce un seul focal_length pour K ; P permet fx et fy distincts.
    for key,value in [('cx',k[0,2]),('cy',k[1,2]),('focal_length',k[0,0]),
                      ('P_fx',k[0,0]),('P_fy',k[1,1]),('P_cx',k[0,2]),('P_cy',k[1,2])]:node(plugin,key,value)
    E.indent(sdf)
    E.ElementTree(sdf).write(folder/'verification.world',encoding='utf-8',xml_declaration=True)
    config['gazebo_projection']={'K':k.tolist(),'distortion':[0]*5,'image_size':[w,h],
        'real_rectification':'cv2.undistort(..., newCameraMatrix=K)',
        'world_marker':'marqueur dans XY, centre origine, face imprimee vers +Z',
        'camera_placement':'positions mesurees au metre et angles saisis ; aucun PnP'}
    (folder/'configuration.json').write_text(json.dumps(config,indent=2,ensure_ascii=False))
    return folder/'verification.world'

if __name__=='__main__':
    import sys
    print(build(sys.argv[1]))
