#!/usr/bin/env python3
"""Captures de CAMERA REELLEMENT RENDUES par gzserver a chaque pose mesuree au metre."""
import argparse,json,time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from gazebo_msgs.srv import SetEntityState
from vision import load_calibration,detect,detector,marker_points


class Renderer(Node):
    def __init__(self):
        super().__init__('verification_calibration_images')
        self.frame=None;self.counter=0;self.info=None
        self.create_subscription(Image,'/verification/image_raw',self.image,qos_profile_sensor_data)
        self.create_subscription(CameraInfo,'/verification/camera_info',self.camera_info,qos_profile_sensor_data)
        self.client=self.create_client(SetEntityState,'/set_entity_state')
    def image(self,msg):
        if msg.encoding not in ('rgb8','bgr8'):return
        f=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
        self.frame=cv2.cvtColor(f,cv2.COLOR_RGB2BGR) if msg.encoding=='rgb8' else f
        self.counter+=1
    def camera_info(self,msg):
        self.info={'width':msg.width,'height':msg.height,'K':list(msg.k),'D':list(msg.d),'P':list(msg.p)}
    def wait(self,predicate,seconds,reason):
        end=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.1)
            if predicate():return
        raise RuntimeError(reason)
    def position(self,row):
        req=SetEntityState.Request();req.state.name='camera_verification';req.state.reference_frame='world'
        p=row['camera_position_marker_m'];q=row['camera_gazebo_quaternion_xyzw']
        req.state.pose.position.x=float(p[0]);req.state.pose.position.y=float(p[1]);req.state.pose.position.z=float(p[2])
        req.state.pose.orientation.x=float(q[0]);req.state.pose.orientation.y=float(q[1]);req.state.pose.orientation.z=float(q[2]);req.state.pose.orientation.w=float(q[3])
        future=self.client.call_async(req)
        self.wait(future.done,10,'Service de placement sans reponse')
        response=future.result()
        if response is None or not response.success:raise RuntimeError('Gazebo a refuse le placement de camera')
        baseline=self.counter
        # Laisser passer plusieurs images apres la confirmation du placement.
        self.wait(lambda:self.counter>=baseline+6,60,'Aucune nouvelle image apres placement')


def main():
    parser=argparse.ArgumentParser();parser.add_argument('session',type=Path);a=parser.parse_args();folder=a.session
    rows=json.loads((folder/'poses.json').read_text());k,d,size,_=load_calibration(folder/'calibration.yaml')
    (folder/'gazebo').mkdir(exist_ok=True);results=[];engine=detector()
    rclpy.init(args=[]);n=Renderer()
    try:
        n.wait(lambda:n.info is not None and n.frame is not None,60,'Gazebo ne publie pas la camera ; consulter gazebo.log et DISPLAY')
        if not n.client.wait_for_service(timeout_sec=15):raise RuntimeError('Service /set_entity_state absent')
        (folder/'camera_info_gazebo.json').write_text(json.dumps(n.info,indent=2))
        if (n.info['width'],n.info['height'])!=size:raise RuntimeError('Resolution Gazebo incoherente')
        info_k=np.asarray(n.info['K']).reshape(3,3)
        info_p=np.asarray(n.info['P']).reshape(3,4)[:,:3]
        (folder/'intrinseques_rendu.json').write_text(json.dumps({'K_demande':k.tolist(),'K_native_camera_info':info_k.tolist(),'P_plugin_ROS':info_p.tolist(),'conversion':'Coins et image Gazebo rectifies de K_native vers K_calibration ; comparer dans le meme repere pixel'},indent=2))
        for row in rows:
            if row['status']!='ok':continue
            print('Rendu Gazebo : '+row['image'],flush=True)
            n.position(row)
            raw_frame=n.frame.copy();frame=cv2.undistort(raw_frame,info_k,None,None,k);stem=Path(row['image']).stem;name=stem+'_gazebo.png'
            cv2.imwrite(str(folder/'gazebo'/name),frame)
            raw_corners=detect(raw_frame,engine)
            corners=None if raw_corners is None else cv2.undistortPoints(raw_corners.reshape(4,1,2),info_k,None,P=k).reshape(4,2)
            cv2.imwrite(str(folder/'gazebo'/(stem+'_gazebo_natif.png')),raw_frame)
            result={'image':row['image'],'gazebo_image':name,
                    'status':'ok' if corners is not None else 'marqueur_non_detecte',
                    'corners_gazebo_natifs_px':None if raw_corners is None else raw_corners.tolist(),
                    'corners_gazebo_px':None if corners is None else corners.tolist()}
            if corners is not None:
                expected=cv2.projectPoints(marker_points(json.loads((folder/'configuration.json').read_text())['marker_side_m']),
                    np.asarray(row['rvec_marker_to_optical']),np.asarray(row['tvec_marker_to_optical_m']),k,None)[0].reshape(4,2)
                result['projection_rendu_max_px']=float(np.linalg.norm(corners-expected,axis=1).max())
                result['projection_ideal_attendue_px']=expected.tolist()
            results.append(result)
            (folder/'rendus.json').write_text(json.dumps(results,indent=2))
    finally:
        n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
