"""Repere marqueur : X droite, Y haut, Z sortant de la face imprimee.
Repere optique OpenCV : X droite, Y bas, Z avant.
"""
from pathlib import Path
import hashlib
import cv2
import numpy as np
import yaml

# Colonnes : axes Gazebo camera (avant, gauche, haut) dans le repere optique.
R_OPTICAL_GAZEBO = np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]])


def load_calibration(path):
    path = Path(path)
    data = yaml.safe_load(path.read_text())
    matrix = np.asarray(data['camera_matrix'], float)
    distortion = np.asarray(data['dist_coeff'], float).reshape(-1)
    size = (int(data['image_width']), int(data['image_height']))
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all() or not np.isfinite(distortion).all():
        raise ValueError('Calibration invalide')
    if matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or min(size) <= 0:
        raise ValueError('Focale ou resolution invalide')
    return matrix, distortion, size, hashlib.sha256(path.read_bytes()).hexdigest()


def marker_points(side):
    a = side / 2
    return np.array([[-a, a, 0], [a, a, 0], [a, -a, 0], [-a, -a, 0]], np.float64)


def detector():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    ctor = getattr(cv2.aruco, 'DetectorParameters', None)
    params = ctor() if ctor else cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary, params) if hasattr(cv2.aruco, 'ArucoDetector') else (dictionary, params)


def detect(frame, engine=None):
    engine = detector() if engine is None else engine
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    if isinstance(engine, tuple):
        corners, ids, _ = cv2.aruco.detectMarkers(gray, engine[0], parameters=engine[1])
    else:
        corners, ids, _ = engine.detectMarkers(gray)
    match = [] if ids is None else np.flatnonzero(ids.ravel() == 23)
    return None if len(match) != 1 else np.asarray(corners[int(match[0])], float).reshape(4, 2)


def quaternion(rotation):
    # Conversion matrice SO(3) -> quaternion xyzw, stable a 180 degres.
    r = np.asarray(rotation)
    if np.trace(r) > 0:
        s = np.sqrt(np.trace(r) + 1.) * 2
        q = [(r[2, 1]-r[1, 2])/s, (r[0, 2]-r[2, 0])/s, (r[1, 0]-r[0, 1])/s, s/4]
    else:
        i = int(np.argmax(np.diag(r)))
        if i == 0:
            s = np.sqrt(1+r[0,0]-r[1,1]-r[2,2])*2
            q = [s/4, (r[0,1]+r[1,0])/s, (r[0,2]+r[2,0])/s, (r[2,1]-r[1,2])/s]
        elif i == 1:
            s = np.sqrt(1+r[1,1]-r[0,0]-r[2,2])*2
            q = [(r[0,1]+r[1,0])/s, s/4, (r[1,2]+r[2,1])/s, (r[0,2]-r[2,0])/s]
        else:
            s = np.sqrt(1+r[2,2]-r[0,0]-r[1,1])*2
            q = [(r[0,2]+r[2,0])/s, (r[1,2]+r[2,1])/s, s/4, (r[1,0]-r[0,1])/s]
    q = np.asarray(q)
    return (q / np.linalg.norm(q)).tolist()


def estimate(points, matrix, distortion, side=.1):
    obj = marker_points(side)
    count, rv, tv, _ = cv2.solvePnPGeneric(obj, np.asarray(points, float), matrix, distortion,
                                         flags=cv2.SOLVEPNP_IPPE_SQUARE)
    solutions = [(r,t,'IPPE_SQUARE') for r,t in zip(rv,tv)]
    ok, ri, ti = cv2.solvePnP(obj, np.asarray(points,float), matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
    if ok:solutions.append((ri,ti,'ITERATIVE'))
    candidates = []
    for r, t, method in solutions:
        r, t = np.asarray(r).reshape(3,1), np.asarray(t).reshape(3,1)
        # Affinement local ; conserver les deux hypotheses planes dans les traces.
        if hasattr(cv2, 'solvePnPRefineLM'):
            r, t = cv2.solvePnPRefineLM(obj, np.asarray(points, float), matrix, distortion, r.copy(), t.copy())
        rotation = cv2.Rodrigues(r)[0]
        depths = (rotation @ obj.T + t)[2]
        camera_position = -rotation.T @ t
        if depths.min() <= 0 or camera_position[2,0] <= 0:
            continue
        projected = cv2.projectPoints(obj, r, t, matrix, distortion)[0].reshape(4,2)
        error = np.linalg.norm(projected-points, axis=1)
        world_rotation = rotation.T @ R_OPTICAL_GAZEBO
        # Euler Rz(yaw) Ry(pitch) Rx(roll), uniquement pour le SDF initial.
        pitch = np.arcsin(np.clip(-world_rotation[2,0], -1, 1))
        roll = np.arctan2(world_rotation[2,1], world_rotation[2,2])
        yaw = np.arctan2(world_rotation[1,0], world_rotation[0,0])
        candidates.append({'method':method,'rvec_marker_to_optical': r.ravel().tolist(),
                           'tvec_marker_to_optical_m': t.ravel().tolist(),
                           'camera_position_marker_m': camera_position.ravel().tolist(),
                           'camera_gazebo_rotation': world_rotation.tolist(),
                           'camera_gazebo_quaternion_xyzw': quaternion(world_rotation),
                           'camera_gazebo_rpy_rad': [float(roll),float(pitch),float(yaw)],
                           'projected_raw_px': projected.tolist(), 'reprojection_rms_px': float(np.sqrt(np.mean(error**2))),
                           'reprojection_max_px': float(error.max())})
    if not candidates:
        raise ValueError('Aucune solution PnP avec profondeurs positives et camera devant la face imprimee')
    candidates.sort(key=lambda v:v['reprojection_rms_px'])
    selected = dict(candidates[0])
    selected['candidates'] = candidates
    selected['rectified_corners_px'] = cv2.undistortPoints(np.asarray(points,float).reshape(4,1,2), matrix, distortion, P=matrix).reshape(4,2).tolist()
    return selected
