"""
How far the base really turned, from two views of the same scene.

Used by `odom_check turns`: features of the first image are placed in 3-D with
the stereo depth and found again in the second image, which gives the camera's
motion; the camera's pose on the base at each view (TF, so a head that moved
in between is taken out) turns that into the base's motion.

Checked 2026-12-08: 0.00 deg with the base still; over a 5-turn spin the two
directions (first image as the reference, then the second) agreed to 0.1 deg
when he ended within 5 deg of where he started. Ending 25 deg off, it read
0.5 deg (2 %) more than the gyro, chip and wheels together: keep the views
close.
"""
import numpy as np

MIN_DEPTH, MAX_DEPTH = 0.3, 4.0     # m: stereo depth that is trusted for the 3-D points
MIN_POINTS = 12


def quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_matrix(translation, quaternion):
    """4x4 from (x, y, z) and (x, y, z, w)."""
    m = np.eye(4)
    m[:3, :3] = quat_matrix(*quaternion)
    m[:3, 3] = translation
    return m


def match_points(gray0, depth0, k, gray1):
    """3-D points of image 0 (its camera frame, from its depth) and the pixels
    the same features have in image 1: (Nx3, Nx2)."""
    import cv2
    orb = cv2.ORB_create(3000, fastThreshold=7)
    kp0, des0 = orb.detectAndCompute(gray0, None)
    kp1, des1 = orb.detectAndCompute(gray1, None)
    if des0 is None or des1 is None:
        return np.zeros((0, 3)), np.zeros((0, 2))
    fx, fy, cx, cy = k[0, 0], k[1, 1], k[0, 2], k[1, 2]
    obj, pix = [], []
    for m in cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(des0, des1):
        u, v = kp0[m.queryIdx].pt
        z = depth0[int(round(v)), int(round(u))]
        if np.isfinite(z) and MIN_DEPTH < z < MAX_DEPTH:
            obj.append(((u - cx) * z / fx, (v - cy) * z / fy, z))
            pix.append(kp1[m.trainIdx].pt)
    return np.array(obj, np.float64).reshape(-1, 3), np.array(pix, np.float64).reshape(-1, 2)


def camera_motion(obj, pix, k):
    """(4x4 taking camera-0 coordinates to camera-1 coordinates, inliers), or
    None when the points do not agree on one."""
    import cv2
    if len(obj) < MIN_POINTS:
        return None
    ok, rvec, tvec, inliers = cv2.solvePnPRansac(obj, pix, k, None, reprojectionError=2.0,
                                                 iterationsCount=500, confidence=0.999)
    if not ok or inliers is None or len(inliers) < MIN_POINTS:
        return None
    inliers = inliers.ravel()
    _, rvec, tvec = cv2.solvePnP(obj[inliers], pix[inliers], k, None, rvec=rvec, tvec=tvec,
                                 useExtrinsicGuess=True)
    m = np.eye(4)
    m[:3, :3] = cv2.Rodrigues(rvec)[0]
    m[:3, 3] = tvec.ravel()
    return m, len(inliers)


def base_motion(base_cam0, cam0_to_cam1, base_cam1):
    """The base's turn (deg, CCW positive, within +-180) and its shift (x
    forward, y left, m; in the base frame it started in).

    base_cam0, base_cam1: the camera's pose on the base at each view
    (base <- camera). cam0_to_cam1: camera_motion()'s matrix."""
    b = base_cam0 @ np.linalg.inv(cam0_to_cam1) @ np.linalg.inv(base_cam1)
    return float(np.degrees(np.arctan2(b[1, 0], b[0, 0]))), b[:2, 3].copy()


def turn_between(view0, view1):
    """view = (gray image, depth, K, base <- camera). Returns (turn deg, shift
    m, inliers, matches with depth) or None."""
    gray0, depth0, k, base_cam0 = view0
    obj, pix = match_points(gray0, depth0, k, view1[0])
    got = camera_motion(obj, pix, k)
    if got is None:
        return None
    turn, shift = base_motion(base_cam0, got[0], view1[3])
    return turn, shift, got[1], len(obj)
