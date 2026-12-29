"""Camera rotation from image homographies (pure numpy).

When a camera only rotates, a point in one frame maps to the next by the
homography H = K R K^-1, where K holds the focal length f and R is the
rotation. Given several such H, the f that makes K^-1 H K closest to a true
rotation is the camera's focal length (self-calibration), and R then gives
the yaw and pitch between the frames.

Camera axes: x right, y down, z forward. Yaw is positive when the camera
turns left, pitch positive when it tilts up.
"""

import numpy as np


def intrinsics(f, width, height):
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.0]])


def rotation_from_homography(H, f, width, height):
    K = intrinsics(f, width, height)
    M = np.linalg.inv(K) @ H @ K
    return M / np.cbrt(np.linalg.det(M))


def _non_rotation(H, f, width, height):
    R = rotation_from_homography(H, f, width, height)
    return np.linalg.norm(R.T @ R - np.eye(3))


def estimate_focal(homographies, width, height, f_range=(0.3, 4.0), samples=600):
    """Focal length in pixels; f_range is a multiple of the image width."""
    if not homographies:
        raise ValueError("need at least one homography")
    fs = np.linspace(f_range[0] * width, f_range[1] * width, samples)
    cost = [np.median([_non_rotation(H, f, width, height) for H in homographies]) for f in fs]
    i = int(np.argmin(cost))
    # refine around the best sample
    lo, hi = fs[max(i - 1, 0)], fs[min(i + 1, samples - 1)]
    fine = np.linspace(lo, hi, 41)
    cost = [np.median([_non_rotation(H, f, width, height) for H in homographies]) for f in fine]
    return float(fine[int(np.argmin(cost))])


def yaw_pitch(R):
    """(yaw, pitch) in degrees of camera B relative to camera A.

    R maps frame-A camera coordinates to frame-B coordinates. We read it from
    its last column, where A's forward direction lands in B: that is where
    the homography sends the image centre, the best-measured part of a
    homography (its perspective terms are much noisier). The inversion
    assumes pan then tilt, as on a gimbal whose tilt axis rides on the pan
    platform: then A's forward in B is (sin y, sin p cos y, cos p cos y).
    """
    ax, ay, az = R[:, 2]
    pitch = np.degrees(np.arctan2(ay, az))
    yaw = np.degrees(np.arctan2(ax, np.hypot(ay, az)))
    return float(yaw), float(pitch)


def rotation(yaw_deg, pitch_deg):
    """R (frame A coords -> frame B) for a camera panned by yaw, then tilted by pitch."""
    y, p = np.radians(yaw_deg), np.radians(pitch_deg)
    pan = np.array([[np.cos(y), 0, -np.sin(y)], [0, 1, 0], [np.sin(y), 0, np.cos(y)]])
    tilt = np.array([[1, 0, 0], [0, np.cos(p), -np.sin(p)], [0, np.sin(p), np.cos(p)]])
    return (pan @ tilt).T   # B's axes in A's coords, transposed


def homography(yaw_deg, pitch_deg, f, width, height):
    K = intrinsics(f, width, height)
    return K @ rotation(yaw_deg, pitch_deg) @ np.linalg.inv(K)
