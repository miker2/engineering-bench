"""Homography between two camera frames from matched ORB features (OpenCV)."""

import cv2
import numpy as np


class Matcher:
    def __init__(self, features=3000, min_inliers=25, ransac_px=2.5):
        self._orb = cv2.ORB_create(features)
        self._bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        self.min_inliers, self.ransac_px = min_inliers, ransac_px
        self._cache = {}

    def _features(self, key, image):
        if key not in self._cache:
            self._cache[key] = self._orb.detectAndCompute(image, None)
        return self._cache[key]

    def homography(self, a, b, key_a=None, key_b=None):
        """H mapping points of grey image a onto b, or None if they don't overlap enough."""
        ka, da = self._features(key_a if key_a is not None else id(a), a)
        kb, db = self._features(key_b if key_b is not None else id(b), b)
        if da is None or db is None:
            return None
        matches = self._bf.match(da, db)
        if len(matches) < self.min_inliers:
            return None
        pa = np.float32([ka[m.queryIdx].pt for m in matches])
        pb = np.float32([kb[m.trainIdx].pt for m in matches])
        H, inliers = cv2.findHomography(pa, pb, cv2.RANSAC, self.ransac_px)
        if H is None or int(inliers.sum()) < self.min_inliers:
            return None
        return H
