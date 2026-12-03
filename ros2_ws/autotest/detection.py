"""Marker detection for the tests: the same detector setup as aruco_ros_publisher.py"""
import cv2

_DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)

# OpenCV >= 4.7 has ArucoDetector; the container's OpenCV 4.5 only has the old functions.
if hasattr(cv2.aruco, "ArucoDetector"):
    _DETECTOR = cv2.aruco.ArucoDetector(_DICTIONARY, cv2.aruco.DetectorParameters())
else:
    _DETECTOR = None
    _PARAMETERS = cv2.aruco.DetectorParameters_create()

def detect_corners(frame, marker_id):
    """Return the 4x2 corners (TL, TR, BR, BL) of marker_id, or None if not found."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if _DETECTOR is not None:
        corners, ids, _ = _DETECTOR.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, _DICTIONARY, parameters=_PARAMETERS)
    
    if ids is None:
        return None
    ids = ids.flatten().tolist()
    if marker_id not in ids:
        return None
    return corners[ids.index(marker_id)].reshape(4, 2)