"""Small coordinate helpers shared by T5 only. No odometry implementation."""
import math
import numpy as np


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rotation(q):
    a=np.array([q.x,q.y,q.z,q.w],dtype=float)
    if not np.isfinite(a).all() or np.linalg.norm(a)<1e-8:
        raise ValueError('invalid TF quaternion')
    x,y,z,w=a/np.linalg.norm(a)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def transform_points(points, transform):
    t=transform.transform.translation
    return points@rotation(transform.transform.rotation).T+np.array([t.x,t.y,t.z])
