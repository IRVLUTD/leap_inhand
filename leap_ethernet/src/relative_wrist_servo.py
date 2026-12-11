"""Map anchored sphere-relative poses to feedback-based Cartesian velocities."""
import math
import threading
from time import monotonic

import numpy as np


def rotation(rpy):
    """Fixed-axis XYZ: Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def pose_matrix(transform):
    """Convert a ROS Transform to a homogeneous matrix."""
    q = transform.rotation
    v = np.array([q.x, q.y, q.z, q.w], dtype=float)
    if not np.all(np.isfinite(v)) or np.linalg.norm(v) < 1e-12:
        raise ValueError("invalid palm orientation")
    x, y, z, w = v / np.linalg.norm(v)
    result = np.eye(4)
    result[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                       [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                       [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    t = transform.translation
    result[:3, 3] = [t.x, t.y, t.z]
    if not np.all(np.isfinite(result)):
        raise ValueError("invalid palm position")
    return result


class RelativeWristServo:
    """Anchor once per engagement; use actual robot feedback, never integrate commands."""
    def __init__(self):
        self.token = None
        self.anchor = None

    def velocity(self, token, wrist, measured, linear_gain, angular_gain):
        if self.token != token:
            self.token, self.anchor = token, measured.copy()
        # Sphere axes are fixed at engagement, matching the relay anchor.
        desired_position = self.anchor[:3, 3] + self.anchor[:3, :3] @ np.asarray(wrist["xyz"])
        desired_rotation = self.anchor[:3, :3] @ rotation(wrist["rpy"])
        # Root-frame rotation error; use the shortest rotation rather than
        # subtracting Euler angles (which wrap and have singularities).
        error = desired_rotation @ measured[:3, :3].T
        quaternion = quaternion_from_matrix(error)
        length = float(np.linalg.norm(quaternion[:3]))
        angular = (np.zeros(3) if length < 1e-12 else
                   quaternion[:3] * (2.0 * math.atan2(length, quaternion[3]) / length))
        return (list(linear_gain * (desired_position - measured[:3, 3]))
                + list(angular_gain * angular))


def quaternion_from_matrix(pose):
    """Return an XYZW unit quaternion from a pose using only NumPy.

    The symmetric eigenproblem also handles rotations near 180 degrees.
    Avoid importing tf: its package imports compiled ROS Python bindings.
    """
    r = np.asarray(pose, dtype=float)[:3, :3]
    matrix = np.array([
        [r[0, 0] - r[1, 1] - r[2, 2], r[0, 1] + r[1, 0], r[0, 2] + r[2, 0], r[2, 1] - r[1, 2]],
        [r[0, 1] + r[1, 0], r[1, 1] - r[0, 0] - r[2, 2], r[1, 2] + r[2, 1], r[0, 2] - r[2, 0]],
        [r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], r[2, 2] - r[0, 0] - r[1, 1], r[1, 0] - r[0, 1]],
        [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)],
    ])
    _, eigenvectors = np.linalg.eigh(matrix)
    quaternion = eigenvectors[:, -1]
    return quaternion if quaternion[3] >= 0.0 else -quaternion


class TransformCache:
    """Latest TF tree using messages only, compatible with Python 3 on Melodic.

    Compose fresh dynamic and timeless static edges in either direction. This
    deliberately provides no historical interpolation or blocking lookup.
    """
    def __init__(self):
        self._lock = threading.RLock()
        self._edges = {}

    def update(self, message, static=False):
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip('/')
            child = transform.child_frame_id.lstrip('/')
            if not parent or not child or parent == child:
                continue
            try:
                matrix = pose_matrix(transform.transform)
                stamp = None if static else transform.header.stamp.to_sec()
                if stamp is not None and not math.isfinite(stamp):
                    continue
            except (ValueError, TypeError, AttributeError):
                continue
            with self._lock:
                self._edges[child] = (parent, matrix, stamp, monotonic())

    def lookup(self, base, palm, now, timeout):
        """Return base-to-palm only if every dynamic edge is fresh."""
        base, palm = base.lstrip('/'), palm.lstrip('/')
        graph = {}
        with self._lock:
            edges = list(self._edges.items())
        received_now = monotonic()
        for child, (parent, matrix, stamp, received) in edges:
            if stamp is not None and (not 0 <= now - stamp <= timeout
                                      or received_now - received > timeout):
                continue
            inverse = np.eye(4)
            inverse[:3, :3] = matrix[:3, :3].T
            inverse[:3, 3] = -matrix[:3, :3].T @ matrix[:3, 3]
            graph.setdefault(parent, []).append((child, matrix))
            graph.setdefault(child, []).append((parent, inverse))
        pending = [(base, np.eye(4))]
        visited = {base}
        for frame, pose in pending:
            if frame == palm:
                return pose
            for child, matrix in graph.get(frame, []):
                if child not in visited:
                    visited.add(child)
                    pending.append((child, pose @ matrix))
        raise ValueError('missing or stale palm TF chain: %s -> %s' % (base, palm))
