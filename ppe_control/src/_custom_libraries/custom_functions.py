#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from scipy.spatial.transform import Rotation as R
from scipy.signal import butter, sosfilt
from collections import deque
import numpy as np
import sympy as sp
import os
from ament_index_python.packages import get_package_share_directory
import yaml
import copy

########################################
# 
# Yaml reading 
# 
########################################

def read_model(file = "robot.yaml"):
    # Locate YAML file
    pkg_path = get_package_share_directory("ppe_control")

    yaml_path = os.path.join(
        pkg_path,
        "config",
        file
    )

    ## Load YAML
    with open(yaml_path, "r") as f:
        cfg = yaml.safe_load(f)

    ## Robot properties
    robot = cfg["robot"]

    mass = robot["mass"]
    cog = robot["cog"]
    cob = robot["cob"]

    # Inertia tensor coefficients
    inertia = np.array(list(
    robot["inertia"].values()
    ))

    ## Hydrodynamics
    hydro = cfg["hydrodynamics"]

    # Added mass coefficients
    added_mass = np.array(list(
        hydro["added_mass"].values()
    ))

    # Linear damping coefficients
    linear_damping = np.array(list(
        hydro["linear_damping"].values()
    ))

    # Quadratic damping coefficients
    quadratic_damping = np.array(list(
        hydro["quadratic_damping"].values()
    ))

    return mass, inertia, added_mass, linear_damping, quadratic_damping, cog, cob

########################################
# 
# Filter
# 
########################################

class PQRFilter: # Gazebo sometime outputs abnormal values for rotational speeds that need to be filtered
    def __init__(
        self,
        fs,
        cutoff=3.0,
        order=2,
        spike_threshold=2.0,
    ):
        self.fs = fs
        self.spike_threshold = spike_threshold

        # Butterworth low-pass filter
        self.sos = butter(
            order,
            cutoff,
            fs=fs,
            btype='low',
            output='sos'
        )

        # Filter state for p, q, r
        self.zi = np.zeros((self.sos.shape[0], 2, 3))

        # Previous samples for spike detection
        self.history = deque(maxlen=2)

    def update(self, pqr):
        """
        Input:
            pqr = [p, q, r]

        Output:
            filtered [p, q, r]
        """
        x = np.asarray(pqr, dtype=float)

        # First samples: nothing to compare against yet
        if len(self.history) < 2:
            self.history.append(x.copy())
            y, self.zi = sosfilt(
                self.sos,
                x.reshape(1, 3),
                axis=0,
                zi=self.zi
            )
            return y[0]

        x1 = self.history[-1]
        x2 = self.history[-2]

        # Linear prediction from the previous two samples
        prediction = x1 + (x1 - x2)

        # Detect isolated spikes
        deviation = np.abs(x - prediction)
        spike = deviation > self.spike_threshold

        # Replace only the channels containing a spike
        x_filtered = x.copy()
        x_filtered[spike] = prediction[spike]

        # Update history with the corrected sample
        self.history.append(x_filtered.copy())

        # Butterworth filtering
        y, self.zi = sosfilt(
            self.sos,
            x_filtered.reshape(1, 3),
            axis=0,
            zi=self.zi
        )

        return y[0]

########################################
# 
# Gazebo interaction
# 
########################################

def pause_gz(pause):
    os.system(f'gz service -s /world/ocean/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --req \'pause: {pause}\' --timeout 1000')

def set_pose_gz(pose):
    x,y,z,phi,theta,psi = pose.astype(float)
    qx, qy, qz, qw = R.from_euler('xyz',[phi, theta, psi]).as_quat()
    
    pause_gz(True)
    os.system(f'gz service -s /world/ocean/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --req \'name: "ppe" position: {{ x: {x}, y: {y}, z: {z} }} orientation: {{ x: {qx}, y: {qy}, z: {qz}, w: {qw} }}\' --timeout 1000')
    pause_gz(False)

def set_current_gz(current_vector):
    x,y,z = current_vector
    os.system(f'gz topic -t "/ocean_current" -m gz.msgs.Vector3d -p "x: {x}, y: {y}, z: {z}"')


########################################
# 
# Quaternion
# 
########################################

def planeFromQuaternion(inState):
    # Extract position
    x,y,z = inState[0:3]

    #Convert and extract euler angles
    phi,theta,psi = R.from_quat(inState[3:7]).as_euler('xyz')

    # Extract robot frame's speeds
    u,v,r = inState[7:]

    return np.array([x,y,psi,u,v,r]).reshape(-1,1)

def quaternion_multiply(q0, q1): # From https://docs.ros.org/en/foxy/Tutorials/Intermediate/Tf2/Quaternion-Fundamentals.html
    """
    Multiplies two quaternions.

    Input
    :param q0: A 4 element array containing the first quaternion (q01, q11, q21, q31)
    :param q1: A 4 element array containing the second quaternion (q02, q12, q22, q32)
    Output

    :return: A 4 element array containing the final quaternion (q03,q13,q23,q33)

    """
    # Extract the values from q0
    w0 = q0[0]
    x0 = q0[1]
    y0 = q0[2]
    z0 = q0[3]

    # Extract the values from q1
    w1 = q1[0]
    x1 = q1[1]
    y1 = q1[2]
    z1 = q1[3]

    # Computer the product of the two quaternions, term by term
    q0q1_w = w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1
    q0q1_x = w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1
    q0q1_y = w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1
    q0q1_z = w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1

    # Create a 4 element array containing the final quaternion
    final_quaternion = np.array([q0q1_w, q0q1_x, q0q1_y, q0q1_z])

    # Return a 4 element array containing the final quaternion (q02,q12,q22,q32)
    return final_quaternion

def quaternion_error(q2, q1): # Returns "q2-q1"
    q1[3] *= -1 # Negate for inverse

    return quaternion_multiply(q2, q1)

def quat_enu_to_ned(q):
    S = 1.0 / np.sqrt(2.0)
    Q_ENU_TO_NED = np.array([0.0, S, S, 0.0])
    Q_FRD_CONJ   = np.array([0.0, -1.0, 0.0, 0.0])   # conjugate of the 180 deg x-rotation

    return quaternion_multiply(quaternion_multiply(Q_ENU_TO_NED, q), Q_FRD_CONJ)

def path_enu_to_ned(path):
    path = copy.deepcopy(path)
    for ps in path.poses:
        pos = ps.pose.position
        pos.x, pos.y, pos.z = pos.y, pos.x, -pos.z

        o = ps.pose.orientation
        qn = quat_enu_to_ned(np.array([o.w, o.x, o.y, o.z]))
        o.w, o.x, o.y, o.z = map(float, qn)
    return path

def quat_to_euler(q):
    rot = R.from_quat(q)
    phi, theta, psi = rot.as_euler('xyz', degrees=False)
    return phi, theta, psi

# Utility to get quaternion as [w, x, y, z] (ROS stores it as x, y, z, w)
def get_quaternion(q):
    arr = np.array([q.w, q.x, q.y, q.z])
    return arr / np.linalg.norm(arr)

# Utility: conjugate (= inverse for a unit quaternion)
def quaternion_conjugate(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])

def make_pose(pose_list, quat = False): #TODO: Make it usable in 3D
    pose = Pose()

    if quat:
        # Position
        pose.position.x = float(pose_list[0])
        pose.position.y = float(pose_list[1])
        pose.position.z = float(pose_list[2])

        pose.orientation.x = float(pose_list[3])
        pose.orientation.y = float(pose_list[4])
        pose.orientation.z = float(pose_list[5])
        pose.orientation.w = float(pose_list[6])

    else:
        x = pose_list[0]
        y = pose_list[1]
        theta = pose_list[2]

        # Position
        pose.position.x = x
        pose.position.y = y
        pose.position.z = 0.0

        # Orientation from yaw (theta)
        qz = np.sin(theta / 2.0)
        qw = np.cos(theta / 2.0)

        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        pose.orientation.z = qz
        pose.orientation.w = qw

    return pose

def compute_target(path, dt, shift = 0, quat = False):

    # Extract current target and next step target
    poses = path.poses[shift:shift+2]
    present = poses[0].pose
    future = poses[1].pose

    # Compute position
    pos_prev = np.array([present.position.x, present.position.y, present.position.z])
    pos = np.array([future.position.x, future.position.y, future.position.z])
    x, y, z = pos

    # Compute orientation
    quat_prev = get_quaternion(present.orientation)
    quat_next = get_quaternion(future.orientation)

    # q and -q are the same orientation: keep both on the same side
    if np.dot(quat_next, quat_prev) < 0:
        quat_next = -quat_next

    # Compute speeds
    d = pos - pos_prev

    # Body-frame linear velocity (mid-orientation between samples)
    # v_body = conj(q_mid) * [0, d] * q_mid
    quat_mid = quat_prev + quat_next
    quat_mid /= np.linalg.norm(quat_mid)
    d_quat = np.array([0.0, *d])
    d_body = quaternion_multiply(quaternion_multiply(quaternion_conjugate(quat_mid), d_quat), quat_mid)
    u, v, w = d_body[1:] / dt

    # Body-frame angular velocity from dq = conj(q_prev) * q_next
    dq = quaternion_multiply(quaternion_conjugate(quat_prev), quat_next)
    if dq[0] < 0:
        dq = -dq
    vec = dq[1:]
    n = np.linalg.norm(vec)
    if n < 1e-9:
        rotvec = 2.0 * vec
    else:
        rotvec = 2.0 * np.arctan2(n, dq[0]) * vec / n
    p, q, r = rotvec / dt

    if quat:
        return [x, y, z, *quat_next, u, v, w, p, q, r]
    else:
        # quat_next is [w, x, y, z]; scipy expects [x, y, z, w]
        phi, theta, psi = quat_to_euler([quat_next[1], quat_next[2], quat_next[3], quat_next[0]])
        return [x, y, z, phi, theta, psi, u, v, w, p, q, r]


########################################
# 
# ROS2 interaction
# 
########################################

def odometry(msg, quat = False):
    # Extract pose
    msg_pose = msg.pose.pose

    # Extract position
    x = msg_pose.position.x
    y = msg_pose.position.y
    z = msg_pose.position.z

    # Extract orientation (quaternion)
    qx = msg_pose.orientation.x
    qy = msg_pose.orientation.y
    qz = msg_pose.orientation.z
    qw = msg_pose.orientation.w

    if quat: # Use quaternion directly
        pose = [x,y,z,qx,qy,qz,qw]

    else:
        # Convert quaternion to roll, pitch, yaw
        rot = R.from_quat([qx, qy, qz, qw])
        roll, pitch, yaw = rot.as_euler('xyz', degrees=False)

        pose = [x,y,z,roll,pitch,yaw]

    # Extract twist
    twist = msg.twist.twist

    u = twist.linear.x
    v = twist.linear.y
    w = twist.linear.z

    p = twist.angular.x
    q = twist.angular.y
    r = twist.angular.z

    twist = [u,v,w,p,q,r]

    return pose, twist

def create_pose_marker(inPose, inPub):
    marker = Marker()
    marker.header.frame_id = "world"
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    marker.scale.x = 0.5  # shaft length
    marker.scale.y = 0.05  # shaft diameter
    marker.scale.z = 0.05  # head diameter
    marker.color.a = 1.0
    marker.color.r = 0.0
    marker.color.g = 0.0
    marker.color.b = 1.0
    marker.pose = inPose

    marker.id = 0
    marker.lifetime.sec = 0  # persistent

    inPub.publish(marker)
