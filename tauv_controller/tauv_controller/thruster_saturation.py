from tauv_msgs.msg import ThrusterSetpoint
from tauv_controller.force_optimizer import solve_thrusts, T
from scipy.optimize import lsq_linear
from geometry_msgs.msg import Wrench
import numpy as np


MAXFORCE = 30.0

def resolve_wrenches(wrenches_dict):
    """
    Vectorized priority-based thrust allocation
    """
    cum_wrench = np.zeros(6)
    cum_force = np.zeros(8)

    prioritized_wrenches = [
        wrenches_dict['grav'] + wrenches_dict['buoy'],
        wrenches_dict['drag'],
        wrenches_dict['z'],
        wrenches_dict['x'] + wrenches_dict['y'],
        wrenches_dict['yaw'],
        wrenches_dict['roll'] + wrenches_dict['pitch']
    ]

    for wrench in prioritized_wrenches:
        new_force = solve_thrusts(wrench)

        s_array = np.ones(8)

        pos_mask = new_force > 1e-6
        s_array[pos_mask] = (MAXFORCE - cum_force[pos_mask]) / new_force[pos_mask]

        neg_mask = new_force < -1e-6
        s_array[neg_mask] = (-MAXFORCE - cum_force[neg_mask]) / new_force[neg_mask]

        s = np.clip(np.min(s_array), 0.0, 1.0)

        cum_wrench += (s * wrench)
        cum_force += (s * new_force)

    thruster_msg = ThrusterSetpoint()
    thruster_msg.thrust = cum_force.tolist()

    wrench_msg = Wrench()
    wrench_msg.force.x = cum_wrench[0]
    wrench_msg.force.y = cum_wrench[1]
    wrench_msg.force.z = cum_wrench[2]
    wrench_msg.torque.x = cum_wrench[3]
    wrench_msg.torque.y = cum_wrench[4]
    wrench_msg.torque.z = cum_wrench[5]

    return thruster_msg, wrench_msg

# Priority weights for [Surge, Sway, Heave, Roll, Pitch, Yaw]
# High weights on Heave (z) keep depth/buoyancy locked in before sacrificing XY or attitude
W = np.diag([10.0, 10.0, 100.0, 5.0, 5.0, 8.0])
reg = 1e-3  # Small energy penalty resolves the 2D nullspace uniquely when feasible

A = np.vstack([W @ T, reg * np.eye(8)])

def resolve_wrenches_lsq(wrenches_dict):
    w_total = sum(wrenches_dict.values())
    b = np.concatenate([W @ w_total, np.zeros(8)])

    res = lsq_linear(A, b, bounds=(-MAXFORCE, MAXFORCE), method='bvls')
    cum_force = res.x
    cum_wrench = T @ cum_force

    thruster_msg = ThrusterSetpoint()
    thruster_msg.thrust = cum_force.tolist()

    wrench_msg = Wrench()
    wrench_msg.force.x = cum_wrench[0]
    wrench_msg.force.y = cum_wrench[1]
    wrench_msg.force.z = cum_wrench[2]
    wrench_msg.torque.x = cum_wrench[3]
    wrench_msg.torque.y = cum_wrench[4]
    wrench_msg.torque.z = cum_wrench[5]

    return thruster_msg, wrench_msg
