"""
/odometry/filtered (/nav_msgs/msg/Odometry): state estimation
/setpoint (nav_msgs/msg/Odometry): desired state, ignore all the covariance matrices
/thruster_forces (tauv_msgs/msg/ThrusterSetpoint): the outputted thruster commands
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tauv_msgs.msg import ThrusterSetpoint
from geometry_msgs.msg import Wrench, Quaternion, AccelStamped
from tauv_msgs.msg import PID
import numpy as np
from tauv_controller.pid import PIDController
from tauv_controller.utils import *
from tauv_controller.thruster_saturation import resolve_wrenches, resolve_wrenches_lsq
import csv
from pathlib import Path
from datetime import datetime
from ament_index_python.packages import get_package_share_directory


class Controller(Node):
    def __init__(self):
        super().__init__('controller')
        self.get_logger().info('Controller node initialized')

        self.declare_parameter('tune', False)
        self.tune = self.get_parameter('tune').get_parameter_value().bool_value
        if self.tune:
            self.get_logger().info('Tuning is ENABLED.')
        else:
            self.get_logger().info('Tuning is DISABLED.')
        self.pid_file_path = Path("/tauv-mono/ros_ws/src/tauv_autonomy/tauv_controller/config/pid_history.csv")
        self.last_csv_row = {}

        self.declare_parameter('debug', False)
        self._debug = self.get_parameter('debug').get_parameter_value().bool_value
        # if (self._debug):
        #     self._traj_pub = self.create_publisher(Path, '/trajectory', 10)

        # Subscriptions
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        self.create_subscription(Odometry, '/setpoint', self.setpoint_callback, 10)
        self.create_subscription(AccelStamped, '/setpoint/accel', self.setpoint_accel_callback, 10)
        self.create_subscription(PID, '/pid', self.pid_callback, 10)

        # Publisher
        self.thruster_pub = self.create_publisher(ThrusterSetpoint, 'thruster_forces', 10)
        self.wrench_pub = self.create_publisher(Wrench, '/cmd_wrench', 10)
        self.pid_gains_pub = self.create_publisher(PID, '/pid', 10)

        # State variables
        self.current_state = None
        self.setpoint = None
        self.setpoint_accel = None

        self.pid_pos = {
            'pos':   PIDController(kp=2.5, kd=0.0, max_output=1.0),
            'ang':   PIDController(kp=3.0, kd=0.0, max_output=1.5)
        }

        self.pid_vel = {
            'x':     PIDController(kp=2.00, ki=0.05, kd=0.0, ti=2.0, max_output=2.3),
            'y':     PIDController(kp=2.00, ki=0.05, kd=0.0, ti=2.0, max_output=2.3),
            'z':     PIDController(kp=2.00, ki=0.05, kd=0.0, ti=2.0, max_output=4.6),
            'roll':  PIDController(kp=10.0, ki=1.00, kd=0.3, ti=0.0, max_output=20.0),
            'pitch': PIDController(kp=10.0, ki=1.00, kd=0.3, ti=0.0, max_output=8.0),
            'yaw':   PIDController(kp=10.0, ki=1.00, kd=0.3, ti=0.0, max_output=30.0),
            'drag':  PIDController(kp=0.00, ki=15.0, kd=0.0, ti=0.0, max_output=15.0) # in Newtons
        }

        # self.load_pid_data()
        if self.tune:
            for axis in ['z', 'roll', 'pitch']:
                self.pid_vel[axis].kp = 0.0
                self.pid_vel[axis].ki = 0.0
                self.pid_vel[axis].kd = 0.0

        self.publish_current_pid_gains()

        # Control loop timer
        self.timer_period = 0.05  # 20Hz
        self.timer = self.create_timer(self.timer_period, self.control_loop)

    def odom_callback(self, msg):
        """Update current state from filtered odometry"""
        self.current_state = msg

    def setpoint_callback(self, msg):
        """Update the desired target state"""
        self.setpoint = msg

    def setpoint_accel_callback(self, msg):
        """Update the desired target state"""
        self.setpoint_accel = msg

    def publish_current_pid_gains(self):
        msg = PID()

        # Helper to extract [kp, ki, kd, ff], defaulting to 0.0 if an attribute doesn't exist
        def get_pidf_array(pidcontroller):
            return [
                float(getattr(pidcontroller, 'kp', 0.0)),
                float(getattr(pidcontroller, 'ki', 0.0)),
                float(getattr(pidcontroller, 'kd', 0.0)),
                float(getattr(pidcontroller, 'ff', 0.0))
            ]

        # Populate Position PIDF values
        # TODO: This will be broken after pid changes
        # msg.pidf_x_pos = get_pidf_array(self.pid_pos['x'])
        # msg.pidf_y_pos = get_pidf_array(self.pid_pos['y'])
        # msg.pidf_z_pos = get_pidf_array(self.pid_pos['z'])
        # msg.pidf_roll_pos = get_pidf_array(self.pid_pos['roll'])
        # msg.pidf_pitch_pos = get_pidf_array(self.pid_pos['pitch'])
        # msg.pidf_yaw_pos = get_pidf_array(self.pid_pos['yaw'])

        # Populate Velocity PIDF values
        msg.pidf_x_vel = get_pidf_array(self.pid_vel['x'])
        msg.pidf_y_vel = get_pidf_array(self.pid_vel['y'])
        msg.pidf_z_vel = get_pidf_array(self.pid_vel['z'])
        msg.pidf_roll_vel = get_pidf_array(self.pid_vel['roll'])
        msg.pidf_pitch_vel = get_pidf_array(self.pid_vel['pitch'])
        msg.pidf_yaw_vel = get_pidf_array(self.pid_vel['yaw'])

        # Publish the message
        self.pid_gains_pub.publish(msg)

    def pid_callback(self, msg):
        """
        Callback to dynamically update PID gains from an external publisher.
        Expects msg arrays to be formatted as [kp, ki, kd, ff].
        """
        # TODO: Fix this after redoing pid
        # Helper function to safely unpack the array and update the controller
        def update_controller_gains(controller, gain_array):
            # Ensure the array has the expected 4 elements before updating
            if len(gain_array) >= 4:
                controller.kp = float(gain_array[0])
                controller.ki = float(gain_array[1])
                controller.kd = float(gain_array[2])
                controller.ff = float(gain_array[3])
            else:
                self.get_logger().warn("Received malformed PID array. Expected 4 elements.")

        try:
            # --- Update Position PIDs ---
            # update_controller_gains(self.pid_pos['x'], msg.pidf_x_pos)
            # update_controller_gains(self.pid_pos['y'], msg.pidf_y_pos)
            # update_controller_gains(self.pid_pos['z'], msg.pidf_z_pos)
            # update_controller_gains(self.pid_pos['roll'], msg.pidf_roll_pos)
            # update_controller_gains(self.pid_pos['pitch'], msg.pidf_pitch_pos)
            # update_controller_gains(self.pid_pos['yaw'], msg.pidf_yaw_pos)

            # --- Update Velocity PIDs ---
            update_controller_gains(self.pid_vel['x'], msg.pidf_x_vel)
            update_controller_gains(self.pid_vel['y'], msg.pidf_y_vel)
            update_controller_gains(self.pid_vel['z'], msg.pidf_z_vel)
            update_controller_gains(self.pid_vel['roll'], msg.pidf_roll_vel)
            update_controller_gains(self.pid_vel['pitch'], msg.pidf_pitch_vel)
            update_controller_gains(self.pid_vel['yaw'], msg.pidf_yaw_vel)

            # self.get_logger().info("Successfully updated PID gains from external message.")

        except Exception as e:
            self.get_logger().error(f"Failed to update PID gains: {e}")

    def control_loop(self):
        """Main control loop triggered by the timer"""
        if self.current_state is None or self.setpoint is None or self.setpoint_accel is None:
            # self.publish_current_pid_gains()
            return

        dt = self.timer_period

        # --- 1. POSE DATA IN WORLD FRAME ---
        cur_pos_world = self.current_state.pose.pose.position
        des_pos_world = self.setpoint.pose.pose.position

        cur_orient_world = self.current_state.pose.pose.orientation
        des_orient_world = self.setpoint.pose.pose.orientation

        w_d, x_d, y_d, z_d = des_orient_world.w, des_orient_world.x, des_orient_world.y, des_orient_world.z
        w_c, x_c, y_c, z_c = cur_orient_world.w, cur_orient_world.x, cur_orient_world.y, cur_orient_world.z

        R_body_to_world = quat_to_rot_matrix(cur_orient_world)
        R_world_to_body = R_body_to_world.T

        # --- 2. CURRENT VELOCITY DATA IN WORLD FRAME ---
        cur_lin_vel_body = np.array([
            self.current_state.twist.twist.linear.x,
            self.current_state.twist.twist.linear.y,
            self.current_state.twist.twist.linear.z
        ])
        cur_ang_vel_body = np.array([
            self.current_state.twist.twist.angular.x,
            self.current_state.twist.twist.angular.y,
            self.current_state.twist.twist.angular.z
        ])

        cur_lin_vel_world = R_body_to_world @ cur_lin_vel_body
        cur_ang_vel_world = R_body_to_world @ cur_ang_vel_body

        # --- 2.5. DESIRED VELOCITY DATA IN WORLD FRAME ---
        # Assuming desired twist is in the desired body frame (standard ROS convention)
        R_des_body_to_world = quat_to_rot_matrix(des_orient_world)

        des_lin_vel_world = np.array([
            self.setpoint.twist.twist.linear.x,
            self.setpoint.twist.twist.linear.y,
            self.setpoint.twist.twist.linear.z
        ])
        des_ang_vel_world = np.array([
            self.setpoint.twist.twist.angular.x,
            self.setpoint.twist.twist.angular.y,
            self.setpoint.twist.twist.angular.z
        ])
        # TODO I think the frames are wrong on the velocity
        des_lin_acc_world = np.array([
            self.setpoint_accel.accel.linear.x,
            self.setpoint_accel.accel.linear.y,
            self.setpoint_accel.accel.linear.z
        ])
        des_ang_acc_world = np.array([
            self.setpoint_accel.accel.angular.x,
            self.setpoint_accel.accel.angular.y,
            self.setpoint_accel.accel.angular.z
        ])

        # TODO: Reference frames are all messed up for setpoint at the moment
        des_lin_vel_body = R_world_to_body @ des_lin_vel_world
        des_ang_vel_body = R_world_to_body @ des_ang_vel_world
        des_lin_acc_body = R_world_to_body @ des_lin_acc_world
        des_ang_acc_body = R_world_to_body @ des_ang_acc_world

        # --- 3. CALCULATE ERRORS ---

        # Positional error (World Frame)
        err_pos_world = np.array([des_pos_world.x - cur_pos_world.x,
                                  des_pos_world.y - cur_pos_world.y,
                                  des_pos_world.z - cur_pos_world.z])
        err_pos_norm = np.linalg.norm(err_pos_world)
        if err_pos_norm > 1e-8:
            err_pos_dir = err_pos_world / err_pos_norm
        else:
            err_pos_dir = np.zeros(3)

        # Quaternion multiplication math (q_des * conjugate(q_cur))
        # Note: The conjugate of q_cur is found by negating its x, y, and z components
        err_w = w_d * w_c + x_d * x_c + y_d * y_c + z_d * z_c
        err_x = x_d * w_c - w_d * x_c - y_d * z_c + z_d * y_c
        err_y = y_d * w_c + x_d * z_c - w_d * y_c - z_d * x_c
        err_z = z_d * w_c - x_d * y_c + y_d * x_c - w_d * z_c

        # Normalize the error quaternion to prevent floating point drift
        norm = np.sqrt(err_w**2 + err_x**2 + err_y**2 + err_z**2)
        if norm < 1e-8:
            err_w, err_x, err_y, err_z = 1.0, 0.0, 0.0, 0.0
        else:
            err_w /= norm
            err_x /= norm
            err_y /= norm
            err_z /= norm

        # Ensure shortest rotation
        if err_w < 0.0:
            err_w = -err_w
            err_x = -err_x
            err_y = -err_y
            err_z = -err_z

        # Calculate orientation error angle
        err_angle = 2.0 * np.arctan2(np.sqrt(err_x**2 + err_y**2 + err_z**2), err_w)

        # Calculate rotation axis
        axis_norm = np.sqrt(err_x**2 + err_y**2 + err_z**2)
        if axis_norm > 1e-8:
            err_axis = np.array([err_x / axis_norm,
                                 err_y / axis_norm,
                                 err_z / axis_norm])
        else:
            err_axis = np.zeros(3)

        # --- 3.75. AUTO-TUNE FEEDFORWARD ---
        # if self.tune:
        #     alpha = -0.5  # Velocity multiplier
        #     beta = 2.0   # Position error multiplier

        #     self.pid_vel['z'].ff += (beta * err_z_world) - (alpha * cur_lin_vel_world[2])
        #     self.pid_vel['roll'].ff += (beta * err_roll_world) - (alpha * cur_ang_vel_world[0])
        #     self.pid_vel['pitch'].ff += (beta * err_pitch_world) - (alpha * cur_ang_vel_world[1])

        # self.publish_current_pid_gains()

        # --- 4. OUTER LOOP: POSITION -> VELOCITY ---
        # Include velocity feedforward directly into the commanded velocity calculations
        des_lin_vel_world *= np.exp(-(err_pos_norm / 2.0 ** 2))
        des_ang_vel_world *= np.exp(-(err_pos_norm / 2.0 ** 2))
        des_lin_vel_body  *= np.exp(-(err_pos_norm / 2.0 ** 2))
        des_lin_acc_body  *= np.exp(-(err_pos_norm / 2.0 ** 2))
        cmd_lin_vel_world = (des_lin_vel_world + err_pos_dir *
                             self.pid_pos['pos'].compute(err_pos_norm, 0.0, dt, -np.dot(err_pos_dir, des_lin_vel_world - cur_lin_vel_world)))
        cmd_ang_vel_world = (des_ang_vel_world + err_axis *
                             self.pid_pos['ang'].compute(err_angle, 0.0, dt, -np.dot(err_axis, des_ang_vel_world - cur_ang_vel_world)))

        # --- 5. INNER LOOP: VELOCITY -> FORCE ---
        cmd_lin_vel_body = R_world_to_body @ cmd_lin_vel_world
        cmd_ang_vel_body = R_world_to_body @ cmd_ang_vel_world

        R_body_to_cont = euler_to_rot_matrix(0.0, 0.0, np.pi/4)
        R_cont_to_body = R_body_to_cont.T
        cmd_lin_vel_cont = R_body_to_cont @ cmd_lin_vel_body
        cur_lin_vel_cont = R_body_to_cont @ cur_lin_vel_body
        des_lin_acc_cont = R_body_to_cont @ des_lin_acc_body

        # drag
        des_lin_vel_norm = np.linalg.norm(des_lin_vel_body)
        des_accel_norm = np.linalg.norm(des_lin_acc_body)
        cur_lin_vel_norm = np.linalg.norm(cur_lin_vel_body)
        if des_lin_vel_norm > 0.05:
            drag_dir = des_lin_vel_body / max(des_lin_vel_norm, 1e-6)
            # Freeze integration during acceleration ramps so added-mass lag doesn't wind up drag
            if des_accel_norm > 0.15:
                saved_integral = self.pid_vel['drag'].integral
                drag_mag = self.pid_vel['drag'].compute(des_lin_vel_norm, cur_lin_vel_norm, dt)
                self.pid_vel['drag'].integral = saved_integral
            else:
                drag_mag = self.pid_vel['drag'].compute(des_lin_vel_norm, cur_lin_vel_norm, dt)
            force_drag_body = drag_dir * drag_mag
        else:
            self.pid_vel['drag'].integral = 0.0
            force_drag_body = np.zeros(3)
        # self.get_logger().info(f'{force_drag_body}, ')

        force_x_cont = self.pid_vel['x'].compute(cmd_lin_vel_cont[0], cur_lin_vel_cont[0], dt) + des_lin_acc_cont[0]
        force_y_cont = self.pid_vel['y'].compute(cmd_lin_vel_cont[1], cur_lin_vel_cont[1], dt) + des_lin_acc_cont[1]
        force_z_cont = self.pid_vel['z'].compute(cmd_lin_vel_cont[2], cur_lin_vel_cont[2], dt) + des_lin_acc_cont[2]
        # TODO: Have some centralized file for robot parameters? The sim doesn't count imo
        force_x_body, force_y_body, force_z_body = R_cont_to_body @ np.array([force_x_cont, force_y_cont, force_z_cont]) * 22

        torque_roll_body  = self.pid_vel['roll'].compute( cmd_ang_vel_body[0], cur_ang_vel_body[0], dt) + des_ang_acc_body[0]
        torque_pitch_body = self.pid_vel['pitch'].compute(cmd_ang_vel_body[1], cur_ang_vel_body[1], dt) + des_ang_acc_body[1]
        torque_yaw_body   = self.pid_vel['yaw'].compute(  cmd_ang_vel_body[2], cur_ang_vel_body[2], dt) + des_ang_acc_body[2]
        # inertia = np.array([[1.0, 0.0, 0.0],
        #                     [0.0, 1.0, 0.0],
        #                     [0.0, 0.0, 1.0]])
        torque_roll_body  *= 1.0
        torque_pitch_body *= 1.0
        torque_yaw_body   *= 1.0

        # --- 6. ITS WRENCHING TIME ---
        force_grav_body = R_world_to_body @ np.array([0.0, 0.0, -22 * 9.81])
        com = np.array([0.0, 0.035, 0.05])
        torque_grav_body = np.array([0.0, 0.0, 0.0])

        force_buoyant_body = R_world_to_body @ np.array([0.0, 0.0, 0.025 * 1000 * 9.81])
        cob = np.array([0.0, 0.035, 0.076])
        torque_buoyant_body = np.cross(cob-com, force_buoyant_body)

        demands_body = {
            'x':     (np.array([force_x_body, 0.0, 0.0]), np.array([0.0, 0.0, 0.0])),
            'y':     (np.array([0.0, force_y_body, 0.0]), np.array([0.0, 0.0, 0.0])),
            'z':     (np.array([0.0, 0.0, force_z_body]), np.array([0.0, 0.0, 0.0])),
            'roll':  (np.array([0.0, 0.0, 0.0]), np.array([torque_roll_body, 0.0, 0.0])),
            'pitch': (np.array([0.0, 0.0, 0.0]), np.array([0.0, torque_pitch_body, 0.0])),
            'yaw':   (np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, torque_yaw_body])),
            'grav':  (-force_grav_body , -torque_grav_body),
            'buoy':  (-force_buoyant_body, -torque_buoyant_body),
            'drag':  (force_drag_body, np.array([0.0, 0.0, 0.0]))
        }

        wrenches = {}
        for axis, (f_body, t_body) in demands_body.items():
            wrenches[axis] = np.concatenate((f_body, t_body))

        thruster_forces, wrench = resolve_wrenches_lsq(wrenches)
        thruster_forces.armed = True
        self.thruster_pub.publish(thruster_forces)
        self.wrench_pub.publish(wrench)

    def _csv_fieldnames(self):
        """Canonical ordered column names matching the flat row structure."""
        names = ['timestamp']
        for loop_name, pid_dict in [('pos', self.pid_pos), ('vel', self.pid_vel)]:
            for axis in pid_dict:
                for gain in ['kp', 'ki', 'kd', 'ff']:
                    names.append(f'{loop_name}_{axis}_{gain}')
        return names

    def load_pid_data(self):
        """Reads the CSV and applies the very last row to the controllers."""
        if not self.pid_file_path.exists():
            self.get_logger().info('No CSV history found. Using hardcoded defaults.')
            return
        try:
            fieldnames = self._csv_fieldnames()
            with open(self.pid_file_path, mode='r') as f:
                first_line = f.readline()
                if not first_line.strip():
                    self.get_logger().info('CSV file is empty. Using hardcoded defaults.')
                    return
                # If the first line is a header row, let DictReader consume it normally.
                # If it's raw data (old headerless file), rewind and supply fieldnames explicitly.
                has_header = first_line.startswith('timestamp')
                if not has_header:
                    f.seek(0)
                reader = csv.DictReader(f, fieldnames=None if has_header else fieldnames)
                rows = list(reader)

            if not rows:
                self.get_logger().info('CSV file is empty. Using hardcoded defaults.')
                return

            self.last_csv_row = rows[-1]

            def get_val(key, default_val):
                val = self.last_csv_row.get(key)
                if val is None:
                    return float(default_val)
                try:
                    return float(val)
                except (ValueError, TypeError):
                    return float(default_val)

            for loop_name, pid_dict in [('pos', self.pid_pos), ('vel', self.pid_vel)]:
                for axis, pid in pid_dict.items():
                    pid.kp = get_val(f'{loop_name}_{axis}_kp', pid.kp)
                    pid.ki = get_val(f'{loop_name}_{axis}_ki', pid.ki)
                    pid.kd = get_val(f'{loop_name}_{axis}_kd', pid.kd)
                    pid.ff = get_val(f'{loop_name}_{axis}_ff', pid.ff)

            self.get_logger().info(f"Loaded PID gains from previous run at: {self.last_csv_row.get('timestamp')}")
            self.publish_current_pid_gains()

        except Exception as e:
            self.get_logger().error(f'Failed to load CSV data: {e}')

    def save_pid_data(self):
        """Builds a flat row of all current gains and appends it to the CSV."""
        row = {'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S')}

        for loop_name, pid_dict in [('pos', self.pid_pos), ('vel', self.pid_vel)]:
            for axis, pid in pid_dict.items():
                row[f'{loop_name}_{axis}_kp'] = pid.kp
                row[f'{loop_name}_{axis}_ki'] = pid.ki
                row[f'{loop_name}_{axis}_kd'] = pid.kd
                row[f'{loop_name}_{axis}_ff'] = pid.ff

        # When tuning, preserve the true gains for zeroed-out axes from the previous row.
        if self.tune and self.last_csv_row:
            for axis in ['z', 'roll', 'pitch']:
                for gain in ['kp', 'ki', 'kd']:
                    col_name = f'vel_{axis}_{gain}'
                    if col_name in self.last_csv_row:
                        row[col_name] = self.last_csv_row[col_name]

        fieldnames = self._csv_fieldnames()
        try:
            is_new_or_empty = (
                not self.pid_file_path.exists()
                or self.pid_file_path.stat().st_size == 0
            )
            with open(self.pid_file_path, mode='a', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                if is_new_or_empty:
                    writer.writeheader()
                writer.writerow(row)
            self.get_logger().info('--- APPENDED NEW PID HISTORY ROW TO CSV ---')
        except Exception as e:
            self.get_logger().error(f'Failed to write to CSV: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt detected. Shutting down...')
        node.save_pid_data()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
