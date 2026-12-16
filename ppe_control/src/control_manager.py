#!/usr/bin/env python3

# rclpy
from rclpy.node import Node, QoSProfile
from rclpy.qos import QoSDurabilityPolicy
import rclpy
from rclpy.executors import ExternalShutdownException

# Common python libraries
import math
import os
import sys
import json
import signal
import subprocess
import threading
import numpy as np
from datetime import datetime

# ROS2 msg libraries
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String, Bool, Float32, Float32MultiArray
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, Pose, Twist, Point, Quaternion, Vector3
from visualization_msgs.msg import Marker

# Custom libraries
from urdf_parser_py import urdf
from ppe_interfaces.srv import RequestPath
from ppe_interfaces.msg import InCtrl
import custom_functions as cf
import report_generator

class Controller(Node):
    def __init__(self):

        super().__init__('control_manager', namespace='ppe')

        # Parameters
        self.declare_parameter('comment', '')
        comment = self.get_parameter('comment').get_parameter_value().string_value
        if comment != '':
            comment = f'_{comment}'

        self.declare_parameter('nb_thrusters', 8) 
        self.nb_thrusters = self.get_parameter('nb_thrusters').get_parameter_value().integer_value

        self.declare_parameter('simulation', True) 
        self.isSimulation = self.get_parameter('simulation').get_parameter_value().bool_value

        self.declare_parameter('dt', 0.05)
        self.dt = self.get_parameter('dt').get_parameter_value().double_value

        # Description of the run, printed on the first page of the PDF report
        self.declare_parameter('trajectory', '')
        self.declare_parameter('speed', 0.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('dof_mode', 6)
        self.declare_parameter('holonomic', True)
        # Also write the report at this simulation time (s); 0 = only when the node is stopped
        self.declare_parameter('report_time', 0.0, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('report_language', 'fr')  # 'fr' or 'en'
        self.declare_parameter('report', True)  # False: save the .npy data only, no PDF
        self.report_time = float(self.get_parameter('report_time').value)

        # EN: Speed governor. The path is played at the demanded speed (parameter 'speed') as long as the robot keeps up.
        #     When the tracking error grows (turns, dives) or a thruster nears its limit, the path clock slows down
        #     (down to 'min_speed_rate' of the demanded speed) and recovers once the robot has caught up.
        # FR: Régulateur de vitesse. La trajectoire est jouée à la vitesse demandée (paramètre 'speed') tant que le robot
        #     suit. Quand l'erreur grandit (virages, plongées) ou qu'un propulseur approche sa limite, l'horloge de la
        #     trajectoire ralentit (jusqu'à 'min_speed_rate' de la vitesse demandée), puis revient au rythme normal.
        self.declare_parameter('adaptive_speed', True)
        self.declare_parameter('min_speed_rate', 0.2)
        self.path_clock = 0.0       # EN: time along the path (s), runs slower than the simulation when slowed | FR: temps le long de la trajectoire
        self.speed_rate = 1.0
        self.last_loop_time = None
        self.report_done = False

        # Subscribers
        self.odom_subscriber = self.create_subscription(Odometry, '/ppe/odom', self.odom_callback, 10)
        self.ready_subscriber = self.create_subscription(Bool, '/ppe/controller_ready', self.ready_callback, 10)
        self.thruster_input_sub = self.create_subscription(Float32MultiArray, "/thruster_input", self.thr_input_callback,10)
        self.control_log_sub = self.create_subscription(Float32MultiArray, "/ppe/control_log", self.control_log_callback, 10)

        # Publishers
        self.controller_publisher = self.create_publisher(InCtrl, "/ppe/InCtrl", 10)
        self.pose_arrow_publisher = self.create_publisher(Marker, "/pose_arrow", 10)
        self.data_publisher = self.create_publisher(Float32MultiArray, "/monitoring_data", 10)

        # Create a client for path request
        self.client = self.create_client(RequestPath, '/path_request')

        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for service...")
            
        self.future = None # Used for client requests

        # Initiate variables
        self.time_set = False
        self.initial_time = None
        self.timer = self.create_timer(self.dt, self.timer_callback)

        self.current_pose = None
        self.current_twist = None

        self.data_pose = None

        self.ready = False
        self.init = False

        self.u = None
        self.control_log = None

        self.pqr_filter = cf.PQRFilter(fs=1.0 / self.dt,
                                    cutoff=3.0,
                                    order=2,
                                    spike_threshold=2.0,
                                    )

        # Initialize controller 
        self.controller_path = Path()

        # Path computation parameters
        self.path_time = self.dt
        self.path_steps = 2

        # Initialize monitoring values
        self.monitoring = []

        column_names = ['t','x','y','z','phi','theta','psi','u','v','w','p','q','r','x_d','y_d','z_d','phi_d','theta_d','psi_d','u_d','v_d','w_d','p_d','q_d','r_d']
        column_names.extend([f'u{i+1}' for i in range(self.nb_thrusters)])
        # Controller internals (see control.py, publish_thrusters): wrench demanded, error, demand before saturation, wrench delivered, limit
        column_names.extend(report_generator.LOG_COLUMNS[:6])
        column_names.extend(report_generator.LOG_COLUMNS[6:12])
        column_names.extend([f'uraw{i+1}' for i in range(self.nb_thrusters)])
        column_names.extend(report_generator.LOG_COLUMNS[12:18])
        column_names.append('limit')
        self.log_size = 6 + 6 + self.nb_thrusters + 6 + 1

        self.monitoring.append(column_names)

        # Rows already converted to the saved (text) format, so each save only converts the new rows.
        # Converting the whole recording every time blocked the control loop more and more as the run grew.
        self.block = np.empty((0, len(column_names)), dtype='<U32')
        self.saving = False
        self.t_record = self.get_time()
        self.t_copy_record = self.t_record

        robot_dict = {6 : 'blueROV2',
                      8 : 'blueROV2Heavy'}

        date = datetime.today().strftime('%Y_%m_%d-%H_%M_%S')
        sim = 'simulation' if self.isSimulation else 'real'
        robot = robot_dict[self.nb_thrusters]
        # EN: One folder per run, named "HH-MM-SS - Dec 11", holding the .npy files and the PDF report
        # FR: Un dossier par essai, nommé "HH-MM-SS - Dec 11", contenant les .npy et le rapport PDF
        now = datetime.today()
        folder = f"data/{now.strftime('%H-%M-%S')} - {now.strftime('%b')} {now.day}"
        self.title = f'{folder}/{date}_{robot}_{sim}{comment}_data'
        os.makedirs(folder, exist_ok=True)

    def get_time(self):
        s,ns = self.get_clock().now().seconds_nanoseconds()
        return s + ns*1e-9

    def odom_callback(self, msg: Odometry):
        pose, twist = cf.odometry(msg, quat = False)

        data_pose,_ = cf.odometry(msg, quat = False)

        # Filter angular velocity [p, q, r]
        twist[3:6] = self.pqr_filter.update(twist[3:6])

        self.data_pose = data_pose

        self.current_pose = pose
        self.current_twist = twist

    def ready_callback(self, msg: Bool):
        if msg.data and not self.ready:
            self.get_logger().info(f'Controller ready')
        self.ready = msg.data

    def thr_input_callback(self, msg):
        self.u = msg.data

    def control_log_callback(self, msg: Float32MultiArray):
        self.control_log = list(msg.data)

    def snapshot(self):
        # Whole recording in the saved format (header row first); only the new rows are converted
        new = self.monitoring[len(self.block):]
        if new:
            self.block = np.concatenate([self.block, np.array(new, dtype='<U32')])
        return self.block

    def save_async(self, path, block):
        # Write in a thread, through a temporary file: the control loop never waits for the disk,
        # and an interrupted write cannot leave a truncated .npy
        def job():
            try:
                np.save(path + '.tmp', block)
                os.replace(path + '.tmp.npy', path + '.npy')
            finally:
                self.saving = False
        self.saving = True
        threading.Thread(target=job, daemon=True).start()

    def save_report(self, rows=None, detached=False):
        # Write the raw data and the PDF report next to each other.
        # detached=True (at shutdown): launch kills this node a few seconds after Ctrl+C, and drawing
        # the PDF takes longer on long runs, so a separate process draws it and outlives the node.
        rows = self.snapshot() if rows is None else rows
        if len(rows) < 3:
            self.get_logger().warn('No data recorded, no report written.')
            return
        np.save(self.title + '.final', rows)
        os.replace(self.title + '.final.npy', self.title + '.npy')
        meta = {
            'trajectory': self.get_parameter('trajectory').get_parameter_value().string_value,
            'speed': float(self.get_parameter('speed').value),
            'adaptive_speed': bool(self.get_parameter('adaptive_speed').value),
            'dof_mode': self.get_parameter('dof_mode').get_parameter_value().integer_value,
            'holonomic': self.get_parameter('holonomic').get_parameter_value().bool_value,
            'nb_thrusters': self.nb_thrusters,
        }
        if not self.get_parameter('report').get_parameter_value().bool_value:
            self.get_logger().info(f'Data saved: {self.title}.npy (PDF report disabled)')
            return
        language = self.get_parameter('report_language').get_parameter_value().string_value
        pdf = self.title + '_report.pdf'
        try:
            if detached:
                script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'report_generator.py')
                subprocess.Popen([sys.executable, script, self.title + '.npy', language, json.dumps(meta)],
                                 start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.get_logger().info(f'Report is being written in the background: {pdf}')
            else:
                report_generator.make_report(rows, pdf, meta, language)
                self.get_logger().info(f'Report written: {pdf}')
        except Exception as e:
            self.get_logger().error(f'Could not write the report: {e}')

    def update_speed_rate(self, now):
        """Advance the path clock by one step, slowed down if the robot is not keeping up."""
        dt = self.dt if self.last_loop_time is None else max(now - self.last_loop_time, 1e-3)
        self.last_loop_time = now
        target_rate = 1.0
        log = self.control_log
        if self.get_parameter('adaptive_speed').value and log is not None and len(log) == self.log_size \
                and not any(math.isnan(v) for v in log):
            pos_err = math.sqrt(sum(v * v for v in log[6:9]))
            att_err = math.sqrt(sum(v * v for v in log[9:12]))
            demand = max(abs(v) for v in log[12:12 + self.nb_thrusters]) / max(log[-1], 1e-6)
            slow = max((pos_err - 0.10) / 0.40, (att_err - 0.25) / 0.75, (demand - 0.85) / 0.60)
            slow = min(max(slow, 0.0), 1.0)
            target_rate = 1.0 - (1.0 - float(self.get_parameter('min_speed_rate').value)) * slow
        # Slow down quickly, recover gently
        if target_rate < self.speed_rate:
            self.speed_rate = max(target_rate, self.speed_rate - 1.0 * dt)
        else:
            self.speed_rate = min(target_rate, self.speed_rate + 0.25 * dt)
        self.path_clock += self.speed_rate * dt

    def timer_callback(self):
        if not self.ready:
            return

        if not self.init:
            self.get_logger().info('Controller node initiated')
            self.init = True

        if not self.time_set:
            self.initial_time = self.get_time()
            self.time_set = True
        
        current_time = self.get_time() - self.initial_time

        ## Update path
        # Check if previous future is still pending
        if self.future is not None:
            if self.future.done():
                try:
                    result = self.future.result()
                    if result is not None:
                        self.controller_path = result.path
                    else:
                        self.get_logger().error("Service returned None.")
                except Exception as e:
                    self.get_logger().error(f"Service call raised exception: {e}")
                finally:
                    self.future = None
                return

        # Send new request
        request = RequestPath.Request()
        self.update_speed_rate(current_time)
        # Samples are spaced by rate * path_time, so the desired velocity the controller derives is the slowed one
        request.path_request.data = self.path_clock + self.speed_rate * np.linspace(0.0, self.path_time, int(self.path_steps), dtype=float)

        self.future = self.client.call_async(request)

        if self.current_pose is None or self.current_twist is None:
            return
        
        current_state = [*self.current_pose, 
                         *self.current_twist] 

        if self.controller_path.poses: # Make sure the path is not empty
            # Display the current desired pose if using gazebo
            if self.isSimulation:
                desired_pose = self.controller_path.poses[0].pose
                cf.create_pose_marker(desired_pose, self.pose_arrow_publisher) 

            target = cf.compute_target(self.controller_path, self.dt, quat=True)

            # Send state and path to controller
            msg = InCtrl()
            msg.state = Float32MultiArray()
            msg.state.data = current_state
            msg.path = self.controller_path
            self.controller_publisher.publish(msg)

        if self.u is None:
            return

        # Update and save monitoring metrics to be graphed later
        if self.controller_path.poses:
            data_state = [*self.data_pose, 
                         *self.current_twist] 
                        
            data_target = cf.compute_target(self.controller_path, self.dt, quat=False)

            log = self.control_log if self.control_log is not None and len(self.control_log) == self.log_size \
                else [float('nan')] * self.log_size
            data_array = [current_time, *data_state, *data_target, *self.u, *log]

            self.monitoring.append(data_array)

            publisher_msg = Float32MultiArray()
            publisher_msg.data = data_array
            self.data_publisher.publish(publisher_msg)

            if self.report_time > 0.0 and not self.report_done and current_time >= self.report_time:
                self.report_done = True
                # Background thread: drawing the PDF takes seconds and must not stall the control loop
                threading.Thread(target=self.save_report, args=(self.snapshot().copy(),), daemon=False).start()

            if (current_time - self.t_record) > 2.0 and not self.saving:  # update the saved file at set interval
                self.t_record = current_time
                self.save_async(self.title, self.snapshot())

            if (current_time - self.t_copy_record) > 30 and not self.saving:  # a second copy, in case the first is ever damaged
                self.t_copy_record = current_time
                self.save_async(self.title + '_backup', self.snapshot())

rclpy.init()
node = Controller()
try:
    rclpy.spin(node)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    # The simulation has ended (Ctrl+C or shutdown): write the PDF report.
    # Ctrl+C reaches this node twice (terminal + launch), so ignore further signals while writing.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    if not node.report_done:
        node.save_report(detached=True)
    try:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    except KeyboardInterrupt:
        pass  # launch sends SIGINT twice