#!/usr/bin/env python3

import math
import numpy as np
from scipy.spatial.transform import Rotation as R
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import Trigger
from ppe_interfaces.msg import InCtrl
import custom_functions as cf


def normalize_angle(angle: float) -> float:
    # EN: Wrap angle into [-pi, pi] | FR: Normalise l'angle dans [-pi, pi]
    return math.atan2(math.sin(angle), math.cos(angle))


class Controller(Node):
    def __init__(self):
        super().__init__('control', namespace='ppe')

        # --- Configurable Parameters | Paramètres configurables ---
        self.declare_parameter('nb_thrusters', 8)
        self.nb_thrusters = self.get_parameter('nb_thrusters').get_parameter_value().integer_value

        self.declare_parameter('dt', 0.05)
        self.dt = self.get_parameter('dt').get_parameter_value().double_value

        # EN: Degrees of Freedom mode: 3 (X,Y,N), 4 (Z,K,M,N - Tank), or 6 (X,Y,Z,K,M,N)
        # FR: Mode de degrés de liberté : 3 (X,Y,N), 4 (Z,K,M,N - Bassin), ou 6 (X,Y,Z,K,M,N)
        self.declare_parameter('dof_mode', 6)

        # EN: Control loop mode: True = Open-Loop (timed), False = Closed-Loop (PID)
        # FR: Mode de boucle : True = Boucle ouverte (temporisée), False = Boucle fermée (PID)
        self.declare_parameter('open_loop', False)

        # EN: Holonomic mode for X-Y translation (used in 3-DOF and 6-DOF modes)
        # FR: Mode holonome pour la translation X-Y (utilisé en modes 3 DDL et 6 DDL)
        self.declare_parameter('holonomic', True)

        # EN: Start automatically or wait for trigger (/ppe/start_demo or /ppe/start_task)
        # FR: Démarrage automatique ou attente du déclencheur (/ppe/start_demo ou /ppe/start_task)
        self.declare_parameter('auto_start', True)

        # EN: Saturation limit per thruster (N). Lower it to see the controller saturate.
        #     It is read at every step, so 'ros2 param set /ppe/control thrust_limit 10.0' works live.
        # FR: Limite de saturation par propulseur (N). La baisser permet de voir la saturation.
        #     Elle est relue à chaque pas : 'ros2 param set /ppe/control thrust_limit 10.0' marche en direct.
        # dynamic_typing: 'thrust_limit:=12' (integer) is accepted as well as 12.0
        self.declare_parameter('thrust_limit', 35.0, ParameterDescriptor(dynamic_typing=True))

        # --- ROS 2 Publishers, Subscribers & Services | Communications ROS 2 ---
        self.InCtrl_subscriber = self.create_subscription(InCtrl, '/ppe/InCtrl', self.ctrl_callback, 10)
        self.start_sub = self.create_subscription(Bool, '/ppe/start_task', self.start_topic_callback, 10)
        self.start_srv = self.create_service(Trigger, '/ppe/start_demo', self.start_service_callback)
        self.thruster_input_publisher = self.create_publisher(Float32MultiArray, '/thruster_input', 10)
        # EN: Internal signals for the PDF report | FR: Signaux internes pour le rapport PDF
        self.log_publisher = self.create_publisher(Float32MultiArray, '/ppe/control_log', 10)

        self.timer = self.create_timer(self.dt, self.move)

        # --- 6x8 Thruster Allocation Matrix B in the FLU body frame ---
        # --- Matrice d'allocation des propulseurs B (6x8) dans le repère corps FLU ---
        B = np.array([
            [ 0.7071,  0.7071, -0.7071, -0.7071,  0.0,     0.0,     0.0,     0.0   ],  # X (Surge / Avance)
            [ 0.7071, -0.7071,  0.7071, -0.7071,  0.0,     0.0,     0.0,     0.0   ],  # Y (Sway / Embardée)
            [ 0.0,     0.0,     0.0,     0.0,     1.0,     1.0,     1.0,     1.0   ],  # Z (Heave / Pilonnement)
            [ 0.0513, -0.0513,  0.0513, -0.0513, -0.215,   0.215,  -0.215,   0.215 ],  # K (Roll / Roulis)
            [-0.0513, -0.0513,  0.0513,  0.0513, -0.1205, -0.1205,  0.1155,  0.1155],  # M (Pitch / Tangage)
            [ 0.1665, -0.1665, -0.1750,  0.1750,  0.0,     0.0,     0.0,     0.0   ]   # N (Yaw / Lacet)
        ])

        # EN: Propeller spin directions (1 = CW, -1 = CCW)
        # FR: Sens de rotation des hélices (1 = horaire, -1 = anti-horaire)
        spin = np.diag([1.0, 1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0])
        self.B = B @ spin

        # EN: Precompute Moore-Penrose pseudoinverses for 6-DOF (also used by 4-DOF) and 3-DOF
        # FR: Pré-calcul des pseudo-inverses de Moore-Penrose pour 6 DDL (aussi utilisée en 4 DDL) et 3 DDL
        self.B_pinv_6dof = np.linalg.pinv(self.B)                         # 8x6: [X, Y, Z, K, M, N]
        self.B_pinv_3dof = np.linalg.pinv(self.B[[0, 1, 5], :4])          # 4x3: [X, Y, N]

        # --- PID Gains for 6 DOF: [X, Y, Z, K (Roll), M (Pitch), N (Yaw)] ---
        # --- Gains PID pour les 6 DDL : [X, Y, Z, K (Roulis), M (Tangage), N (Lacet)] ---
        self.kp = np.array([100.0, 100.0, 100.0, 15.0, 20.0, 20.0])
        self.ki = np.array([ 10.0,  10.0,  10.0,  2.0,  3.0,  3.0])
        self.kd = np.array([ 45.0,  35.0,  35.0,  6.0, 10.0,  8.0])

        self.integral_error = np.zeros(6)
        self.integral_limit = np.array([5.0, 5.0, 5.0, 1.0, 1.0, 2.0])
        self.u_max = 35.0  # EN: Max thrust per T200 (N), updated from 'thrust_limit' | FR: Poussée max par T200 (N), mise à jour depuis 'thrust_limit'

        # EN: Last values, published for the report | FR: Dernières valeurs, publiées pour le rapport
        self.last_error = np.zeros(6)
        self.last_tau = np.zeros(6)
        self.last_u_raw = np.zeros(self.nb_thrusters)

        # EN: Hydrostatics of the simulated robot (from bluerov2Heavy.xacro)
        # FR: Hydrostatique du robot simulé (d'après bluerov2Heavy.xacro)
        self.net_buoyancy = 3.2  # EN: buoyancy - weight (N) | FR: poussée d'Archimède - poids (N)
        self.buoyancy = 153.8    # EN: buoyancy force (N)    | FR: poussée d'Archimède (N)
        self.bg = 0.087          # EN: CoB above CoG (m)     | FR: centre de carène au-dessus du CdG (m)

        # EN: Non-holonomic steering | FR: Guidage non holonome
        self.lookahead = 0.5       # EN: line-of-sight distance (m) | FR: distance de visée (m)
        self.near_radius = 0.3     # EN: below: follow the path (m) | FR: en dessous : suivre la trajectoire (m)
        self.far_radius = 1.0      # EN: above: aim at target (m)   | FR: au-dessus : viser la cible (m)
        self.min_path_speed = 0.1  # EN: full correction above (m/s) | FR: correction complète au-delà (m/s)

        # EN: Internal state and task timer variables
        # FR: Variables d'état interne et de chronométrage de la tâche
        self.state = None
        self.q_state = None
        self.target = None
        self.q_target = None

        self.active = self.get_parameter('auto_start').get_parameter_value().bool_value
        self.start_time = None

    def get_time(self) -> float:
        s, ns = self.get_clock().now().seconds_nanoseconds()
        return s + ns * 1e-9

    def start_topic_callback(self, msg: Bool):
        # EN: Trigger or pause task via /ppe/start_task topic (Cockpit / BlueOS)
        # FR: Déclenchement ou pause via le topic /ppe/start_task (Cockpit / BlueOS)
        if msg.data and not self.active:
            self.active = True
            self.start_time = self.get_time()
            self.reset_pid()
            self.get_logger().info('Task started via /ppe/start_task | Tâche démarrée via /ppe/start_task')
        elif not msg.data:
            self.active = False
            self.start_time = None
            self.get_logger().info('Task paused via /ppe/start_task | Tâche mise en pause')

    def start_service_callback(self, request, response):
        # EN: Trigger demo via ROS 2 service call (/ppe/start_demo)
        # FR: Déclenchement de la démonstration via appel de service ROS 2 (/ppe/start_demo)
        self.active = True
        self.start_time = self.get_time()
        self.reset_pid()
        response.success = True
        response.message = 'Demo started! | Démonstration démarrée !'
        self.get_logger().info(response.message)
        return response

    def reset_pid(self):
        # EN: Clear the accumulated integral | FR: Réinitialisation de l'intégrale du PID
        self.integral_error = np.zeros(6)

    def ctrl_callback(self, msg: InCtrl):
        _, _, _, phi, theta, psi, *_ = msg.state.data

        # EN: Everything stays in the ROS convention: ENU world frame, FLU body frame
        # FR: Tout reste dans la convention ROS : repère monde ENU, repère corps FLU
        self.state = np.array(msg.state.data, dtype=float)

        # 1. EN: Current attitude quaternion [w, x, y, z] (avoids Gimbal Lock during 360° rotations)
        #    FR: Quaternion d'attitude actuel [w, x, y, z] (évite le blocage de cardan lors des tours à 360°)
        q_xyzw = R.from_euler('xyz', [phi, theta, psi]).as_quat()
        self.q_state = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])

        # 2. EN: Desired pose, quaternion and body-frame speeds from the target path
        #    FR: Pose, quaternion et vitesses désirées (repère corps) d'après la trajectoire cible
        target_quat_list = cf.compute_target(msg.path, self.dt, quat=True)
        # target_quat_list = [x, y, z, qw, qx, qy, qz, u, v, w, p, q, r]
        self.target = np.array(target_quat_list[:3] + [0.0, 0.0, 0.0] + target_quat_list[7:], dtype=float)
        self.q_target = np.array(target_quat_list[3:7], dtype=float)

    def compute_open_loop_wrench(self, elapsed: float) -> np.ndarray:
        """
        EN: Timed open-loop sequence (max 30s) in the FLU body frame:
            Returns generalized wrench tau = [X, Y, Z, K, M, N]^T in N / N.m.
        FR: Séquence temporisée en boucle ouverte (max 30s) dans le repère corps FLU :
            Renvoie le torseur d'efforts tau = [X, Y, Z, K, M, N]^T en N / N.m.
        """
        tau = np.zeros(6)

        # EN: +Z points up, so diving is negative; -3.2 N cancels the net buoyancy and holds depth
        # FR: +Z pointe vers le haut, donc plonger est négatif ; -3.2 N annulent la flottabilité
        tau[2] = -5.4 if elapsed <= 5.0 else -self.net_buoyancy

        if 5.0 < elapsed <= 8.5:
            tau[3] = 6.7   # EN: Roll tilt, then self-rights | FR: Inclinaison en roulis puis redressement
        elif 10.0 < elapsed <= 13.5:
            tau[4] = 6.7   # EN: Pitch tilt, then self-rights | FR: Inclinaison en tangage puis redressement
        elif 15.0 < elapsed <= 26.5:
            tau[5] = 13.0  # EN: One yaw turn | FR: Un tour en lacet

        return tau

    def compute_closed_loop_wrench(self, holonomic: bool) -> np.ndarray:
        """
        EN: Closed-loop 6-DOF PID controller using quaternion attitude error.
        FR: Contrôleur PID 6 DDL en boucle fermée utilisant l'erreur d'attitude par quaternions.
        """
        x, y, z = self.state[0], self.state[1], self.state[2]
        x_d, y_d, z_d = self.target[0], self.target[1], self.target[2]

        # EN: Desired yaw from the target quaternion | FR: Lacet désiré depuis le quaternion cible
        psi_d = R.from_quat([self.q_target[1], self.q_target[2], self.q_target[3], self.q_target[0]]).as_euler('ZYX')[0]

        dx = x_d - x
        dy = y_d - y
        dz = z_d - z

        # --- EN: Body-frame position error (FLU), valid at any attitude, even upside down ---
        # --- FR: Erreur de position dans le repère corps (FLU), valable même à l'envers ---
        rot_body = R.from_quat([self.q_state[1], self.q_state[2], self.q_state[3], self.q_state[0]])
        ex_body, ey_body, ez_body = rot_body.inv().apply([dx, dy, dz])

        # EN: Non-holonomic: no sway. The surge error stays signed (negative if the target is behind),
        #     and the target heading is bent toward the path so that steering removes the side offset.
        # FR: Non holonome : pas d'embardée. L'erreur d'avance reste signée (négative si la cible est
        #     derrière), et le cap désiré est incliné vers la trajectoire pour annuler l'écart latéral.
        q_ref = self.q_target
        if not holonomic:
            ey_body = 0.0
            delta = self.steering_correction(dx, dy, psi_d)
            q_delta = np.array([math.cos(delta / 2.0), 0.0, 0.0, math.sin(delta / 2.0)])
            q_ref = cf.quaternion_multiply(q_delta, self.q_target)

        # --- EN: 3D Attitude error via quaternion multiplication: q_err = conj(q_state) * q_target ---
        # --- FR: Erreur d'attitude 3D par produit de quaternions : q_err = conj(q_state) * q_target ---
        q_err = cf.quaternion_multiply(cf.quaternion_conjugate(self.q_state), q_ref)
        if q_err[0] < 0.0:
            q_err = -q_err  # EN: Ensure shortest rotation path | FR: Garantit le chemin de rotation le plus court

        # EN: Body-frame angular error vector [e_roll, e_pitch, e_yaw]
        # FR: Vecteur d'erreur angulaire dans le repère corps [e_roulis, e_tangage, e_lacet]
        e_roll = 2.0 * q_err[1]
        e_pitch = 2.0 * q_err[2]
        e_yaw = 2.0 * q_err[3]

        error = np.array([ex_body, ey_body, ez_body, e_roll, e_pitch, e_yaw])
        self.last_error = error

        # --- EN: PID Computation with anti-windup | FR: Calcul PID avec anti-emballement intégral ---
        self.integral_error = np.clip(
            self.integral_error + error * self.dt,
            -self.integral_limit,
            self.integral_limit
        )

        # EN: D term = desired speed - measured speed (body frame). Differencing the error would
        #     spike, because new states arrive less often than this loop runs.
        # FR: Terme D = vitesse désirée - vitesse mesurée (repère corps). Dériver l'erreur
        #     créerait des pics, car les états arrivent moins souvent que cette boucle.
        velocity_error = self.target[6:] - self.state[6:]
        if not holonomic:
            velocity_error[1] = 0.0

        tau = self.kp * error + self.ki * self.integral_error + self.kd * velocity_error
        return tau + self.hydrostatic_compensation()

    def steering_correction(self, dx: float, dy: float, psi_d: float) -> float:
        """
        EN: Angle to add to the path heading in non-holonomic mode (line-of-sight guidance).
        FR: Angle à ajouter au cap de la trajectoire en mode non holonome (guidage par ligne de visée).
        """
        # EN: Near the path: lean toward it, more as the side offset grows (only if the target moves)
        # FR: Près de la trajectoire : s'en rapprocher selon l'écart latéral (si la cible avance)
        cross = -math.sin(psi_d) * dx + math.cos(psi_d) * dy
        moving = min(math.hypot(self.target[6], self.target[7]) / self.min_path_speed, 1.0)
        near = moving * math.atan2(cross, self.lookahead)

        # EN: Far from the target: head straight for it, with a smooth blend between the two
        # FR: Loin de la cible : viser directement, avec une transition progressive entre les deux
        far = normalize_angle(math.atan2(dy, dx) - psi_d)
        blend = np.clip((math.hypot(dx, dy) - self.near_radius) / (self.far_radius - self.near_radius), 0.0, 1.0)
        return near + blend * normalize_angle(far - near)

    def hydrostatic_compensation(self) -> np.ndarray:
        """
        EN: Wrench cancelling the net buoyancy and the self-righting torque at the current attitude.
        FR: Torseur annulant la flottabilité nette et le couple de redressement à l'attitude actuelle.
        """
        q = self.q_state
        up_body = R.from_quat([q[1], q[2], q[3], q[0]]).inv().apply([0.0, 0.0, 1.0])
        force = -self.net_buoyancy * up_body
        torque_k = self.bg * self.buoyancy * up_body[1]
        torque_m = -self.bg * self.buoyancy * up_body[0]
        return np.array([force[0], force[1], force[2], torque_k, torque_m, 0.0])

    def allocate_thrusters(self, tau: np.ndarray, dof_mode: int) -> np.ndarray:
        """
        EN: Map generalized forces/torques tau onto the 8 thrusters according to dof_mode:
            - dof_mode == 3: [X, Y, N] on horizontal thrusters 1..4 (verticals = 0)
            - dof_mode == 4: [Z, K, M, N] on all 8 thrusters (zero X/Y force, no position control)
            - dof_mode == 6: [X, Y, Z, K, M, N] on all 8 thrusters (full 6-DOF control)
        FR: Répartit les efforts tau sur les 8 propulseurs selon dof_mode :
            - dof_mode == 3 : [X, Y, N] sur les propulseurs horizontaux 1..4 (verticaux = 0)
            - dof_mode == 4 : [Z, K, M, N] sur les 8 propulseurs (force X/Y nulle, sans asservissement en position)
            - dof_mode == 6 : [X, Y, Z, K, M, N] sur les 8 propulseurs (contrôle complet 6 DDL)
        """
        u = np.zeros(self.nb_thrusters, dtype=np.float32)
        u_raw = np.zeros(self.nb_thrusters)
        self.u_max = float(self.get_parameter('thrust_limit').value)

        # EN: u_raw is the demand before saturation, u is what the thrusters can deliver
        # FR: u_raw est la demande avant saturation, u ce que les propulseurs peuvent fournir
        if dof_mode == 3:
            tau_used = np.array([tau[0], tau[1], 0.0, 0.0, 0.0, tau[5]])
            u_raw[:4] = self.B_pinv_3dof @ tau_used[[0, 1, 5]]
            u[:4] = np.clip(u_raw[:4], -self.u_max, self.u_max).astype(np.float32)
        else:
            if dof_mode == 4:
                # EN: Zero X/Y force, so that pitch and roll commands do not push the robot sideways
                # FR: Force X/Y nulle, pour que le tangage et le roulis ne déplacent pas le robot
                tau_used = np.array([0.0, 0.0, tau[2], tau[3], tau[4], tau[5]])
            else:  # 6 DOF / 6 DDL
                tau_used = np.asarray(tau, dtype=float)
            u_raw[:] = self.B_pinv_6dof @ tau_used
            u[:] = np.clip(u_raw, -self.u_max, self.u_max).astype(np.float32)

        self.last_tau = tau_used
        self.last_u_raw = u_raw
        return u

    def publish_thrusters(self, u: np.ndarray):
        msg = Float32MultiArray()
        msg.data = u.tolist()
        self.thruster_input_publisher.publish(msg)

        # EN: Log layout: tau(6) | error(6) | demand before saturation(nb) | wrench delivered(6) | limit(1)
        # FR: Format du journal : tau(6) | erreur(6) | demande avant saturation(nb) | torseur fourni(6) | limite(1)
        tau_done = self.B @ np.pad(np.asarray(u, dtype=float), (0, 8 - len(u)))
        log = Float32MultiArray()
        log.data = [float(v) for v in [*self.last_tau, *self.last_error, *self.last_u_raw, *tau_done, self.u_max]]
        self.log_publisher.publish(log)

    def move(self):
        # EN: Keep thrusters idle until triggered | FR: Maintient les propulseurs à l'arrêt avant déclenchement
        if not self.active:
            self.last_tau[:], self.last_error[:], self.last_u_raw[:] = 0.0, 0.0, 0.0
            self.publish_thrusters(np.zeros(self.nb_thrusters, dtype=np.float32))
            return

        # EN: Wait for the first state, so the timers start once the simulation is running
        # FR: Attente du premier état, pour que les chronomètres démarrent avec la simulation
        if self.state is None:
            return

        if self.start_time is None:
            self.start_time = self.get_time()

        elapsed = self.get_time() - self.start_time
        dof_mode = self.get_parameter('dof_mode').get_parameter_value().integer_value
        open_loop = self.get_parameter('open_loop').get_parameter_value().bool_value
        holonomic = self.get_parameter('holonomic').get_parameter_value().bool_value

        if open_loop:
            # EN: Stop all thrusters after the 30s sequence completes
            # FR: Arrêt de tous les propulseurs une fois la séquence de 30s terminée
            if elapsed > 30.0:
                self.publish_thrusters(np.zeros(self.nb_thrusters, dtype=np.float32))
                return
            tau = self.compute_open_loop_wrench(elapsed)
        else:
            if self.q_state is None or self.q_target is None:
                return
            tau = self.compute_closed_loop_wrench(holonomic)

        u = self.allocate_thrusters(tau, dof_mode)
        self.publish_thrusters(u)


def main(args=None):
    rclpy.init(args=args)
    node = Controller()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
