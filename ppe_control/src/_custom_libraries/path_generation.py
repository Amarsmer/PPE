#!/usr/bin/env python3

import math
import numpy as np
from scipy.spatial.transform import Rotation as R
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float32
from rcl_interfaces.msg import ParameterDescriptor
from ppe_interfaces.srv import RequestPath


# EN: Speed (m/s) at which each trajectory is played by default; the 'speed' parameter is relative to it.
#     None = no translation, so 'speed' has no effect.
# FR: Vitesse (m/s) à laquelle chaque trajectoire est jouée par défaut ; le paramètre 'speed' s'y rapporte.
#     None = pas de translation, donc 'speed' sans effet.
CRUISE_SPEED = {
    'station_keeping': None,
    'circle': 0.32,
    'straight_line': 0.566,       # 0.4 m/s in x and in y
    'sin': 0.33,                  # mean speed along the wave
    'spiral': 0.50,
    'tank_demo': None,
    'kin_square': 0.45,
    'location_inspection': 0.35,  # scan and dive; the orbit is faster at its middle (cosine ramp)
}


class PathGeneration(Node):
    def __init__(self):
        super().__init__('path_generation')

        # EN: Declare ROS 2 parameters for logging and trajectory selection
        # FR: Déclaration des paramètres ROS 2 pour les journaux et la sélection de trajectoire
        self.declare_parameter('display_log', False)
        self.display_log = self.get_parameter('display_log').value

        self.declare_parameter('trajectory', 'tank_demo')
        self.trajectory = self.get_parameter('trajectory').get_parameter_value().string_value

        # EN: Speed along the trajectory in m/s (cruise speed). 0 = the trajectory's own speed (see CRUISE_SPEED).
        #     The path is the same, only played faster or slower, so the thrusters work more or less.
        #     Read at every request, so it can be changed live with 'ros2 param set'.
        # FR: Vitesse le long de la trajectoire en m/s (vitesse de croisière). 0 = vitesse propre à la trajectoire
        #     (voir CRUISE_SPEED). Le chemin est le même, parcouru plus ou moins vite : les propulseurs travaillent
        #     plus ou moins. Relu à chaque requête (modifiable avec 'ros2 param set').
        self.declare_parameter('speed', 0.0, ParameterDescriptor(dynamic_typing=True))

        # EN: Create the service that computes and returns trajectories on demand
        # FR: Création du service qui calcule et renvoie les trajectoires à la demande
        self.path_service = self.create_service(RequestPath, '/path_request', self.generate_path)

    def station_keeping(self, t):
        # EN: Hold fixed position and orientation at the origin (0, 0, 0)
        # FR: Maintien d'une position et d'une orientation fixes à l'origine (0, 0, 0)
        return 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    def circle(self, t):
        # EN: Planar circular trajectory at z = -1.0 m with tangent heading
        # FR: Trajectoire circulaire planaire à z = -1.0 m avec cap tangent à la courbe
        radius = 4.0
        t *= 0.08
        x = radius * np.cos(t)
        y = radius * np.sin(t)
        z = -1.0

        dx = -radius * np.sin(t)
        dy = radius * np.cos(t)
        yaw = (np.arctan2(dy, dx) + np.pi) % (2 * np.pi) - np.pi
        return x, y, z, 0.0, 0.0, yaw

    def straight_line(self, t):
        # EN: Constant velocity diagonal straight line
        # FR: Ligne droite diagonale à vitesse constante
        return 0.4 * t, 0.4 * t, 0.0, 0.0, 0.0, np.pi / 4

    def sine_wave(self, t):
        # EN: Planar sine wave along X and Y at fixed depth
        # FR: Onde sinusoïdale planaire selon X et Y à profondeur fixe
        t /= 2.0
        a = 3.0
        f = 0.2
        vx = 0.5

        x = vx * t
        y = a * np.sin(f * t - np.pi / 2) + a
        z = -1.0

        dx = vx
        dy = a * f * np.cos(f * t - np.pi / 2)
        yaw = np.arctan2(dy, dx)
        return x, y, z, 0.0, 0.0, yaw

    def spiral(self, t):
        """
        EN: 3D Spiral (helix) trajectory combining X-Y circular motion and Z sine oscillation.
        FR: Trajectoire en spirale 3D (hélice) combinant un cercle en X-Y et une sinusoïde en Z.
        """
        omega = 0.25          # EN: Angular frequency (rad/s) | FR: Fréquence angulaire (rad/s)
        radius = 2.0          # EN: Horizontal radius (m)     | FR: Rayon horizontal (m)
        z_center = -1.0       # EN: Mean depth in ENU (m)     | FR: Profondeur moyenne en ENU (m)
        z_amp = 0.5           # EN: Vertical sine amplitude (m) | FR: Amplitude verticale (m)

        x = radius * np.cos(omega * t)
        y = radius * np.sin(omega * t)
        z = z_center + z_amp * np.sin(0.5 * omega * t)

        # EN: Compute tangent yaw along the horizontal projection
        # FR: Calcul du lacet (yaw) tangent à la projection horizontale
        dx = -radius * omega * np.sin(omega * t)
        dy = radius * omega * np.cos(omega * t)
        yaw = (np.arctan2(dy, dx) + np.pi) % (2 * np.pi) - np.pi

        return float(x), float(y), float(z), 0.0, 0.0, float(yaw)

    def tank_demo(self, t):
        """
        EN: 80s ENIB test tank demonstration (4 DOF: Heave + RPY):
            - 0s to 5s:   Smooth dive to 40 cm depth (z = -0.40 m in ENU)
            - 5s to 19s:  360° Roll rotation
            - 22s to 58s: 360° Pitch rotation (slowest: least spare torque)
            - 61s to 75s: 360° Yaw rotation
            - Pauses in between and at the end to stabilize
        FR: Démonstration de 80s dans le bassin d'essais de l'ENIB (4 DDL : Immersion + RPY) :
            - 0s à 5s :   Immersion douce jusqu'à 40 cm (z = -0.40 m en ENU)
            - 5s à 19s :  Rotation de 360° en roulis
            - 22s à 58s : Rotation de 360° en tangage (la plus lente : peu de couple disponible)
            - 61s à 75s : Rotation de 360° en lacet
            - Pauses entre les rotations et à la fin pour stabiliser
        """
        z_target = -0.40
        roll, pitch, yaw = 0.0, 0.0, 0.0

        # EN: Cosine ramp from 0 to 1 | FR: Rampe cosinusoïdale de 0 à 1
        def ramp(start, duration):
            s = min(max((t - start) / duration, 0.0), 1.0)
            return 0.5 * (1.0 - math.cos(math.pi * s))

        z = z_target * ramp(0.0, 5.0)

        if 5.0 < t <= 19.0:
            roll = 2.0 * math.pi * ramp(5.0, 14.0)
        elif 22.0 < t <= 58.0:
            pitch = 2.0 * math.pi * ramp(22.0, 36.0)
        elif 61.0 < t <= 75.0:
            yaw = 2.0 * math.pi * ramp(61.0, 14.0)

        return 0.0, 0.0, float(z), float(roll), float(pitch), float(yaw)

    def kin_square(self, t):
        # EN: Piecewise straight segments forming a square wave in X-Y
        # FR: Segments droits successifs formant une onde carrée en X-Y
        segment_length = 5.0
        surge_speed = 0.3
        z = 0.0
        t *= 1.5
        segment_time = segment_length / surge_speed
        segment_index = int(t // segment_time)
        t_in_segment = t % segment_time

        directions = [(1, 0), (0, 1), (1, 0), (0, -1)]
        yaws = [0, math.pi / 2, 0, -math.pi / 2]

        dir_idx = segment_index % 4
        dx, dy = directions[dir_idx]
        yaw = yaws[dir_idx]

        x, y = 0.0, -2.5
        for i in range(segment_index):
            dxi, dyi = directions[i % 4]
            x += dxi * segment_length
            y += dyi * segment_length

        x += dx * surge_speed * t_in_segment
        y += dy * surge_speed * t_in_segment
        return x, y, z, 0.0, 0.0, yaw

    def location_inspection(self, t):
        """
        EN: Seabed scan, dive toward a location (a point in space), then one orbit facing it:
            (times at the default 0.35 m/s; no pause between the phases)
            - 0s to 8s:    Dive straight down 1 m (nose toward +X)
            - 8s to 13.9s: Move 1 m forward
            - 13.9s to 54.4s: Scan (turning right into it): 5 m straight, left semicircle of 1 m radius, 5 m straight
            - 54.4s to 66.5s: Sloping dive: 3 m forward and 3 m down (45 degrees), nose tilted down along the slope,
                           turning toward the location during its first seconds
            - 66.5s to 126.5s: One orbit of 3 m radius, nose always toward the location
            - 126.5s to 141.6s: straight line at constant speed to the point 3 m above the centre of the circle,
                           nose tipping down gradually to 90 degrees, reached on arrival; then hold there
        FR: Balayage du fond, plongée vers un emplacement (un point), puis un tour face à lui, puis saut de la cible 3 m au-dessus du centre, nez vers le bas :
            (durées à 0,35 m/s par défaut ; aucune pause entre les phases)
            - 0s à 8s :    Plongée verticale de 1 m (nez vers +X)
            - 8s à 13,9s : Avance de 1 m
            - 13,9s à 54,4s : Balayage (virage à droite au début) : 5 m droit, demi-cercle à gauche de 1 m de rayon, 5 m droit
            - 54,4s à 66,5s : Plongée en pente : 3 m en avant et 3 m en bas (45 degrés), nez incliné selon la pente,
                           virage vers l'emplacement pendant les premières secondes
            - 66,5s à 126,5s : Un tour de 3 m de rayon, nez toujours vers l'emplacement
            - 126,5s à 141,6s : ligne droite à vitesse constante jusqu'au point 3 m au-dessus du centre du cercle,
                           nez basculant progressivement jusqu'à 90 degrés à l'arrivée ; puis maintien
        """
        # EN: Distances (m) | FR: Distances (m)
        scan_z = -1.0                 # EN: scan depth (ENU) | FR: profondeur de balayage
        leg = 5.0                     # EN: each straight leg of the scan | FR: chaque segment droit du balayage
        turn_radius = 1.0             # EN: radius of the left semicircle | FR: rayon du demi-cercle à gauche
        dive_depth = 3.0              # EN: extra depth gained in the sloping dive | FR: profondeur gagnée dans la plongée
        dive_horizontal = 3.0         # EN: forward distance covered by the dive (the hypotenuse follows) | FR: distance horizontale de la plongée (l'hypoténuse en découle)
        forward = 1.0                 # EN: straight move forward after the first dive | FR: avance en ligne droite après la première plongée
        orbit_radius = 3.0
        orbits = 1
        final_lift = 3.0              # EN: after the lap, the target jumps this far above the orbit centre | FR: après le tour, la cible monte en ligne droite à cette hauteur au-dessus du centre
        # EN: Timing (s) | FR: Durées (s)
        scan_speed = 0.35             # EN: cruise speed on the scan and the dive (m/s) | FR: vitesse de croisière (m/s)
        orbit_time = 60.0             # EN: seconds per orbit | FR: secondes par tour
        turn_time = 6.0               # EN: each turn in place | FR: chaque virage sur place

        # EN: Scan segments: (length in m, curvature in 1/m; 0 = straight, + = left turn), starting nose toward -Y
        # FR: Segments du balayage : (longueur en m, courbure en 1/m ; 0 = droit, + = à gauche), départ nez vers -Y
        segments = [
            (leg, 0.0),
            (math.pi * turn_radius, 1.0 / turn_radius),
            (leg, 0.0),
        ]
        scan_yaw0 = -math.pi / 2.0

        def ramp(start, duration):
            s = min(max((t - start) / duration, 0.0), 1.0)
            return 0.5 * (1.0 - math.cos(math.pi * s))

        def along_scan(distance):
            x, y, yaw = forward, 0.0, scan_yaw0
            for length, curvature in segments:
                d = min(distance, length)
                if curvature == 0.0:
                    x += d * math.cos(yaw)
                    y += d * math.sin(yaw)
                else:
                    new_yaw = yaw + curvature * d
                    x += (math.sin(new_yaw) - math.sin(yaw)) / curvature
                    y -= (math.cos(new_yaw) - math.cos(yaw)) / curvature
                    yaw = new_yaw
                distance -= d
                if distance <= 0.0:
                    break
            return x, y, yaw

        # EN: Key times and points | FR: Instants et points clés
        total = sum(length for length, _ in segments)
        accel = 3.0
        scan_duration = total / scan_speed + accel
        t_turn1 = 8.0
        fwd_duration = forward / scan_speed + accel
        t_fwd = t_turn1 + fwd_duration                         # EN: forward move after the first dive | FR: avance après la première plongée
        t_scan = t_fwd                                         # EN: the scan (and the turn right) starts as the forward move ends | FR: le balayage (et le virage à droite) commence à la fin de l'avance
        t_turn2 = t_scan + scan_duration
        t_dive = t_turn2                                       # EN: the slope dive starts as the scan ends | FR: la plongée en pente commence à la fin du balayage
        dive_duration = math.hypot(dive_horizontal, dive_depth) / scan_speed
        t_orbit = t_dive + dive_duration

        end_x, end_y, end_yaw = along_scan(total)
        bearing = end_yaw - math.pi / 2.0                      # EN: turn right | FR: virage à droite
        target_x = end_x + (dive_horizontal + orbit_radius) * math.cos(bearing)
        target_y = end_y + (dive_horizontal + orbit_radius) * math.sin(bearing)
        target_z = scan_z - dive_depth
        entry_x = target_x - orbit_radius * math.cos(bearing)
        entry_y = target_y - orbit_radius * math.sin(bearing)

        def soft_distance(tau, length, duration):
            # EN: Constant speed with a 3 s soft start and stop | FR: Vitesse constante, départ et arrêt doux
            v = length / (duration - accel)
            if tau < accel:
                return 0.5 * v * tau ** 2 / accel
            if tau > duration - accel:
                return length - 0.5 * v * (duration - tau) ** 2 / accel
            return v * (tau - 0.5 * accel)

        if t <= t_turn1:
            # EN: Dive straight down by 1 m, nose along +X | FR: Plongée verticale de 1 m, nez vers +X
            return 0.0, 0.0, scan_z * ramp(0.0, t_turn1), 0.0, 0.0, 0.0

        if t <= t_fwd:
            # EN: Move 1 m straight forward at the dive depth | FR: Avance de 1 m en ligne droite à cette profondeur
            return soft_distance(t - t_turn1, forward, fwd_duration), 0.0, scan_z, 0.0, 0.0, 0.0

        if t <= t_turn2:
            x, y, yaw = along_scan(soft_distance(t - t_scan, total, scan_duration))
            # EN: the turn right happens as the scan starts: the nose goes from +X to the scan heading
            # FR: le virage à droite se fait au début du balayage : le nez passe de +X au cap du balayage
            yaw -= scan_yaw0 * (1.0 - ramp(t_scan, turn_time))
            return x, y, scan_z, 0.0, 0.0, yaw

        if t <= t_orbit:
            # EN: Straight sloping line; the nose follows the slope (positive pitch = nose down),
            #     tilting in over the first 4 s and back to level over the last 4 s
            # FR: Ligne droite en pente ; le nez suit la pente (tangage positif = nez vers le bas),
            #     inclinaison progressive sur 4 s, puis retour à plat sur les 4 dernières secondes
            s = ramp(t_dive, dive_duration)
            x = end_x + (entry_x - end_x) * s
            y = end_y + (entry_y - end_y) * s
            z = scan_z + (target_z - scan_z) * s
            slope = math.atan2(dive_depth, dive_horizontal)
            pitch = slope * ramp(t_dive, 4.0) * (1.0 - ramp(t_orbit - 4.0, 4.0))
            # EN: the turn toward the location happens during the first seconds of the dive
            # FR: le virage vers l'emplacement se fait pendant les premières secondes de la plongée
            yaw_dive = end_yaw + (bearing - end_yaw) * ramp(t_dive, turn_time)
            return x, y, z, 0.0, pitch, yaw_dive

        t_up = t_orbit + orbit_time * orbits
        if t > t_up:
            # EN: End of the lap: a straight line at constant speed (soft start and stop) from the end of the orbit
            #     to the point straight above the centre of the circle. The nose tips down gradually, reaching
            #     90 degrees exactly as the robot arrives; the robot then holds there until the run is stopped.
            # FR: Fin du tour : ligne droite à vitesse constante (départ et arrêt doux) depuis la fin de l'orbite
            #     jusqu'au point à la verticale du centre du cercle. Le nez bascule progressivement et atteint
            #     90 degrés vers le bas à l'arrivée ; le robot y reste jusqu'à l'arrêt de l'essai.
            up_x, up_y, up_z = target_x, target_y, target_z + final_lift
            up_length = math.dist((entry_x, entry_y, target_z), (up_x, up_y, up_z))
            up_duration = up_length / scan_speed + accel
            s_up = soft_distance(min(t - t_up, up_duration), up_length, up_duration) / up_length
            return (entry_x + (up_x - entry_x) * s_up, entry_y + (up_y - entry_y) * s_up,
                    target_z + (up_z - target_z) * s_up, 0.0, (math.pi / 2.0) * ramp(t_up, up_duration), bearing)

        # EN: Counterclockwise orbits; the yaw turns with them, so the nose stays on the location
        # FR: Orbites anti-horaires ; le lacet suit, le nez reste pointé sur l'emplacement
        yaw = bearing + 2.0 * math.pi * orbits * ramp(t_orbit, orbit_time * orbits)
        x = target_x - orbit_radius * math.cos(yaw)
        y = target_y - orbit_radius * math.sin(yaw)
        return x, y, target_z, 0.0, 0.0, yaw

    def single_pose(self, t: float, path_shape='tank_demo') -> PoseStamped:
        trajectory_list = {
            'station_keeping': self.station_keeping,
            'circle': self.circle,
            'straight_line': self.straight_line,
            'sin': self.sine_wave,
            'spiral': self.spiral,
            'tank_demo': self.tank_demo,
            'kin_square': self.kin_square,
            'location_inspection': self.location_inspection,
        }

        # EN: Read parameter dynamically so runtime changes via 'ros2 param set' take effect immediately
        # FR: Lecture dynamique du paramètre pour appliquer immédiatement les changements via 'ros2 param set'
        current_shape = self.get_parameter('trajectory').get_parameter_value().string_value
        fn = trajectory_list.get(current_shape, self.tank_demo)
        # EN: speed in m/s -> time scale relative to the trajectory's own cruise speed (none for trajectories
        #     that do not translate: station_keeping, tank_demo)
        # FR: vitesse en m/s -> échelle de temps par rapport à la vitesse de croisière de la trajectoire
        #     (aucune pour les trajectoires sans translation : station_keeping, tank_demo)
        wanted = float(self.get_parameter('speed').value)
        cruise = CRUISE_SPEED.get(current_shape)
        scale = wanted / cruise if wanted > 0.0 and cruise else 1.0
        x, y, z, roll, pitch, yaw = fn(t * scale)

        # EN: Intrinsic ZYX Euler-to-Quaternion conversion to prevent attitude ambiguity
        # FR: Conversion intrinsèque Euler ZYX vers Quaternion pour éviter toute ambiguïté d'attitude
        quat = R.from_euler('ZYX', [yaw, pitch, roll]).as_quat()

        pose = PoseStamped()
        pose.header.frame_id = "world"
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        pose.pose.orientation.x = float(quat[0])
        pose.pose.orientation.y = float(quat[1])
        pose.pose.orientation.z = float(quat[2])
        pose.pose.orientation.w = float(quat[3])
        return pose

    def generate_path(self, request, response):
        # EN: Build the Path message for all requested timestamps
        # FR: Construction du message Path pour tous les instants demandés
        path_msg = Path()
        path_msg.header.frame_id = 'world'

        for t in request.path_request.data:
            temp_pose = self.single_pose(t, self.trajectory)
            temp_pose.header.stamp = self.get_clock().now().to_msg()
            path_msg.poses.append(temp_pose)

        response.path = path_msg
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PathGeneration()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
