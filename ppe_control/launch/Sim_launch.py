import subprocess
from simple_launch import SimpleLauncher

sl = SimpleLauncher(use_sim_time=True)

# Simulation parameters
sl.declare_arg('thrusters', default_value='blueROV2Heavy')
sl_spawn = sl.declare_arg('spawn_pose', default_value='0.0 0.0 0.0 0.0 0.0 0.0')
sl_current = sl.declare_arg('current', default_value='0.0 0.0 0.0')
# RViz camera: 'follow' (outside, follows the robot) or 'front' (inside the nose, looking forward)
sl_view = sl.declare_arg('rviz_view', default_value='follow')

# Control & trajectory parameters
sl_trajectory = sl.declare_arg('trajectory', default_value='tank_demo')
sl_comment = sl.declare_arg('comment', default_value='')
sl_dt = sl.declare_arg('dt', default_value=0.05)
# Demand on the thrusters: faster path and/or lower per-thruster limit => more saturation
sl_speed = sl.declare_arg('speed', default_value=0.0)  # m/s along the trajectory, 0 = the trajectory's own speed
sl_limit = sl.declare_arg('thrust_limit', default_value=35.0)
# True: the path slows down when the robot cannot keep up (turns, dives, saturation); False: strict timing
sl_adaptive = sl.declare_arg('adaptive_speed', default_value=True)
# PDF report: also written at this simulation time (s); 0 = only when the simulation is stopped
sl_report_time = sl.declare_arg('report_time', default_value=0.0)
# Time span of the path drawn in RViz (s); must cover the whole trajectory
sl_path_time = sl.declare_arg('path_display_time', default_value=260.0)
sl_report = sl.declare_arg('report', default_value=True)
sl_report_lang = sl.declare_arg('report_language', default_value='fr')

# Controller mode arguments (3/4/6 DOF, open/closed loop, holonomic, trigger start)
sl_dof = sl.declare_arg('dof_mode', default_value=6)
sl_open_loop = sl.declare_arg('open_loop', default_value=False)
sl_holonomic = sl.declare_arg('holonomic', default_value=True)
sl_auto_start = sl.declare_arg('auto_start', default_value=True)

architecture_param = {
    'blueROV2': {'xacro': 'thrusters_blueROV2', 'thrusters': 6},
    'blueROV2Heavy': {'xacro': 'thrusters_blueROV2Heavy', 'thrusters': 8},
}


def launch_setup():
    # EN: A Gazebo or controller left over from a previous launch would keep the robot where that run ended
    #     (the new robot is not spawned into a fresh world) and fight the new nodes. Stop them first.
    # FR: Un Gazebo ou un contrôleur resté d'un lancement précédent garderait le robot là où l'essai précédent s'est
    #     arrêté (le nouveau robot n'apparaît pas dans un monde neuf) et entrerait en conflit avec les nouveaux nœuds.
    for pattern in ('gz sim', 'install/ppe_control/lib/ppe_control', 'parameter_bridge', 'robot_state_publisher'):
        subprocess.run(['pkill', '-f', pattern], check=False)
    subprocess.run(['sleep', '1.5'], check=False)

    archi = architecture_param.get(sl.arg('thrusters'), {})
    thr_file = archi.get('xacro')
    thr_nb = archi.get('thrusters')

    sl.include(
        'ppe_description',
        'world_launch.py',
        launch_arguments={'sliders': False, 'thr': thr_file, 'nb_thr': thr_nb, 'rviz_view': sl_view},
    )

    sl.node('ppe_control', 'path_generation.py', parameters={'trajectory': sl_trajectory, 'speed': sl_speed})

    sl.node('ppe_control', 'path_publisher.py', parameters={'total_time': sl_path_time})

    sl.node(
        'ppe_control',
        'simulation_interface.py',
        parameters={
            'nb_thrusters': thr_nb,
            'dt': sl_dt,
            'spawn_pose': sl_spawn,
            'current': sl_current,
        },
    )

    sl.node(
        'ppe_control',
        'control_manager.py',
        parameters={
            'comment': sl_comment,
            'trajectory': sl_trajectory,
            'speed': sl_speed,
            'adaptive_speed': sl_adaptive,
            'dof_mode': sl_dof,
            'holonomic': sl_holonomic,
            'report_time': sl_report_time,
            'report_language': sl_report_lang,
            'report': sl_report,
            'nb_thrusters': thr_nb,
            'simulation': True,
            'use_sim_time': True,
        },
    )

    sl.node(
        'ppe_control',
        'control.py',
        parameters={
            'nb_thrusters': thr_nb,
            'dt': sl_dt,
            'dof_mode': sl_dof,
            'thrust_limit': sl_limit,
            'open_loop': sl_open_loop,
            'holonomic': sl_holonomic,
            'auto_start': sl_auto_start,
        },
    )

    return sl.launch_description()


generate_launch_description = sl.launch_description(opaque_function=launch_setup)
