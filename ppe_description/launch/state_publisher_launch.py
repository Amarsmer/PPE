from simple_launch import SimpleLauncher


sl = SimpleLauncher(use_sim_time = False)

sl.declare_arg('namespace', default_value='ppe')
sl.declare_arg('jsp', True)
sl.declare_arg('rviz', True)
# 'follow': camera follows the robot from outside (orbit). 'nopip': same, without the onboard-camera panel. 'front': camera in the nose of the robot, looking forward.
sl.declare_arg('rviz_view', 'follow')
sl.declare_arg('thr','thrusters_plasmar2')


def launch_setup():
    
    namespace = sl.arg('namespace')
    thr_file = sl.arg('thr')

    xacro_files = {
        'thrusters_blueROV2': 'bluerov2.xacro',
        'thrusters_blueROV2Heavy': 'bluerov2Heavy.xacro',
    }

    xacro_name = xacro_files.get(thr_file, 'ppe.xacro')
    
    with sl.group(ns=namespace):

        # xacro parsing + change moving joints to fixed if no Gazebo here
        xacro_args = {'namespace': namespace, 'simulation': sl.sim_time, 'thrusters': thr_file}
        sl.robot_state_publisher('ppe_description', xacro_name, xacro_args=xacro_args)

        with sl.group(if_arg='jsp'):
            sl.joint_state_publisher(True)

    with sl.group(if_arg='rviz'):
        if sl.arg('rviz_view') == 'front':
            # Frame placed at the nose of the robot (0.25 m ahead of base_link, x forward); RViz follows it
            sl.node('tf2_ros', 'static_transform_publisher',
                    arguments=['--x', '0.25', '--frame-id', namespace + '/base_link',
                               '--child-frame-id', namespace + '/front_camera'])
            sl.rviz(sl.find('ppe_description', 'rov_front.rviz'))
        elif sl.arg('rviz_view') == 'nopip':
            # same follow camera as the default view, without the onboard-camera picture panel
            sl.rviz(sl.find('ppe_description', 'rov_nopip.rviz'))
        else:
            sl.rviz(sl.find('ppe_description', 'rov.rviz'))
        
    return sl.launch_description()


generate_launch_description = sl.launch_description(launch_setup)
