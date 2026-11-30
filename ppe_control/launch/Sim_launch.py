from simple_launch import SimpleLauncher

sl = SimpleLauncher(use_sim_time = True)

# Simulation parameters
sl.declare_arg('thrusters', default_value='blueROV2Heavy')                                  # Robot architecture
sl_spawn = sl.declare_arg('spawn_pose', default_value='0.0 0.0 0.0 0.0 0.0 0.0') # Initial robot coordinates in 3D (x, y, z, phi, theta, psi)
sl_current = sl.declare_arg('current', default_value='0.0 0.0 0.0')              # Initial current (x,y,z)

# Control parameters
sl_trajectory = sl.declare_arg('trajectory', default_value = 'station_keeping')  # Compute selected trajectory
sl_comment = sl.declare_arg('comment', default_value='')                         # Add specified comment to the recorded data filename
sl_dt = sl.declare_arg('dt', default_value = 0.05)                               # Make sure different systems use the same time period

architecture_param = {'blueROV2': {
                                'xacro': 'thrusters_blueROV2',
                                'thrusters': 6
                        },
                      'blueROV2Heavy': {
                                'xacro': 'thrusters_blueROV2Heavy',
                                'thrusters': 8
                        },
                }
                        
def launch_setup():
        archi = architecture_param.get(sl.arg('thrusters'), {})
        thr_file = archi.get('xacro')
        thr_nb = archi.get('thrusters')
                    
        sl.include('ppe_description', 
                   'world_launch.py',  
                   launch_arguments={'sliders': False,  
                                     'thr': thr_file,
                                     'nb_thr' : thr_nb})

        sl.node('ppe_control', 
                'path_generation.py', 
                parameters={'trajectory' : sl_trajectory})

        sl.node('ppe_control',
                'path_publisher.py')

        sl.node('ppe_control', 
                'simulation_interface.py',
                parameters={'nb_thrusters' : thr_nb,
                            'dt' : sl_dt,
                            'spawn_pose': sl_spawn,
                            'current' : sl_current})

        sl.node('ppe_control',
                'control_manager.py',
                parameters={'comment' : sl_comment,
                            'nb_thrusters' : thr_nb,
                            'simulation' : True,
                            'use_sim_time': True})

        sl.node('ppe_control',
                'control.py',
                parameters={'nb_thrusters' : thr_nb,
                            'dt' : sl_dt})

        return sl.launch_description()

generate_launch_description = sl.launch_description(opaque_function = launch_setup)