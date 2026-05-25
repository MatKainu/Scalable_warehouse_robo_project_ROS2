from launch import LaunchDescription, actions
from launch_ros.actions import Node
from datetime import datetime
import yaml

# PACKAGE AND NODE INFO
MRS_PKG = 'armrs_package'
MRS_NAMESPACE = 'mrs'

# YAML TO PARSE
src_path = "/home/<USER>/Documents/<PROJECT NAME>/ros2_ws/src/" # TODO change the path to be where package is
yaml_path = src_path + MRS_PKG + "/" + MRS_PKG + "/" 

param_file = yaml_path + "sim_setup.yaml"

scenario_file = yaml_path + "scenario_warehouse.yaml" # Use this to see all algorithm at the same time
# Flags for sim_setup.yaml file for scenario_warehouse
#use_collision:     true
#use_formation:     true  
#use_consensus:     true
#use_communication: true

#### All individual demos can also be used with collision algorithm for safety ####
#scenario_file = yaml_path + "scenario_collision.yaml" # Used in collision algorithm demo
# Flags for sim_setup.yaml file for scenario_collision
#use_collision:     true
#use_formation:     false
#use_consensus:     false
#use_communication: false

#scenario_file = yaml_path + "scenario_formation.yaml" # Used in formation algorithm demo
# Flags for sim_setup.yaml file for scenario_formation
#use_collision:     false
#use_formation:     true
#use_consensus:     false
#use_communication: false

#scenario_file = yaml_path + "scenario_consensus.yaml" # Used in consensus algorithm demo
# Flags for sim_setup.yaml file for scenario_consensus
#use_collision:     false
#use_formation:     false
#use_consensus:     true
#use_communication: false

#scenario_file = yaml_path + "scenario_communication.yaml" # Used in communication algorithm demo
# Flags for sim_setup.yaml file for scenario_communication
#use_collision:     false
#use_formation:     false
#use_consensus:     false
#use_communication: true


##-------INITIAL DEMO---------##
#scenario_file = yaml_path + "scenario_demo_1formation.yaml" # TODO: robot and controller parameter
# scenario_file = yaml_path + "scenario_demo_2formation.yaml" # TODO: robot and controller parameter
##----------------------------##

# EXTRACT LIST OF ROBOT
with open(scenario_file, 'r') as stream:
    scenario_dict = yaml.safe_load(stream)

all_robots_ID = scenario_dict['robot_ID']

# LAUNCH SETTINGS
IS_AUTOMATIC_ROSBAG = False # Require folder ros2_ws/rosbag2
IS_DISTRIBUTED_COMPUTATION = True 



def generate_launch_description():
    ld = LaunchDescription()

    yaml_param = { 'param_yaml': param_file, 
                   'scenario_yaml': scenario_file } 

    if IS_AUTOMATIC_ROSBAG:
        # ROS2 BAG recording
        now = datetime.now() # current date and time
        filename = 'simulation_' + now.strftime("%Y%m%d_%H%M%S")
        ld.add_action(
            actions.ExecuteProcess(cmd=['ros2', 'bag', 'record', '-a',
                '-o', filename], 
            cwd='rosbag2', output='screen', log_cmd=True)
        )

    # Simulator Node
    ld.add_action(
        Node(package=MRS_PKG, namespace=MRS_NAMESPACE,
             executable='ROS2_sim', name='sim',
             parameters=[ yaml_param ]
        )
    )

    ld.add_action(
        Node(package=MRS_PKG, namespace=MRS_NAMESPACE,
             executable='ROS2_sensors', name='sens',
             parameters=[ yaml_param ]
        )
    )
    
    # Fleet Evaluator
    ld.add_action(
        Node(package=MRS_PKG, namespace=MRS_NAMESPACE,
             executable='ROS2_fleet_evaluator', name='fleet',
             parameters=[ yaml_param ]
        )
    )

    # Visualizer
    ld.add_action(
        Node(package=MRS_PKG, namespace=MRS_NAMESPACE,
             executable='ROS2_visualizer', name='viz',
             parameters=[ yaml_param ]
        )
    )

    if not IS_DISTRIBUTED_COMPUTATION:
        # Centralized Controller
        ld.add_action(
            Node(package=MRS_PKG, namespace=MRS_NAMESPACE,
                executable='ROS2_controller', name='controller',
                parameters=[ yaml_param ]
            )
        )

    else:
        # Distributed Controller
        for i in all_robots_ID:
            i_param = {'robot_ID': i}
            i_param.update(yaml_param)

            ld.add_action(
                Node(package=MRS_PKG,namespace=MRS_NAMESPACE,
                    executable='ROS2_dist_controller',
                    name='controller_' + str(i),
                    parameters=[ i_param ]
                )
            )

    return ld