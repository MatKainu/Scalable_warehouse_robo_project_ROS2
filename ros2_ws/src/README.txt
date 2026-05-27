1. For this 'Scalable Warehouse Multi-Robot System' open project to work you need to do first set the absolute path in:
   'ros2_ws/src/armrs_package/launch/ROS2_sim_launch.py' -file, where the package is located in the variable 'src_path'

2. In same ROS2_sim_launch.py file, determine the right scenario by uncommenting scenario file variable.
   Make sure that only one scenario is uncommented at all times. By default the 'warehouse' scenario runs.

3. Set what algorithms to run in 'ros2_ws/src/armrs_package/armrs_package/sim_setup.yaml' -file. Writing 'true' or 'false'
   for each flag changes the algorithms to be in use. By default all the algorithms are on.

4. For individual demos to be ran, set the obstacles in armrs_package/armrs_package/sim_setup.yaml.
   There are two different sets of obstacles that are used.
   Each block is commented as 1. and 2. In 1. obstacle set there are more shelves than 2. block of obstacles.
        Collision = Use block 1. and comment block 2. 
        Formation = Comment both blocks 1., 2. and obstacles:
        Consensus = Comment both blocks 1., 2. and obstacles:
        Formation = Comment both blocks 1., 2. and obstacles:
        Warehouse (all algorithms) = Comment block 1. use block 2.

5. Run the simulation in the terminal by building colcon, point to source and run ROS2_sim_launch.py with command:
         $ cd <path to ros2_ws>
         $ colcon build --symlink-install; source install/setup.bash; ros2 launch armrs_package ROS2_sim_launch.py

    Matplot lib should pop up and robots moves respectively if no errors occured during setting path. Preferably for the ros2_ws use path:
        "/home/<USER>/Documents/<PROJECT_NAME>/ros2_ws/src/"

6. To stop the simulation press ctrl+c