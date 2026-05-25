import yaml
import numpy as np

class ParamLoader():
    def __init__(self, param_file):
        # Load parameters from yaml file
        with open(param_file, 'r') as stream:
            self.param_dict = yaml.safe_load(stream)

        self.Ts = self.param_dict['Ts']
        self.Tmax = self.param_dict['t_max']
        self.ell = self.param_dict['look_ahead_ell']

        self.LIDAR_Ts = self.param_dict['LIDAR_Ts']

        field = self.param_dict['field']
        self.field_x = [field[0], field[1]]
        self.field_y = [field[2], field[3]]

        self.parse_obstacles()

        # Algorithm flags
        self.use_collision = self.param_dict.get('use_collision', False)
        self.use_formation = self.param_dict.get('use_formation', False)
        self.use_consensus = self.param_dict.get('use_consensus', False)
        self.use_communication = self.param_dict.get('use_communication', False)

    def parse_obstacles(self):
        self.obstacles={}
        if 'obstacles' in self.param_dict:
            for key in self.param_dict['obstacles']:
                self.obstacles[key] = np.array(self.param_dict['obstacles'][key], dtype=float)


class ScenarioLoader():

    def __init__(self, scenario_file):
        with open(scenario_file, 'r') as stream:
            self.scenario_dict = yaml.safe_load(stream)

        self.list_robot_ID = self.scenario_dict['robot_ID']
        self.robot_num = len(self.scenario_dict['robot_ID'])

        self.parse_formation()
        self.parse_goals()
        self.parse_tasks()
        self.parse_desired_displacements()

    def parse_formation(self):
        self.form_param = {}
        self.init_pos   = {}
        self.init_theta = {}
        self.grouping   = {}

        # Store param for each formation group
        for form_id in self.scenario_dict['formation']:
            param = self.scenario_dict['formation'][form_id]
            # Store formation distance (A matrix) and tolerance (epsilon value)
            self.form_param[form_id] = {
                'ids': np.array(param['member'], dtype=int),
                'adj_mat': np.array(param['adjacency_mat'], dtype=int),
            }

            # Parse initial position
            init_pose = np.array(param['init_pos'], dtype=float)
            for i in range(len(param['member'])):
                robot_id = param['member'][i]

                self.init_pos[robot_id] = np.array([init_pose[i][0], init_pose[i][1], 0.])
                self.init_theta[robot_id] = init_pose[i][2]
                self.grouping[robot_id] = form_id

    def parse_goals(self):
        """
        {robot_id: [np.array([x,y]), ...]}
        Empty dict if 'goals' key absent.
        """
        self.goals = {}
        if 'goals' not in self.scenario_dict:
            return
        for robot_id, waypoints in self.scenario_dict['goals'].items():
            self.goals[int(robot_id)] = [np.array(wp[:2], dtype=float)
                                         for wp in waypoints]

    def parse_tasks(self):
        """
        {task_id: np.array([x,y])}
        Empty dict if 'tasks' key absent.
        """
        self.tasks = {}
        if 'tasks' not in self.scenario_dict:
            return
        for t in self.scenario_dict['tasks']:
            self.tasks[int(t['id'])] = np.array(t['pos'][:2], dtype=float)

    def parse_desired_displacements(self):
        """
        Desired displacement vectors for displacement-based formation.
        Empty dict if key absent — other scenarios unaffected.
        """
        self.desired_displacements = {}
        if 'desired_displacements' not in self.scenario_dict:
            return
        for robot_i, neighbours in self.scenario_dict['desired_displacements'].items():
            i = int(robot_i)
            self.desired_displacements[i] = {}
            for robot_j, disp in neighbours.items():
                self.desired_displacements[i][int(robot_j)] = np.array(disp, dtype=float)

    def get_neigh_ids(self, robot_id):
        # grab robot's formation id and robot's index in list of ids
        form_id = self.grouping[robot_id]
        i = np.where(self.form_param[form_id]['ids'] == robot_id)[0][0]

        # Extract neighbours from Adjacency matrix
        i_neigh = []
        ids = self.form_param[form_id]['ids']
        A = self.form_param[form_id]['adj_mat']
        for j in range(len(ids)):
            if (i != j) and (A[i, j] > 0.):
                i_neigh += [ids[j]]
        return i_neigh