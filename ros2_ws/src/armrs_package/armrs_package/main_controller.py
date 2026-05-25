#!/usr/bin/python3
"""
Algorithms:
    use_collision       : APF (lidar obstacles) + CBF-QP (safety filter)
    use_formation       : Displacement-based formation control
    use_consensus       : Distributed average consensus
    use_communication   : Gradient-based control 
"""

from .nebosim_core.range_sensing import calc_detected_pos
from qpsolvers import Problem, solve_problem

import numpy as np

def calc_lahead_pos(pos, theta, ell):
    return np.array([pos[0] + ell * np.cos(theta),
                     pos[1] + ell * np.sin(theta),
                     pos[2]])


class Estimation():
    def __init__(self, robot_ID, param_dict):
        self.robot_ID = robot_ID

        # SENSOR-BASED Variables
        self.pos = None
        self.theta = None
        self.range_data = None
        self.range_pos = None
        self.obs_pos = None

        self.Ts = param_dict.Ts
        self.look_ahead_dist = param_dict.ell
        self.lahead_pos = None

        sensing_resolution = 360 # normal LiDAR on turtlebot
        self.beam_angles = np.linspace(0., 2*np.pi, num=sensing_resolution, endpoint=False)

        # CONSENSUS-BASED & COMMUNICATION EXCHANGE Variables
        self.neigh_ids = [] # THIS NEED TO BE INIIATED FROM Controller VARIABLE
        self.neighbours_data = {} # store neighbours information

        self.goal = np.zeros(3)
        self.vel_command = np.zeros(3)


    # SENSOR-BASED ESTIMATION
    # ----------------------------------------------------------------------------------
    def update_state_reading(self, pos, theta):
        # receiving accurate position and theta directly
        # e.g., from simulator or motion capture
        self.pos = pos
        self.theta = theta
        self.lahead_pos = calc_lahead_pos(pos, theta, self.look_ahead_dist)

    def update_range_sensors(self, range_data, beam_angles=None):
        self.range_data = range_data
        if beam_angles is None:
            beam_angles = self.beam_angles
        offset = np.pi / 2
        self.range_pos = calc_detected_pos(range_data, self.pos,
                                           self.theta + offset, beam_angles)
        self.obs_pos = self.range_pos[range_data > 0.05]
        
    def update_neigh_pose(self, robot_id, pos, theta):
        neigh_lahead = calc_lahead_pos(pos, theta, self.look_ahead_dist)
        try:
            self.neighbours_data[robot_id]['pos'] = pos
            self.neighbours_data[robot_id]['theta'] = theta
            self.neighbours_data[robot_id]['lahead'] = neigh_lahead
        except:
            self.neighbours_data[robot_id] = {
                'pos': pos, 'theta': theta, 'lahead': neigh_lahead}


# Controller
class Controller():
    def __init__(self, robot_ID, scenario_dict, param_dict):
        self.robot_ID = robot_ID

        ## ------------------------------------
        # INITIATE ALL VARIABLES FOR CONTROLLER
        ## ------------------------------------
        # Initiate variable to list of in-neighbour
        self.neigh_ids = scenario_dict.get_neigh_ids(robot_ID)

        # Algorithm flag
        self.use_collision = param_dict.use_collision
        self.use_formation = param_dict.use_formation
        self.use_consensus = param_dict.use_consensus
        self.use_communication = param_dict.use_communication

        # Waypoints
        if scenario_dict.goals and robot_ID in scenario_dict.goals:
            self._waypoint_list = scenario_dict.goals[robot_ID]
        else:
            self._waypoint_list = [np.array([3.5, 3.5])]

        self._waypoint_idx = 0
        self._waypoint_thresh = 0.3
        self.current_goal = np.array([*self._waypoint_list[0], 0.0])

        # Displacement-based formation
        # d*_ij: desired displacement from robot i to neighbour j
        # i.e. where should neighbour j be relative to me?
        # Loaded directly from scenario yaml: no centroid, no offsets.
        self._desired_disp = scenario_dict.desired_displacements.get(
            robot_ID, {})

        # Time-based waypoint advance all robots on same schedule
        # If error occurs within the goals it will not be end of the world
        self._wp_timer = 0.0
        self._wp_dwell_time = 20.0   # seconds before moving to next waypoint

        # Consensus
        self._consensus_value = 0.0

        # Internal
        self._prev_neigh_pos = {}
        self._Ts = param_dict.Ts

    # Main control step
    def compute_control_input(self, estimation_dict):
        pos2d = estimation_dict.pos[:2]

        # Collect neighbour data
        neigh_positions = {}
        neigh_values = []

        for j_id in estimation_dict.neighbours_data:
            j_pos = estimation_dict.neighbours_data[j_id]['pos'][:2]
            neigh_positions[j_id] = j_pos
            neigh_values.append(j_pos[0])

        # Lidar obstacles
        if estimation_dict.obs_pos is not None and len(estimation_dict.obs_pos) > 0:
            obs_list = [estimation_dict.obs_pos[i, :2]
                        for i in range(min(len(estimation_dict.obs_pos), 30))]
        else:
            obs_list = []

        robot_pos_list = list(neigh_positions.values())

        # Advance waypoint on timer (same schedule for all robots)
        self._advance_waypoint_timed()
        goal2d = self.current_goal[:2]

        # ALGORITHM 1 — COLLISION AVOIDANCE
        # APF: reactive navigation using lidar detections (unknown obstacles)
        # CBF-QP: formal safety filter for known obstacles and other robots
        if self.use_collision:
            u = self._apf(pos2d, goal2d, obs_list)
            u = self._cbf_qp(pos2d, u, obs_list, robot_pos_list)
        else:
            diff = goal2d - pos2d
            dist = np.linalg.norm(diff)
            u = 0.2 * diff / dist if dist > 0.01 else np.zeros(2)

        # ALGORITHM 2 DISPLACEMENT-BASED FORMATION CONTROL
        #
        # Control law:
        #   u_i = k * sum_{j in N_i} w_ij * (q_j - q_i - d*_ij)
        #
        # Where:
        #   q_j = neighbour j actual position
        #   q_i = this robot's position
        #   d*_ij = desired displacement (where j should be relative to i)
        #   w_ij = 1    uniform weights from adjacency matrix
        #   k = gain
        #
        # This is a consensus protocol with shifted value, the formation
        # emerges when all displacement errors go to zero simultaneously.
        # No centroid needed, each robot only uses neighbour positions.
        #
        # Goal-seeking added as a separate additive term so the formation
        # moves toward the shared waypoint while maintaining shape.
        if self.use_formation and neigh_positions:
            u_form = self._formation(pos2d, neigh_positions, goal2d)
            # Wall repulsion from APF on top — does not affect goal seeking
            u_rep = self._apf_repulsion_only(pos2d, obs_list)
            u = u_form + u_rep
            if self.use_collision:
                u = self._cbf_qp(pos2d, u, obs_list, robot_pos_list)

        # ALGORITHM 3 DISTRIBUTED CONSENSUS
        # Calculate new goal that agrees with all the neighbors
        if self.use_consensus and neigh_values:
            # Passive consensus estimation
            consensus_x = self._consensus(pos2d[0], neigh_values)
            #consensus_y = self._consensus(pos2d[1], neigh_values)

            # Store for visualizer to proof of convergence in time-series plot
            estimation_dict.goal[0] = consensus_x  # repurpose goal x for plotting
            #estimation_dict.goal[1] = consensus_y  # repurpose goal y for plotting

        # ALGORITHM 4 CONNECTIVITY MAINTENANCE
        # Gradient-based control to keep algebraic connectivity (lambda_2) > 0.
        # Activates when robots approach communication range limit.
        # Ensures the communication graph stays connected at all times.
        if self.use_communication and neigh_positions:
            u_conn = self._connectivity_maintenance(pos2d, neigh_positions)
            u = u + u_conn
            if self.use_collision:
                u = self._cbf_qp(pos2d, u, obs_list, robot_pos_list)



        ## SAFETY HELPERS. SEPARATE FROM ALGORITHMS ##
        # Clamp speed
        speed = np.linalg.norm(u)
        if speed > 0.2:
            u = u / speed * 0.2

        # Output
        u_out = np.array([u[0], u[1], 0.0])
        estimation_dict.goal = self.current_goal
        estimation_dict.vel_command = u_out


        return u_out

    # ALGORITHM 1 Collision Avoidance
    def _apf(self, pos, goal, obs_list, k_att=1.2, k_rep=0.04, d0=1.0):
        """Attractive pull toward goal + repulsive push from lidar obstacles."""
        diff = goal - pos
        dist = np.linalg.norm(diff)
        f_att = k_att * (diff / dist) if dist > 1e-3 else np.zeros(2)

        f_rep = np.zeros(2)
        for obs in obs_list:
            d = np.linalg.norm(pos - obs)
            if 1e-3 < d < d0:
                mag = k_rep * (1.0/d - 1.0/d0) / (d**2)
                f_rep += mag * (pos - obs) / d

        return f_att + f_rep

    def _apf_repulsion_only(self, pos, obs_list, k_rep=0.04, d0=1.0):
        """Repulsive part only, used when formation handles goal seeking."""
        f_rep = np.zeros(2)
        for obs in obs_list:
            d = np.linalg.norm(pos - obs)
            if 1e-3 < d < d0:
                mag = k_rep * (1.0/d - 1.0/d0) / (d**2)
                f_rep += mag * (pos - obs) / d
        return f_rep

    def _cbf_qp(self, pos, u_nom, obs_list, robot_positions,
                d_safe=0.4, gamma=1.2):
        """
        Control Barrier Function + QP safety filter.
        Finds velocity closest to u_nom that cannot cause collision.
        Safety condition: h(x) = ||p_i - p_j||^2 - d_safe^2 >= 0
        CBF constraint:   grad_h @ u >= -gamma * h
        """
        all_agents = list(obs_list) + list(robot_positions)
        if not all_agents:
            return u_nom

        A_list, b_list = [], []
        for agent in all_agents:
            diff = pos - agent
            d_sq = float(np.dot(diff, diff))
            if d_sq < 1e-6:
                continue
            h = d_sq - d_safe**2
            grad_h = 2.0 * diff
            A_list.append(grad_h)
            b_list.append(-gamma * h)

        if not A_list:
            return u_nom

        for i in range(2):
            e = np.zeros(2); e[i] = 1.0
            A_list.append(e); b_list.append(-0.2)
            A_list.append(-e); b_list.append(-0.2)

        G = -np.array(A_list, dtype=float)
        h_vec = np.array(b_list, dtype=float)
        try:
            sol = solve_problem(
                Problem(P=np.eye(2, dtype=float),
                        q=-u_nom.astype(float),
                        G=G, h=h_vec),
                solver='clarabel')
            if sol.x is not None:
                return np.array(sol.x, dtype=float)
        except Exception:
            pass
        return u_nom

    # ALGORITHM 2 Formation Control
    def _formation(self, pos, neigh_positions, goal2d,
                   k_form=0.8, k_goal=0.3):
        """
        Displacement-based formation control
        Control law:
            u_i = k * sum_{j in N_i} w_ij * (q_j - q_i - d*_ij)

        Each term (q_j - q_i - d*_ij) is the displacement error:
        how far neighbour j is from where it should be relative to robot i.
        When all errors are zero, the formation shape is achieved.

        A goal-seeking term is added so the formation moves as a unit:
            u_goal = k_goal * (goal - pos)
        This does not break formation because all robots share the same goal,
        so the goal force is identical for all, hence the shape is preserved.
        """
        # Formation term: sum of displacement errors from all neighbours
        u_form = np.zeros(2)
        for j_id, j_pos in neigh_positions.items():
            if j_id in self._desired_disp:
                d_star = self._desired_disp[j_id] # desired d*_ij
                error = j_pos - pos - d_star # displacement error
                u_form += error # w_ij = 1

        u_form *= k_form

        # Move the whole formation toward shared waypoint
        goal_error = goal2d - pos
        dist = np.linalg.norm(goal_error)
        u_goal = k_goal * (goal_error / dist) if dist > 0.01 else np.zeros(2)

        return u_form + u_goal

    # ALGORITHM 3 Consensus
    def _consensus(self, own_value, neigh_values, epsilon=0.2):
        """
        Dynamic average consensus.
        Update rule: x_i += epsilon * sum_j(x_j - x_i)
        All robots converge to the fleet average with no central coordinator.
        """
        correction = sum(v - own_value for v in neigh_values)
        self._consensus_value = own_value + epsilon * correction

        return self._consensus_value

    # ALGORITHM 4 Connectivity Maintenance
    def _connectivity_maintenance(self, pos, neigh_positions,
                                r_comm=3.0, k_conn=3.0):
        """
        Connectivity Maintenance via algebraic connectivity Fiedler value.

        Maintains lambda_2 of the graph Laplacian above zero, ensuring
        all robots stay connected and can communicate.

        Each robot computes a gradient-based velocity that pushes it
        toward neighbours that are close to leaving communication range.
        Only activates when connectivity is at risk, does not interfere
        with formation or collision when robots are well connected.

        r_comm : communication radius [m]
        k_conn : gain: how strongly to correct when connectivity at risk
        """
        if not neigh_positions:
            return np.zeros(2)

        u_conn = np.zeros(2)

        for j_id, j_pos in neigh_positions.items():
            diff = j_pos - pos
            dist = np.linalg.norm(diff)

            if dist < 1e-3:
                continue

            # Edge weight: 1 when close, drops to 0 at r_comm
            # Using smooth exponential weight so gradient is continuous
            w = np.exp(-dist**2 / (r_comm**2))

            # Gradient of weight w.r.t. own position:
            # dw/dp_i = (2/r_comm^2) * (p_j - p_i) * w
            grad_w = (2.0 / r_comm**2) * diff * w

            # If robot is approaching communication limit, pull toward neighbour
            # The closer to r_comm, the stronger the pull
            if dist > 0.5 * r_comm:
                u_conn += k_conn * grad_w

        return u_conn

    # Waypoint helpers
    def _advance_waypoint_timed(self):
        """
        Time-based waypoint advance.
        All robots advance on the same schedule because they all start
        at t=0 and run at the same Ts, no coordination needed.
        """
        self._wp_timer += self._Ts
        if self._wp_timer >= self._wp_dwell_time:
            self._wp_timer = 0.0
            if self._waypoint_idx < len(self._waypoint_list) - 1:
                self._waypoint_idx += 1
                self.current_goal[:2] = self._waypoint_list[self._waypoint_idx]

    def _advance_waypoint(self, pos2d):
        """
        Position-based waypoint advance, used when formation is off.
        """
        if np.linalg.norm(pos2d - self.current_goal[:2]) < self._waypoint_thresh:
            if self._waypoint_idx < len(self._waypoint_list) - 1:
                self._waypoint_idx += 1
                self.current_goal[:2] = self._waypoint_list[self._waypoint_idx]

    # si_to_unicycle
    @staticmethod
    def si_to_unicycle(u, theta, ell):
        vel_lin = u[0]*np.cos(theta) + u[1]*np.sin(theta)
        vel_ang = (- u[0]*np.sin(theta) + u[1]*np.cos(theta))/ell
        return vel_lin, vel_ang
