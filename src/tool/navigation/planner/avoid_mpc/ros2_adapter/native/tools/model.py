# Native model derived from Avoid-MPC, MIT; see ../LICENSE.
# Baseline model without project tilt constraints.
# Baseline: 04717780ba6f2a0d5f4daaec4d75290e29d627a8.
import casadi as ca
import numpy as np

class high_lvl_mpc:
    """
    MPC with high-level decision variables
    """

    def __init__(
        self,
        T,
        dt,
        nearest_point_conut=3,
        so_path="./nmpc.so",
        use_drag_coefficient=False,
    ):
        """
        Nonlinear MPC for quadrotor control
        """
        self.so_path = so_path

        # Time constant
        self._T = T
        self._dt = dt
        self._N = int(self._T / self._dt)
        self.nearest_point_conut = nearest_point_conut
        # Gravity
        self._gz = 9.81
        #
        # state dimension (px, py, pz, yaw          # quadrotor position
        #                  vx, vy, vz,
        #                  ax, ay, az)           # quadrotor linear velocity
        self._s_dim = 10
        # action dimensions (ax_cmd, ay_cmd, az_cmd, yaw_cmd)
        self._u_dim = 4
        self._obstacle_dim = 3
        self._weights_dim = self._s_dim * 2 + self._u_dim + 1
        self._initDynamics(use_drag_coefficient)

    def _initDynamics(self, use_drag_coefficient=False):
        # # # # # # # # # # # # # # # # # # #
        # ---------- Input states -----------
        # # # # # # # # # # # # # # # # # # #

        px, py, pz = ca.SX.sym("px"), ca.SX.sym("py"), ca.SX.sym("pz")
        yaw = ca.SX.sym("yaw")
        #
        vx, vy, vz = ca.SX.sym("vx"), ca.SX.sym("vy"), ca.SX.sym("vz")
        ax, ay, az = ca.SX.sym("ax"), ca.SX.sym("ay"), ca.SX.sym("az")
        # -- conctenated vector
        self._x = ca.vertcat(px, py, pz, yaw, vx, vy, vz, ax, ay, az)

        # # # # # # # # # # # # # # # # # # #
        # --------- Control Command ------------
        # # # # # # # # # # # # # # # # # # #

        ax_cmd, ay_cmd, az_cmd = (
            ca.SX.sym("ax_cmd"),
            ca.SX.sym("ay_cmd"),
            ca.SX.sym("az_cmd"),
        )
        yaw_dot = ca.SX.sym("yaw_dot")
        # -- conctenated vector
        self._u = ca.vertcat(ax_cmd, ay_cmd, az_cmd, yaw_dot)
        P = ca.SX.sym(
            "P",
            self._s_dim
            + self._s_dim * self._N
            + self.nearest_point_conut * self._obstacle_dim * self._N
            + self._s_dim
            + self._u_dim * 2
            + self._weights_dim
            + 1,
        )
        # init pose + reference waypoint* N + nearest obstacle point* N+ target state + weight+drone_radius

        # # # # # # # # # # # # # # # # # # #
        # --------- System Dynamics ---------
        # # # # # # # # # # # # # # # # # # #
        gain_start_index = -self._u_dim * 2 - self._weights_dim - 1
        tau_start_index = gain_start_index + self._u_dim
        gain = P[gain_start_index: gain_start_index + self._u_dim]
        tau = P[tau_start_index: tau_start_index + self._u_dim]
        if use_drag_coefficient:  # Greatly increases solution time
            rotmat = self.acc2rotmat(ca.vertcat(ax, ay, az + self._gz), yaw)
            air_drag = (
                rotmat
                * ca.diag([0.033, 0.033, 0.033])
                * rotmat.T
                * ca.vertcat(vx, vy, vz)
            )

        else:
            air_drag = ca.vertcat(0, 0, 0)
        x_dot = ca.vertcat(
            vx,
            vy,
            vz,
            yaw_dot,
            ax - air_drag[0],
            ay - air_drag[1],
            az - air_drag[2],
            # (gain[0] * ax_cmd - ax) * tau[0],
            # (gain[1] * ay_cmd - ay) * tau[1],
            # (gain[2] * az_cmd - self._gz - az) * tau[2],
            # The gain parameter significantly affects the operational efficiency.
            # We recommend incorporating it directly into the code during the build process for deployment
            (ax_cmd - ax) * tau[0],
            (ay_cmd - ay) * tau[1],
            (az_cmd - self._gz - az) * tau[2],
        )
        self.f = ca.Function(
            "f",
            [self._x, self._u, tau, gain],
            [x_dot],
            ["x", "u", "tau", "gain"],
            ["ode"],
        )
        # # Fold
        F = self.sys_dynamics(self._dt)
        X = ca.SX.sym("X", self._s_dim, self._N + 1)
        U = ca.SX.sym("U", self._u_dim, self._N)
        self.init_pose = P[0: self._s_dim]

        self.ref_traj = P[self._s_dim: self._s_dim + self._s_dim * self._N]
        obstacle_start_index = self._s_dim + self._s_dim * self._N
        obstacle_size = self.nearest_point_conut * self._obstacle_dim * self._N
        self.obstacles = P[obstacle_start_index: obstacle_start_index + obstacle_size]
        tartget_start_index = obstacle_start_index + obstacle_size
        self.target = P[tartget_start_index: tartget_start_index + self._s_dim]
        weights = P[-self._weights_dim - 1: -1]
        self._Q_goal = ca.diag(weights[0: self._s_dim])
        self._Q_pen = ca.diag(weights[self._s_dim: self._s_dim + self._s_dim])
        self._Q_u = ca.diag(
            weights[self._s_dim * 2: self._s_dim * 2 + self._u_dim])
        self._Q_colide = ca.diag(weights[-4:-1])
        self.avoidance_lambda = weights[-1]
        self.drone_ridius = P[-1]
        # # # # # # # # # # # # # # # # # # # #
        # # ---- Non-linear Optimization -----
        # # # # # # # # # # # # # # # # # # # #
        self.nlp_w = []  # nlp variables
        self.mpc_obj = 0  # objective
        self.nlp_g = []  # constraint functions
        fMap = F.map(self._N, "serial")  # parallel
        X_next = fMap(X[:, : self._N], U, tau, gain)
        self.nlp_w += [X[:, 0]]
        # # starting point.
        self.nlp_g += [X[:, 0] - P[0: self._s_dim]]
        step_weight = 1.0
        for k in range(self._N):
            #
            self.nlp_w += [U[:, k]]
            vi = X[4:7, k + 1]
            # cost for tracking the goal position
            cost_goal_k, cost_gap_k, cost_collide_k = 0, 0, 0
            if k >= self._N - 1:  # The goal postion.
                delta_s_k = X[:, k + 1] - self.target
                cost_goal_k = delta_s_k.T @ self._Q_goal @ delta_s_k
            else:
                ref_index = self._s_dim * k
                x_target = self.ref_traj[ref_index: ref_index + self._s_dim]
                cos_yaw = ca.cos(x_target[3])
                sin_yaw = ca.sin(-x_target[3])
                rot = ca.SX.eye(self._s_dim)
                rot[0, 0] = cos_yaw
                rot[0, 1] = -sin_yaw
                rot[1, 0] = sin_yaw
                rot[1, 1] = cos_yaw

                rot[4, 4] = cos_yaw
                rot[4, 5] = -sin_yaw
                rot[5, 4] = sin_yaw
                rot[5, 5] = cos_yaw
                obstacle_index = self.nearest_point_conut * self._obstacle_dim * k
                for d_index in range(
                    0, self.nearest_point_conut * self._obstacle_dim, self._obstacle_dim
                ):
                    p_obstacle = self.obstacles[
                        obstacle_index
                        + d_index: obstacle_index
                        + d_index
                        + self._obstacle_dim
                    ]
                    vec2obstacle = p_obstacle - X[0:3, k + 1]
                    viToObstacle = ca.dot(
                        vi, vec2obstacle / ca.norm_2(vec2obstacle))
                    viToObstacle = ca.norm_2(viToObstacle)
                    dist = ca.norm_2(vec2obstacle) - self.drone_ridius
                    cost_collide_k += (
                        self.avoidance_lambda * self.softplus(
                            dist * -32) * viToObstacle
                    )

                delta_p_k = X[:, k + 1] - x_target
                cost_gap_k = (
                    rot @ delta_p_k).T @ self._Q_pen @ (rot @ delta_p_k)
            delta_u_k = U[:, k] - [0, 0, self._gz, 0.0]
            cost_u_k = delta_u_k.T @ self._Q_u @ delta_u_k

            self.mpc_obj = (
                self.mpc_obj + cost_goal_k + cost_u_k + cost_gap_k + cost_collide_k
            )

            # New NLP variable for state at end of interval
            self.nlp_w += [X[:, k + 1]]
            # Add equality constraint
            self.nlp_g += [X_next[:, k] - X[:, k + 1]]
            step_weight *= 1.0
        # nlp objective
        self.nlp_dict = {
            "f": self.mpc_obj,
            "x": ca.vertcat(*self.nlp_w),
            "p": P,
            "g": ca.vertcat(*self.nlp_g),
        }

        # # # # # # # # # # # # # # # # # # #
        # -- ipopt
        # # # # # # # # # # # # # # # # # # #
        self.ipopt_options = {
            "verbose": False,
            "ipopt.tol": 1e-4,
            "ipopt.acceptable_tol": 1e-8,
            "ipopt.max_iter": 10,
            "ipopt.warm_start_init_point": "yes",
            "ipopt.print_level": 0,
            "print_time": False,
        }
        self.solver = ca.nlpsol(
            "solver", "ipopt", self.nlp_dict, self.ipopt_options)

    def sigmoid(self, x):
        return 1 / (1 + ca.exp(-x))

    def relu(self, x):
        return ca.fmax(0, x)

    def softplus(self, x):
        return ca.log(1 + ca.exp(x))

    def acc2rotmat(self, acc, yaw):
        proj_xb_des = ca.veccat(ca.cos(yaw), ca.sin(yaw), 0)
        zb_des = acc / ca.norm_2(acc)
        yb_des = ca.cross(zb_des, proj_xb_des) / ca.norm_2(
            ca.cross(zb_des, proj_xb_des)
        )
        xb_des = ca.cross(yb_des, zb_des)
        rotmat = ca.SX.zeros(3, 3)
        rotmat[:, 0] = xb_des
        rotmat[:, 1] = yb_des
        rotmat[:, 2] = zb_des
        return rotmat

    def solve(
        self, ref_states, gain, tau, weights, drone_radius, nlp_w0, lbw, ubw, lbg, ubg
    ):
        # # # # # # # # # # # # # # # #
        # -------- solve NLP ---------
        # # # # # # # # # # # # # # # #
        #
        self.sol = self.solver(
            x0=nlp_w0,
            lbx=lbw,
            ubx=ubw,
            p=ref_states + gain + tau + weights + [drone_radius],
            lbg=lbg,
            ubg=ubg,
        )
        #
        sol_x0 = self.sol["x"].full()
        opt_u = sol_x0[self._s_dim: self._s_dim + self._u_dim]

        nlp_w0 = sol_x0
        #
        x0_array = np.reshape(
            sol_x0[: -self._s_dim], newshape=(-1, self._s_dim + self._u_dim)
        )

        # return optimal action, and a sequence of predicted optimal trajectory.
        return opt_u, x0_array, nlp_w0

    def sys_dynamics(self, dt):
        M = 4  # refinement
        DT = dt / M
        X0 = ca.SX.sym("X", self._s_dim)
        U = ca.SX.sym("U", self._u_dim)
        tau = ca.SX.sym("tau", self._u_dim)
        gain = ca.SX.sym("gain", self._u_dim)
        # #
        X = X0
        for _ in range(M):
            # --------- RK4------------
            k1 = DT * self.f(X, U, tau, gain)
            k2 = DT * self.f(X + 0.5 * k1, U, tau, gain)
            k3 = DT * self.f(X + 0.5 * k2, U, tau, gain)
            k4 = DT * self.f(X + k3, U, tau, gain)
            #
            X = X + (k1 + 2 * k2 + 2 * k3 + k4) / 6
        # Fold
        F = ca.Function("F", [X0, U, tau, gain], [X])
        return F
