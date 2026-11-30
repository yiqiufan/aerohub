"""Drive and measure one known moving AirSim cube in the Blocks swap."""
import math

from rmader_msgs.msg import DynTraj
from scoring import OBSTACLE_WIDTH as WIDTH, SPAWNS_NED, obstacle_clearances


AMPLITUDE = 1.40
PERIOD = 8.0
HEIGHT = 2.0
OMEGA = 2 * math.pi / PERIOD
AXES = ("x_val", "y_val", "z_val")


def vector(value):
    xyz = [value[k] for k in AXES]
    if not all(map(math.isfinite, xyz)):
        raise ValueError(f"non-finite AirSim vector: {xyz}")
    return xyz


class CrossingObstacle:
    def __init__(self, station):
        self.station = station
        self.rpc = station.rpc
        self.publisher = station.create_publisher(DynTraj, "/trajs", 20)
        self.name = "RMaderCrossingCube"
        self.epoch = None
        self.previous = None
        self.min_gap = [None, None]
        self.bounds = [None, None]
        self.report = dict(asset="Cube", width_m=WIDTH, amplitude_m=AMPLITUDE,
                           period_s=PERIOD, height_m=HEIGHT, samples=0,
                           minimum_clearance_m=self.min_gap, north_range_m=self.bounds)
        station.report["crossing_obstacle"] = self.report

    def pose(self, north):
        n, e, d = self.origin
        return dict(position=dict(zip(AXES, (n+north, e, d-HEIGHT))),
                    orientation=dict(w_val=1., x_val=0., y_val=0., z_val=0.))

    def prepare(self):
        station = self.station
        receivers = {("/agent_1", "planner"), ("/agent_2", "planner")}
        station.wait(lambda: receivers.issubset({(e.node_namespace, e.node_name)
                     for e in station.get_subscriptions_info_by_topic("/trajs")
                     if e.topic_type == "rmader_msgs/msg/DynTraj"}) and
                     self.publisher.get_subscription_count() >= 2,
                     "missing RMADER obstacle inputs", 10)
        origins = []
        for i, (_, east, _) in enumerate(SPAWNS_NED):
            ground = vector(self.rpc.call("simGetObjectPose", f"Drone{i}")["position"])
            local = vector(self.rpc.call("simGetGroundTruthKinematics", f"Drone{i}")["position"])
            origins.append([ground[0]-local[0], ground[1]-local[1]-east,
                            ground[2]-local[2]+station.truth_ground_down[i]])
        if math.dist(*origins) > .05:
            raise RuntimeError(f"vehicles disagree on fleet origin: {origins}")
        self.origin = [sum(v)/2 for v in zip(*origins)]
        if self.rpc.call("simListSceneObjects", self.name+".*") != [self.name]:
            raise RuntimeError("private collision cube missing")
        if max(abs(v-WIDTH) for v in vector(
                self.rpc.call("simGetObjectScale", self.name))) > .001:
            raise RuntimeError("cube identity or dimensions do not match")
        if not self.rpc.call("simSetObjectPose", self.name, self.pose(-AMPLITUDE), True):
            raise RuntimeError("could not place the private cube in its initial position")
        self.report.update(origins_ned_m=origins, receivers=sorted(receivers), object_name=self.name)
        station.wait(lambda: all(station.data[i, "status"].pre_flight_checks_pass for i in range(2)),
                     "both PX4 instances must report passing preflight checks before arming", 45)
        self.report["px4_preflight_ready"] = {i: station.data[i, "status"].pre_flight_checks_pass for i in range(2)}

    def start(self, epoch):
        self.epoch = epoch
        self.report["epoch_sim_s"] = epoch
        self.function = ["0", f"-{AMPLITUDE}*cos({OMEGA:.16g}*(t-{epoch:.9f}))", str(HEIGHT)]
        self.drive(epoch)

    def drive(self, t):
        north = -AMPLITUDE * math.cos(OMEGA * (t-self.epoch))
        if not self.rpc.call("simSetObjectPose", self.name, self.pose(north), False):
            raise RuntimeError("AirSim rejected cube motion")
        n, e, d = vector(self.rpc.call("simGetObjectPose", self.name)["position"])
        measured = [e-self.origin[1], n-self.origin[0], self.origin[2]-d]
        if math.dist(measured, [0., north, HEIGHT]) > .03:
            raise RuntimeError(f"cube readback differs from command: {measured}, {north}")
        msg = DynTraj(id=4001, is_agent=False, is_committed=True, time_created=t,
                      bbox=[WIDTH]*3, function=self.function)
        msg.header.frame_id = "world"
        msg.header.stamp = self.station.get_clock().now().to_msg()
        msg.pos.x, msg.pos.y, msg.pos.z = measured
        self.publisher.publish(msg)
        return measured

    def observe(self, row):
        cube = self.drive(row["t"])
        positions = [s["p"] for s in row["states"]]
        row["obstacle_world_enu_m"] = cube
        for i, margin in enumerate(obstacle_clearances(self.previous, positions, cube)):
            self.min_gap[i] = margin if self.min_gap[i] is None else min(self.min_gap[i], margin)
        self.previous = positions, cube
        self.report["samples"] += 1
        self.bounds[:] = [min(cube[1],self.bounds[0]), max(cube[1],self.bounds[1])] if self.bounds[0] is not None else [cube[1]]*2
        if min(self.min_gap) <= 0:
            raise RuntimeError(f"vehicle and obstacle envelopes overlap: {self.min_gap}")

    def verify(self):
        if not self.report["samples"] or self.bounds[0] > -1.30 or self.bounds[1] < 1.30:
            raise RuntimeError("cube did not traverse both sides of the route")
