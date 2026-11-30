"""Native navigation calculation lifecycle; ROS transport belongs to the caller.

No motion publication here. A returned Command must still pass the Behavior and
execution authority. Callbacks carry the immutable Snapshot used for calculation.
"""
from dataclasses import dataclass
import math
import time

import numpy as np
from navrl_observation import encode


class Rejected(RuntimeError):
    pass


class ObservationExpired(Rejected):
    """Discard this computation; the existing execution watchdog is unchanged."""
    pass


@dataclass(frozen=True)
class Execution:
    session: str
    token: str
    revision: int
    goal: tuple
    direction: tuple
    max_speed: float
    arrival_radius: float = 0.


@dataclass(frozen=True)
class Snapshot:
    frame: str
    # Actual acquisition stamps; never service response arrival timestamps.
    state_ns: int
    lidar_ns: int
    obstacles_ns: int
    position: tuple
    velocity: tuple
    raypoints: tuple
    obstacles: tuple
    detector_ready: bool
    static_bounds: tuple = ()
    static_boxes: tuple = ()


@dataclass(frozen=True)
class Command:
    execution: Execution
    sequence: int
    computed_ns: int
    observation_ns: int
    frame: str
    velocity: tuple
    route: str


def requires_policy(encoded):
    # Exact upstream check_obstacle: front horizontal quarters, v indices 1:.
    lidar=np.asarray(encoded['lidar']);dynamic=np.asarray(encoded['dynamic_obstacle'])
    return not (np.all(lidar[:9,1:]<.2) and np.all(lidar[-9:,1:]<.2) and np.all(dynamic==0))


class NavigationCycle:
    """One in-flight computation; generation checks fence all late completions.

    Replace execution only after the old Behavior has stopped. This class does
    not grant execution rights, acknowledge arrival or perform motion handoff.
    """
    def __init__(self, ros_now_ns, *, wall_now=time.monotonic, frame='earth',
                 state_age=.2, observation_age=.3, skew=.08, deadline=.15,
                 robot_radius=.3, safety_distance=.3, policy_static_clearance=0., policy_static_geometry='radial', exact_inference_cache=False):
        self.ros_now_ns = ros_now_ns
        self.wall_now = wall_now
        self.frame = frame
        for name, value in [('state_age',state_age),('observation_age',observation_age),
                            ('skew',skew),('deadline',deadline),('robot_radius',robot_radius),('safety_distance',safety_distance)]:
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name+' must be finite and positive')
        if not math.isfinite(policy_static_clearance) or not 0 <= policy_static_clearance < 4.:
            raise ValueError('invalid policy_static_clearance')
        if policy_static_geometry not in ('radial','sampled_spheres'):raise ValueError('invalid policy_static_geometry')
        self.policy_static_geometry=policy_static_geometry
        self.policy_static_clearance=policy_static_clearance
        self.state_age=state_age;self.observation_age=observation_age
        self.skew=skew;self.deadline=deadline;self.radius=robot_radius;self.safety_distance=safety_distance
        self.exact_inference_cache=exact_inference_cache;self.inference_memo=None;self.inference_cache_hit=False
        self.execution=None;self.generation=0;self.sequence=0;self.busy=False
        self.last_ros=ros_now_ns();self.progress_wall=wall_now();self.planning_goal=None;self.arrival_guide=None

    def activate(self, execution):
        if not execution.session or not execution.token or execution.revision < 1:
            raise ValueError('missing execution identity')
        goal=np.asarray(execution.goal,dtype=float);direction=np.asarray(execution.direction,dtype=float)
        if (goal.shape!=(3,) or direction.shape!=(3,) or not np.isfinite(goal).all() or
            not np.isfinite(direction).all() or direction[2]!=0 or np.linalg.norm(direction)<1e-6 or
            not math.isfinite(execution.max_speed) or execution.max_speed<=0 or
            not math.isfinite(execution.arrival_radius) or execution.arrival_radius<0):
            raise ValueError('invalid goal, fixed axis or speed bound')
        # Copy containers so caller mutation cannot change an in-flight destination.
        self.execution=Execution(execution.session,execution.token,execution.revision,
                                 tuple(goal),tuple(direction),execution.max_speed,execution.arrival_radius)
        self.generation+=1;self.sequence=0;self.arrival_guide=None;self.inference_memo=None

    def revoke(self):
        self.generation+=1;self.execution=None;self.inference_memo=None

    def observe_clock(self):
        now=self.ros_now_ns();wall=self.wall_now()
        if now<self.last_ros:
            self.revoke();self.last_ros=now;self.progress_wall=wall
            raise Rejected('ROS clock reversed')
        if now!=self.last_ros:
            self.last_ros=now;self.progress_wall=wall
        if wall-self.progress_wall>self.state_age:
            self.revoke();raise Rejected('ROS clock frozen')
        return now,wall

    def check(self, generation, snapshot, started):
        now,wall=self.observe_clock()
        if self.execution is None or generation!=self.generation:
            raise Rejected('execution revoked or destination superseded')
        if wall-started>self.deadline:
            raise Rejected('calculation deadline exceeded')
        if snapshot.frame!=self.frame:
            raise Rejected('snapshot world frame mismatch')
        stamps=[snapshot.state_ns,snapshot.lidar_ns,snapshot.obstacles_ns]
        for source,value,age in zip(['state','lidar','obstacles'],stamps,[self.state_age,self.observation_age,self.observation_age]):
            if not isinstance(value,int) or value<=0 or value>now:
                raise Rejected('source observation future or missing')
            if now-value>age*1e9:
                raise ObservationExpired('source observation stale: '+source+' age_ms='+str((now-value)/1e6)+' limit_ms='+str(age*1000))
        if max(stamps)-min(stamps)>self.skew*1e9:
            raise Rejected('source observations not synchronized')
        return now

    def select_planning_goal(self, snapshot, execution):
        """Observed-surface heuristic, never a clearance certificate.

        The public goal remains authoritative. Only choose a horizontal guide
        inside its arrival ball, retaining source samples and mandatory safety.
        Max-range returns are excluded; unknown space is not certified free.
        """
        goal=np.asarray(execution.goal,dtype=float)
        if execution.arrival_radius<=0:return goal
        points=np.asarray(snapshot.raypoints,dtype=float)
        hits=points[np.linalg.norm(points-np.asarray(snapshot.position),axis=1)<4.-1e-6]
        if not len(hits):return self.arrival_guide.copy() if self.arrival_guide is not None else goal
        clearance=self.radius+self.safety_distance
        if self.arrival_guide is not None:
            if np.linalg.norm(hits-self.arrival_guide,axis=1).min()>=clearance+.05:return self.arrival_guide.copy()
            self.arrival_guide=None
        if np.linalg.norm(hits-goal,axis=1).min()>=clearance:return goal
        radius=.9*execution.arrival_radius
        offsets=np.array([(x,y,0.) for x in np.linspace(-radius,radius,17)
                          for y in np.linspace(-radius,radius,17) if x*x+y*y<=radius*radius])
        candidates=goal+offsets
        distances=np.linalg.norm(candidates[:,None,:]-hits[None,:,:],axis=2).min(axis=1)
        valid=np.flatnonzero(distances>=clearance+.05)
        if not len(valid):return goal
        # The goal is an arrival set: approach its nearest observed-admissible
        # part, rather than steering to the most distant side for excess margin.
        best=min(valid,key=lambda i:(float(np.linalg.norm(candidates[i]-snapshot.position)),-float(distances[i])))
        self.arrival_guide=candidates[best].copy()
        return self.arrival_guide.copy()

    async def compute(self, snapshot, infer, safety):
        """infer(encoded)->velocity3; safety(snapshot,preferred,max_speed)->velocity3.

        ROS wrappers must validate response success/identity/source headers before
        returning values. Exceptions propagate; no fallback to unsafe policy output.
        Safety is mandatory even in the official no-obstacle direct-goal branch.
        """
        if self.busy:
            raise Rejected('calculation already in flight')
        self.busy=True;self.inference_cache_hit=False
        try:
            # Freeze caller containers before the first suspension.
            snapshot=Snapshot(snapshot.frame,snapshot.state_ns,snapshot.lidar_ns,snapshot.obstacles_ns,
                tuple(snapshot.position),tuple(snapshot.velocity),
                tuple(tuple(row) for row in snapshot.raypoints),
                tuple(tuple(row) for row in snapshot.obstacles),snapshot.detector_ready,
                tuple(snapshot.static_bounds),tuple(tuple(row) for row in snapshot.static_boxes))
            generation=self.generation;execution=self.execution;started=self.wall_now()
            self.check(generation,snapshot,started)
            self.planning_goal=self.select_planning_goal(snapshot,execution)
            encoded=encode(snapshot.position,snapshot.velocity,self.planning_goal,execution.direction,
                           snapshot.raypoints,snapshot.obstacles,
                           detector_ready=snapshot.detector_ready,robot_radius=self.radius,
                           static_clearance=self.policy_static_clearance,static_geometry=self.policy_static_geometry)
            policy=requires_policy(encoded)
            terminal=(execution.arrival_radius>0 and self.arrival_guide is not None and
                      np.linalg.norm(np.asarray(execution.goal)-snapshot.position)<=2*execution.arrival_radius)
            if terminal:
                # Native precision stage, not a model-error fallback. The guide
                # remains inside the public arrival ball; mandatory safety below
                # checks every velocity, including proportional height correction.
                preferred=np.asarray(self.planning_goal)-np.asarray(snapshot.position)
                route='arrival'
            elif policy:
                # The admitted actor uses ExplorationType.MEAN. Memoize only its
                # raw deterministic output for an identical source tuple AND all
                # serialized float32 input tensors. Safety is always recomputed.
                key=(snapshot.frame,snapshot.state_ns,snapshot.lidar_ns,snapshot.obstacles_ns,
                     *(np.asarray(encoded[name],dtype=np.float32).tobytes()
                       for name in ('state','lidar','dynamic_obstacle','direction')))
                if self.exact_inference_cache and self.inference_memo is not None and self.inference_memo[0]==key:
                    preferred=self.inference_memo[1];self.inference_cache_hit=True
                else:
                    preferred=self.vector(await infer(encoded),'inference')
                    self.check(generation,snapshot,started)
                    if self.exact_inference_cache:self.inference_memo=(key,tuple(preferred))
                route='policy'
            else:
                relative=np.asarray(self.planning_goal)-np.asarray(snapshot.position)
                distance=np.linalg.norm(relative)
                # Arrival is handled by Tool; exact goal must never divide by zero.
                if distance<1e-6:
                    raise Rejected('at destination; stop confirmation required')
                preferred=relative/distance*execution.max_speed  # negotiated task bound; safety still mandatory
                route='direct'
            self.check(generation,snapshot,started)
            preferred=self.vector(preferred,'inference')
            # Upstream navigation slows within 3m before its 1m stop region.
            # Our public tolerance is tighter, so retain approach motion below
            # 1m with a proportional cap. Apply this before mandatory safety;
            # never rescale the already certified safety output.
            limit=execution.max_speed
            goal_distance=float(np.linalg.norm(np.asarray(execution.goal)-snapshot.position))
            if execution.arrival_radius>0 and goal_distance<=3.:
                limit=min(limit,1.,goal_distance)
                magnitude=float(np.linalg.norm(preferred))
                if magnitude>limit:preferred=preferred*(limit/magnitude)
            velocity=await safety(snapshot,preferred,limit)
            computed=self.check(generation,snapshot,started)
            velocity=self.vector(velocity,'safety')
            if np.linalg.norm(velocity)>limit+1e-6:
                raise Rejected('safety result exceeds task speed bound')
            self.sequence+=1
            return Command(execution,self.sequence,computed,
                           min(snapshot.state_ns,snapshot.lidar_ns,snapshot.obstacles_ns),
                           snapshot.frame,tuple(velocity),route)
        finally:
            self.busy=False

    @staticmethod
    def vector(value,source):
        value=np.asarray(value,dtype=float)
        if value.shape!=(3,) or not np.isfinite(value).all():
            raise Rejected(source+' returned invalid velocity')
        return value
