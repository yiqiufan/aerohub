"""Native policy observation encoder; no inference, ROS, TF or motion side effects.

Reference: NavRL 3725bcc2, navigation.py:get_action/get_dynamic_obstacles.
Caller owns source freshness, common world frame, and confirmed detector readiness.
"""
import numpy as np


def array(value, shape, name):
    value = np.asarray(value, dtype=np.float32)
    if value.shape != shape or not np.isfinite(value).all():
        raise ValueError(f'{name} requires finite float32 shape {shape}')
    return value


def encode(position, velocity_world, goal, direction, raypoints,
           obstacles, *, detector_ready, robot_radius=0.3, static_clearance=0., static_geometry='radial'):
    if detector_ready is not True:
        raise ValueError('missing detector input is not confirmed empty space')
    if not np.isfinite(robot_radius) or robot_radius <= 0:
        raise ValueError('robot_radius must be positive and finite')
    if static_geometry not in ('radial','sampled_spheres'):
        raise ValueError('invalid static_geometry')
    if not np.isfinite(static_clearance) or not 0 <= static_clearance < 4.:
        raise ValueError('static_clearance requires finite metres in [0,4)')
    pos = array(position, (3,), 'position')
    vel = array(velocity_world, (3,), 'velocity')
    goal = array(goal, (3,), 'goal')
    axis = array(direction, (3,), 'direction')
    if axis[2] != 0 or np.linalg.norm(axis) < 1e-6:
        raise ValueError('direction must be a fixed nonzero horizontal goal axis')
    axis = axis / np.linalg.norm(axis)
    rotation = np.stack([axis, np.array([-axis[1], axis[0], 0], dtype=np.float32),
                         np.array([0, 0, 1], dtype=np.float32)], axis=1)
    relative = goal-pos
    state = np.concatenate([(relative / max(np.linalg.norm(relative), 1e-6)) @ rotation,
                            [np.linalg.norm(relative[:2]), relative[2]], vel @ rotation])
    rays = array(raypoints, (144, 3), 'raypoints')
    distances = np.minimum(np.linalg.norm(rays-pos, axis=1), 4.0)
    # Deployment radius adaptation, explicitly configured separately from safety.
    # Contract only measured finite hits along their ray. Max-range returns carry
    # no surface evidence and stay max range, including float32 endpoint noise.
    # This radial approximation is NOT a volumetric map dilation. The safety
    # service still receives the original immutable physical ray endpoints.
    hits = distances < 4.0-1e-5
    if static_geometry=='radial':
        distances[hits] = np.maximum(0., distances[hits]-static_clearance)
    elif static_clearance>0 and np.any(hits):
        # Configuration-space approximation from measured hits only. Unlike
        # radial shortening, neighboring ray angles intersect the same sphere.
        # Sparse returns omit unseen surfaces: this is not full map dilation.
        relative=rays-pos
        lengths=np.linalg.norm(relative,axis=1)
        directions=relative/np.maximum(lengths[:,None],1e-6)
        centers=relative[hits]
        projection=directions@centers.T
        perpendicular=np.maximum(0.,np.sum(centers*centers,axis=1)[None,:]-projection**2)
        valid=(perpendicular<=static_clearance**2)&(projection>0)
        entry=projection-np.sqrt(np.maximum(0.,static_clearance**2-perpendicular))
        entry=np.where(valid,np.maximum(0.,entry),np.inf)
        distances=np.minimum(distances,np.min(entry,axis=1))
    lidar = (4.0-distances).reshape(36, 4)
    # Each obstacle row is world position3, world velocity3, dimensions3.
    obs = np.asarray(obstacles, dtype=np.float32)
    if obs.size == 0:
        obs = np.empty((0, 9), dtype=np.float32)
    if obs.ndim != 2 or obs.shape[1] != 9 or not np.isfinite(obs).all():
        raise ValueError('obstacles require finite N x 9 rows')
    if len(obs) and np.any(obs[:, 6:] <= 0):
        raise ValueError('physical obstacle dimensions must be positive')
    distances = np.linalg.norm(obs[:, :2]-pos[:2], axis=1)
    # Same service selection: horizontal range <=4, sorted nearest first, at most five.
    within = obs[distances <= 4.0]
    selected = within[np.argsort(np.linalg.norm(within[:, :2]-pos[:2], axis=1), kind='stable')][:5]
    padded = np.zeros((5, 9), dtype=np.float32)
    padded[:len(selected)] = selected
    size = padded[:, 6:].copy()
    rpos = padded[:, :3]-pos
    rpos[size[:, 2] == 0] = 0
    rpos[size[:, 2] > 1, 2] = 0  # Official tall-obstacle feature, not a geometric height change.
    local = rpos @ rotation
    distance = np.linalg.norm(rpos, axis=1, keepdims=True)
    width = np.clip(np.ceil((np.max(size[:, :2], axis=1)+2*robot_radius)/0.25)-1, 0, 3)
    width[size[:, 2] == 0] = 0
    height = size[:, 2].copy()
    height[(height <= 1) & (height != 0)] = 1
    height[height > 1] = 0
    dynamic = np.concatenate([local/np.maximum(distance, 1e-6),
                              np.linalg.norm(local[:, :2], axis=1, keepdims=True),
                              local[:, 2:3], padded[:, 3:6] @ rotation,
                              width[:, None], height[:, None]], axis=1)
    if not all(np.isfinite(value).all() for value in (state, lidar, dynamic)):
        raise ValueError('observation arithmetic overflow')
    return dict(state=state.astype(np.float32).tolist(), lidar=lidar.tolist(),
                dynamic_obstacle=dynamic.tolist(), direction=list(map(float, direction)))
