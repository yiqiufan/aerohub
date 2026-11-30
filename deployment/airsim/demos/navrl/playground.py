"""Reuse the shared Playground course geometry; never give reference routes to NavRL."""
import math
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[4]


def configure(settings, profile, section_number, *, speed=.5, forest_from_stage2_end=False):
    layout_path = ROOT / 'config/simulator/blocks_obstacle_course.yaml'
    layout = yaml.safe_load(layout_path.read_text())
    section = layout['sections'][section_number - 1]
    takeoff = section['start_m'] - layout['takeoff_offset_m']
    if not math.isfinite(speed) or not 0<speed<=2.:raise ValueError('speed must be in (0,2] m/s')
    if forest_from_stage2_end:
        if section_number!=3:raise ValueError('stage2-end start requires forest section 3')
        takeoff=layout['sections'][1]['finish_m']
    first_takeoff = layout['sections'][0]['start_m'] - layout['takeoff_offset_m']
    settings['Vehicles']['PX4'].update(X=takeoff-first_takeoff, Y=0, Z=0, Yaw=0)
    profile.update(binary_resource='airsim_playground', project='/Game/AerohubObstacleCourse')
    profile['args'].append('-AerohubPlaygroundViews')
    distance = section['finish_m'] - takeoff
    # New course cases, declared before running: allow turns at half the .5m/s cap.
    return dict(section=section_number, id=section['id'], distance_m=distance,
                goal_offset_enu_m=[0., distance, 0.], timeout_s=math.ceil(45+distance/(speed*.5)),
                speed_limit_m_s=speed, start_station_m=takeoff, finish_station_m=section['finish_m'], forest_from_stage2_end=forest_from_stage2_end, position_tolerance_m=.6,
                bounds_relative_min_m=[-layout['clear_width_m']/2, -2., -1.8],
                bounds_relative_max_m=[layout['clear_width_m']/2, distance+4., 4.],
                layout_path=str(layout_path.relative_to(ROOT)))
