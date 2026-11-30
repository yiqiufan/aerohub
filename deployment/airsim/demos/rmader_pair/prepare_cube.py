"""Run only inside UE4Editor-Cmd for a fresh private Blocks project copy."""
import json
from pathlib import Path
import unreal as ue

level = ue.EditorLevelLibrary
if "FlyingExampleMap" not in level.get_editor_world().get_path_name():
    raise RuntimeError("unexpected editor world")
mesh = ue.load_asset("/Engine/BasicShapes/Cube.Cube")
actor = level.spawn_actor_from_class(ue.StaticMeshActor, ue.Vector(15000, 15000, 400))
actor.rename("RMaderCrossingCube")
component = actor.static_mesh_component
component.set_mobility(ue.ComponentMobility.MOVABLE)
component.set_static_mesh(mesh)
component.set_collision_profile_name("BlockAllDynamic")
component.set_collision_enabled(ue.CollisionEnabled.QUERY_AND_PHYSICS)
component.set_simulate_physics(False)
actor.set_actor_scale3d(ue.Vector(.6, .6, .6))
center, extent = actor.get_actor_bounds(True)
if actor.get_name() != "RMaderCrossingCube" or any(abs(v-30) > .05 for v in (extent.x,extent.y,extent.z)):
    raise RuntimeError("unexpected private cube name or collision bounds")
if not level.save_current_level():
    raise RuntimeError("could not save the private Blocks level")
directory = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_dir())).resolve().parent
(directory / "cube-geometry.json").write_text(json.dumps(dict(name=actor.get_name(),
    mesh=mesh.get_path_name(), half_extents_cm=[extent.x,extent.y,extent.z],
    collision=str(component.get_collision_profile_name()), mobility=str(component.mobility))))
