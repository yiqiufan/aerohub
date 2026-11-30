"""Build the RMADER native candidate and the AeroHub onboard image (linux/amd64)."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import uuid


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
PLANNER = ROOT / "src/tool/navigation/planner/rmader"
NATIVE = PLANNER / "ros2_adapter/native"
sys.path.insert(0, str(ROOT))
from deployment.swarm.topology import load_config


def build(source, config, offline):
    image = load_config(config)["nodes"]["onboard_computer"]["image"]
    recipe = source / "ros2/docker/Dockerfile"
    if not recipe.is_file():
        raise SystemExit("Missing migrated native checkout. For a local candidate pass --native-source PATH.")
    if not (source / "submodules/separator/src/separator_glpk.cpp").is_file():
        raise SystemExit("Initialize the separator submodule of the native checkout first.")
    subprocess.run([sys.executable, str(recipe.with_name("prepare.py")),
                    *(["--offline"] if offline else [])], check=True)
    options = ["docker", "build", "--platform", "linux/amd64"]
    if offline:
        options += ["--network", "none"]
    # Each concurrent build consumes the native image it produced.
    native_tag = "aerohub/rmader-native:build-" + uuid.uuid4().hex
    release = json.loads((ROOT / "deployment/releases/v0.1.1.json").read_bytes())
    runtime = release["images"]["onboard_computer"]
    base = runtime["registry_reference"].rsplit(":", 1)[0] + "@" + runtime["registry_digest"]
    try:
        subprocess.run([*options, "--build-arg", "BASE=" + base, "-t", native_tag,
                        "-f", str(recipe), str(source)], check=True)
        subprocess.run([*options, "--build-arg", "NATIVE=" + native_tag, "-t", image,
                        "-f", str(HERE / "Dockerfile"), str(ROOT)], check=True)
    finally:
        subprocess.run(["docker", "image", "rm", native_tag], capture_output=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native-source", type=Path, default=NATIVE)
    parser.add_argument("--config", type=Path, default=HERE / "swarm.yaml")
    parser.add_argument("--offline", action="store_true", help="Use the checksum-verified dependency cache.")
    args = parser.parse_args()
    build(args.native_source.resolve(), args.config.resolve(), args.offline)
