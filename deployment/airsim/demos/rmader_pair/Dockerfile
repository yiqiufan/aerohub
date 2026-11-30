ARG NATIVE
FROM ghcr.io/air-suck/flight-board@sha256:1eff3190ca7870d0267ddb1531365dd7c68d85c6e52ade3d25b17b84b4758843 AS airsim_rpc_deps
FROM ${NATIVE} AS build
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /opt/aerohub-build
COPY src/tool/navigation/interfaces interfaces
COPY src/behavior/follow_path behavior
COPY src/tool/navigation/planner/rmader/ros2_adapter/bridge adapter
RUN source /opt/ros/humble/setup.bash && source /opt/px4_ws/install/setup.bash && \
    source /root/aerostack2_ws/install/setup.bash && source /opt/rmader/local_setup.bash && \
    MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --merge-install --executor sequential \
      --base-paths interfaces behavior adapter --install-base /opt/rmader-aerohub \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON && \
    ctest --test-dir build/uav_follow_path_execution --output-on-failure

FROM ${NATIVE}
COPY --from=airsim_rpc_deps /usr/lib/python3/dist-packages/msgpack /usr/lib/python3/dist-packages/msgpack
COPY --from=airsim_rpc_deps /usr/share/doc/python3-msgpack/copyright /usr/share/doc/python3-msgpack/copyright
COPY --from=build /opt/rmader-aerohub /opt/rmader-aerohub
COPY deployment/airsim/demos/rmader_pair/entrypoint.sh /opt/rmader-aerohub/entrypoint.sh
COPY deployment/airsim/demos/rmader_pair/onboard.launch.py /opt/rmader-aerohub/onboard.launch.py
COPY deployment/airsim/demos/rmader_pair/check_graph.py /opt/rmader-aerohub/check_graph.py
COPY deployment/airsim/demos/rmader_pair/mission /opt/rmader-aerohub/mission
COPY src/tool/navigation/framework/uav_planner_framework /opt/rmader-aerohub/mission/uav_planner_framework
COPY simulator/airsim/sensors/uav_as2_sensor_adapter/rpc.py /opt/rmader-aerohub/mission/airsim_rpc.py
RUN /bin/bash /opt/rmader-aerohub/entrypoint.sh python3 /opt/rmader-aerohub/mission/run.py --help
ENTRYPOINT ["/bin/bash", "/opt/rmader-aerohub/entrypoint.sh"]
CMD ["ros2", "launch", "/opt/rmader-aerohub/onboard.launch.py", "--show-args"]
