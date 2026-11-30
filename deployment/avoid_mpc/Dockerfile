# Build with repository root as context. The upstream gitlink must be initialized.
ARG BASE_IMAGE=onboard_computer:v0.1.2
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-lc"]
COPY artifacts/avoid-mpc/dependencies/casadi-3.6.4-cp310-none-manylinux2014_x86_64.whl /tmp/avoid-mpc-casadi.whl
RUN echo 'e12311692cf7b950ad06805ca935046202d470bf5f7a151fa1e466d3f1012f25  /tmp/avoid-mpc-casadi.whl' | sha256sum --check - && python3 -m zipfile -e /tmp/avoid-mpc-casadi.whl /opt/avoid-mpc/python
COPY src/tool/navigation/planner/avoid_mpc/upstream/roswrapper/ros/src/avoid_mpc /opt/avoid-mpc/source/avoid_mpc/upstream/roswrapper/ros/src/avoid_mpc
COPY src/tool/navigation/planner/avoid_mpc/ros2_adapter /opt/avoid-mpc/source/avoid_mpc/ros2_adapter
COPY src/behavior/follow_reference /opt/avoid-mpc/source/follow_reference
COPY src/tool/navigation/interfaces /opt/avoid-mpc/source/interfaces
COPY src/tool/system/motion_resource /opt/avoid-mpc/source/motion_resource
COPY simulator/airsim/sensors /opt/avoid-mpc/source/sensors
RUN source /opt/ros/humble/setup.bash && source /opt/aerostack2_ws/install/setup.bash && source /opt/uav_execution_ws/install/setup.bash && \
    colcon --log-base /opt/avoid-mpc/ws/log build --base-paths /opt/avoid-mpc/source/avoid_mpc/ros2_adapter /opt/avoid-mpc/source/follow_reference /opt/avoid-mpc/source/interfaces /opt/avoid-mpc/source/motion_resource /opt/avoid-mpc/source/sensors \
    --build-base /opt/avoid-mpc/ws/build --install-base /opt/avoid-mpc/ws/install --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    cd /opt/avoid-mpc/ws/build/uav_avoid_mpc_native && ctest --output-on-failure
COPY deployment/airsim/as2/selected_behaviors.launch.py /opt/avoid-mpc/runtime/selected_behaviors.launch.py
COPY deployment/airsim/config/as2 /opt/avoid-mpc/config/as2
COPY deployment/avoid_mpc/compute.py deployment/avoid_mpc/mission.py deployment/avoid_mpc/archive_bags.py /opt/avoid-mpc/runtime/
COPY deployment/avoid_mpc/entrypoint.sh /opt/avoid-mpc/entrypoint.sh
COPY deployment/avoid_mpc/dependencies.json /opt/avoid-mpc/dependencies.json
ARG RUNTIME_INPUT_SHA256
LABEL org.aerohub.runtime-input-sha256="${RUNTIME_INPUT_SHA256}"
LABEL org.aerohub.component="navigation.avoid_mpc" org.aerohub.upstream="04717780ba6f2a0d5f4daaec4d75290e29d627a8"
ENTRYPOINT ["/opt/avoid-mpc/entrypoint.sh"]
CMD ["compute"]
