ARG BASE_IMAGE=onboard_computer:v0.1.2
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /opt/navrl_ws
COPY src/tool/system/motion_resource src/motion_resource
COPY src/tool/system/interfaces src/system_interfaces
COPY src/tool/system/ros2_adapter src/system_tool
COPY src/tool/system/python_api src/system_python_api
COPY src/tool/navigation/interfaces src/navigation_interfaces
COPY src/tool/navigation/python_api src/navigation_python_api
COPY src/basic_function/inference/interfaces src/inference_interfaces
COPY src/basic_function/inference/ros2_adapter src/inference_adapter
COPY src/behavior/follow_reference_velocity src/follow_reference_velocity
COPY src/tool/navigation/planner/navrl/ros2_adapter/native src/navrl_adapter/native
RUN source /root/aerostack2_ws/install/setup.bash && \
    colcon build --base-paths src/motion_resource src/system_interfaces src/system_tool src/system_python_api \
      src/navigation_interfaces src/navigation_python_api src/inference_interfaces src/inference_adapter \
      src/follow_reference_velocity src/navrl_adapter/native --merge-install --executor sequential \
      --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release && \
    rm -rf build log src
COPY src/tool/navigation/planner/navrl/ros2_adapter/bridge /tmp/navrl_bridge
RUN source /opt/navrl_ws/install/setup.bash && colcon build --base-paths /tmp/navrl_bridge --merge-install --executor sequential && rm -rf /tmp/navrl_bridge build log
COPY src/behavior/follow_reference_velocity/tests/authority_integration.py /opt/navrl_app/authority_fixture.py
COPY deployment/airsim/demos/navrl /opt/navrl_app
COPY deployment/airsim/config/as2 /opt/navrl_app/as2
ENV AEROHUB_MOTION_LOCK_DIR=/motion
ENTRYPOINT ["/bin/bash", "/opt/navrl_app/entrypoint.sh"]
CMD ["compute"]
