# FUTURE BUILD ONLY. Existing local resolver/build approval guards still apply.
# A separate artifact; never retag or replace the production or G1 artifact.
ARG GATEWAY_PRODUCTION_IMAGE
FROM ${GATEWAY_PRODUCTION_IMAGE}
ARG GATEWAY_PRODUCTION_IMAGE
ARG STAGING_SOURCE_REVISION
USER root
SHELL ["/bin/bash", "-e", "-o", "pipefail", "-c"]
RUN /usr/bin/python3 -B -c 'import re,sys; assert sys.argv[1] == "gfa26se22-hsmibot-gateway@sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31"; assert re.fullmatch("[0-9a-f]{40}",sys.argv[2])' "${GATEWAY_PRODUCTION_IMAGE}" "${STAGING_SOURCE_REVISION}"
# Rebuild the real Gateway with optional staging subclass hooks. No pip/apt or
# replacement protocol/session implementation; inherit the exact pinned deps.
COPY ros2_ws/src/robot_gateway /opt/robot-gateway/source/robot_gateway
RUN source /opt/ros/humble/setup.bash && \
    /usr/bin/colcon --log-base /opt/robot-gateway/build-log build \
      --base-paths /opt/robot-gateway/source --packages-select robot_gateway \
      --build-base /opt/robot-gateway/build --install-base /opt/robot-gateway/install
# Minimal import closure of the existing SB02C Agent. No optional adapters,
# normal Agent entrypoint, Nav2, sensors or hardware modules are copied here.
COPY ros2_ws/src/robot_agent/robot_agent/__init__.py ros2_ws/src/robot_agent/robot_agent/models.py ros2_ws/src/robot_agent/robot_agent/dispatcher.py ros2_ws/src/robot_agent/robot_agent/registry.py ros2_ws/src/robot_agent/robot_agent/request_pipeline.py ros2_ws/src/robot_agent/robot_agent/isolated_wait.py ros2_ws/src/robot_agent/robot_agent/wait_only_test_node.py /opt/robot-gateway/g4-agent/robot_agent/
COPY ros2_ws/src/robot_agent/robot_agent/steps/__init__.py ros2_ws/src/robot_agent/robot_agent/steps/base.py ros2_ws/src/robot_agent/robot_agent/steps/condition.py /opt/robot-gateway/g4-agent/robot_agent/steps/
COPY ops/container/gateway_staging.py ops/container/gateway-staging-entrypoint.sh ops/container/gateway_g4_policy.py ops/container/gateway_g4_runtime.py /opt/robot-gateway/staging/
RUN chmod -R a-w /opt/robot-gateway/g4-agent /opt/robot-gateway/staging && \
    chmod 0555 /opt/robot-gateway/staging/gateway-staging-entrypoint.sh
LABEL org.hsmibot.profile="G4_WAIT_1S_ONLY" org.opencontainers.image.revision="${STAGING_SOURCE_REVISION}"
USER ubuntu
# Inherit the exact guarded production ENTRYPOINT and inert CMD.
