# Build from the repository root only after independent review.
# REQUIRED: gateway-build.sh preflight BEFORE invoking any Docker build.
# Builds are currently BLOCKED: local-only builder resolution is unproven.
# The RUN guard is defense in depth, not a guard on FROM resolution.
# GATEWAY_BASE_IMAGE must be supplied explicitly as repository@sha256:<64 hex>.
ARG GATEWAY_BASE_IMAGE
FROM ${GATEWAY_BASE_IMAGE}
ARG GATEWAY_BASE_IMAGE

USER root
SHELL ["/bin/bash", "-e", "-o", "pipefail", "-c"]
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
WORKDIR /opt/robot-gateway

# Do not resolve a mutable tag, install apt packages, or upgrade system Python.
RUN /usr/bin/python3 -B -c 'import os, platform, sys; valid = sys.argv[1] == "gfa26se22-hsmibot-humble@sha256:1f21a927b827d0604fe841416ffce3b4c53f05ff858cd68a13fd6ea3c2190eae" and platform.machine() == "aarch64" and sys.version_info[:2] == (3, 10) and os.path.isfile("/opt/ros/humble/setup.bash") and platform.freedesktop_os_release().get("VERSION_ID") == "22.04"; sys.exit(0 if valid else 64)' "${GATEWAY_BASE_IMAGE}"

COPY ros2_ws/src/robot_gateway/requirements-realtime.txt ./requirements-realtime.txt
RUN /usr/bin/python3 -m venv --system-site-packages /opt/robot-gateway/venv && \
    /opt/robot-gateway/venv/bin/python -m pip install --no-deps --only-binary=:all: --no-cache-dir --no-compile --ignore-installed -r /opt/robot-gateway/requirements-realtime.txt

# Build a separate immutable overlay; never reuse the live workspace install.
COPY ros2_ws/src/robot_gateway ./source/robot_gateway
RUN source /opt/ros/humble/setup.bash && \
    /usr/bin/colcon --log-base /opt/robot-gateway/build-log build \
      --base-paths /opt/robot-gateway/source --packages-select robot_gateway \
      --build-base /opt/robot-gateway/build --install-base /opt/robot-gateway/install

# Reuse the independently reviewed closed YAML grammar and bounded file reader.
COPY ops/robot_ops/__init__.py ops/robot_ops/inspection.py ./inspection/robot_ops/
COPY ops/container/gateway-entrypoint.sh ./gateway-entrypoint.sh
RUN chmod 0555 /opt/robot-gateway/gateway-entrypoint.sh
USER ubuntu
RUN /opt/robot-gateway/gateway-entrypoint.sh --verify-image
ENTRYPOINT ["/opt/robot-gateway/gateway-entrypoint.sh"]
CMD ["--help"]
