# FUTURE BUILD ONLY: independent build authorization/local resolver review required.
# Do not use gateway-build.sh to bypass its current BUILDER_LOCAL_ONLY_UNPROVEN gate.
# Extend the approved real Gateway artifact; never retag/overwrite production.
ARG GATEWAY_PRODUCTION_IMAGE
FROM ${GATEWAY_PRODUCTION_IMAGE}
ARG GATEWAY_PRODUCTION_IMAGE
ARG STAGING_SOURCE_REVISION
USER root
RUN /usr/bin/python3 -B -c 'import re,sys; assert sys.argv[1] == "gfa26se22-hsmibot-gateway@sha256:78e30d9e5155fefd30c0a6d111b4c4764f282cdb55653fcea7eee7a08a8b4e31"; assert re.fullmatch("[0-9a-f]{40}",sys.argv[2])' "${GATEWAY_PRODUCTION_IMAGE}" "${STAGING_SOURCE_REVISION}"
COPY ops/container/gateway_staging.py ops/container/gateway-staging-entrypoint.sh /opt/robot-gateway/staging/
RUN chmod 0555 /opt/robot-gateway/staging/gateway-staging-entrypoint.sh && chmod 0444 /opt/robot-gateway/staging/gateway_staging.py
LABEL org.hsmibot.profile="SB02C_WAIT_ONLY" org.opencontainers.image.revision="${STAGING_SOURCE_REVISION}"
LABEL org.hsmibot.supported_profiles="SB02C_WAIT_ONLY,G1_CONNECT_ONLY"
USER ubuntu
# Inherit the original guarded production ENTRYPOINT and --help CMD. Staging
# requires explicit --entrypoint /opt/robot-gateway/staging/gateway-staging-entrypoint.sh.
