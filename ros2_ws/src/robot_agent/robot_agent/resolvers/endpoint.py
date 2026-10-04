from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict


@dataclass(frozen=True)
class EndpointPose:
    """Resolved navigation pose for one endpoint."""

    x: float
    y: float
    yaw: float
    frame_id: str = "map"


class EndpointResolver:
    """Resolve workflow endpoint IDs into navigation poses."""

    def __init__(
        self,
        endpoints: Dict[str, EndpointPose],
    ) -> None:
        self._endpoints = dict(endpoints)

    def resolve(self, endpoint_id: str) -> EndpointPose:
        """Resolve an endpoint ID into a validated pose."""
        if not isinstance(endpoint_id, str) or not endpoint_id.strip():
            raise ValueError(
                "endpoint_id must be a non-empty string"
            )

        normalized_id = endpoint_id.strip()

        if normalized_id not in self._endpoints:
            raise ValueError(
                f"Unknown endpoint_id '{normalized_id}'"
            )

        pose = self._endpoints[normalized_id]
        self._validate_pose(normalized_id, pose)

        return pose

    @staticmethod
    def _validate_pose(
        endpoint_id: str,
        pose: EndpointPose,
    ) -> None:
        if not isinstance(pose, EndpointPose):
            raise TypeError(
                f"Endpoint '{endpoint_id}' must contain EndpointPose"
            )

        for name, value in (
            ("x", pose.x),
            ("y", pose.y),
            ("yaw", pose.yaw),
        ):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
            ):
                raise ValueError(
                    f"Endpoint '{endpoint_id}' has invalid {name}"
                )

        if (
            not isinstance(pose.frame_id, str)
            or not pose.frame_id.strip()
        ):
            raise ValueError(
                f"Endpoint '{endpoint_id}' has invalid frame_id"
            )


def load_endpoint_resolver(config_path: str) -> EndpointResolver:
    """Load endpoint poses from a YAML configuration file."""
    from pathlib import Path

    import yaml

    path = Path(config_path)

    if not path.is_file():
        raise ValueError(
            f"Endpoint config file does not exist: {path}"
        )

    with path.open(
        "r",
        encoding="utf-8",
    ) as file:
        data = yaml.safe_load(file)

    if not isinstance(data, dict):
        raise ValueError(
            "Endpoint config must contain a YAML object"
        )

    map_id = data.get("map_id")

    if not isinstance(map_id, str) or not map_id.strip():
        raise ValueError(
            "Endpoint config 'map_id' must be a non-empty string"
        )

    raw_endpoints = data.get("endpoints")

    if not isinstance(raw_endpoints, dict):
        raise ValueError(
            "Endpoint config 'endpoints' must be an object"
        )

    endpoints: Dict[str, EndpointPose] = {}

    for endpoint_id, raw_pose in raw_endpoints.items():
        if (
            not isinstance(endpoint_id, str)
            or not endpoint_id.strip()
        ):
            raise ValueError(
                "Endpoint IDs must be non-empty strings"
            )

        if not isinstance(raw_pose, dict):
            raise ValueError(
                f"Endpoint '{endpoint_id}' must be an object"
            )

        try:
            pose = EndpointPose(
                x=raw_pose["x"],
                y=raw_pose["y"],
                yaw=raw_pose["yaw"],
                frame_id=raw_pose.get(
                    "frame_id",
                    "map",
                ),
            )
        except KeyError as exc:
            raise ValueError(
                f"Endpoint '{endpoint_id}' is missing "
                f"required field '{exc.args[0]}'"
            ) from exc

        EndpointResolver._validate_pose(
            endpoint_id,
            pose,
        )

        endpoints[endpoint_id.strip()] = pose

    return EndpointResolver(endpoints)
