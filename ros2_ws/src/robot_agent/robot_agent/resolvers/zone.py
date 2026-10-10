from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple


@dataclass(frozen=True)
class ZonePoint:
    x: float
    y: float


@dataclass(frozen=True)
class PatrolZone:
    """Geometry of one patrol zone."""

    polygon: Tuple[ZonePoint, ...]
    frame_id: str = "map"


class ZoneResolver:
    """Resolve workflow zone IDs into patrol-zone geometry."""

    def __init__(
        self,
        zones: Dict[str, PatrolZone],
    ) -> None:
        self._zones = dict(zones)

    def resolve(self, zone_id: str) -> PatrolZone:
        if not isinstance(zone_id, str) or not zone_id.strip():
            raise ValueError(
                "zone_id must be a non-empty string"
            )

        normalized_id = zone_id.strip()

        if normalized_id not in self._zones:
            raise ValueError(
                f"Unknown zone_id '{normalized_id}'"
            )

        zone = self._zones[normalized_id]
        self._validate_zone(normalized_id, zone)

        return zone

    @staticmethod
    def _validate_zone(
        zone_id: str,
        zone: PatrolZone,
    ) -> None:
        if not isinstance(zone, PatrolZone):
            raise TypeError(
                f"Zone '{zone_id}' must contain PatrolZone"
            )

        if len(zone.polygon) < 3:
            raise ValueError(
                f"Zone '{zone_id}' must contain at least 3 polygon points"
            )

        for point in zone.polygon:
            if not isinstance(point, ZonePoint):
                raise TypeError(
                    f"Zone '{zone_id}' polygon must contain ZonePoint"
                )

            for name, value in (
                ("x", point.x),
                ("y", point.y),
            ):
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(float(value))
                ):
                    raise ValueError(
                        f"Zone '{zone_id}' has invalid point {name}"
                    )

        if (
            not isinstance(zone.frame_id, str)
            or not zone.frame_id.strip()
        ):
            raise ValueError(
                f"Zone '{zone_id}' has invalid frame_id"
            )


def load_zone_resolver(config_path: str) -> ZoneResolver:
    """Load patrol zones from a YAML configuration file."""
    from pathlib import Path

    import yaml

    path = Path(config_path)

    if not path.is_file():
        raise ValueError(
            f"Zone config file does not exist: {path}"
        )

    with path.open(
        "r",
        encoding="utf-8",
    ) as file:
        data = yaml.safe_load(file)

    if not isinstance(data, dict):
        raise ValueError(
            "Zone config must contain a YAML object"
        )

    map_id = data.get("map_id")

    if not isinstance(map_id, str) or not map_id.strip():
        raise ValueError(
            "Zone config 'map_id' must be a non-empty string"
        )

    raw_zones = data.get("zones")

    if not isinstance(raw_zones, dict):
        raise ValueError(
            "Zone config 'zones' must be an object"
        )

    zones: Dict[str, PatrolZone] = {}

    for zone_id, raw_zone in raw_zones.items():
        if (
            not isinstance(zone_id, str)
            or not zone_id.strip()
        ):
            raise ValueError(
                "Zone IDs must be non-empty strings"
            )

        if not isinstance(raw_zone, dict):
            raise ValueError(
                f"Zone '{zone_id}' must be an object"
            )

        raw_polygon = raw_zone.get("polygon")

        if not isinstance(raw_polygon, list):
            raise ValueError(
                f"Zone '{zone_id}' polygon must be a list"
            )

        polygon = []

        for index, raw_point in enumerate(raw_polygon):
            if not isinstance(raw_point, dict):
                raise ValueError(
                    f"Zone '{zone_id}' polygon point "
                    f"{index} must be an object"
                )

            try:
                point = ZonePoint(
                    x=raw_point["x"],
                    y=raw_point["y"],
                )
            except KeyError as exc:
                raise ValueError(
                    f"Zone '{zone_id}' polygon point "
                    f"{index} is missing '{exc.args[0]}'"
                ) from exc

            polygon.append(point)

        zone = PatrolZone(
            polygon=tuple(polygon),
            frame_id=raw_zone.get(
                "frame_id",
                "map",
            ),
        )

        ZoneResolver._validate_zone(
            zone_id,
            zone,
        )

        zones[zone_id.strip()] = zone

    return ZoneResolver(zones)
