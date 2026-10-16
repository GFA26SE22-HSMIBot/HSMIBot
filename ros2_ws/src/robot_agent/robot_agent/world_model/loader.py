"""JSON loader for robot world-model snapshots."""

import json
import math
from pathlib import Path
from typing import Any
from typing import Dict
from typing import List
from typing import Optional

from robot_agent.world_model.models import EndpointGroupMember
from robot_agent.world_model.models import EndpointGroupModel
from robot_agent.world_model.models import EndpointModel
from robot_agent.world_model.models import MapModel
from robot_agent.world_model.models import WorldPoint
from robot_agent.world_model.models import ZoneModel
from robot_agent.world_model.store import WorldModelStore


def load_world_model(
    config_path: str,
) -> WorldModelStore:
    """Load and validate one world-model snapshot from JSON."""
    path = Path(config_path)

    if not path.is_file():
        raise ValueError(
            f"World model file does not exist: {path}"
        )

    try:
        with path.open(
            "r",
            encoding="utf-8",
        ) as file:
            data = json.load(file)
    except json.JSONDecodeError as exc:
        raise ValueError(
            f"Invalid world model JSON: {exc}"
        ) from exc

    if not isinstance(data, dict):
        raise ValueError(
            "World model root must be a JSON object"
        )

    schema_version = data.get(
        "schema_version"
    )

    if schema_version != 1:
        raise ValueError(
            "Unsupported world model schema_version "
            f"'{schema_version}'"
        )

    map_model = _parse_map(
        _required_object(
            data,
            "map",
        )
    )

    zones = [
        _parse_zone(item)
        for item in _object_list(
            data,
            "zones",
        )
    ]

    endpoints = [
        _parse_endpoint(item)
        for item in _object_list(
            data,
            "endpoints",
        )
    ]

    endpoint_groups = [
        _parse_endpoint_group(item)
        for item in _object_list(
            data,
            "endpoint_groups",
        )
    ]

    return WorldModelStore(
        map_model=map_model,
        zones=zones,
        endpoints=endpoints,
        endpoint_groups=endpoint_groups,
    )


def _parse_map(
    raw: Dict[str, Any],
) -> MapModel:
    return MapModel(
        map_id=_required_id(
            raw,
            "map_id",
        ),
        map_name=_required_string(
            raw,
            "map_name",
        ),
        map_version=_required_string(
            raw,
            "map_version",
        ),
        frame_id=_optional_string(
            raw,
            "frame_id",
            "map",
        ),
        status=_optional_string(
            raw,
            "status",
            "ACTIVE",
        ),
    )


def _parse_zone(
    raw: Dict[str, Any],
) -> ZoneModel:
    boundary = tuple(
        WorldPoint(
            x=_required_number(
                point,
                "x",
            ),
            y=_required_number(
                point,
                "y",
            ),
        )
        for point in _object_list(
            raw,
            "boundary_data",
        )
    )

    return ZoneModel(
        zone_id=_required_id(
            raw,
            "zone_id",
        ),
        map_id=_required_id(
            raw,
            "map_id",
        ),
        zone_name=_required_string(
            raw,
            "zone_name",
        ),
        zone_type=_required_string(
            raw,
            "zone_type",
        ),
        boundary=boundary,
        priority=_optional_int(
            raw,
            "priority",
            0,
        ),
        restricted=_optional_bool(
            raw,
            "restricted",
            False,
        ),
        speed_limit=_optional_number(
            raw,
            "speed_limit",
        ),
        allowed_robot=_optional_bool(
            raw,
            "allowed_robot",
            True,
        ),
        status=_optional_string(
            raw,
            "status",
            "ACTIVE",
        ),
        description=_optional_nullable_string(
            raw,
            "description",
        ),
    )


def _parse_endpoint(
    raw: Dict[str, Any],
) -> EndpointModel:
    return EndpointModel(
        endpoint_id=_required_id(
            raw,
            "endpoint_id",
        ),
        map_id=_required_id(
            raw,
            "map_id",
        ),
        endpoint_name=_required_string(
            raw,
            "endpoint_name",
        ),
        endpoint_type=_required_string(
            raw,
            "endpoint_type",
        ),
        position_x=_required_number(
            raw,
            "position_x",
        ),
        position_y=_required_number(
            raw,
            "position_y",
        ),
        orientation=_required_number(
            raw,
            "orientation",
        ),
        tolerance=_required_number(
            raw,
            "tolerance",
        ),
        status=_optional_string(
            raw,
            "status",
            "ACTIVE",
        ),
        description=_optional_nullable_string(
            raw,
            "description",
        ),
    )


def _parse_endpoint_group(
    raw: Dict[str, Any],
) -> EndpointGroupModel:
    members = tuple(
        EndpointGroupMember(
            endpoint_id=_required_id(
                member,
                "endpoint_id",
            ),
            sequence_no=_required_int(
                member,
                "sequence_no",
            ),
            required=_optional_bool(
                member,
                "required",
                True,
            ),
        )
        for member in _object_list(
            raw,
            "members",
        )
    )

    return EndpointGroupModel(
        endpoint_group_id=_required_id(
            raw,
            "endpoint_group_id",
        ),
        map_id=_required_id(
            raw,
            "map_id",
        ),
        group_name=_required_string(
            raw,
            "group_name",
        ),
        group_type=_required_string(
            raw,
            "group_type",
        ),
        members=members,
        status=_optional_string(
            raw,
            "status",
            "ACTIVE",
        ),
        description=_optional_nullable_string(
            raw,
            "description",
        ),
    )


def _required_object(
    raw: Dict[str, Any],
    key: str,
) -> Dict[str, Any]:
    value = raw.get(key)

    if not isinstance(value, dict):
        raise ValueError(
            f"'{key}' must be an object"
        )

    return value


def _object_list(
    raw: Dict[str, Any],
    key: str,
) -> List[Dict[str, Any]]:
    value = raw.get(key)

    if not isinstance(value, list):
        raise ValueError(
            f"'{key}' must be a list"
        )

    if not all(
        isinstance(item, dict)
        for item in value
    ):
        raise ValueError(
            f"'{key}' must contain only objects"
        )

    return value


def _required_id(
    raw: Dict[str, Any],
    key: str,
):
    value = raw.get(key)

    if isinstance(value, bool):
        raise ValueError(
            f"'{key}' must be an int or non-empty string"
        )

    if not isinstance(
        value,
        (int, str),
    ):
        raise ValueError(
            f"'{key}' must be an int or non-empty string"
        )

    if isinstance(value, str):
        value = value.strip()

        if not value:
            raise ValueError(
                f"'{key}' must not be empty"
            )

    return value


def _required_string(
    raw: Dict[str, Any],
    key: str,
) -> str:
    value = raw.get(key)

    if not isinstance(value, str):
        raise ValueError(
            f"'{key}' must be a non-empty string"
        )

    value = value.strip()

    if not value:
        raise ValueError(
            f"'{key}' must be a non-empty string"
        )

    return value


def _optional_string(
    raw: Dict[str, Any],
    key: str,
    default: str,
) -> str:
    if key not in raw:
        return default

    return _required_string(
        raw,
        key,
    )


def _optional_nullable_string(
    raw: Dict[str, Any],
    key: str,
) -> Optional[str]:
    value = raw.get(key)

    if value is None:
        return None

    if not isinstance(value, str):
        raise ValueError(
            f"'{key}' must be a string or null"
        )

    value = value.strip()

    if not value:
        return None

    return value


def _required_number(
    raw: Dict[str, Any],
    key: str,
) -> float:
    if key not in raw:
        raise ValueError(
            f"Missing required field '{key}'"
        )

    return _number(
        raw[key],
        key,
    )


def _optional_number(
    raw: Dict[str, Any],
    key: str,
) -> Optional[float]:
    value = raw.get(key)

    if value is None:
        return None

    return _number(
        value,
        key,
    )


def _number(
    value: Any,
    key: str,
) -> float:
    if isinstance(value, bool):
        raise ValueError(
            f"'{key}' must be a finite number"
        )

    if not isinstance(
        value,
        (int, float),
    ):
        raise ValueError(
            f"'{key}' must be a finite number"
        )

    number = float(value)

    if not math.isfinite(number):
        raise ValueError(
            f"'{key}' must be a finite number"
        )

    return number


def _required_int(
    raw: Dict[str, Any],
    key: str,
) -> int:
    value = raw.get(key)

    if isinstance(value, bool):
        raise ValueError(
            f"'{key}' must be an integer"
        )

    if not isinstance(value, int):
        raise ValueError(
            f"'{key}' must be an integer"
        )

    return value


def _optional_int(
    raw: Dict[str, Any],
    key: str,
    default: int,
) -> int:
    if key not in raw:
        return default

    return _required_int(
        raw,
        key,
    )


def _optional_bool(
    raw: Dict[str, Any],
    key: str,
    default: bool,
) -> bool:
    if key not in raw:
        return default

    value = raw[key]

    if not isinstance(value, bool):
        raise ValueError(
            f"'{key}' must be a boolean"
        )

    return value
