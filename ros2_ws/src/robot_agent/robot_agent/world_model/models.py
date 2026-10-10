"""Domain models for the robot semantic world model."""

from dataclasses import dataclass
from typing import Optional
from typing import Tuple
from typing import Union


EntityId = Union[int, str]


@dataclass(frozen=True)
class MapModel:
    """Metadata for the navigation map used by the robot."""

    map_id: EntityId
    map_name: str
    map_version: str
    frame_id: str = "map"
    status: str = "ACTIVE"


@dataclass(frozen=True)
class WorldPoint:
    """A 2D point expressed in the active map frame."""

    x: float
    y: float


@dataclass(frozen=True)
class ZoneModel:
    """A semantic zone and its robot navigation rules."""

    zone_id: EntityId
    map_id: EntityId
    zone_name: str
    zone_type: str
    boundary: Tuple[WorldPoint, ...]
    priority: int = 0
    restricted: bool = False
    speed_limit: Optional[float] = None
    allowed_robot: bool = True
    status: str = "ACTIVE"
    description: Optional[str] = None


@dataclass(frozen=True)
class EndpointModel:
    """A semantic destination that can become a Nav2 goal."""

    endpoint_id: EntityId
    map_id: EntityId
    endpoint_name: str
    endpoint_type: str
    position_x: float
    position_y: float
    orientation: float
    tolerance: float
    status: str = "ACTIVE"
    description: Optional[str] = None


@dataclass(frozen=True)
class EndpointGroupMember:
    """One ordered endpoint reference inside an endpoint group."""

    endpoint_id: EntityId
    sequence_no: int
    required: bool = True


@dataclass(frozen=True)
class EndpointGroupModel:
    """An ordered semantic group of endpoints."""

    endpoint_group_id: EntityId
    map_id: EntityId
    group_name: str
    group_type: str
    members: Tuple[EndpointGroupMember, ...]
    status: str = "ACTIVE"
    description: Optional[str] = None
