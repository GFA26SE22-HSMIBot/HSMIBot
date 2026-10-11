"""Validated in-memory store for the robot world model."""

from typing import Dict
from typing import Iterable
from typing import Tuple

from robot_agent.world_model.models import EndpointGroupModel
from robot_agent.world_model.models import EndpointModel
from robot_agent.world_model.models import EntityId
from robot_agent.world_model.models import MapModel
from robot_agent.world_model.models import ZoneModel


def normalize_entity_id(value: EntityId) -> str:
    """Convert supported entity IDs to one stable lookup key."""
    if isinstance(value, bool):
        raise TypeError(
            "entity ID must be an int or non-empty string"
        )

    if not isinstance(value, (int, str)):
        raise TypeError(
            "entity ID must be an int or non-empty string"
        )

    normalized = str(value).strip()

    if not normalized:
        raise ValueError(
            "entity ID must not be empty"
        )

    return normalized


class WorldModelStore:
    """Read-only, validated semantic world-model snapshot."""

    def __init__(
        self,
        map_model: MapModel,
        zones: Iterable[ZoneModel],
        endpoints: Iterable[EndpointModel],
        endpoint_groups: Iterable[EndpointGroupModel],
    ) -> None:
        self._map = map_model
        self._map_key = normalize_entity_id(
            map_model.map_id
        )

        self._zones = self._index_unique(
            zones,
            "zone_id",
            "zone",
        )

        self._endpoints = self._index_unique(
            endpoints,
            "endpoint_id",
            "endpoint",
        )

        self._endpoint_groups = self._index_unique(
            endpoint_groups,
            "endpoint_group_id",
            "endpoint group",
        )

        self._validate_relationships()

    @property
    def map(self) -> MapModel:
        """Return metadata for the active map."""
        return self._map

    @property
    def zones(self) -> Tuple[ZoneModel, ...]:
        """Return all zones in this snapshot."""
        return tuple(
            self._zones.values()
        )

    @property
    def endpoints(self) -> Tuple[EndpointModel, ...]:
        """Return all endpoints in this snapshot."""
        return tuple(
            self._endpoints.values()
        )

    @property
    def endpoint_groups(
        self,
    ) -> Tuple[EndpointGroupModel, ...]:
        """Return all endpoint groups in this snapshot."""
        return tuple(
            self._endpoint_groups.values()
        )

    def get_zone(
        self,
        zone_id: EntityId,
    ) -> ZoneModel:
        """Resolve a zone by its semantic ID."""
        key = normalize_entity_id(
            zone_id
        )

        if key not in self._zones:
            raise ValueError(
                f"Unknown zone_id '{key}'"
            )

        return self._zones[key]

    def get_endpoint(
        self,
        endpoint_id: EntityId,
    ) -> EndpointModel:
        """Resolve an endpoint by its semantic ID."""
        key = normalize_entity_id(
            endpoint_id
        )

        if key not in self._endpoints:
            raise ValueError(
                f"Unknown endpoint_id '{key}'"
            )

        return self._endpoints[key]

    def get_endpoint_group(
        self,
        endpoint_group_id: EntityId,
    ) -> EndpointGroupModel:
        """Resolve an endpoint group by its semantic ID."""
        key = normalize_entity_id(
            endpoint_group_id
        )

        if key not in self._endpoint_groups:
            raise ValueError(
                "Unknown endpoint_group_id "
                f"'{key}'"
            )

        return self._endpoint_groups[key]

    def resolve_endpoint_group(
        self,
        endpoint_group_id: EntityId,
    ) -> Tuple[EndpointModel, ...]:
        """Resolve group members to endpoints in sequence order."""
        group = self.get_endpoint_group(
            endpoint_group_id
        )

        members = sorted(
            group.members,
            key=lambda member: member.sequence_no,
        )

        return tuple(
            self.get_endpoint(
                member.endpoint_id
            )
            for member in members
        )

    @staticmethod
    def _index_unique(
        items: Iterable[object],
        id_attribute: str,
        label: str,
    ) -> Dict[str, object]:
        indexed: Dict[str, object] = {}

        for item in items:
            key = normalize_entity_id(
                getattr(
                    item,
                    id_attribute,
                )
            )

            if key in indexed:
                raise ValueError(
                    f"Duplicate {label} ID '{key}'"
                )

            indexed[key] = item

        return indexed

    def _validate_relationships(
        self,
    ) -> None:
        for zone in self._zones.values():
            self._require_active_map(
                related_map_id=zone.map_id,
                entity_label="Zone",
                entity_id=zone.zone_id,
            )

            if len(zone.boundary) < 3:
                raise ValueError(
                    f"Zone '{zone.zone_id}' boundary "
                    "must contain at least 3 points"
                )

            if (
                zone.speed_limit is not None
                and zone.speed_limit <= 0
            ):
                raise ValueError(
                    f"Zone '{zone.zone_id}' speed_limit "
                    "must be > 0"
                )

        for endpoint in self._endpoints.values():
            self._require_active_map(
                related_map_id=endpoint.map_id,
                entity_label="Endpoint",
                entity_id=endpoint.endpoint_id,
            )

            if endpoint.tolerance < 0:
                raise ValueError(
                    f"Endpoint '{endpoint.endpoint_id}' "
                    "tolerance must be >= 0"
                )

        for group in self._endpoint_groups.values():
            self._require_active_map(
                related_map_id=group.map_id,
                entity_label="EndpointGroup",
                entity_id=group.endpoint_group_id,
            )

            self._validate_endpoint_group(
                group
            )

    def _validate_endpoint_group(
        self,
        group: EndpointGroupModel,
    ) -> None:
        seen_sequences = set()
        seen_endpoints = set()

        for member in group.members:
            if member.sequence_no <= 0:
                raise ValueError(
                    "EndpointGroup "
                    f"'{group.endpoint_group_id}' "
                    "contains sequence_no <= 0"
                )

            if member.sequence_no in seen_sequences:
                raise ValueError(
                    "EndpointGroup "
                    f"'{group.endpoint_group_id}' "
                    "contains duplicate sequence_no "
                    f"'{member.sequence_no}'"
                )

            seen_sequences.add(
                member.sequence_no
            )

            endpoint_key = normalize_entity_id(
                member.endpoint_id
            )

            if endpoint_key in seen_endpoints:
                raise ValueError(
                    "EndpointGroup "
                    f"'{group.endpoint_group_id}' "
                    "contains duplicate endpoint_id "
                    f"'{endpoint_key}'"
                )

            seen_endpoints.add(
                endpoint_key
            )

            self.get_endpoint(
                member.endpoint_id
            )

    def _require_active_map(
        self,
        related_map_id: EntityId,
        entity_label: str,
        entity_id: EntityId,
    ) -> None:
        related_key = normalize_entity_id(
            related_map_id
        )

        if related_key != self._map_key:
            raise ValueError(
                f"{entity_label} '{entity_id}' belongs "
                f"to map '{related_key}', expected "
                f"'{self._map_key}'"
            )
