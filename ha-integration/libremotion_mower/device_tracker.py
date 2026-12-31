"""TrackerEntity exposing LibreMotion GPS coordinates on the HA map."""

from __future__ import annotations

from typing import Any

from homeassistant.components.device_tracker import SourceType
from homeassistant.components.device_tracker.config_entry import TrackerEntity
from homeassistant.config_entries import ConfigEntry
from homeassistant.const import STATE_UNAVAILABLE, STATE_UNKNOWN
from homeassistant.core import Event, HomeAssistant, callback
from homeassistant.helpers import device_registry as dr
from homeassistant.helpers.device_registry import DeviceInfo
from homeassistant.helpers.entity_platform import AddEntitiesCallback
from homeassistant.helpers.event import async_track_state_change_event

from . import MOWER_MAC

ENT_LAT = "sensor.libremotion_gps_latitude"
ENT_LON = "sensor.libremotion_gps_longitude"
ENT_BATTERY = "sensor.libremotion_battery"

TRACKED_ENTITIES = [ENT_LAT, ENT_LON, ENT_BATTERY]


async def async_setup_entry(
    hass: HomeAssistant,
    entry: ConfigEntry,
    async_add_entities: AddEntitiesCallback,
) -> None:
    async_add_entities([LibreMotionTracker()])


class LibreMotionTracker(TrackerEntity):
    """Exposes LibreMotion as device_tracker.mahroboter."""

    _attr_has_entity_name = False
    _attr_name = "Mähroboter"
    _attr_unique_id = "libremotion_yuka_tracker"
    _attr_icon = "mdi:robot-mower"
    _attr_should_poll = False
    _attr_source_type = SourceType.GPS

    def __init__(self) -> None:
        self.entity_id = "device_tracker.mahroboter"
        self._attr_device_info = DeviceInfo(
            connections={(dr.CONNECTION_NETWORK_MAC, MOWER_MAC)}
        )
        self._latitude: float | None = None
        self._longitude: float | None = None
        self._battery: int | None = None

    async def async_added_to_hass(self) -> None:
        self.async_on_remove(
            async_track_state_change_event(
                self.hass, TRACKED_ENTITIES, self._handle_source_change
            )
        )
        self._sync_state()

    @callback
    def _handle_source_change(self, _event: Event[Any]) -> None:
        self._sync_state()
        self.async_write_ha_state()

    def _float_val(self, entity_id: str) -> float | None:
        st = self.hass.states.get(entity_id)
        if st is None or st.state in (STATE_UNAVAILABLE, STATE_UNKNOWN):
            return None
        try:
            return float(st.state)
        except ValueError:
            return None

    @callback
    def _sync_state(self) -> None:
        lat = self._float_val(ENT_LAT)
        lon = self._float_val(ENT_LON)
        batt = self._float_val(ENT_BATTERY)
        if lat is not None and lon is not None and abs(lat) > 0.001 and abs(lon) > 0.001:
            self._latitude = lat
            self._longitude = lon
            self._attr_available = True
        else:
            self._latitude = None
            self._longitude = None
            self._attr_available = False
        self._battery = int(round(batt)) if batt is not None else None

    @property
    def latitude(self) -> float | None:
        return self._latitude

    @property
    def longitude(self) -> float | None:
        return self._longitude

    @property
    def location_accuracy(self) -> int:
        return 1

    @property
    def battery_level(self) -> int | None:
        return self._battery
