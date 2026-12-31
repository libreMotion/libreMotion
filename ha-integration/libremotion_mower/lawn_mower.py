"""LawnMowerEntity wrapping the LibreMotion ESPHome native entities."""

from __future__ import annotations

from typing import Any

from homeassistant.components.lawn_mower import (
    LawnMowerActivity,
    LawnMowerEntity,
    LawnMowerEntityFeature,
)
from homeassistant.config_entries import ConfigEntry
from homeassistant.const import STATE_ON, STATE_UNAVAILABLE, STATE_UNKNOWN
from homeassistant.core import Event, HomeAssistant, callback
from homeassistant.helpers import device_registry as dr
from homeassistant.helpers.device_registry import DeviceInfo
from homeassistant.helpers.entity_platform import AddEntitiesCallback
from homeassistant.helpers.event import async_track_state_change_event

from . import MOWER_MAC

ENT_STATE = "sensor.libremotion_mower_state"
ENT_ERROR = "binary_sensor.libremotion_error_present"
ENT_DOCKED = "binary_sensor.libremotion_docked"
ENT_MOWING = "binary_sensor.libremotion_mowing_active"
ENT_BATTERY = "sensor.libremotion_battery"
ENT_PROGRESS = "sensor.libremotion_mowing_progress"
ENT_NAV_PHASE = "sensor.libremotion_navigation_phase"

BTN_START = "button.libremotion_start_mowing"
BTN_RESUME = "button.libremotion_resume_interrupted_task"
BTN_PAUSE = "button.libremotion_pause"
BTN_DOCK = "button.libremotion_return_to_dock"
BTN_STOP = "button.libremotion_stop"

TRACKED_ENTITIES = [
    ENT_STATE,
    ENT_ERROR,
    ENT_DOCKED,
    ENT_MOWING,
    ENT_BATTERY,
    ENT_PROGRESS,
    ENT_NAV_PHASE,
]


async def async_setup_entry(
    hass: HomeAssistant,
    entry: ConfigEntry,
    async_add_entities: AddEntitiesCallback,
) -> None:
    async_add_entities([LibreMotionLawnMower()])


class LibreMotionLawnMower(LawnMowerEntity):
    """Exposes LibreMotion as lawn_mower.mahroboter (including HomeKit support)."""

    _attr_has_entity_name = False
    _attr_name = "Mähroboter"
    _attr_unique_id = "libremotion_yuka_lawn_mower"
    _attr_icon = "mdi:robot-mower"
    _attr_should_poll = False
    _attr_supported_features = (
        LawnMowerEntityFeature.START_MOWING
        | LawnMowerEntityFeature.PAUSE
        | LawnMowerEntityFeature.DOCK
        | LawnMowerEntityFeature.STOP
    )

    def __init__(self) -> None:
        self.entity_id = "lawn_mower.mahroboter"
        self._attr_device_info = DeviceInfo(
            connections={(dr.CONNECTION_NETWORK_MAC, MOWER_MAC)}
        )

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

    def _state_val(self, entity_id: str) -> str | None:
        st = self.hass.states.get(entity_id)
        if st is None or st.state in (STATE_UNAVAILABLE, STATE_UNKNOWN):
            return None
        return st.state

    @callback
    def _sync_state(self) -> None:
        mode = self._state_val(ENT_STATE)
        err = self._state_val(ENT_ERROR)
        docked = self._state_val(ENT_DOCKED)
        mowing = self._state_val(ENT_MOWING)

        if mode is None:
            self._attr_available = False
            self._attr_activity = None
            return

        self._attr_available = True
        norm = mode.strip().lower()
        if err == STATE_ON or norm in ("error", "emergency", "locked", "fault"):
            self._attr_activity = LawnMowerActivity.ERROR
        elif norm in ("mowing", "working", "cutting", "escape") or mowing == STATE_ON:
            self._attr_activity = LawnMowerActivity.MOWING
        elif norm in ("returning", "docking", "return_to_dock"):
            self._attr_activity = LawnMowerActivity.RETURNING
        elif norm in ("paused", "pause", "obstacle_hold"):
            self._attr_activity = LawnMowerActivity.PAUSED
        elif norm in ("docked", "charging") or docked == STATE_ON:
            self._attr_activity = LawnMowerActivity.DOCKED
        else:
            self._attr_activity = LawnMowerActivity.IDLE

        attrs: dict[str, Any] = {"raw_mode": mode}
        phase = self._state_val(ENT_NAV_PHASE)
        if phase is not None:
            attrs["nav_phase"] = phase
        batt = self._state_val(ENT_BATTERY)
        if batt is not None:
            try:
                attrs["battery_level"] = float(batt)
            except ValueError:
                pass
        prog = self._state_val(ENT_PROGRESS)
        if prog is not None:
            try:
                attrs["mowing_progress"] = float(prog)
            except ValueError:
                pass
        self._attr_extra_state_attributes = attrs

    async def _press(self, entity_id: str) -> None:
        await self.hass.services.async_call(
            "button", "press", {"entity_id": entity_id}, blocking=True
        )

    async def async_start_mowing(self) -> None:
        if self._attr_activity == LawnMowerActivity.PAUSED:
            await self._press(BTN_RESUME)
        else:
            await self._press(BTN_START)

    async def async_pause(self) -> None:
        await self._press(BTN_PAUSE)

    async def async_dock(self) -> None:
        await self._press(BTN_DOCK)

    async def async_stop(self) -> None:
        await self._press(BTN_STOP)
