"""libreMotion Mähroboter wrapper integration (lawn_mower + device_tracker)."""

from __future__ import annotations

from homeassistant.config_entries import ConfigEntry
from homeassistant.const import Platform
from homeassistant.core import HomeAssistant

DOMAIN = "libremotion_mower"
PLATFORMS: list[Platform] = [Platform.LAWN_MOWER, Platform.DEVICE_TRACKER]
MOWER_MAC = "02:4c:4d:00:00:01"


async def async_setup_entry(hass: HomeAssistant, entry: ConfigEntry) -> bool:
    await hass.config_entries.async_forward_entry_setups(entry, PLATFORMS)
    return True


async def async_unload_entry(hass: HomeAssistant, entry: ConfigEntry) -> bool:
    return await hass.config_entries.async_unload_platforms(entry, PLATFORMS)
