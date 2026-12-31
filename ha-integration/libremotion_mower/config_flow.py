"""Single-instance config flow for libreMotion Mähroboter."""

from __future__ import annotations

from typing import Any

from homeassistant.config_entries import ConfigFlow, ConfigFlowResult

DOMAIN = "libremotion_mower"


class LibreMotionMowerConfigFlow(ConfigFlow, domain=DOMAIN):
    """Config flow for the local libreMotion ESPHome lawn_mower & tracker wrapper."""

    VERSION = 1

    async def async_step_user(
        self, user_input: dict[str, Any] | None = None
    ) -> ConfigFlowResult:
        await self.async_set_unique_id("libremotion_yuka_mini2")
        self._abort_if_unique_id_configured()
        return self.async_create_entry(title="Mähroboter", data={})
