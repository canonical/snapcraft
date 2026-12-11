# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2018-2022 Canonical Ltd.
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License version 3 as
# published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

"""Extension base class definition."""

import copy
import os
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import craft_platforms
from craft_application.extensions import Extension as CraftExtension
from craft_application.extensions import merge_snippet
from craft_cli import emit
from typing_extensions import override

from snapcraft import errors


class Extension(CraftExtension):
    """Extension is the class from which all extensions inherit.

    Extensions have the ability to add snippets to apps, parts, and indeed add new parts
    to a given snapcraft.yaml.

    In addition to the snippets provided by
    :class:`craft_application.extensions.Extension`, Snapcraft extensions can
    provide an app snippet through :meth:`get_app_snippet`, which is merged into
    the apps that declared the extension.

    :param yaml_data: Loaded snapcraft.yaml data.
    """

    def __init__(
        self,
        *,
        project_root: Path | None = None,
        yaml_data: dict[str, Any],
        extension_name: str = "",
        app_name: str = "snapcraft",
        platform: str | None = None,
    ) -> None:
        """Create a new Extension.

        ``extension_name`` defaults to the class name for backwards
        compatibility with extensions and tests that don't provide it; the
        extension applier always passes it explicitly.
        """
        if not extension_name:
            extension_name = type(self).__name__
        super().__init__(
            project_root=project_root or Path(),
            yaml_data=yaml_data,
            extension_name=extension_name,
            app_name=app_name,
            platform=platform,
        )

    @property
    def arch(self) -> str:
        """The architecture the snap is being built on.

        Derived from the project's ``platforms`` or, for core22 projects, the
        ``architectures`` key; falls back to the host architecture.
        """
        return self._get_archs()[0]

    @property
    def target_arch(self) -> str:
        """The architecture the snap is being built for."""
        return self._get_archs()[1]

    def _get_archs(self) -> tuple[str, str]:
        """Return the build-on and build-for architectures for this run.

        The platform entry comes from the project's ``platforms`` key for
        core24 and newer snaps, or the ``architectures`` key for core22.
        """
        platforms = self.yaml_data.get("platforms")
        if isinstance(platforms, dict):
            if self.platform is None:
                # The project service selects a platform when one is needed; a
                # None platform means there is nothing to look up (for example
                # a core22 project). Fall back to the host architecture.
                return self._host_arch(), self._host_arch()
            entry = platforms.get(self.platform) or {}
            build_on = entry.get("build-on") or self.platform
            build_for = entry.get("build-for") or self.platform
            build_on = build_on[0] if isinstance(build_on, list) else build_on
            build_for = build_for[0] if isinstance(build_for, list) else build_for
            return str(build_on), str(build_for)

        architectures = self.yaml_data.get("architectures")
        if isinstance(architectures, list) and architectures:
            first = architectures[0]
            if isinstance(first, str):
                return str(first), str(first)
            build_on = first.get("build-on") or self._host_arch()
            build_for = first.get("build-for") or build_on
            build_on = build_on[0] if isinstance(build_on, list) else build_on
            build_for = build_for[0] if isinstance(build_for, list) else build_for
            return str(build_on), str(build_for)

        return self._host_arch(), self._host_arch()

    @staticmethod
    def _host_arch() -> str:
        """Return the host architecture."""
        return str(craft_platforms.DebianArchitecture.from_host())

    @staticmethod
    @override
    def get_supported_bases() -> Sequence[str]:
        """Return a tuple of supported bases."""
        return ()

    @staticmethod
    @override
    def is_experimental(base: str | None) -> bool:
        """Return whether or not this extension is unstable for given base."""
        return False

    @staticmethod
    def get_supported_confinement() -> tuple[str, ...]:
        """Return a tuple of supported confinement settings."""
        return ()

    def get_app_snippet(self, *, app_name: str) -> dict[str, Any]:
        """Return the app snippet to apply.

        :param app_name: the name of the app where the snippet will be applied
        """
        del app_name
        return {}

    def get_part_snippet(
        self,
        *,
        part_name: str = "",
        plugin_name: str | None = None,
    ) -> dict[str, Any]:
        """Return the part snippet to apply to existing parts.

        ``part_name`` is provided by the craft-application extension
        mechanism; extensions that don't need it can ignore it.

        :param part_name: the name of the part where the snippet will be applied
        :param plugin_name: the name of the plugin the part uses
        """
        del part_name, plugin_name
        return {}

    @override
    def apply(self, yaml_data: dict[str, Any]) -> None:
        """Apply this extension to the project data, in place."""
        super().apply(yaml_data)

        # Apply the app-specific components of the extension to the apps that
        # declared it. The declarations stay in the project data: they are
        # removed by the extension service once every extension was applied.
        apps = yaml_data.get("apps")
        if not isinstance(apps, dict):
            return
        for app_name, app_definition in apps.items():
            if not isinstance(app_definition, dict):
                continue
            if self.extension_name not in app_definition.get("extensions", []):
                continue
            # Merge into a copy, as apps can share a mapping through a YAML alias.
            app_copy = copy.deepcopy(app_definition)
            for key, value in self.get_app_snippet(app_name=app_name).items():
                app_copy[key] = merge_snippet(app_copy.get(key), value)
            apps[app_name] = app_copy

    @override
    def _validate(self) -> None:
        """Validate that the extension can be used with the current project.

        :raises errors.ExtensionError: if the extension is incompatible with
            the project.
        """
        base: str | None = self.yaml_data.get("base")
        confinement: str | None = self.yaml_data.get("confinement")

        if self.is_experimental(base) and not os.getenv(
            "SNAPCRAFT_ENABLE_EXPERIMENTAL_EXTENSIONS"
        ):
            raise errors.ExtensionError(
                f"Extension is experimental: {self.extension_name!r}",
                docs_url="https://documentation.ubuntu.com/snapcraft/stable/reference/extensions",
            )

        if self.is_experimental(base):
            emit.progress(
                f"*EXPERIMENTAL* extension {self.extension_name!r} enabled",
                permanent=True,
            )

        if (
            confinement is not None
            and confinement not in self.get_supported_confinement()
        ):
            raise errors.ExtensionError(
                f"Extension {self.extension_name!r} does not support confinement "
                f"{confinement!r}"
            )


def get_extensions_data_dir() -> Path:
    """Return the path to the extension data directory."""
    return Path(sys.prefix) / "share" / "snapcraft" / "extensions"


def append_to_env(env_variable: str, paths: Sequence[str], separator: str = ":") -> str:
    """Return a string for env_variable with one of more paths appended.

    :param env_variable: the variable to operate on.
    :param paths: one or more paths to append.
    :param separator: the separator to use.
    :returns: a shell string where one or more paths are appended
                  to env_variable. The code takes into account the case
                  where the environment variable is empty, to avoid putting
                  a separator token at the start.
    """
    return f"${{{env_variable}:+${env_variable}{separator}}}" + separator.join(paths)


def prepend_to_env(
    env_variable: str, paths: Sequence[str], separator: str = ":"
) -> str:
    """Return a string for env_variable with one or more paths prepended.

    :param env_variable: the variable to operate on.
    :param paths: one or more paths to prepend.
    :param separator: the separator to use.
    :returns: a shell string where one or more paths are prepended
                  before env_variable. The code takes into account the case
                  where the environment variable is empty, to avoid putting
                  a separator token at the end.
    """
    return separator.join(paths) + f"${{{env_variable}:+{separator}${env_variable}}}"
