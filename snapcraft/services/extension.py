# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2025 Canonical Ltd.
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

"""Snapcraft extension service."""

from __future__ import annotations

import copy
import os
from typing import TYPE_CHECKING, Any, cast

from craft_application.services import extension as _ca_extension_module
from craft_cli import emit
from typing_extensions import override

from snapcraft import errors

if TYPE_CHECKING:
    from snapcraft.extensions.extension import Extension


class ExtensionService(_ca_extension_module.ExtensionService):
    """Snapcraft specialization of the extension service.

    Unlike the other craft applications, Snapcraft declares extensions per app
    (``apps.<app>.extensions``) instead of in a project-wide ``extensions``
    key. The declarations are left in place, so extensions can merge their app
    snippet into only the apps that declared them.
    """

    @override
    def apply_extensions(  # ty: ignore[incompatible-method-override] (Snapcraft needs the arches)
        self,
        yaml_data: dict[str, Any],
        *,
        project_root: Any,
        platform: str | None,
        arch: str,
        target_arch: str,
    ) -> None:
        """Apply all extensions declared in the project, in place.

        Extensions are applied in alphabetical order so the result doesn't
        depend on the order they're declared in. Each extension is applied once
        and sees the project as modified by the extensions before it.

        :param yaml_data: Loaded, unprocessed snapcraft.yaml.
        :param project_root: The directory containing the project file.
        :param platform: The name of the platform being processed, if any.
        :param arch: The host architecture.
        :param target_arch: The target architecture.
        :raises ExtensionError: If an extension is unknown, invalid for the
            project, or experimental and not enabled.
        """
        declared = self._get_declared_extensions(yaml_data)

        # Duplicate declarations are applied once.
        for name in sorted(set(declared)):
            extension = self.get_extension_class(name)(
                project_root=project_root,
                yaml_data=copy.deepcopy(yaml_data),
                extension_name=name,
                app_name=self._app.name,
                platform=platform,
            )
            # Snapcraft extensions additionally receive the architectures of
            # the current build, which craft-application does not model.
            snap_extension = cast("Extension", extension)
            snap_extension.arch = arch
            snap_extension.target_arch = target_arch
            snap_extension.validate()
            self._check_experimental(snap_extension)
            emit.debug(f"Applying extension {name!r}")
            snap_extension.apply(yaml_data)

        # Every extension saw the declarations; now remove them.
        apps = yaml_data.get("apps", {})
        if isinstance(apps, dict):
            for app_definition in apps.values():
                if isinstance(app_definition, dict):
                    app_definition.pop("extensions", None)

    @override
    def _get_declared_extensions(self, yaml_data: dict[str, Any]) -> list[str]:
        """Collect the extensions declared in a project's apps.

        Snapcraft declares extensions in ``apps.<app>.extensions``; the
        declarations are left in the project so each extension's
        :meth:`~snapcraft.extensions.extension.Extension.apply` can find the
        apps that declared it.

        :param yaml_data: The raw project data.
        :returns: The names of the declared extensions. Duplicates are allowed
            and each extension is applied once.
        :raises ExtensionError: If the declarations are invalid.
        """
        declared_extensions: list[str] = []

        # Need to be careful since YAML data is not validated yet.
        apps = yaml_data.get("apps", {})
        if not isinstance(apps, dict):
            return declared_extensions

        for _app_name, app_definition in apps.items():
            if not isinstance(app_definition, dict):
                continue

            extension_names = app_definition.get("extensions", [])
            if not isinstance(extension_names, list) or not all(
                isinstance(name, str) for name in extension_names
            ):
                raise errors.ExtensionError(
                    "The app 'extensions' key must be a list of extension names.",
                    resolution="Ensure all entries in 'extensions' are strings.",
                )
            declared_extensions.extend(extension_names)

        return declared_extensions

    @override
    def _check_experimental(self, extension: Any) -> None:  # noqa: ANN401
        """Ensure experimental extensions are only used when enabled.

        Overrides the craft-application check to use Snapcraft's environment
        variable, which is also forwarded to managed instances.

        :raises ExtensionError: If the extension is experimental and not
            enabled.
        """
        base = extension.yaml_data.get("base")
        if not extension.is_experimental(base):
            return

        if not os.getenv("SNAPCRAFT_ENABLE_EXPERIMENTAL_EXTENSIONS"):
            raise errors.ExtensionError(
                f"Extension is experimental: {extension.extension_name!r}",
                docs_url=(
                    "https://documentation.ubuntu.com/snapcraft/stable/reference/extensions"
                ),
            )

        emit.progress(
            f"*EXPERIMENTAL* extension {extension.extension_name!r} enabled",
            permanent=True,
        )
