# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2017-2022 Canonical Ltd.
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

"""Extension application helpers.

These helpers drive the craft-application extension mechanism
(:class:`craft_application.extensions.Extension`) with Snapcraft's per-app
``extensions`` declarations.
"""

import collections
import contextlib
import copy
from typing import Any

from craft_application.extensions import merge_snippet

from .extension import Extension
from .registry import get_extension_class


def apply_extensions(yaml_data: dict[str, Any], *, arch: str, target_arch: str) -> None:
    """Apply all extensions declared in the project, in place.

    Snapcraft declares extensions per app (``apps.<app>.extensions``), unlike
    the project-wide ``extensions`` key used by other craft applications. The
    declarations are collected here, removed from the apps, and each extension
    is then applied through the craft-application Extension base class.

    :param dict yaml_data: Loaded, unprocessed snapcraft.yaml
    :param arch: the host architecture.
    :param target_arch: the target architecture.
    """
    # Mapping of extension names to set of app names to which the extension needs to be
    # applied.
    declared_extensions: dict[str, set[str]] = collections.defaultdict(set)

    # Need to be careful since YAML data is not validated yet.
    apps = yaml_data.get("apps", {})
    if not isinstance(apps, dict):
        return

    for app_name, app_definition in apps.items():
        if not isinstance(app_definition, dict):
            continue

        extension_names = app_definition.get("extensions", [])

        for extension_name in extension_names:
            declared_extensions[extension_name].add(app_name)

        # Now that we've saved the app -> extension relationship, remove the property
        # from this app's declaration in the YAML.
        with contextlib.suppress(KeyError):
            del yaml_data["apps"][app_name]["extensions"]

    # Process extensions in a consistent order
    for extension_name in sorted(declared_extensions.keys()):
        extension_class = get_extension_class(extension_name)
        extension = extension_class(
            project_root=None,
            yaml_data=copy.deepcopy(yaml_data),
            extension_name=extension_name,
            app_name="snapcraft",
            platform=None,
            arch=arch,
            target_arch=target_arch,
        )
        extension.validate()
        _apply_extension(yaml_data, declared_extensions[extension_name], extension)


def _apply_extension(
    yaml_data: dict[str, Any],
    app_names: set[str],
    extension: Extension,
) -> None:
    """Apply an extension to the YAML data, in place.

    :param yaml_data: Loaded, unprocessed snapcraft.yaml.
    :param app_names: The app names to which the extension should be applied.
    :param extension: The extension to apply.
    """
    extension._app_names = set(app_names)
    extension.apply(yaml_data)


def _apply_extension_property(existing_property: Any, extension_property: Any) -> Any:
    """Merge an extension property into an existing property.

    Kept as a thin wrapper around
    :func:`craft_application.extensions.merge_snippet` for backwards
    compatibility.
    """
    return merge_snippet(existing_property, extension_property)


def _remove_list_duplicates(seq: list[str]) -> list[str]:
    """De-dupe string list maintaining ordering."""
    seen: set[str] = set()
    deduped: list[str] = []

    for item in seq:
        if item not in seen:
            seen.add(item)
            deduped.append(item)

    return deduped
