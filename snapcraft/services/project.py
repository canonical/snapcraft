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

"""Snapcraft Project service."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, cast

import craft_cli
import craft_platforms
import craft_providers.bases
from craft_application import ProjectService
from craft_application.errors import CraftValidationError
from craft_application.models.constraints import LicenseStr
from craft_application.util import is_managed_mode
from pydantic import TypeAdapter, ValidationError
from typing_extensions import override

from snapcraft.models.project import ComponentProject, Platform, apply_root_packages
from snapcraft.parts import grammar, set_global_environment
from snapcraft.parts.yaml_utils import (
    create_project_vars,
    extract_parse_info,
    get_snap_project,
)
from snapcraft.providers import SNAPCRAFT_BASE_TO_PROVIDER_BASE
from snapcraft.utils import get_effective_base

if TYPE_CHECKING:
    import pathlib

    import craft_parts

    from snapcraft.services import ExtensionService


class Project(ProjectService):
    """Snapcraft-specific project service."""

    __project_file_path: pathlib.Path | None = None

    # Set by the lint command to render the project from a snap file's
    # snapcraft.yaml instead of the one in the project directory.
    _snapcraft_yaml_file: pathlib.Path | None = None

    # Used to only issue key warnings once.
    _ua_service_warning: bool = False
    _license_spdx_warning: bool = False

    @override
    def _app_preprocess_project(
        self,
        project: dict[str, Any],
        *,
        build_on: str,
        build_for: str,
        platform: str,
    ) -> None:
        extension_service = cast("ExtensionService", self._services.get("extension"))
        extension_service.apply_extensions(
            project,
            project_root=self.resolve_project_file_path().parent,
            platform=platform,
        )
        # process grammar after extensions, which may append to 'assumes'
        if assumes := project.get("assumes"):
            craft_cli.emit.debug("Processing grammar for 'assumes'.")
            project["assumes"] = grammar.process_assumes(
                assumes=assumes, arch=build_on, target_arch=build_for
            )
        # craft-parts doesn't allow `parse-info` in parts
        extract_parse_info(project)
        apply_root_packages(project)
        Project.validate_ua_services(project)
        Project.validate_license_spdx(project)

    def get_parse_info(self) -> dict[str, list[str]]:
        return extract_parse_info(self.get_raw())

    @classmethod
    def validate_license_spdx(cls, project: dict[str, Any]) -> None:
        if cls._license_spdx_warning:
            return
        cls._license_spdx_warning = True

        if is_managed_mode():
            return

        lic = project.get("license")
        if lic is None:
            return

        try:
            TypeAdapter(LicenseStr).validate_python(lic)
        except ValidationError:
            craft_cli.emit.warning(
                "Non-SPDX licenses are deprecated. Use SPDX license strings or 'proprietary' instead. For more information, see https://spdx.org/licenses/."
            )

    @classmethod
    def validate_ua_services(cls, project: dict[str, Any]) -> None:
        """Warn if the 'ua-services' key is used for a base other than core22.

        This warning is shown no more than once - either before launching a managed
        instance or in destructive mode.
        """
        # one-shot
        if cls._ua_service_warning:
            return
        cls._ua_service_warning = True

        if is_managed_mode():
            return

        base = get_effective_base(
            base=project.get("base"),
            build_base=project.get("build-base"),
            project_type=project.get("type"),
            name=project.get("name"),
            translate_devel=True,
        )
        if base is not None and base != "core22" and project.get("ua-services"):
            craft_cli.emit.warning(
                f"The 'ua-services' key is ignored for {base!r}. "
                "Use '--pro=<services>' instead."
            )

    @override
    def resolve_project_file_path(self) -> pathlib.Path:
        """Overridden to handle all locations for a snapcraft.yaml (craft-application#583)"""
        if self._snapcraft_yaml_file is not None:
            return self._snapcraft_yaml_file

        if self.__project_file_path:
            return self.__project_file_path

        self.__project_file_path = get_snap_project(
            project_dir=self._project_dir
        ).project_file
        craft_cli.emit.debug(
            f"Project file found at {str(self.__project_file_path.resolve())!r}"
        )
        return self.__project_file_path

    @override
    def get_partitions_for(
        self,
        *,
        platform: str,
        build_for: str,
        build_on: craft_platforms.DebianArchitecture,
    ) -> list[str] | None:
        project = self._preprocess(
            build_for=build_for, build_on=cast(str, build_on), platform=platform
        )
        components = ComponentProject.unmarshal(project)
        return components.get_partitions()

    @override
    def _app_render_legacy_platforms(self) -> dict[str, craft_platforms.PlatformDict]:
        project = self.get_raw()
        if project.get("base") == "core22" and "platforms" in project:
            raise CraftValidationError(
                "'platforms' key is not supported for base 'core22'.",
                resolution="Use 'architectures' key instead.",
            )

        effective_base = SNAPCRAFT_BASE_TO_PROVIDER_BASE.get(
            str(
                get_effective_base(
                    base=project.get("base"),
                    build_base=project.get("build-base"),
                    project_type=project.get("type"),
                    name=project.get("name"),
                    translate_devel=False,
                )
            )
        )

        platforms: dict[str, craft_platforms.PlatformDict]
        # For backwards compatibility with core22, convert the platforms.
        if (
            effective_base == craft_providers.bases.BuilddBaseAlias.JAMMY
            and project.get("architectures")
        ):
            platforms = {
                key: cast(craft_platforms.PlatformDict, value.marshal())
                for key, value in Platform.from_architectures(
                    project["architectures"]
                ).items()
            }
        else:
            host_arch = str(craft_platforms.DebianArchitecture.from_host())
            platforms = {
                host_arch: {
                    "build-on": [host_arch],
                    "build-for": [host_arch],
                }
            }

        return platforms

    @override
    def update_project_environment(self, info: craft_parts.ProjectInfo) -> None:
        """Set global environment variables."""
        super().update_project_environment(info)
        set_global_environment(info)

    @override
    def _create_project_vars(
        self, project: dict[str, Any]
    ) -> craft_parts.ProjectVarInfo:
        return create_project_vars(project)
