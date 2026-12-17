# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2023 Canonical Ltd.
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

"""Snapcraft Service Factory."""

from __future__ import annotations

from typing import TYPE_CHECKING

from craft_application import ServiceFactory

if TYPE_CHECKING:
    from snapcraft import models

# Add new services to this mapping to add them to the service factory
# Internal service name : Stringified service class name
_SERVICES: dict[str, str] = {
    "build_plan": "BuildPlan",
    "confdb_schemas": "ConfdbSchemas",
    "init": "Init",
    "lifecycle": "Lifecycle",
    "package": "Package",
    "provider": "Provider",
    "project": "Project",
    "remote_build": "RemoteBuild",
    "validation_sets": "ValidationSets",
}


class SnapcraftServiceFactory(ServiceFactory):
    """Snapcraft-specific Service Factory."""

    project: models.Project | None = None
    # Startup sets this before the project service is created. Project loads
    # follow it, so version and shell completion do not run project-variant.
    run_project_variant_hook: bool = True
    # Set when startup catches a selection error, so the later project load
    # reports that error instead of running project-variant again.
    project_file_error: Exception | None = None

    # Allow static type check to report correct types for Snapcraft services
    if TYPE_CHECKING:
        from . import (  # noqa: PLC0415 (import-outside-top-level)
            ConfdbSchemas,
            ValidationSets,
        )

        # Allow static type check to report correct types for Snapcraft services
        confdb_schemas: ConfdbSchemas = None  # ty: ignore[invalid-assignment]
        validation_sets: ValidationSets = None  # ty: ignore[invalid-assignment]


def register_snapcraft_services() -> None:
    """Register Snapcraft-specific services."""
    for name, service in _SERVICES.items():
        module_name = name.replace("_", "")
        SnapcraftServiceFactory.register(
            name, service, module=f"snapcraft.services.{module_name}"
        )
