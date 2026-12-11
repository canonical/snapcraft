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

The extension service
(:class:`snapcraft.services.extension.ExtensionService`) applies extensions
when a full application is available. These helpers let code without access
to the running application (the core22 code path, the lint and plugins
commands) apply extensions through the same service.
"""

from typing import Any


def apply_extensions(yaml_data: dict[str, Any], *, arch: str, target_arch: str) -> None:
    """Apply all extensions declared in the project, in place.

    A convenience wrapper that applies extensions without a running
    application, using a standalone extension service. Code running inside
    the application should use the extension service instead.

    :param dict yaml_data: Loaded, unprocessed snapcraft.yaml
    :param arch: the host architecture.
    :param target_arch: the target architecture.
    """
    # Imported here to avoid a circular import: snapcraft.services imports
    # snapcraft.parts, which imports this package.
    from snapcraft.application import (  # noqa: PLC0415
        APP_METADATA,
    )
    from snapcraft.services.extension import (  # noqa: PLC0415
        ExtensionService as SnapcraftExtensionService,
    )

    service = SnapcraftExtensionService(APP_METADATA, services=None)  # ty: ignore[invalid-argument-type] (standalone service never touches the factory)
    service.apply_extensions(
        yaml_data,
        project_root=None,
        platform=None,
        arch=arch,
        target_arch=target_arch,
    )
