# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2026 Canonical Ltd.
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

"""The Snapcraft pnpm plugin."""

import shlex
from typing import Literal, cast

from craft_parts import infos, plugins
from typing_extensions import override


class PnpmPluginProperties(plugins.PluginProperties, frozen=True):
    """The part properties used by the pnpm plugin."""

    plugin: Literal["pnpm"] = "pnpm"

    source: str
    pnpm_version: str = "latest"
    pnpm_build_script: str | None = None


class PnpmPlugin(plugins.Plugin):
    """A plugin for Node.js projects that use pnpm.

    This plugin uses the common plugin keywords as well as those for "sources".
    For more information check the 'plugins' topic for the former and the
    'sources' topic for the latter.

    Additionally, this plugin uses the following plugin-specific keywords:
        - pnpm-version
          (str, default: latest)
          The version of pnpm to install, as an npm version or dist-tag.
        - pnpm-build-script
          (str, default: None)
          The name of a script in package.json to run after installing dependencies.
    """

    properties_class = PnpmPluginProperties

    def __init__(
        self, *, properties: plugins.PluginProperties, part_info: infos.PartInfo
    ) -> None:
        super().__init__(properties=properties, part_info=part_info)

        # Keep pnpm out of the install directory so it isn't shipped in the snap.
        self._pnpm_dir = part_info.part_build_dir.parent / "pnpm"

    @override
    def get_build_snaps(self) -> set[str]:
        return set()

    @override
    def get_build_packages(self) -> set[str]:
        return {"nodejs", "npm"}

    @override
    def get_build_environment(self) -> dict[str, str]:
        return {"PATH": f"{self._pnpm_dir / 'bin'}:${{PATH}}"}

    @override
    def get_build_commands(self) -> list[str]:
        options = cast(PnpmPluginProperties, self._options)

        commands = [
            f"npm install -g --prefix {shlex.quote(str(self._pnpm_dir))} "
            f"{shlex.quote(f'pnpm@{options.pnpm_version}')}",
            "pnpm install",
        ]

        if options.pnpm_build_script:
            commands.append(f"pnpm run {shlex.quote(options.pnpm_build_script)}")

        # Pack with pnpm, then install the tarball the same way the npm plugin does.
        commands += [
            'PACKAGE="$(pnpm pack --pack-destination "${CRAFT_PART_BUILD}/.pnpm-pack" '
            '| tail -1)"',
            'npm install -g --prefix "${CRAFT_PART_INSTALL}" "${PACKAGE}"',
        ]

        return commands
