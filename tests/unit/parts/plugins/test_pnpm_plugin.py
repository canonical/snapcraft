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

import pytest
from craft_parts import Part, PartInfo, ProjectInfo

from snapcraft.parts.plugins import PnpmPlugin
from snapcraft.parts.plugins.register import get_plugins


@pytest.fixture(autouse=True)
def part_info(new_dir):
    yield PartInfo(
        project_info=ProjectInfo(
            application_name="test", project_name="test-snap", cache_dir=new_dir
        ),
        part=Part("my-part", {}),
    )


def _plugin(part_info, **extra):
    properties = PnpmPlugin.properties_class.unmarshal({"source": ".", **extra})
    return PnpmPlugin(properties=properties, part_info=part_info)


def test_registered():
    assert get_plugins(core22=True)["pnpm"] is PnpmPlugin
    assert get_plugins(core22=False)["pnpm"] is PnpmPlugin


def test_get_build_snaps(part_info):
    assert _plugin(part_info).get_build_snaps() == set()


def test_get_build_packages(part_info):
    assert _plugin(part_info).get_build_packages() == {"nodejs", "npm"}


def test_get_build_environment(part_info):
    plugin = _plugin(part_info)
    assert plugin.get_build_environment() == {
        "PATH": f"{plugin._pnpm_dir / 'bin'}:${{PATH}}"
    }


def test_get_build_commands_defaults(part_info):
    plugin = _plugin(part_info)
    commands = plugin.get_build_commands()

    assert commands[0].endswith("pnpm@latest")
    assert commands[1] == "pnpm install"
    assert not any("pnpm run" in command for command in commands)
    assert (
        commands[-1] == 'npm install -g --prefix "${CRAFT_PART_INSTALL}" "${PACKAGE}"'
    )


def test_get_build_commands_options(part_info):
    commands = _plugin(
        part_info, **{"pnpm-version": "9.1.0", "pnpm-build-script": "build:linux"}
    ).get_build_commands()

    assert commands[0].endswith("pnpm@9.1.0")
    assert commands[1] == "pnpm install"
    assert commands[2] == "pnpm run build:linux"


def test_build_script_is_quoted(part_info):
    commands = _plugin(
        part_info, **{"pnpm-build-script": "build; rm -rf /"}
    ).get_build_commands()

    assert "pnpm run 'build; rm -rf /'" in commands
