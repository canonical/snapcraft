# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2022 Canonical Ltd.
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
from craft_application.services import ExtensionService

from snapcraft import errors


@pytest.mark.usefixtures("fake_extension")
@pytest.mark.usefixtures("fake_extension_extra")
@pytest.mark.usefixtures("fake_extension_experimental")
def test_get_extension_names():
    assert sorted(ExtensionService.get_extension_names()) == sorted(
        [
            "dotnet8",
            "dotnet9",
            "dotnet10",
            "dotnet11",
            "env-injector",
            "gnome",
            "gpu",
            "ros2-humble",
            "ros2-humble-ros-core",
            "ros2-humble-ros-base",
            "ros2-humble-desktop",
            "ros2-jazzy",
            "ros2-jazzy-ros-core",
            "ros2-jazzy-ros-base",
            "ros2-jazzy-desktop",
            "ros2-lyrical",
            "ros2-lyrical-ros-core",
            "ros2-lyrical-ros-base",
            "ros2-lyrical-desktop",
            "kde-neon",
            "kde-neon-6",
            "kde-neon-qt6",
            "fake-extension",
            "fake-extension-experimental",
            "fake-extension-extra",
        ]
    )


def test_get_extension_class(fake_extension):
    assert ExtensionService.get_extension_class("fake-extension") == fake_extension


def test_get_extesion_class_not_found():
    # This is a developer error.
    with pytest.raises(errors.ExtensionError) as raised:
        ExtensionService.get_extension_class("fake-extension-not-found")

    assert str(raised.value) == "Extension 'fake-extension-not-found' does not exist."


def test_lazy_registration():
    """Built-in extensions are registered by name and module."""
    entry = ExtensionService._extension_classes["gnome"]

    assert entry == ("snapcraft.extensions.gnome", "GNOME")
