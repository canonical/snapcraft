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

"""Extension registry.

Backed by the craft-application ``ExtensionService``, which is the single
registry of extensions for all craft applications.
"""

from craft_application.services import ExtensionService


def register_extensions() -> None:
    """Register Snapcraft's built-in extensions with the ExtensionService.

    Extensions are registered by name and module so each module is only
    imported when its extension is first used.
    """
    built_in_extensions = {
        "dotnet8": "dotnet8.Dotnet8Extension",
        "dotnet9": "dotnet9.Dotnet9Extension",
        "dotnet10": "dotnet10.Dotnet10Extension",
        "dotnet11": "dotnet11.Dotnet11Extension",
        "env-injector": "env_injector.EnvInjector",
        "gnome": "gnome.GNOME",
        "gpu": "gpu_extension.GPUExtension",
        "ros2-humble": "ros2_humble.ROS2HumbleExtension",
        "ros2-humble-ros-core": "ros2_humble_ros_core.ROS2HumbleRosCoreExtension",
        "ros2-humble-ros-base": "ros2_humble_ros_base.ROS2HumbleRosBaseExtension",
        "ros2-humble-desktop": "ros2_humble_desktop.ROS2HumbleDesktopExtension",
        "ros2-jazzy": "ros2_jazzy.ROS2JazzyExtension",
        "ros2-jazzy-ros-core": "ros2_jazzy_ros_core.ROS2JazzyRosCoreExtension",
        "ros2-jazzy-ros-base": "ros2_jazzy_ros_base.ROS2JazzyRosBaseExtension",
        "ros2-jazzy-desktop": "ros2_jazzy_desktop.ROS2JazzyDesktopExtension",
        "ros2-lyrical": "ros2_lyrical.ROS2LyricalExtension",
        "ros2-lyrical-ros-core": "ros2_lyrical_ros_core.ROS2LyricalRosCoreExtension",
        "ros2-lyrical-ros-base": "ros2_lyrical_ros_base.ROS2LyricalRosBaseExtension",
        "ros2-lyrical-desktop": "ros2_lyrical_desktop.ROS2LyricalDesktopExtension",
        "kde-neon": "kde_neon.KDENeon",
        "kde-neon-6": "kde_neon_6.KDENeon6",
        "kde-neon-qt6": "kde_neon_qt6.KDENeonQt6",
    }

    for name, qualified_class in built_in_extensions.items():
        module, extension_class = qualified_class.rsplit(".", maxsplit=1)
        ExtensionService.register(
            name, extension_class, module=f"snapcraft.extensions.{module}"
        )
