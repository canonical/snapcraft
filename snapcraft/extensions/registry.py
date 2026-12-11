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

from typing import cast

from craft_application.services import ExtensionService

from snapcraft import errors

from .extension import Extension


def get_extension_names() -> list[str]:
    """Obtain the list of available extensions, in registration order.

    :return: The list of available extensions.
    """
    return list(ExtensionService._extension_classes)


def get_extension_class(extension_name: str) -> type[Extension]:
    """Obtain an extension class given the name.

    :param extension_name: The extension name.
    :return: The extension class.
    :raises ExtensionError: If the extension name is invalid.
    """
    if extension_name not in ExtensionService._extension_classes:
        raise errors.ExtensionError(f"Extension {extension_name!r} does not exist")
    extension_class = ExtensionService.get_extension_class(extension_name)
    return cast("type[Extension]", extension_class)


def register(extension_name: str, extension_class: type[Extension]) -> None:
    """Register extension.

    :param extension_name: the name to register.
    :param extension_class: the Extension implementation.
    """
    ExtensionService.register(extension_name, extension_class)


def unregister(extension_name: str) -> None:
    """Unregister extension_name.

    :raises KeyError: if extension_name is not registered.
    """
    ExtensionService.unregister(extension_name)


def register_extensions() -> None:
    """Register Snapcraft's built-in extensions with the ExtensionService.

    Extensions from external projects should register themselves the same way,
    through :func:`register` or
    :meth:`craft_application.services.ExtensionService.register`.
    """
    from . import (  # noqa: PLC0415 (import-outside-top-level: avoid a cycle)
        dotnet8,
        dotnet9,
        dotnet10,
        dotnet11,
        env_injector,
        gnome,
        gpu_extension,
        kde_neon,
        kde_neon_6,
        kde_neon_qt6,
        ros2_humble,
        ros2_humble_desktop,
        ros2_humble_ros_base,
        ros2_humble_ros_core,
        ros2_jazzy,
        ros2_jazzy_desktop,
        ros2_jazzy_ros_base,
        ros2_jazzy_ros_core,
        ros2_lyrical,
        ros2_lyrical_desktop,
        ros2_lyrical_ros_base,
        ros2_lyrical_ros_core,
    )

    register("dotnet8", dotnet8.Dotnet8Extension)
    register("dotnet9", dotnet9.Dotnet9Extension)
    register("dotnet10", dotnet10.Dotnet10Extension)
    register("dotnet11", dotnet11.Dotnet11Extension)
    register("env-injector", env_injector.EnvInjector)
    register("gnome", gnome.GNOME)
    register("gpu", gpu_extension.GPUExtension)
    register("ros2-humble", ros2_humble.ROS2HumbleExtension)
    register("ros2-humble-ros-core", ros2_humble_ros_core.ROS2HumbleRosCoreExtension)
    register("ros2-humble-ros-base", ros2_humble_ros_base.ROS2HumbleRosBaseExtension)
    register("ros2-humble-desktop", ros2_humble_desktop.ROS2HumbleDesktopExtension)
    register("ros2-jazzy", ros2_jazzy.ROS2JazzyExtension)
    register("ros2-jazzy-ros-core", ros2_jazzy_ros_core.ROS2JazzyRosCoreExtension)
    register("ros2-jazzy-ros-base", ros2_jazzy_ros_base.ROS2JazzyRosBaseExtension)
    register("ros2-jazzy-desktop", ros2_jazzy_desktop.ROS2JazzyDesktopExtension)
    register("ros2-lyrical", ros2_lyrical.ROS2LyricalExtension)
    register("ros2-lyrical-ros-core", ros2_lyrical_ros_core.ROS2LyricalRosCoreExtension)
    register("ros2-lyrical-ros-base", ros2_lyrical_ros_base.ROS2LyricalRosBaseExtension)
    register("ros2-lyrical-desktop", ros2_lyrical_desktop.ROS2LyricalDesktopExtension)
    register("kde-neon", kde_neon.KDENeon)
    register("kde-neon-6", kde_neon_6.KDENeon6)
    register("kde-neon-qt6", kde_neon_qt6.KDENeonQt6)
