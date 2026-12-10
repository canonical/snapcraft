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
# GNU General Public License version 3 for more details.

"""Pytest configuration for the legacy tests.

setuptools 81 removed pkg_resources, which pyramid 2.0 imports at module
load time. The legacy fake servers only register routes and views, so
this installs a small stand-in for the pkg_resources APIs pyramid touches
when pkg_resources is not available.
"""

import importlib
import importlib.metadata
import os
import sys
import types


def _resource_filename(package: str, resource_name: str) -> str:
    module = importlib.import_module(package)
    base = os.path.dirname(os.path.abspath(module.__file__))
    return os.path.join(base, resource_name) if resource_name else base


def _resource_stream(package: str, resource_name: str):
    return open(_resource_filename(package, resource_name), "rb")


def _resource_isdir(package: str, resource_name: str) -> bool:
    return os.path.isdir(_resource_filename(package, resource_name))


def _resource_listdir(package: str, resource_name: str) -> list:
    return os.listdir(_resource_filename(package, resource_name))


def _resource_exists(package: str, resource_name: str) -> bool:
    return os.path.exists(_resource_filename(package, resource_name))


def _resource_string(package: str, resource_name: str) -> bytes:
    return _resource_stream(package, resource_name).read()


class _DefaultProvider:
    """Minimal stand-in for pkg_resources.DefaultProvider."""

    def __init__(self, module):
        self.module = module

    def get_resource_filename(self, manager, resource_name):
        return _resource_filename(self.module.__name__, resource_name)

    def get_resource_stream(self, manager, resource_name):
        return _resource_stream(self.module.__name__, resource_name)

    def get_resource_string(self, manager, resource_name):
        return _resource_string(self.module.__name__, resource_name)

    def has_resource(self, resource_name):
        return _resource_exists(self.module.__name__, resource_name)

    def resource_isdir(self, resource_name):
        return _resource_isdir(self.module.__name__, resource_name)

    def resource_listdir(self, resource_name):
        return _resource_listdir(self.module.__name__, resource_name)


class _WorkingSet:
    """Iterable of installed distributions, like pkg_resources.working_set."""

    def __iter__(self):
        yield from importlib.metadata.distributions()


class _EntryPoint:
    """Minimal stand-in for pkg_resources.EntryPoint."""

    def __init__(self, target: str):
        self._target = target

    @classmethod
    def parse(cls, value: str) -> "_EntryPoint":
        _, target = value.split("=", maxsplit=1)
        return cls(target)

    def resolve(self):
        module_name, _, attr = self._target.partition(":")
        module = importlib.import_module(module_name)
        return getattr(module, attr) if attr else module


def _get_distribution(name: str):
    distribution = importlib.metadata.distribution(name)
    distribution.version = distribution.version  # noqa: B010 - attribute API
    return distribution


def _iter_entry_points(group: str):
    return iter(importlib.metadata.entry_points(group=group))


def _register_loader_type(loader_type, provider_class):
    # No package providers are registered in the legacy test environment.
    pass


try:
    import pkg_resources  # noqa: F401
except ModuleNotFoundError:
    _pkg_resources = types.ModuleType("pkg_resources")
    _pkg_resources.resource_filename = _resource_filename  # type: ignore[attr-defined]
    _pkg_resources.resource_stream = _resource_stream  # type: ignore[attr-defined]
    _pkg_resources.resource_isdir = _resource_isdir  # type: ignore[attr-defined]
    _pkg_resources.resource_listdir = _resource_listdir  # type: ignore[attr-defined]
    _pkg_resources.resource_exists = _resource_exists  # type: ignore[attr-defined]
    _pkg_resources.resource_string = _resource_string  # type: ignore[attr-defined]
    _pkg_resources.DefaultProvider = _DefaultProvider  # type: ignore[attr-defined]
    _pkg_resources.working_set = _WorkingSet()  # type: ignore[attr-defined]
    _pkg_resources.EntryPoint = _EntryPoint  # type: ignore[attr-defined]
    _pkg_resources.get_distribution = _get_distribution  # type: ignore[attr-defined]
    _pkg_resources.iter_entry_points = _iter_entry_points  # type: ignore[attr-defined]
    _pkg_resources.register_loader_type = _register_loader_type  # type: ignore[attr-defined]
    sys.modules["pkg_resources"] = _pkg_resources
