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

"""Grammar processor."""

from typing import Any

from craft_grammar import GrammarProcessor
from craft_grammar.errors import GrammarSyntaxError

from snapcraft import errors

_KEYS = [
    "source",
    "build-environment",
    "build-packages",
    "stage-packages",
    "build-snaps",
    "stage-snaps",
]

_SCALAR_VALUES = ["source"]


def process_part(
    *, part_yaml_data: dict[str, Any], processor: GrammarProcessor
) -> dict[str, Any]:
    """Process grammar for a given part."""
    existing_keys = (key for key in _KEYS if key in part_yaml_data)

    for key in existing_keys:
        unprocessed_grammar = part_yaml_data[key]

        if key in _SCALAR_VALUES and isinstance(unprocessed_grammar, str):
            unprocessed_grammar = [unprocessed_grammar]

        processed_grammar: list[Any] | None = processor.process(
            grammar=unprocessed_grammar
        )

        if key in _SCALAR_VALUES and isinstance(processed_grammar, list):
            if processed_grammar:
                processed_grammar = processed_grammar[0]
            else:
                processed_grammar = None
        part_yaml_data[key] = processed_grammar

    return part_yaml_data


def process_parts(
    *, parts_yaml_data: dict[str, Any], arch: str, target_arch: str
) -> dict[str, Any]:
    """Process grammar for parts.

    :param yaml_data: unprocessed snapcraft.yaml.
    :returns: process snapcraft.yaml.
    """
    processor = GrammarProcessor(arch=arch, target_arch=target_arch)

    for part in parts_yaml_data.values():
        process_part(part_yaml_data=part, processor=processor)

    return parts_yaml_data


def process_assumes(*, assumes: Any, arch: str, target_arch: str) -> Any:
    """Process grammar for the root-level 'assumes' key.

    :param assumes: The unprocessed 'assumes' data.
    :param arch: Architecture the project builds on.
    :param target_arch: Architecture the project builds for.

    :returns: The processed assumes data.
    """
    # Only a list of strings and grammar clauses can contain grammar.
    # Anything else is returned as-is so that project validation reports it.
    if not isinstance(assumes, list) or not all(
        isinstance(item, str | dict) for item in assumes
    ):
        return assumes

    processor = GrammarProcessor(arch=arch, target_arch=target_arch)

    try:
        return processor.process(grammar=assumes)
    except GrammarSyntaxError as err:
        raise errors.ProjectValidationError(
            f"Invalid grammar syntax while processing 'assumes': {err}"
        ) from err


def process_package_repositories(
    *, package_repositories: Any, arch: str, target_arch: str
) -> Any:
    """Process grammar for the root-level 'package-repositories' key.

    :param package_repositories: The unprocessed 'package-repositories' data.
    :param arch: Architecture the project builds on.
    :param target_arch: Architecture the project builds for.

    :returns: The processed package repositories data.
    """
    # Repositories and grammar clauses are both dicts. Anything else is returned
    # as-is so that project validation reports it.
    if not isinstance(package_repositories, list) or not all(
        isinstance(item, dict) for item in package_repositories
    ):
        return package_repositories

    processor = GrammarProcessor(arch=arch, target_arch=target_arch)

    try:
        return processor.process(grammar=package_repositories)
    except GrammarSyntaxError as err:
        raise errors.ProjectValidationError(
            f"Invalid grammar syntax while processing 'package-repositories': {err}"
        ) from err
