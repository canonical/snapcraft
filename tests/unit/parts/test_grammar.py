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

"""Grammar processor tests."""

from collections import namedtuple

import pytest
from craft_grammar import GrammarProcessor

from snapcraft import errors
from snapcraft.parts.grammar import (
    process_assumes,
    process_package_repositories,
    process_part,
    process_parts,
)

_PROCESSOR = GrammarProcessor(
    arch="amd64",
    target_arch="amd64",
    checker=lambda x: x == x,  # noqa: PLR0124 (comparison-with-itself)
)
GrammarEntry = namedtuple("GrammarEntry", ["value", "expected"])

GRAMMAR_SCALAR_ENTRIES = [
    # no grammar.
    GrammarEntry("entry", "entry"),
    # on arch match.
    GrammarEntry([{"on amd64": "entry"}], "entry"),
    # on else match.
    GrammarEntry([{"on arm64": "entry"}, {"else": "else-entry"}], "else-entry"),
    # on other-arch no else.
    GrammarEntry([{"on arm64": "entry"}], None),
    # TODO: on <arch> to <target-arch> match
]


@pytest.mark.parametrize("grammar_entry", GRAMMAR_SCALAR_ENTRIES)
@pytest.mark.parametrize("key", ["source"])
def test_scalar_values(key, grammar_entry):
    part_yaml_data = {key: grammar_entry.value}

    value = process_part(part_yaml_data=part_yaml_data, processor=_PROCESSOR)

    expected = {key: grammar_entry.expected}
    assert value == expected


GRAMMAR_LIST_ENTRIES = [
    # no grammar.
    GrammarEntry(["entry"], ["entry"]),
    # on arch match.
    GrammarEntry([{"on amd64": ["entry"]}], ["entry"]),
    # on else match.
    GrammarEntry([{"on arm64": ["entry"]}, {"else": ["else-entry"]}], ["else-entry"]),
    # on other-arch no else.
    GrammarEntry([{"on arm64": ["entry"]}], []),
    # TODO: on <arch> to <target-arch> match
]


@pytest.mark.parametrize("grammar_entry", GRAMMAR_LIST_ENTRIES)
@pytest.mark.parametrize(
    "key",
    [
        "build-environment",
        "build-packages",
        "stage-packages",
        "build-snaps",
        "stage-snaps",
    ],
)
def test_list_values(key, grammar_entry):
    part_yaml_data = {key: grammar_entry.value}

    value = process_part(part_yaml_data=part_yaml_data, processor=_PROCESSOR)

    expected = {key: grammar_entry.expected}
    assert value == expected


def test_process_grammar():
    assert process_parts(
        parts_yaml_data={
            "no-grammar": {
                "source": "source-foo",
                "build-environment": ["env-foo"],
                "build-packages": ["build-pkg-foo"],
                "stage-packages": ["stage-pkg-foo"],
                "build-snaps": ["build-snap-foo"],
                "stage-snaps": ["stage-snap-foo"],
            },
            "grammar": {
                "source": [
                    {
                        "on amd64": "source-foo",
                    },
                ],
                "build-environment": [
                    {
                        "on amd64": ["env-foo"],
                    },
                ],
                "build-packages": [
                    {
                        "on amd64": ["build-pkg-foo"],
                    },
                ],
                "stage-packages": [
                    {
                        "on amd64": ["stage-pkg-foo"],
                    },
                ],
                "build-snaps": [
                    {
                        "on amd64": ["build-snap-foo"],
                    },
                ],
                "stage-snaps": [
                    {
                        "on amd64": ["stage-snap-foo"],
                    },
                ],
            },
        },
        arch="amd64",
        target_arch="amd64",
    ) == {
        "no-grammar": {
            "source": "source-foo",
            "build-environment": ["env-foo"],
            "build-packages": ["build-pkg-foo"],
            "stage-packages": ["stage-pkg-foo"],
            "build-snaps": ["build-snap-foo"],
            "stage-snaps": ["stage-snap-foo"],
        },
        "grammar": {
            "source": "source-foo",
            "build-environment": ["env-foo"],
            "build-packages": ["build-pkg-foo"],
            "stage-packages": ["stage-pkg-foo"],
            "build-snaps": ["build-snap-foo"],
            "stage-snaps": ["stage-snap-foo"],
        },
    }


@pytest.mark.parametrize(
    ("assumes", "expected"),
    [
        pytest.param(["snapd2.55.5"], ["snapd2.55.5"], id="no-grammar"),
        pytest.param([], [], id="empty-list"),
        pytest.param([{"on amd64": ["feature"]}], ["feature"], id="on-build-on-match"),
        pytest.param([{"on riscv64": ["feature"]}], [], id="on-build-on-no-match"),
        pytest.param(
            [{"on riscv64": ["feature"]}, {"else": ["else-feature"]}],
            ["else-feature"],
            id="on-no-match-with-else",
        ),
        pytest.param(
            [{"to riscv64": ["isa-riscv64-rva23"]}],
            ["isa-riscv64-rva23"],
            id="to-target-match",
        ),
        pytest.param([{"to amd64": ["feature"]}], [], id="to-target-no-match"),
        pytest.param(
            [{"on amd64 to riscv64": ["feature"]}],
            ["feature"],
            id="on-to-match",
        ),
        pytest.param(
            [{"on riscv64 to riscv64": ["feature"]}],
            [],
            id="on-to-no-match",
        ),
        pytest.param(
            [
                "snapd2.55.5",
                {"to riscv64": ["isa-riscv64-rva23"]},
                {"else": ["snapd2.100"]},
            ],
            ["snapd2.55.5", "isa-riscv64-rva23"],
            id="strings-with-grammar-clauses",
        ),
    ],
)
def test_process_assumes(assumes, expected):
    assert (
        process_assumes(assumes=assumes, arch="amd64", target_arch="riscv64")
        == expected
    )


@pytest.mark.parametrize(
    "assumes",
    [
        pytest.param("snapd2.55.5", id="not-a-list"),
        pytest.param([42], id="non-string-item"),
        pytest.param(["snapd2.55.5", 42], id="mixed-invalid-items"),
    ],
)
def test_process_assumes_without_grammar(assumes):
    assert (
        process_assumes(assumes=assumes, arch="amd64", target_arch="amd64") == assumes
    )


def test_process_assumes_invalid_grammar():
    with pytest.raises(
        errors.ProjectValidationError,
        match="Invalid grammar syntax while processing 'assumes'",
    ):
        process_assumes(
            assumes=[{"else": ["feature"]}], arch="amd64", target_arch="amd64"
        )


_PPA_REPO = {"type": "apt", "ppa": "snappy-dev/snapcraft-daily"}
_PORTS_REPO = {
    "type": "apt",
    "architectures": ["$CRAFT_ARCH_BUILD_FOR"],
    "formats": ["deb", "deb-src"],
    "components": ["main"],
    "suites": ["resolute", "resolute-updates"],
    "key-id": "F6ECB3762474EDA9D21B7022871920D1991BC93C",
    "url": "http://ports.ubuntu.com/ubuntu-ports",
}


@pytest.mark.parametrize(
    ("package_repositories", "expected"),
    [
        pytest.param([_PPA_REPO], [_PPA_REPO], id="no-grammar"),
        pytest.param([], [], id="empty-list"),
        pytest.param(
            [{"on amd64": [_PORTS_REPO]}], [_PORTS_REPO], id="on-build-on-match"
        ),
        pytest.param([{"on riscv64": [_PORTS_REPO]}], [], id="on-build-on-no-match"),
        pytest.param(
            [{"on riscv64": [_PORTS_REPO]}, {"else": [_PPA_REPO]}],
            [_PPA_REPO],
            id="on-no-match-with-else",
        ),
        pytest.param(
            [{"to riscv64": [_PORTS_REPO]}], [_PORTS_REPO], id="to-target-match"
        ),
        pytest.param([{"to amd64": [_PORTS_REPO]}], [], id="to-target-no-match"),
        pytest.param(
            [{"on amd64 to riscv64": [_PORTS_REPO]}],
            [_PORTS_REPO],
            id="on-to-match",
        ),
        pytest.param(
            [{"on riscv64 to riscv64": [_PORTS_REPO]}], [], id="on-to-no-match"
        ),
        pytest.param(
            [
                _PPA_REPO,
                {"to riscv64": [_PORTS_REPO]},
                {"else": [{"type": "apt", "ppa": "other/ppa"}]},
            ],
            [_PPA_REPO, _PORTS_REPO],
            id="repositories-with-grammar-clauses",
        ),
    ],
)
def test_process_package_repositories(package_repositories, expected):
    assert (
        process_package_repositories(
            package_repositories=package_repositories,
            arch="amd64",
            target_arch="riscv64",
        )
        == expected
    )


@pytest.mark.parametrize(
    "package_repositories",
    [
        pytest.param(_PPA_REPO, id="not-a-list"),
        pytest.param(["ppa:snappy-dev/snapcraft-daily"], id="non-dict-item"),
        pytest.param([_PPA_REPO, 42], id="mixed-invalid-items"),
    ],
)
def test_process_package_repositories_without_grammar(package_repositories):
    assert (
        process_package_repositories(
            package_repositories=package_repositories,
            arch="amd64",
            target_arch="amd64",
        )
        == package_repositories
    )


def test_process_package_repositories_invalid_grammar():
    with pytest.raises(
        errors.ProjectValidationError,
        match="Invalid grammar syntax while processing 'package-repositories'",
    ):
        process_package_repositories(
            package_repositories=[{"else": [_PPA_REPO]}],
            arch="amd64",
            target_arch="amd64",
        )
