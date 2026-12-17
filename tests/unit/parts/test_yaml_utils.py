# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2022-2024 Canonical Ltd.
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


import io
import os
import pathlib
import re
import signal
import sys
import time
from pathlib import Path
from textwrap import dedent

import craft_application.errors
import pytest
from craft_parts import ProjectVar, ProjectVarInfo

from snapcraft import const, errors
from snapcraft.parts import yaml_utils


def test_yaml_load():
    assert yaml_utils.load(
        io.StringIO(
            dedent(
                """\
        base: core22
        entry:
            sub-entry:
              - list1
              - list2
        scalar: scalar-value
    """
            )
        )
    ) == {
        "base": "core22",
        "entry": {
            "sub-entry": ["list1", "list2"],
        },
        "scalar": "scalar-value",
    }


def test_yaml_load_duplicates_errors():
    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.load(
            io.StringIO(
                dedent(
                    """\
            base: core22
            entry: value1
            entry: value2
    """
                )
            )
        )

    assert str(raised.value) == dedent(
        """\
        snapcraft.yaml parsing error: while constructing a mapping
        found duplicate key 'entry'
          in "<file>", line 1, column 1"""
    )


def test_yaml_load_unhashable_errors():
    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.load(
            io.StringIO(
                dedent(
                    """\
            base: core22
            entry: {{value}}
    """
                )
            )
        )

    assert str(raised.value) == dedent(
        """\
        snapcraft.yaml parsing error: while constructing a mapping
          in "<file>", line 2, column 8
        found unhashable key
          in "<file>", line 2, column 9"""
    )


def test_yaml_load_build_base():
    assert yaml_utils.load(
        io.StringIO(
            dedent(
                """\
        base: foo
        build-base: core22
    """
            )
        )
    ) == {
        "base": "foo",
        "build-base": "core22",
    }


@pytest.mark.parametrize("base", const.ESM_BASES)
def test_yaml_load_esm_base(base):
    with pytest.raises(errors.MaintenanceBase):
        yaml_utils.load(
            io.StringIO(
                dedent(
                    f"""\
                    base: {base}
                    """
                )
            )
        )


def test_yaml_load_no_base():
    expected = re.escape("Project file has no base or build-base.")

    with pytest.raises(errors.MissingBase, match=expected):
        yaml_utils.load(
            io.StringIO(
                dedent(
                    """\
                    entry: foo
                    """
                )
            )
        )


def test_extract_parse_info():
    yaml_data = {
        "name": "foo",
        "parts": {"p1": {"plugin": "nil", "parse-info": "foo/metadata.xml"}, "p2": {}},
    }
    parse_info = yaml_utils.extract_parse_info(yaml_data)
    assert yaml_data == {"name": "foo", "parts": {"p1": {"plugin": "nil"}, "p2": {}}}
    assert parse_info == {"p1": "foo/metadata.xml"}


@pytest.fixture
def minimal_yaml_data():
    return {
        "name": "name",
        "base": "core22",
        "confinement": "strict",
        "grade": "devel",
        "version": "1.0",
        "summary": "summary",
        "description": "description",
        "parts": {"nil": {}},
    }


@pytest.mark.parametrize("key", ("build-packages", "build-snaps"))
@pytest.mark.parametrize("value", (["foo"], [{"on amd64": ["foo"]}]))
def test_apply_yaml_defines_root_packages(minimal_yaml_data, key, value):
    minimal_yaml_data[key] = value

    assert yaml_utils.apply_yaml(
        minimal_yaml_data, build_on="amd64", build_for="amd64"
    ) == {
        "name": "name",
        "base": "core22",
        "confinement": "strict",
        "grade": "devel",
        "version": "1.0",
        "summary": "summary",
        "description": "description",
        "architectures": [{"build-on": "amd64", "build-for": "amd64"}],
        "parts": {"nil": {}, "snapcraft/core": {"plugin": "nil", key: ["foo"]}},
    }


@pytest.mark.parametrize(
    ("build_for", "expected_assumes"),
    [
        pytest.param("amd64", ["snapd2.55.5"], id="other-arch"),
        pytest.param("riscv64", ["snapd2.55.5", "isa-riscv64-rva23"], id="target-arch"),
    ],
)
def test_apply_yaml_processes_assumes_grammar(
    minimal_yaml_data, build_for, expected_assumes
):
    minimal_yaml_data["assumes"] = [
        "snapd2.55.5",
        {"to riscv64": ["isa-riscv64-rva23"]},
    ]

    yaml_data = yaml_utils.apply_yaml(
        minimal_yaml_data, build_on="amd64", build_for=build_for
    )

    assert yaml_data["assumes"] == expected_assumes


def test_get_base(mocker):
    mock_get_effective_base = mocker.patch(
        "snapcraft.parts.yaml_utils.utils.get_effective_base",
        return_value="test-effective-base",
    )
    yaml = io.StringIO(
        dedent(
            """\
            name: test-name
            type: test-type
            base: test-base
            build-base: test-build-base
            """
        )
    )

    effective_base = yaml_utils.get_base(yaml)

    mock_get_effective_base.assert_called_with(
        base="test-base",
        build_base="test-build-base",
        name="test-name",
        project_type="test-type",
    )
    assert effective_base == "test-effective-base"


def test_get_base_from_yaml(mocker):
    mock_get_effective_base = mocker.patch(
        "snapcraft.parts.yaml_utils.utils.get_effective_base",
        return_value="test-effective-base",
    )
    yaml_dict = {
        "name": "test-name",
        "type": "test-type",
        "base": "test-base",
        "build-base": "test-build-base",
    }

    effective_base = yaml_utils.get_base_from_yaml(yaml_dict)

    mock_get_effective_base.assert_called_with(
        base="test-base",
        build_base="test-build-base",
        name="test-name",
        project_type="test-type",
    )
    assert effective_base == "test-effective-base"


@pytest.mark.parametrize("project", yaml_utils._SNAP_PROJECT_FILES)
@pytest.mark.parametrize("project_dir", [None, "test-project-dir"])
def test_get_snap_project(project, project_dir, new_dir):
    project_dir = pathlib.Path(project_dir) if project_dir else new_dir
    (project_dir / project.project_file).parent.mkdir(parents=True, exist_ok=True)
    (project_dir / project.project_file).touch()

    actual_project = yaml_utils.get_snap_project(project_dir)

    assert actual_project == project


@pytest.mark.parametrize("project_dir", [None, "test-project-dir"])
def test_get_snap_project_snap_not_a_directory(project_dir, new_dir):
    project_dir = pathlib.Path(project_dir) if project_dir else new_dir
    project_dir.mkdir(parents=True, exist_ok=True)
    (project_dir / "snap").touch()

    with pytest.raises(craft_application.errors.ProjectDirectoryTypeError) as raised:
        yaml_utils.get_snap_project(project_dir)

    assert "Given project directory path is not a directory:" in str(raised.value)


def _write_project_file(
    project_dir: pathlib.Path, project: yaml_utils._SnapProject
) -> None:
    path = project_dir / project.project_file
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("name: default\n", encoding="utf-8")


@pytest.mark.parametrize("project", yaml_utils._SNAP_PROJECT_FILES)
def test_get_snap_project_variant_sibling(project, new_dir, monkeypatch):
    """A snapcraft-<name>.yaml project variant replaces the default project file."""
    _write_project_file(new_dir, project)
    variant = project.project_file.parent / "snapcraft-fips.yaml"
    (new_dir / variant).write_text("name: fips\n", encoding="utf-8")
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", variant.as_posix())

    actual = yaml_utils.get_snap_project(new_dir)

    assert actual.project_file == variant
    assert actual.assets_dir == project.assets_dir


def test_get_snap_project_variant_filename_is_from_root(new_dir, monkeypatch):
    """A bare filename is a path from the project root."""
    project = yaml_utils._SNAP_PROJECT_FILES[2]
    _write_project_file(new_dir, project)
    variant = project.project_file.with_name("snapcraft-fips.yaml")
    (new_dir / variant).write_text("name: fips\n", encoding="utf-8")
    (new_dir / "snapcraft-fips.yaml").write_text("name: root\n", encoding="utf-8")
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", "snapcraft-fips.yaml")

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "same directory" in str(raised.value)


def test_get_snap_project_blank_project_file_is_unset(new_dir, monkeypatch):
    """A blank SNAPCRAFT_PROJECT_FILE keeps the default project file."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", "  ")

    assert yaml_utils.get_snap_project(new_dir) == project


@pytest.mark.parametrize("project", yaml_utils._SNAP_PROJECT_FILES)
def test_get_snap_project_explicit_default_file(project, new_dir, monkeypatch):
    """Each default project file can be selected by its path from the project root."""
    _write_project_file(new_dir, project)
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", project.project_file.as_posix())

    assert yaml_utils.get_snap_project(new_dir) == project


def test_get_snap_project_snapcraft_yaml_is_not_hidden_default(new_dir, monkeypatch):
    """``snapcraft.yaml`` does not select ``.snapcraft.yaml``."""
    project = yaml_utils._SNAP_PROJECT_FILES[3]
    _write_project_file(new_dir, project)
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", "snapcraft.yaml")

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert ".snapcraft.yaml" in str(raised.value)


@pytest.mark.parametrize(
    "selected",
    [
        "/tmp/snapcraft-fips.yaml",
        "../snapcraft-fips.yaml",
        "local/snapcraft-fips.yaml",
    ],
)
def test_get_snap_project_variant_wrong_directory(selected, new_dir, monkeypatch):
    """A path outside the default project file's directory is rejected."""
    project = yaml_utils._SNAP_PROJECT_FILES[2]
    _write_project_file(new_dir, project)
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", selected)

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "same directory" in str(raised.value)


def test_get_snap_project_variant_missing(new_dir, monkeypatch):
    """A project variant that is not on disk is reported as missing."""
    project = yaml_utils._SNAP_PROJECT_FILES[2]
    _write_project_file(new_dir, project)
    monkeypatch.setenv(
        "SNAPCRAFT_PROJECT_FILE",
        project.project_file.with_name("snapcraft-fips.yaml").as_posix(),
    )

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "does not exist" in str(raised.value)


def test_get_snap_project_variant_symlink_must_stay_beside_default(
    new_dir, monkeypatch
):
    """A symlink target outside the default project file's directory is rejected."""
    project = yaml_utils._SNAP_PROJECT_FILES[2]
    _write_project_file(new_dir, project)
    outside = new_dir / "outside.yaml"
    outside.write_text("name: outside\n", encoding="utf-8")
    link = new_dir / project.project_file.with_name("snapcraft-fips.yaml")
    link.symlink_to(outside)
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", link.relative_to(new_dir).as_posix())

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "same directory" in str(raised.value)


def test_get_snap_project_variant_symlink_in_directory(new_dir, monkeypatch):
    """A symlink to another file in the same directory is accepted."""
    project = yaml_utils._SNAP_PROJECT_FILES[2]
    _write_project_file(new_dir, project)
    target = new_dir / project.project_file.with_name("snapcraft-real.yaml")
    target.write_text("name: real\n", encoding="utf-8")
    link = new_dir / project.project_file.with_name("snapcraft-fips.yaml")
    link.symlink_to(target.name)
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", link.relative_to(new_dir).as_posix())

    actual = yaml_utils.get_snap_project(new_dir)

    assert actual.project_file == project.project_file.with_name("snapcraft-fips.yaml")
    assert actual.assets_dir == project.assets_dir


@pytest.fixture
def restore_project_file_env():
    """Restore ``SNAPCRAFT_PROJECT_FILE`` after a hook assigns it."""
    previous = os.environ.get("SNAPCRAFT_PROJECT_FILE")
    yield
    if previous is None:
        os.environ.pop("SNAPCRAFT_PROJECT_FILE", None)
    else:
        os.environ["SNAPCRAFT_PROJECT_FILE"] = previous


def _write_hook(project_dir: pathlib.Path, relative: str, script: str) -> pathlib.Path:
    path = project_dir / relative
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"#!/bin/sh\n{script}", encoding="utf-8")
    path.chmod(0o755)
    return path


def test_get_snap_project_without_hook_keeps_default(new_dir, restore_project_file_env):
    """No project-variant hook leaves the default project file in place."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)

    assert yaml_utils.get_snap_project(new_dir) == project


@pytest.mark.parametrize("project", yaml_utils._SNAP_PROJECT_FILES)
def test_get_snap_project_hook_beside_default(
    project, new_dir, restore_project_file_env
):
    """The project-variant hook beside the default project file selects the variant."""
    _write_project_file(new_dir, project)
    variant = project.project_file.with_name("snapcraft-fips.yaml")
    (new_dir / variant).write_text("name: fips\n", encoding="utf-8")
    hook = project.project_file.parent / "project-variant"
    _write_hook(new_dir, hook.as_posix(), f"printf '%s\\n' {variant.as_posix()}\n")
    _write_hook(new_dir, "hooks/project-variant", "exit 1\n")

    actual = yaml_utils.get_snap_project(new_dir)

    assert actual.project_file == variant
    assert actual.assets_dir == project.assets_dir
    assert os.environ["SNAPCRAFT_PROJECT_FILE"] == variant.as_posix()


def test_get_snap_project_set_variable_skips_hook(
    new_dir, monkeypatch, restore_project_file_env
):
    """A set SNAPCRAFT_PROJECT_FILE skips the project-variant hook."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    variant = new_dir / "snapcraft-fips.yaml"
    variant.write_text("name: fips\n", encoding="utf-8")
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", "snapcraft-fips.yaml")
    _write_hook(new_dir, "project-variant", "touch hook-ran\nexit 1\n")

    actual = yaml_utils.get_snap_project(new_dir)

    assert actual.project_file == pathlib.Path("snapcraft-fips.yaml")
    assert not (new_dir / "hook-ran").exists()


def test_get_snap_project_run_hook_false_keeps_default(
    new_dir, restore_project_file_env
):
    """run_hook false does not execute project-variant."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(new_dir, "project-variant", "touch hook-ran\nexit 1\n")

    assert yaml_utils.get_snap_project(new_dir, run_hook=False) == project
    assert not (new_dir / "hook-ran").exists()
    assert "SNAPCRAFT_PROJECT_FILE" not in os.environ


def test_get_snap_project_hook_selects_default_file(
    new_dir, emitter, restore_project_file_env
):
    """The hook may print the default project file."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(new_dir, "project-variant", "printf '%s\\n' snapcraft.yaml\n")

    assert yaml_utils.get_snap_project(new_dir) == project
    assert all(interaction[0] != "warning" for interaction in emitter.interactions)


def test_get_snap_project_hook_selects_build_aux_variant(
    new_dir, restore_project_file_env
):
    """A hook may print a project variant beside build-aux/snap/snapcraft.yaml."""
    project = yaml_utils._SNAP_PROJECT_FILES[2]
    _write_project_file(new_dir, project)
    variant = project.project_file.with_name("snapcraft-fips.yaml")
    (new_dir / variant).write_text("name: fips\n", encoding="utf-8")
    _write_hook(
        new_dir,
        "build-aux/snap/project-variant",
        "printf '%s\\n' build-aux/snap/snapcraft-fips.yaml\n",
    )

    actual = yaml_utils.get_snap_project(new_dir)

    assert actual.project_file == variant
    assert actual.assets_dir == project.assets_dir
    assert os.environ["SNAPCRAFT_PROJECT_FILE"] == variant.as_posix()


@pytest.mark.parametrize("printed", ["snapcraft-fips.yaml", "../snapcraft-fips.yaml"])
def test_get_snap_project_hook_bad_path_names_the_hook(
    printed, new_dir, restore_project_file_env
):
    """A rejected hook path is described as hook output."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(new_dir, "project-variant", f"printf '%s\\n' {printed}\n")

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    message = str(raised.value)
    assert "hook printed" in message
    assert "SNAPCRAFT_PROJECT_FILE" not in message
    assert "SNAPCRAFT_PROJECT_FILE" not in os.environ


def test_get_snap_project_unreadable_variant(
    new_dir, monkeypatch, restore_project_file_env
):
    """An unreadable project variant is a SnapcraftError, not PermissionError."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    (new_dir / "snapcraft-fips.yaml").write_text("name: fips\n", encoding="utf-8")
    _write_hook(new_dir, "project-variant", "printf '%s\\n' snapcraft.yaml\n")
    real_read_bytes = Path.read_bytes

    def fail_variant(self: Path) -> bytes:
        if self.name == "snapcraft-fips.yaml":
            raise PermissionError(13, "Permission denied")
        return real_read_bytes(self)

    monkeypatch.setattr(Path, "read_bytes", fail_variant)

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert not isinstance(raised.value, PermissionError)
    assert "snapcraft-fips.yaml" in str(raised.value)
    assert "Permission denied" in str(raised.value)


def test_get_snap_project_hook_runs_once(new_dir, restore_project_file_env):
    """A later lookup reads SNAPCRAFT_PROJECT_FILE and does not run the hook again."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    (new_dir / "snapcraft-fips.yaml").write_text("name: fips\n", encoding="utf-8")
    hook = _write_hook(
        new_dir,
        "project-variant",
        "printf '%s\\n' snapcraft-fips.yaml\n",
    )

    first = yaml_utils.get_snap_project(new_dir)
    hook.unlink()
    second = yaml_utils.get_snap_project(new_dir)

    assert (
        first.project_file == second.project_file == pathlib.Path("snapcraft-fips.yaml")
    )


@pytest.mark.parametrize("mutated", ["snapcraft-fips.yaml", "snapcraft-other.yaml"])
def test_get_snap_project_hook_rejects_changed_variant(
    mutated, new_dir, restore_project_file_env
):
    """The hook fails when a project variant's bytes change."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    for name in ("snapcraft-fips.yaml", "snapcraft-other.yaml"):
        (new_dir / name).write_text(f"name: {name}\n", encoding="utf-8")
    _write_hook(
        new_dir,
        "project-variant",
        f"printf '%s\\n' '# changed' >> {mutated}\n"
        "printf '%s\\n' snapcraft-fips.yaml\n",
    )

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "changed" in str(raised.value)
    assert "SNAPCRAFT_PROJECT_FILE" not in os.environ


def test_get_snap_project_hook_rejects_symlink_outside_project(
    new_dir, restore_project_file_env
):
    """A project-variant hook that resolves outside the project is rejected."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    outside = new_dir.parent / "outside-project-variant"
    outside.write_text("#!/bin/sh\nprintf '%s\\n' snapcraft.yaml\n", encoding="utf-8")
    outside.chmod(0o755)
    link = new_dir / "project-variant"
    link.symlink_to(outside)

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "inside the project" in str(raised.value)


def test_get_snap_project_hook_accepts_symlink_inside_project(
    new_dir, restore_project_file_env
):
    """A project-variant hook may be a symlink to a file inside the project."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(new_dir, "real-variant", "printf '%s\\n' snapcraft.yaml\n")
    link = new_dir / "project-variant"
    link.symlink_to("real-variant")

    assert yaml_utils.get_snap_project(new_dir) == project


def test_get_snap_project_hook_rejects_extra_stdout(new_dir, restore_project_file_env):
    """The hook fails when it prints more than one path."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "printf '%s\\n' snapcraft.yaml\nprintf '%s\\n' extra\n",
    )

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "one path" in str(raised.value)


def test_get_snap_project_hook_rejects_long_stdout(
    new_dir, monkeypatch, restore_project_file_env
):
    """A path longer than the stdout limit is rejected, not truncated."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    monkeypatch.setattr(yaml_utils, "_HOOK_STDOUT_LIMIT", 8)
    _write_hook(new_dir, "project-variant", "printf '%s\\n' snapcraft.yaml\n")

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "one path" in str(raised.value)


def test_get_snap_project_hook_drains_large_stdout(new_dir, restore_project_file_env):
    """A large stdout stream is drained and rejected without stalling."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "dd if=/dev/zero bs=1024 count=512 status=none\n",
    )
    started = time.monotonic()

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert time.monotonic() - started < 5
    assert "one path" in str(raised.value)


def test_get_snap_project_hook_bounds_stderr(
    new_dir, monkeypatch, restore_project_file_env
):
    """A failed hook keeps the tail of its standard error."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    monkeypatch.setattr(yaml_utils, "_HOOK_STDERR_TAIL", 32)
    _write_hook(
        new_dir,
        "project-variant",
        "printf '%s' 'HEAD-MARKER-' >&2\n"
        "printf '%s' 'xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx' >&2\n"
        "printf '%s' '-TAIL-MARKER' >&2\n"
        "exit 1\n",
    )

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert raised.value.details is not None
    assert "TAIL-MARKER" in raised.value.details
    assert "HEAD-MARKER" not in raised.value.details
    assert len(raised.value.details.encode()) <= 32


def test_get_snap_project_hook_does_not_block_on_stderr(
    new_dir, monkeypatch, restore_project_file_env
):
    """A blocked Snapcraft stderr does not stall reading the hook."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "printf '%s\\n' 'hook warning' >&2\nprintf '%s\\n' snapcraft.yaml\n",
    )

    def blocked_write(data: bytes) -> int:
        raise AssertionError("hook output was written to stderr")

    monkeypatch.setattr(sys.stderr.buffer, "write", blocked_write)
    monkeypatch.setattr(sys.stderr.buffer, "flush", lambda: None)

    assert yaml_utils.get_snap_project(new_dir) == project


def test_get_snap_project_hook_includes_stderr(new_dir, restore_project_file_env):
    """A failed hook's standard error is included in the build error."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "printf '%s\\n' 'variant missing' >&2\nexit 1\n",
    )

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert raised.value.details is not None
    assert "variant missing" in raised.value.details


def test_get_snap_project_hook_stderr_does_not_fail(new_dir, restore_project_file_env):
    """Standard error from a successful hook does not fail the lookup."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "printf '%s\\n' warning >&2\nprintf '%s\\n' snapcraft.yaml\n",
    )

    assert yaml_utils.get_snap_project(new_dir) == project


def test_get_snap_project_hook_rejects_nonzero(new_dir, restore_project_file_env):
    """A non-zero project-variant hook fails the lookup."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(new_dir, "project-variant", "exit 1\n")

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "exit code 1" in str(raised.value)


def test_get_snap_project_hook_rejects_timeout(
    new_dir, monkeypatch, restore_project_file_env
):
    """The project-variant hook fails when it exceeds its time limit."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    monkeypatch.setattr(yaml_utils, "_PROJECT_VARIANT_HOOK_TIMEOUT", 0.2)
    _write_hook(new_dir, "project-variant", "sleep 30\n")

    with pytest.raises(errors.SnapcraftError) as raised:
        yaml_utils.get_snap_project(new_dir)

    assert "timed out" in str(raised.value)


def test_get_snap_project_hook_stops_background_child(
    new_dir, emitter, restore_project_file_env
):
    """A child left in the hook's process group is stopped."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "sleep 30 &\nprintf '%s\\n' snapcraft.yaml\n",
    )
    started = time.monotonic()

    assert yaml_utils.get_snap_project(new_dir) == project

    assert time.monotonic() - started < 5
    emitter.assert_warning(
        "The project-variant hook left a child running. Snapcraft stopped it."
    )


def test_get_snap_project_hook_warns_about_detached_child(
    new_dir, emitter, restore_project_file_env
):
    """A child that left the process group does not stall the lookup."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "setsid sh -c 'echo $$ > child.pid; exec sleep 30' &\n"
        "while [ ! -s child.pid ]; do :; done\n"
        "printf '%s\\n' snapcraft.yaml\n",
    )
    started = time.monotonic()
    try:
        assert yaml_utils.get_snap_project(new_dir) == project
        assert time.monotonic() - started < 5
        emitter.assert_warning(
            "The project-variant hook left a process running. "
            "Snapcraft did not wait for it."
        )
    finally:
        pid_file = new_dir / "child.pid"
        if pid_file.exists():
            os.kill(int(pid_file.read_text()), signal.SIGKILL)


def test_get_snap_project_hook_stops_writing_child(
    new_dir, emitter, restore_project_file_env
):
    """A child that keeps writing is stopped instead of holding the pipes open."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "yes >&2 &\nprintf '%s\\n' snapcraft.yaml\n",
    )
    started = time.monotonic()

    assert yaml_utils.get_snap_project(new_dir) == project

    assert time.monotonic() - started < 5
    emitter.assert_warning(
        "The project-variant hook left a child running. Snapcraft stopped it."
    )


def test_get_snap_project_hook_does_not_wait_for_detached_writer(
    new_dir, emitter, restore_project_file_env
):
    """A detached child that keeps writing does not hold the lookup open."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(
        new_dir,
        "project-variant",
        "setsid sh -c 'echo $$ > child.pid; exec yes >&2' &\n"
        "while [ ! -s child.pid ]; do :; done\n"
        "printf '%s\\n' snapcraft.yaml\n",
    )
    started = time.monotonic()
    try:
        assert yaml_utils.get_snap_project(new_dir) == project
        assert time.monotonic() - started < 5
        emitter.assert_warning(
            "The project-variant hook left a process running. "
            "Snapcraft did not wait for it."
        )
    finally:
        pid_file = new_dir / "child.pid"
        if pid_file.exists():
            try:
                os.kill(int(pid_file.read_text()), signal.SIGKILL)
            except ProcessLookupError:
                pass


def test_get_snap_project_hook_rejects_nul(new_dir, restore_project_file_env):
    """A null byte in the printed path is a SnapcraftError."""
    project = yaml_utils._SNAP_PROJECT_FILES[0]
    _write_project_file(new_dir, project)
    _write_hook(new_dir, "project-variant", "printf 'snapcraft-\\000fips.yaml\\n'\n")

    with pytest.raises(errors.SnapcraftError, match="one path"):
        yaml_utils.get_snap_project(new_dir)


@pytest.mark.parametrize(
    ("data", "expected"),
    [
        pytest.param(
            {},
            ProjectVarInfo.unmarshal(
                {
                    "version": ProjectVar().marshal(),
                    "grade": ProjectVar().marshal(),
                }
            ),
            id="minimal",
        ),
        pytest.param(
            {
                "version": "1.0",
                "grade": "stable",
                "adopt-info": "part1",
                "components": {
                    "my-component": {
                        "version": "2.0",
                        "adopt-info": "part2",
                    },
                    "your-component": {
                        "version": "3.0",
                        "adopt-info": "part3",
                    },
                },
            },
            ProjectVarInfo.unmarshal(
                {
                    "version": ProjectVar(
                        value="1.0",
                        part_name="part1",
                    ).marshal(),
                    "grade": ProjectVar(
                        value="stable",
                        part_name="part1",
                    ).marshal(),
                    "components": {
                        "my-component": {
                            "version": ProjectVar(
                                value="2.0",
                                part_name="part2",
                            ).marshal(),
                        },
                        "your-component": {
                            "version": ProjectVar(
                                value="3.0",
                                part_name="part3",
                            ).marshal(),
                        },
                    },
                }
            ),
            id="complex",
        ),
    ],
)
def test_create_project_vars(data, expected):
    """Create a minimal project var."""
    project_vars = yaml_utils.create_project_vars(
        {
            "name": "name",
            "base": "core22",
            "confinement": "strict",
            "summary": "summary",
            "description": "description",
            "parts": {"nil": {}},
            **data,
        }
    )

    assert project_vars == expected
