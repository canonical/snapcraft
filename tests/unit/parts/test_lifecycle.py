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

import argparse
import re
import shutil
import textwrap
from datetime import datetime
from pathlib import Path
from unittest.mock import ANY, Mock, PropertyMock, call

import craft_application.errors
import craft_parts
import pydantic
import pytest
import yaml
from craft_cli import EmitterMode, emit
from craft_cli.pytest_plugin import raises_craft_error
from craft_parts import (
    Action,
    Features,
    ProjectInfo,
    ProjectVar,
    ProjectVarInfo,
    Step,
    callbacks,
)
from craft_platforms import DebianArchitecture
from craft_providers.bases.ubuntu import BuilddBaseAlias

from snapcraft import errors
from snapcraft.elf import ElfFile
from snapcraft.models import MANDATORY_ADOPTABLE_FIELDS, Project
from snapcraft.parts import lifecycle as parts_lifecycle
from snapcraft.parts import set_global_environment, yaml_utils
from snapcraft.parts.plugins import KernelPlugin
from snapcraft.parts.update_metadata import update_project_metadata

_SNAPCRAFT_YAML_FILENAMES = [
    "snap/snapcraft.yaml",
    "build-aux/snap/snapcraft.yaml",
    "snapcraft.yaml",
    ".snapcraft.yaml",
]


@pytest.fixture(autouse=True)
def disable_install(mocker):
    mocker.patch("craft_parts.packages.deb.Ubuntu.install_packages")
    mocker.patch("craft_parts.packages.snaps.install_snaps")


@pytest.fixture(autouse=True)
def unregister_callbacks(mocker):
    callbacks.unregister_all()


@pytest.fixture(autouse=True)
def disable_getxattrs(mocker):
    mocker.patch("os.getxattr", new=lambda x, y: b"pkg")


@pytest.fixture
def project_vars(mocker):
    yield mocker.patch(
        "snapcraft.parts.PartsLifecycle.project_vars",
        new_callable=PropertyMock,
        return_value={"version": "0.1", "grade": "stable"},
    )


@pytest.fixture()
def mock_provider(mocker, mock_instance, fake_provider):
    _mock_provider = Mock(wraps=fake_provider)
    mocker.patch(
        "snapcraft.parts.lifecycle.providers.get_provider", return_value=_mock_provider
    )
    yield _mock_provider


@pytest.fixture()
def mock_get_instance_name(mocker):
    yield mocker.patch(
        "snapcraft.parts.lifecycle.providers.get_instance_name",
        return_value="test-instance-name",
    )


@pytest.fixture
def stub_component_data():
    """Returns data for two components named `foo` and `bar-baz`."""
    data = {
        "type": "test",
        "summary": "test summary",
        "description": "test description",
        "version": "1.0",
    }

    return {"foo": data, "bar-baz": data}


def test_config_not_found(new_dir):
    """If snapcraft.yaml is not found, raise an error."""
    with raises_craft_error(
        craft_application.errors.ProjectFileMissingError,
        match=re.escape(
            f"Project file 'snapcraft.yaml' not found in {str(new_dir)!r}."
        ),
        resolution=re.escape("Ensure the project file exists."),
    ):
        parts_lifecycle.run("pull", argparse.Namespace())


def test_config_loading_error(new_dir, mocker, snapcraft_yaml):
    """Catch OSErrors when loading snapcraft.yaml"""
    mocker.patch(
        "builtins.open",
        side_effect=OSError(2, "test-message", "test-filename"),
    )
    snapcraft_yaml(base="core22")
    with pytest.raises(errors.SnapcraftError) as raised:
        parts_lifecycle.run("pull", argparse.Namespace())

    assert str(raised.value) == ("test-message: 'test-filename'.")


@pytest.mark.parametrize("filename", _SNAPCRAFT_YAML_FILENAMES)
def test_snapcraft_yaml_load(new_dir, snapcraft_yaml, filename, mocker):
    """Snapcraft.yaml should be parsed as a valid yaml file."""
    yaml_data = snapcraft_yaml(base="core22", filename=filename)
    run_command_mock = mocker.patch("snapcraft.parts.lifecycle._run_command")
    mocker.patch("snapcraft.utils.get_parallel_build_count", return_value=5)

    parts_lifecycle.run(
        "pull",
        argparse.Namespace(
            parts=["part1"],
            destructive_mode=True,
            use_lxd=False,
            provider=None,
            enable_manifest=False,
            manifest_image_information=None,
            bind_ssh=False,
            ua_token=None,
            build_for=None,
        ),
    )

    arch = DebianArchitecture.from_host().value
    applied_yaml = yaml_utils.apply_yaml(yaml_data, arch, arch)
    project = Project.unmarshal(applied_yaml)

    if filename == "build-aux/snap/snapcraft.yaml":
        assets_dir = Path("build-aux/snap")
    else:
        assets_dir = Path("snap")

    assert run_command_mock.mock_calls == [
        call(
            "pull",
            project=project,
            parse_info={},
            assets_dir=assets_dir,
            parallel_build_count=5,
            start_time=mocker.ANY,
            parsed_args=argparse.Namespace(
                parts=["part1"],
                destructive_mode=True,
                use_lxd=False,
                provider=None,
                enable_manifest=False,
                manifest_image_information=None,
                bind_ssh=False,
                ua_token=None,
                build_for=None,
            ),
        ),
    ]


def _generate_manifest(new_dir, mocker) -> Path:
    prime = new_dir / "prime"
    (prime / "snap").mkdir(parents=True)
    lifecycle = Mock()
    lifecycle.prime_dir = prime
    lifecycle.get_primed_stage_packages.return_value = []
    mocker.patch("snapcraft.parts.lifecycle.manifest.write")
    project_model = Mock()
    project_model.parts = {}
    project_model.get_build_for.return_value = "amd64"
    parts_lifecycle._generate_manifest(
        project_model,
        lifecycle=lifecycle,
        start_time=datetime.now(),
        parsed_args=argparse.Namespace(manifest_image_information=None),
    )
    return prime / "snap" / "snapcraft.yaml"


@pytest.mark.parametrize("project", yaml_utils._SNAP_PROJECT_FILES)
def test_generate_manifest_packs_variant_as_snapcraft_yaml(
    project, new_dir, mocker, monkeypatch
):
    """A project variant is packed as snap/snapcraft.yaml."""
    default = new_dir / project.project_file
    default.parent.mkdir(parents=True, exist_ok=True)
    default.write_text("name: default\n", encoding="utf-8")
    variant = default.with_name("snapcraft-fips.yaml")
    variant.write_text("name: fips\n", encoding="utf-8")
    monkeypatch.setenv(
        "SNAPCRAFT_PROJECT_FILE", variant.relative_to(new_dir).as_posix()
    )

    packed = _generate_manifest(new_dir, mocker)

    assert packed.read_text(encoding="utf-8") == "name: fips\n"
    assert not (packed.parent / "snapcraft-fips.yaml").exists()


def test_generate_manifest_packs_hidden_default_as_snapcraft_yaml(
    new_dir, mocker, monkeypatch
):
    """``.snapcraft.yaml`` is packed as snap/snapcraft.yaml."""
    monkeypatch.delenv("SNAPCRAFT_PROJECT_FILE", raising=False)
    hidden = new_dir / ".snapcraft.yaml"
    hidden.write_text("name: hidden\n", encoding="utf-8")

    packed = _generate_manifest(new_dir, mocker)

    assert packed.read_text(encoding="utf-8") == "name: hidden\n"
    assert not (packed.parent / ".snapcraft.yaml").exists()


def _core22_project() -> Project:
    return Project.unmarshal(
        {
            "name": "mytest",
            "version": "0.1",
            "summary": "Just some test data",
            "description": "This is just some test data.",
            "grade": "stable",
            "confinement": "strict",
            "base": "core22",
            "parts": {"part1": {"plugin": "nil"}},
        }
    )


def _write_manifest(new_dir) -> Path:
    lifecycle = Mock()
    lifecycle.prime_dir = new_dir / "prime"
    lifecycle.get_part_pull_assets.return_value = None
    lifecycle.get_primed_stage_packages.return_value = []
    parts_lifecycle._generate_manifest(
        _core22_project(),
        lifecycle=lifecycle,
        start_time=datetime.now(),
        parsed_args=argparse.Namespace(manifest_image_information=None),
    )
    return lifecycle.prime_dir / "snap" / "manifest.yaml"


def test_generate_manifest_records_variant_path(new_dir, monkeypatch):
    """The manifest records a snapcraft-<name>.yaml variant."""
    (new_dir / "snapcraft.yaml").write_text("name: default\n", encoding="utf-8")
    (new_dir / "snapcraft-fips.yaml").write_text("name: fips\n", encoding="utf-8")
    monkeypatch.setenv("SNAPCRAFT_PROJECT_FILE", "snapcraft-fips.yaml")

    manifest = yaml.safe_load(_write_manifest(new_dir).read_text(encoding="utf-8"))

    assert manifest["snapcraft-project-file"] == "snapcraft-fips.yaml"


def test_generate_manifest_records_hidden_default_path(new_dir, monkeypatch):
    """The manifest records .snapcraft.yaml when that file is the default."""
    monkeypatch.delenv("SNAPCRAFT_PROJECT_FILE", raising=False)
    (new_dir / ".snapcraft.yaml").write_text("name: hidden\n", encoding="utf-8")

    manifest = yaml.safe_load(_write_manifest(new_dir).read_text(encoding="utf-8"))

    assert manifest["snapcraft-project-file"] == ".snapcraft.yaml"


@pytest.mark.usefixtures("enable_partitions_feature")
def test_lifecycle_run_with_components(
    new_dir, snapcraft_yaml, mocker, stub_component_data
):
    """Use partitions when components are defined."""
    yaml_data = snapcraft_yaml(base="core22", components=stub_component_data)

    mock_run_command = mocker.patch("snapcraft.parts.lifecycle._run_command")
    mock_expand_env = mocker.patch("snapcraft.parts.lifecycle._expand_environment")
    mocker.patch("snapcraft.utils.get_parallel_build_count", return_value=5)

    parts_lifecycle.run(
        "pull",
        argparse.Namespace(
            parts=["part1"],
            destructive_mode=True,
            use_lxd=False,
            provider=None,
            build_for=None,
        ),
    )

    arch = DebianArchitecture.from_host().value
    applied_yaml = yaml_utils.apply_yaml(yaml_data, arch, arch)
    project = Project.unmarshal(applied_yaml)

    assert mock_run_command.mock_calls == [
        call(
            "pull",
            project=project,
            parse_info={},
            assets_dir=Path("snap"),
            parallel_build_count=5,
            start_time=mocker.ANY,
            parsed_args=argparse.Namespace(
                parts=["part1"],
                destructive_mode=True,
                use_lxd=False,
                provider=None,
                build_for=None,
            ),
        ),
    ]
    assert mock_expand_env.mock_calls == [
        call(
            mocker.ANY,
            parallel_build_count=5,
            target_arch=mocker.ANY,
            partitions=["default", "component/foo", "component/bar-baz"],
        )
    ]
    assert Features().enable_partitions is True


def test_lifecycle_run_no_components(new_dir, snapcraft_yaml, mocker):
    """Do not use partitions when components are not defined."""
    yaml_data = snapcraft_yaml(base="core22")

    mock_run_command = mocker.patch("snapcraft.parts.lifecycle._run_command")
    mock_expand_env = mocker.patch("snapcraft.parts.lifecycle._expand_environment")
    mocker.patch("snapcraft.utils.get_parallel_build_count", return_value=5)

    parts_lifecycle.run(
        "pull",
        argparse.Namespace(
            parts=["part1"],
            destructive_mode=True,
            use_lxd=False,
            provider=None,
            build_for=None,
        ),
    )

    arch = DebianArchitecture.from_host().value
    applied_yaml = yaml_utils.apply_yaml(yaml_data, arch, arch)
    project = Project.unmarshal(applied_yaml)

    assert mock_run_command.mock_calls == [
        call(
            "pull",
            project=project,
            parse_info={},
            assets_dir=Path("snap"),
            parallel_build_count=5,
            start_time=mocker.ANY,
            parsed_args=argparse.Namespace(
                parts=["part1"],
                destructive_mode=True,
                use_lxd=False,
                provider=None,
                build_for=None,
            ),
        ),
    ]
    assert mock_expand_env.mock_calls == [
        call(
            mocker.ANY, parallel_build_count=5, target_arch=mocker.ANY, partitions=None
        )
    ]
    assert Features().enable_partitions is False


@pytest.mark.parametrize(
    "cmd", ["pull", "build", "stage", "prime", "pack", "snap", "clean"]
)
def test_lifecycle_run_ua_services_without_token(cmd, snapcraft_yaml, new_dir, mocker):
    """UA services require --ua-token."""
    snapcraft_yaml(base="core22", **{"ua-services": ["svc1", "svc2"]})
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")

    with pytest.raises(errors.SnapcraftError) as raised:
        parts_lifecycle.run(
            cmd,
            parsed_args=argparse.Namespace(
                destructive_mode=False,
                use_lxd=False,
                provider=None,
                ua_token=None,
                build_for=str(DebianArchitecture.from_host()),
            ),
        )

    assert run_mock.mock_calls == []
    assert str(raised.value) == "UA services require a UA token to be specified."


@pytest.mark.parametrize(
    "cmd", ["pull", "build", "stage", "prime", "pack", "snap", "clean"]
)
def test_lifecycle_run_ua_services_without_experimental_flag(
    cmd, snapcraft_yaml, new_dir, mocker
):
    """UA services require --ua-token."""
    snapcraft_yaml(base="core22", **{"ua-services": ["svc1", "svc2"]})
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")

    with pytest.raises(errors.SnapcraftError) as raised:
        parts_lifecycle.run(
            cmd,
            parsed_args=argparse.Namespace(
                destructive_mode=False,
                use_lxd=False,
                provider=None,
                ua_token="my-token",  # noqa: S106 (hardcoded-password-func-arg)
                build_for=str(DebianArchitecture.from_host()),
                enable_experimental_ua_services=False,
            ),
        )

    assert run_mock.mock_calls == []
    assert str(raised.value) == (
        "Using UA services requires --enable-experimental-ua-services."
    )


@pytest.mark.parametrize(
    "cmd,step",
    [
        ("pull", "pull"),
        ("build", "build"),
        ("stage", "stage"),
        ("prime", "prime"),
    ],
)
@pytest.mark.parametrize("debug_shell", [None, "shell", "shell_after"])
def test_lifecycle_run_command_step(
    cmd, step, debug_shell, snapcraft_yaml, project_vars, new_dir, mocker
):
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.meta.snap_yaml.write")
    mocker.patch("snapcraft.pack.pack_snap")

    parsed_args = argparse.Namespace(
        debug=False,
        destructive_mode=True,
        enable_manifest=False,
        shell=False,
        shell_after=False,
        use_lxd=False,
        ua_token=None,
        parts=[],
    )

    if debug_shell:
        setattr(parsed_args, debug_shell, True)

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=parsed_args,
    )

    call_args = {"shell": False, "shell_after": False, "rerun_step": False}
    if debug_shell:
        call_args[debug_shell] = True

    assert run_mock.mock_calls == [call(step, **call_args)]


def test_lifecycle_run_try_command(snapcraft_yaml, project_vars, new_dir, mocker):
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.meta.snap_yaml.write")
    mocker.patch("snapcraft.pack.pack_snap")

    parsed_args = argparse.Namespace(
        debug=False,
        destructive_mode=True,
        enable_manifest=False,
        shell=False,
        shell_after=False,
        use_lxd=False,
        ua_token=None,
        parts=[],
    )

    parts_lifecycle._run_command(
        "try",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=parsed_args,
    )

    assert run_mock.mock_calls == [
        call("prime", shell=False, shell_after=False, rerun_step=True)
    ]


@pytest.mark.parametrize("managed_mode", [True, False])
@pytest.mark.parametrize("build_env", [None, "host", "multipass", "lxd", "other"])
@pytest.mark.parametrize("cmd", ["pack", "snap"])
def test_lifecycle_run_local_destructive_mode(
    managed_mode,
    build_env,
    cmd,
    snapcraft_yaml,
    project_vars,
    new_dir,
    mocker,
    monkeypatch,
):
    """Run the lifecycle locally when destructive_mode is True."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_in_provider_mock = mocker.patch("snapcraft.parts.lifecycle._run_in_provider")
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    pack_mock = mocker.patch("snapcraft.pack.pack_snap")
    mocker.patch("snapcraft.utils.is_managed_mode", return_value=managed_mode)
    mocker.patch(
        "snapcraft.utils.get_managed_environment_home_path",
        return_value=new_dir / "home",
    )
    if build_env:
        monkeypatch.setenv("SNAPCRAFT_BUILD_ENVIRONMENT", build_env)
    else:
        monkeypatch.delenv("SNAPCRAFT_BUILD_ENVIRONMENT", raising=False)

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            destructive_mode=True,
            enable_manifest=False,
            shell=False,
            shell_after=False,
            use_lxd=False,
            ua_token=None,
            parts=[],
        ),
    )

    assert run_in_provider_mock.mock_calls == []
    assert run_mock.mock_calls == [
        call("prime", shell=False, shell_after=False, rerun_step=False)
    ]
    assert pack_mock.mock_calls[:1] == [
        call(
            new_dir / "home/prime" if managed_mode else new_dir / "prime",
            output=None,
            compression="xz",
            name="mytest",
            version="0.1",
            target=str(DebianArchitecture.from_host()),
        )
    ]


@pytest.mark.parametrize("destructive_mode", [True, False])
@pytest.mark.parametrize("build_env", [None, "host", "multipass", "lxd", "other"])
@pytest.mark.parametrize("cmd", ["pack", "snap"])
def test_lifecycle_run_local_managed_mode(
    destructive_mode,
    build_env,
    cmd,
    snapcraft_yaml,
    project_vars,
    new_dir,
    mocker,
    monkeypatch,
):
    """Run the lifecycle locally when managed_mode is True."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_in_provider_mock = mocker.patch("snapcraft.parts.lifecycle._run_in_provider")
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    pack_mock = mocker.patch("snapcraft.pack.pack_snap")
    mocker.patch("snapcraft.utils.is_managed_mode", return_value=True)
    mocker.patch(
        "snapcraft.utils.get_managed_environment_home_path",
        return_value=new_dir / "home",
    )
    if build_env:
        monkeypatch.setenv("SNAPCRAFT_BUILD_ENVIRONMENT", build_env)
    else:
        monkeypatch.delenv("SNAPCRAFT_BUILD_ENVIRONMENT", raising=False)

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            enable_manifest=False,
            destructive_mode=destructive_mode,
            shell=False,
            shell_after=False,
            use_lxd=False,
            ua_token=None,
            parts=[],
        ),
    )

    assert run_in_provider_mock.mock_calls == []
    assert run_mock.mock_calls == [
        call("prime", shell=False, shell_after=False, rerun_step=False)
    ]
    assert pack_mock.mock_calls[:1] == [
        call(
            new_dir / "home/prime",
            output=None,
            compression="xz",
            name="mytest",
            version="0.1",
            target=str(DebianArchitecture.from_host()),
        )
    ]


@pytest.mark.parametrize("managed_mode", [True, False])
@pytest.mark.parametrize("destructive_mode", [True, False])
@pytest.mark.parametrize("cmd", ["pack", "snap"])
def test_lifecycle_run_local_build_env(
    managed_mode,
    destructive_mode,
    cmd,
    monkeypatch,
    snapcraft_yaml,
    project_vars,
    new_dir,
    mocker,
):
    """Run the lifecycle locally when the build environment is 'host'."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_in_provider_mock = mocker.patch("snapcraft.parts.lifecycle._run_in_provider")
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    pack_mock = mocker.patch("snapcraft.pack.pack_snap")
    mocker.patch("snapcraft.utils.is_managed_mode", return_value=managed_mode)
    mocker.patch(
        "snapcraft.utils.get_managed_environment_home_path",
        return_value=new_dir / "home",
    )
    monkeypatch.setenv("SNAPCRAFT_BUILD_ENVIRONMENT", "host")

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            bind_ssh=False,
            build_for=None,
            enable_manifest=False,
            manifest_image_information=None,
            destructive_mode=destructive_mode,
            shell=False,
            shell_after=False,
            use_lxd=False,
            ua_token=None,
            parts=[],
        ),
    )

    assert run_in_provider_mock.mock_calls == []
    assert run_mock.mock_calls == [
        call("prime", shell=False, shell_after=False, rerun_step=False)
    ]
    assert pack_mock.mock_calls[:1] == [
        call(
            new_dir / "home/prime" if managed_mode else new_dir / "prime",
            output=None,
            compression="xz",
            name="mytest",
            version="0.1",
            target=str(DebianArchitecture.from_host()),
        )
    ]


@pytest.mark.parametrize("build_env", [None, "lxd", "multipass", "other"])
@pytest.mark.parametrize("cmd", ["pack", "snap"])
def test_lifecycle_run_in_provider_by_default(
    build_env, cmd, snapcraft_yaml, new_dir, mocker, monkeypatch
):
    """Run lifecycle in a provider when not in managed_mode, not in destructive_mode,
    and the build environment is not 'host'."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_in_provider_mock = mocker.patch("snapcraft.parts.lifecycle._run_in_provider")
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.utils.is_managed_mode", return_value=False)
    if build_env:
        monkeypatch.setenv("SNAPCRAFT_BUILD_ENVIRONMENT", build_env)
    else:
        monkeypatch.delenv("SNAPCRAFT_BUILD_ENVIRONMENT", raising=False)

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            destructive_mode=False,
            use_lxd=False,
            parts=[],
        ),
    )

    assert run_mock.mock_calls == []
    assert run_in_provider_mock.mock_calls == [
        call(
            project,
            cmd,
            argparse.Namespace(
                directory=None,
                output=None,
                destructive_mode=False,
                use_lxd=False,
                parts=[],
            ),
        )
    ]


@pytest.mark.parametrize("managed_mode", [True, False])
@pytest.mark.parametrize("destructive_mode", [True, False])
@pytest.mark.parametrize("build_env", [None, "host", "lxd", "multipass", "other"])
@pytest.mark.parametrize("cmd", ["pack", "snap"])
def test_lifecycle_run_in_provider_use_lxd(
    managed_mode,
    destructive_mode,
    build_env,
    cmd,
    mocker,
    monkeypatch,
    new_dir,
    project_vars,
    snapcraft_yaml,
):
    """Run the lifecycle in a provider when `use_lxd` is true."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_in_provider_mock = mocker.patch("snapcraft.parts.lifecycle._run_in_provider")
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.pack.pack_snap")
    mocker.patch(
        "snapcraft.utils.get_managed_environment_home_path",
        return_value=new_dir / "home",
    )
    mocker.patch("snapcraft.utils.is_managed_mode", return_value=managed_mode)
    if build_env:
        monkeypatch.setenv("SNAPCRAFT_BUILD_ENVIRONMENT", build_env)
    else:
        monkeypatch.delenv("SNAPCRAFT_BUILD_ENVIRONMENT", raising=False)

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            enable_manifest=False,
            destructive_mode=destructive_mode,
            shell=False,
            shell_after=False,
            use_lxd=True,
            ua_token=None,
            parts=[],
        ),
    )

    assert run_mock.mock_calls == []
    assert run_in_provider_mock.mock_calls == [
        call(
            project,
            cmd,
            argparse.Namespace(
                directory=None,
                output=None,
                debug=False,
                enable_manifest=False,
                destructive_mode=destructive_mode,
                shell=False,
                shell_after=False,
                use_lxd=True,
                ua_token=None,
                parts=[],
            ),
        )
    ]


@pytest.mark.parametrize("cmd", ["pack", "snap"])
def test_lifecycle_pack_metadata_error(cmd, snapcraft_yaml, new_dir, mocker):
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_mock = mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.utils.is_managed_mode", return_value=True)
    mocker.patch(
        "snapcraft.utils.get_managed_environment_home_path",
        return_value=new_dir / "home",
    )
    mocker.patch(
        "snapcraft.parts.PartsLifecycle.project_vars",
        new_callable=PropertyMock,
        return_value={"version": "0.1", "grade": "invalid"},  # invalid value
    )
    pack_mock = mocker.patch("snapcraft.pack.pack_snap")
    mocker.patch("snapcraft.meta.snap_yaml.write")

    with pytest.raises(errors.SnapcraftError) as raised:
        parts_lifecycle._run_command(
            cmd,
            project=project,
            assets_dir=Path(),
            start_time=datetime.now(),
            parse_info={},
            parallel_build_count=8,
            parsed_args=argparse.Namespace(
                directory=None,
                output=None,
                debug=False,
                destructive_mode=False,
                shell=False,
                shell_after=False,
                use_lxd=False,
                ua_token=None,
                parts=[],
            ),
        )

    assert str(raised.value) == (
        "error setting grade: Input should be 'stable' or 'devel'"
    )
    assert run_mock.mock_calls == [
        call("prime", shell=False, shell_after=False, rerun_step=False)
    ]
    assert pack_mock.mock_calls == []


@pytest.mark.parametrize("field", MANDATORY_ADOPTABLE_FIELDS)
def test_lifecycle_metadata_empty(field, snapcraft_yaml, new_dir):
    """Adoptable fields shouldn't be empty after adoption."""
    yaml_data = snapcraft_yaml(base="core22")
    yaml_data.pop(field)
    yaml_data["adopt-info"] = "part"
    project = Project.unmarshal(yaml_data)

    with pytest.raises(errors.SnapcraftError) as raised:
        update_project_metadata(
            project,
            project_vars={"version": None, "grade": None},
            metadata_list=[],
            assets_dir=new_dir,
            prime_dir=new_dir,
        )

    assert str(raised.value) == f"Field {field!r} was not adopted from metadata"


def test_lifecycle_run_command_clean(
    snapcraft_yaml, project_vars, new_dir, mocker, mock_get_instance_name
):
    """Clean provider project when called without parts."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    clean_mock = mocker.patch(
        "snapcraft.providers.LXDProvider.clean_project_environments"
    )

    parts_lifecycle._run_command(
        "clean",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            destructive_mode=False,
            use_lxd=False,
            parts=None,
        ),
    )

    assert clean_mock.mock_calls == [call(instance_name="test-instance-name")]


def test_lifecycle_clean_destructive_mode(
    snapcraft_yaml, project_vars, new_dir, mocker
):
    """Clean local project if called in destructive mode."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    clean_mock = mocker.patch("snapcraft.parts.PartsLifecycle.clean")

    parts_lifecycle._run_command(
        "clean",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            destructive_mode=True,
            use_lxd=False,
            parts=None,
        ),
    )

    assert clean_mock.mock_calls == [call(part_names=None)]


def test_lifecycle_clean_part_names(snapcraft_yaml, project_vars, new_dir, mocker):
    """Clean project inside provider if called with part names."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_in_provider_mock = mocker.patch("snapcraft.parts.lifecycle._run_in_provider")

    parts_lifecycle._run_command(
        "clean",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            destructive_mode=False,
            use_lxd=False,
            parts=["part1"],
        ),
    )

    assert run_in_provider_mock.mock_calls == [
        call(
            project,
            "clean",
            argparse.Namespace(
                directory=None,
                output=None,
                destructive_mode=False,
                use_lxd=False,
                parts=["part1"],
            ),
        )
    ]


def test_lifecycle_clean_part_names_destructive_mode(
    snapcraft_yaml, project_vars, new_dir, mocker
):
    """Clean local project if called in destructive mode."""
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    clean_mock = mocker.patch("snapcraft.parts.PartsLifecycle.clean")

    parts_lifecycle._run_command(
        "clean",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            destructive_mode=True,
            use_lxd=False,
            parts=["part1"],
        ),
    )

    assert clean_mock.mock_calls == [call(part_names=["part1"])]


def test_lifecycle_clean_managed(snapcraft_yaml, project_vars, new_dir, mocker):
    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    run_in_provider_mock = mocker.patch("snapcraft.parts.lifecycle._run_in_provider")
    clean_mock = mocker.patch("snapcraft.parts.PartsLifecycle.clean")
    mocker.patch("snapcraft.utils.is_managed_mode", return_value=True)
    mocker.patch(
        "snapcraft.utils.get_managed_environment_home_path",
        return_value=new_dir / "home",
    )

    parts_lifecycle._run_command(
        "clean",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            destructive_mode=False,
            use_lxd=False,
            parts=["part1"],
        ),
    )

    assert run_in_provider_mock.mock_calls == []
    assert clean_mock.mock_calls == [call(part_names=["part1"])]


@pytest.mark.parametrize("cmd", ["pull", "build", "stage", "prime", "pack", "snap"])
def test_lifecycle_debug_shell(snapcraft_yaml, cmd, new_dir, mocker):
    """Adoptable fields shouldn't be empty after adoption."""
    mocker.patch("craft_parts.executor.Executor.execute", side_effect=Exception)
    mock_shell = mocker.patch("snapcraft.parts.lifecycle.launch_shell")
    project = Project.unmarshal(snapcraft_yaml(base="core22"))

    with pytest.raises(errors.SnapcraftError):
        parts_lifecycle._run_command(
            cmd,
            project=project,
            parse_info={},
            assets_dir=Path(),
            start_time=datetime.now(),
            parallel_build_count=8,
            parsed_args=argparse.Namespace(
                directory=None,
                output=None,
                debug=True,
                destructive_mode=True,
                shell=False,
                shell_after=False,
                use_lxd=False,
                enable_manifest=False,
                ua_token=None,
                parts=["part1"],
            ),
        )

    assert mock_shell.mock_calls == [call()]


def test_lifecycle_post_lifecycle_debug_shell(snapcraft_yaml, new_dir, mocker):
    """Adoptable fields shouldn't be empty after adoption."""
    mocker.patch("snapcraft.pack.pack_snap", side_effect=Exception)
    mocker.patch("snapcraft.meta.snap_yaml.write")
    mock_shell = mocker.patch("snapcraft.parts.lifecycle.launch_shell")
    project = Project.unmarshal(snapcraft_yaml(base="core22"))

    with pytest.raises(errors.SnapcraftError):
        parts_lifecycle._run_command(
            "pack",
            project=project,
            parse_info={},
            assets_dir=Path(),
            start_time=datetime.now(),
            parallel_build_count=8,
            parsed_args=argparse.Namespace(
                directory=None,
                output=None,
                debug=True,
                destructive_mode=True,
                shell=False,
                shell_after=False,
                use_lxd=False,
                enable_manifest=False,
                parts=["part1"],
            ),
        )

    assert mock_shell.mock_calls == [()]


@pytest.mark.parametrize(
    "cmd,expected_last_step",
    [
        ("pull", None),
        ("build", Step.PULL),
        ("stage", Step.BUILD),
        ("prime", Step.STAGE),
    ],
)
def test_lifecycle_shell(snapcraft_yaml, cmd, expected_last_step, new_dir, mocker):
    """Check if the last step executed before shell is the previous step."""
    last_step = None

    def _fake_execute(_, action: Action, **kwargs):
        nonlocal last_step
        last_step = action.step

    mocker.patch("craft_parts.executor.Executor.execute", new=_fake_execute)
    mock_shell = mocker.patch("subprocess.run")
    project = Project.unmarshal(snapcraft_yaml(base="core22"))

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            destructive_mode=True,
            shell=True,
            shell_after=False,
            use_lxd=False,
            enable_manifest=False,
            ua_token=None,
            parts=["part1"],
        ),
    )

    assert last_step == expected_last_step
    assert mock_shell.mock_calls[-1] == call(["bash"], check=False, cwd=None)


@pytest.mark.parametrize(
    "cmd,expected_last_step",
    [
        ("pull", Step.PULL),
        ("build", Step.BUILD),
        ("stage", Step.STAGE),
        ("prime", Step.PRIME),
    ],
)
def test_lifecycle_shell_after(
    snapcraft_yaml, cmd, expected_last_step, new_dir, mocker
):
    """Check if the last step executed before shell is the current step."""
    last_step = None

    def _fake_execute(_, action: Action, **kwargs):
        nonlocal last_step
        last_step = action.step

    mocker.patch("craft_parts.executor.Executor.execute", new=_fake_execute)
    mock_shell = mocker.patch("subprocess.run")
    project = Project.unmarshal(snapcraft_yaml(base="core22"))

    parts_lifecycle._run_command(
        cmd,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            destructive_mode=True,
            shell=False,
            shell_after=True,
            use_lxd=False,
            enable_manifest=False,
            ua_token=None,
            parts=["part1"],
        ),
    )

    assert last_step == expected_last_step
    assert mock_shell.mock_calls[-1] == call(["bash"], check=False, cwd=None)


def test_lifecycle_adopt_project_vars(snapcraft_yaml, new_dir):
    """Adoptable fields shouldn't be empty after adoption."""
    yaml_data = snapcraft_yaml(base="core22")
    yaml_data.pop("version")
    yaml_data.pop("grade")
    yaml_data["adopt-info"] = "part"
    project = Project.unmarshal(yaml_data)

    project = update_project_metadata(
        project,
        project_vars={"version": "42", "grade": "devel"},
        metadata_list=[],
        assets_dir=new_dir,
        prime_dir=new_dir,
    )

    assert project.version == "42"
    assert project.grade == "devel"


def test_check_experimental_plugins_disabled(snapcraft_yaml, mocker):
    craft_parts.plugins.register({"kernel": KernelPlugin})
    project = Project.unmarshal(
        snapcraft_yaml(
            base="core22",
            parts={"foo": {"plugin": "kernel", "source": "."}},
        )
    )

    with pytest.raises(errors.SnapcraftError) as raised:
        parts_lifecycle._check_experimental_plugins(project, False)
    assert str(raised.value) == (
        "Plugin 'kernel' in part 'foo' is unstable and may change in the future."
    )


def test_check_experimental_plugins_enabled(snapcraft_yaml, mocker):
    craft_parts.plugins.register({"kernel": KernelPlugin})
    project = Project.unmarshal(
        snapcraft_yaml(
            base="core22", parts={"foo": {"plugin": "kernel", "source": "."}}
        )
    )
    parts_lifecycle._check_experimental_plugins(project, True)


def test_get_snap_project_no_base(snapcraft_yaml, new_dir):
    error = "Value error, Missing 'base' key for snap"
    with pytest.raises(pydantic.ValidationError, match=error):
        Project.unmarshal(snapcraft_yaml(base=None))


@pytest.mark.parametrize("base", ["core22", "core24"])
def test_set_global_environment(base, mocker, new_dir):
    """Set the global environment."""
    expected_global_environment = {
        "SNAPCRAFT_PARALLEL_BUILD_COUNT": "1",
        "SNAPCRAFT_PRIME": f"{new_dir}/prime",
        "SNAPCRAFT_PROJECT_DIR": str(new_dir),
        "SNAPCRAFT_PROJECT_GRADE": "test-grade",
        "SNAPCRAFT_PROJECT_NAME": "None",
        "SNAPCRAFT_PROJECT_VERSION": "test-version",
        "SNAPCRAFT_STAGE": f"{new_dir}/stage",
    }
    if base == "core22":
        expected_global_environment.update(
            {
                "SNAPCRAFT_ARCH_TRIPLET": "aarch64-linux-gnu",
                "SNAPCRAFT_TARGET_ARCH": "arm64",
            }
        )
    mocker.patch("platform.machine", return_value="aarch64")

    info = ProjectInfo(
        application_name="test",
        base=base,
        project_vars=ProjectVarInfo.unmarshal(
            {
                "version": ProjectVar(value="test-version").marshal(),
                "grade": ProjectVar(value="test-grade").marshal(),
            }
        ),
        arch="arm64",
        cache_dir=new_dir,
    )
    set_global_environment(info)

    assert info.global_environment == expected_global_environment


def test_expand_environment(new_dir, mocker):
    mocker.patch("platform.machine", return_value="aarch64")

    yaml_data = {
        "name": "test-env",
        "version": "1.2.3",
        "grade": "stable",
        "base": "core22",
        "field0": "$CRAFT_PROJECT_NAME",
        "field1": "$SNAPCRAFT_PROJECT_NAME",
        "field2": "$SNAPCRAFT_PROJECT_VERSION",
        "field3": "$SNAPCRAFT_PROJECT_GRADE",
        "field4": "$CRAFT_ARCH_TRIPLET",
        "field5": "$SNAPCRAFT_ARCH_TRIPLET",
        "field6": "$CRAFT_TARGET_ARCH",
        "field8": "$SNAPCRAFT_TARGET_ARCH",
        "dirs": {
            "field9": ["$CRAFT_STAGE", "$SNAPCRAFT_STAGE"],
            "field10": ["${CRAFT_PRIME}", "${SNAPCRAFT_PRIME}"],
            "field11": ["$CRAFT_PROJECT_DIR", "$SNAPCRAFT_PROJECT_DIR"],
        },
        "field12": ["$CRAFT_PARALLEL_BUILD_COUNT", "$SNAPCRAFT_PARALLEL_BUILD_COUNT"],
    }
    parts_lifecycle._expand_environment(
        yaml_data,
        parallel_build_count=8,
        target_arch="arm64",
        partitions=None,
    )

    assert yaml_data == {
        "base": "core22",
        "name": "test-env",
        "version": "1.2.3",
        "grade": "stable",
        "field0": "test-env",
        "field1": "test-env",
        "field2": "1.2.3",
        "field3": "stable",
        "field4": "aarch64-linux-gnu",
        "field5": "aarch64-linux-gnu",
        "field6": "arm64",
        "field8": "arm64",
        "dirs": {
            "field9": [f"{new_dir}/stage", f"{new_dir}/stage"],
            "field10": [f"{new_dir}/prime", f"{new_dir}/prime"],
            "field11": [f"{new_dir}", f"{new_dir}"],
        },
        "field12": ["8", "8"],
    }


@pytest.mark.usefixtures("enable_partitions_feature")
def test_expand_environment_with_partitions(new_dir, mocker):
    mocker.patch("platform.machine", return_value="aarch64")

    yaml_data = {
        "field9": ["$CRAFT_STAGE", "$SNAPCRAFT_STAGE"],
        "field10": ["$CRAFT_DEFAULT_STAGE", "$SNAPCRAFT_DEFAULT_STAGE"],
        "field11": ["$CRAFT_COMPONENT_FOO_STAGE", "$SNAPCRAFT_COMPONENT_FOO_STAGE"],
        "field12": [
            "$CRAFT_COMPONENT_BAR_BAZ_STAGE",
            "$SNAPCRAFT_COMPONENT_BAR_BAZ_STAGE",
        ],
        "field13": ["$CRAFT_PRIME", "$SNAPCRAFT_PRIME"],
        "field14": ["$CRAFT_DEFAULT_PRIME", "$SNAPCRAFT_DEFAULT_PRIME"],
        "field15": ["$CRAFT_COMPONENT_FOO_PRIME", "$SNAPCRAFT_COMPONENT_FOO_PRIME"],
        "field16": [
            "$CRAFT_COMPONENT_BAR_BAZ_PRIME",
            "$SNAPCRAFT_COMPONENT_BAR_BAZ_PRIME",
        ],
        "field17": ["$CRAFT_PROJECT_DIR", "$SNAPCRAFT_PROJECT_DIR"],
    }
    parts_lifecycle._expand_environment(
        yaml_data,
        parallel_build_count=8,
        target_arch="arm64",
        partitions=["default", "component/foo", "component/bar-baz"],
    )

    assert yaml_data == {
        "field9": [f"{new_dir}/stage", f"{new_dir}/stage"],
        "field10": [f"{new_dir}/stage", f"{new_dir}/stage"],
        "field11": [
            f"{new_dir}/partitions/component/foo/stage",
            f"{new_dir}/partitions/component/foo/stage",
        ],
        "field12": [
            f"{new_dir}/partitions/component/bar-baz/stage",
            f"{new_dir}/partitions/component/bar-baz/stage",
        ],
        "field13": [f"{new_dir}/prime", f"{new_dir}/prime"],
        "field14": [f"{new_dir}/prime", f"{new_dir}/prime"],
        "field15": [
            f"{new_dir}/partitions/component/foo/prime",
            f"{new_dir}/partitions/component/foo/prime",
        ],
        "field16": [
            f"{new_dir}/partitions/component/bar-baz/prime",
            f"{new_dir}/partitions/component/bar-baz/prime",
        ],
        "field17": [f"{new_dir}", f"{new_dir}"],
    }


@pytest.mark.slow
def test_lifecycle_run_expand_snapcraft_vars(new_dir, mocker):
    mocker.patch("platform.machine", return_value="aarch64")
    mocker.patch(
        "snapcraft.parts.lifecycle.get_build_plan",
        return_value=[("arm64", "arm64")],
    )

    content = textwrap.dedent(
        """\
        name: mytest
        version: "0.1"
        base: core22
        summary: Environment expansion test
        description: Environment expansion test
        grade: stable
        confinement: strict

        apps:
          app:
            command: usr/$SNAPCRAFT_ARCH_TRIPLET/foo

        parts:
          part1:
            plugin: nil
            override-build: |
              touch $SNAPCRAFT_PART_INSTALL/foo
              chmod +x $SNAPCRAFT_PART_INSTALL/foo
            organize:
              foo: usr/$SNAPCRAFT_ARCH_TRIPLET/foo
        """
    )

    yaml_path = Path("snapcraft.yaml")
    yaml_path.write_text(content)

    parts_lifecycle.run(
        "prime",
        argparse.Namespace(
            parts=[],
            destructive_mode=True,
            use_lxd=False,
            provider=None,
            enable_manifest=False,
            manifest_image_information=None,
            bind_ssh=False,
            ua_token=None,
            build_for=None,
            debug=False,
        ),
    )

    assert Path(new_dir / "prime/usr/aarch64-linux-gnu/foo").is_file()

    meta_yaml = Path(new_dir / "prime/meta/snap.yaml").read_text()
    assert "command: usr/aarch64-linux-gnu/foo" in meta_yaml


@pytest.mark.slow
def test_lifecycle_run_expand_craft_vars(new_dir, mocker):
    mocker.patch("platform.machine", return_value="aarch64")
    mocker.patch(
        "snapcraft.parts.lifecycle.get_build_plan",
        return_value=[("arm64", "arm64")],
    )

    content = textwrap.dedent(
        """\
        name: mytest
        version: "0.1"
        base: core22
        summary: Environment expansion test
        description: Environment expansion test
        grade: stable
        confinement: strict

        apps:
          app:
            command: usr/$CRAFT_ARCH_TRIPLET/foo

        parts:
          part1:
            plugin: nil
            override-build: |
              touch $CRAFT_PART_INSTALL/foo
              chmod +x $CRAFT_PART_INSTALL/foo
            organize:
              foo: usr/$CRAFT_ARCH_TRIPLET/foo
        """
    )

    yaml_path = Path("snapcraft.yaml")
    yaml_path.write_text(content)

    parts_lifecycle.run(
        "prime",
        argparse.Namespace(
            parts=[],
            destructive_mode=True,
            use_lxd=False,
            provider=None,
            enable_manifest=False,
            manifest_image_information=None,
            bind_ssh=False,
            ua_token=None,
            build_for=None,
            debug=False,
        ),
    )

    assert Path(new_dir / "prime/usr/aarch64-linux-gnu/foo").is_file()

    meta_yaml = Path(new_dir / "prime/meta/snap.yaml").read_text()
    assert "command: usr/aarch64-linux-gnu/foo" in meta_yaml


@pytest.mark.slow
def test_lifecycle_run_permission_denied(new_dir):
    content = textwrap.dedent(
        """\
        name: mytest
        version: "0.1"
        base: core22
        summary: Permission error test
        description: Permission error test
        grade: stable
        confinement: strict

        parts:
          part1:
            plugin: nil
        """
    )

    yaml_path = Path("snapcraft.yaml")
    yaml_path.write_text(content)

    Path("prime/meta/").mkdir(parents=True)
    Path("prime/meta/snap.yaml").touch()
    Path("prime/meta/snap.yaml").chmod(0o000)

    with raises_craft_error(
        errors.FilePermissionError,
        match=re.escape(f"Permission denied in file {new_dir!s}/prime/meta/snap.yaml"),
        resolution=re.escape(
            "Make sure the file is part of the current project "
            "and its permissions and ownership are correct."
        ),
    ):
        parts_lifecycle.run(
            "prime",
            argparse.Namespace(
                parts=[],
                destructive_mode=True,
                use_lxd=False,
                provider=None,
                enable_manifest=False,
                manifest_image_information=None,
                bind_ssh=False,
                ua_token=None,
                build_for=None,
                debug=False,
            ),
        )


def test_lifecycle_run_in_provider_default(
    mock_get_instance_name,
    mock_instance,
    mock_provider,
    mocker,
    snapcraft_yaml,
    tmp_path,
):
    """Verify default calls made in `run_in_provider()`"""
    mock_base_configuration = Mock()
    mock_get_base_configuration = mocker.patch(
        "snapcraft.parts.lifecycle.providers.get_base_configuration",
        return_value=mock_base_configuration,
    )
    mock_capture_logs_from_instance = mocker.patch(
        "snapcraft.parts.lifecycle.providers.capture_logs_from_instance"
    )
    mock_ensure_provider_is_available = mocker.patch(
        "snapcraft.parts.lifecycle.providers.ensure_provider_is_available"
    )
    mock_prepare_instance = mocker.patch(
        "snapcraft.parts.lifecycle.providers.prepare_instance"
    )
    mocker.patch(
        "snapcraft.models.project.Project.get_build_on", return_value="test-arch-1"
    )
    mocker.patch(
        "snapcraft.models.project.Project.get_build_for", return_value="test-arch-2"
    )

    expected_command = [
        "snapcraft",
        "test",
        "--verbosity=quiet",
        "--build-for",
        "test-arch-2",
    ]

    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    parts_lifecycle._run_in_provider(
        project=project,
        command_name="test",
        parsed_args=argparse.Namespace(
            use_lxd=False,
            debug=False,
            bind_ssh=False,
            http_proxy=None,
            https_proxy=None,
        ),
    )

    mock_ensure_provider_is_available.assert_called_once_with(mock_provider)
    mock_get_instance_name.assert_called_once_with(
        project_name="mytest",
        project_path=tmp_path,
        build_on="test-arch-1",
        build_for="test-arch-2",
    )
    mock_get_base_configuration.assert_called_once_with(
        alias=BuilddBaseAlias.JAMMY,
        instance_name="test-instance-name",
        http_proxy=None,
        https_proxy=None,
    )
    mock_provider.launched_environment.assert_called_with(
        project_name="mytest",
        project_path=ANY,
        base_configuration=mock_base_configuration,
        instance_name="test-instance-name",
        allow_unstable=False,
    )
    mock_prepare_instance.assert_called_with(
        instance=mock_instance, host_project_path=tmp_path, bind_ssh=False
    )
    mock_instance.execute_run.assert_called_once_with(
        expected_command, check=True, cwd=Path("/root/project")
    )
    mock_capture_logs_from_instance.assert_called_once()


@pytest.mark.parametrize(
    "emit_mode,verbosity",
    [
        (EmitterMode.VERBOSE, "--verbosity=verbose"),
        (EmitterMode.QUIET, "--verbosity=quiet"),
        (EmitterMode.BRIEF, "--verbosity=brief"),
        (EmitterMode.DEBUG, "--verbosity=debug"),
        (EmitterMode.TRACE, "--verbosity=trace"),
    ],
)
def test_lifecycle_run_in_provider_all_options(
    mock_get_instance_name,
    mock_instance,
    mock_provider,
    mocker,
    snapcraft_yaml,
    tmp_path,
    emit_mode,
    verbosity,
):
    """Verify all project options are parsed in `run_in_provider()`."""
    mock_base_configuration = Mock()
    mock_get_base_configuration = mocker.patch(
        "snapcraft.parts.lifecycle.providers.get_base_configuration",
        return_value=mock_base_configuration,
    )
    mock_capture_logs_from_instance = mocker.patch(
        "snapcraft.parts.lifecycle.providers.capture_logs_from_instance"
    )
    mock_ensure_provider_is_available = mocker.patch(
        "snapcraft.parts.lifecycle.providers.ensure_provider_is_available"
    )
    mock_prepare_instance = mocker.patch(
        "snapcraft.parts.lifecycle.providers.prepare_instance"
    )
    mocker.patch(
        "snapcraft.models.project.Project.get_build_on", return_value="test-arch-1"
    )
    mocker.patch(
        "snapcraft.models.project.Project.get_build_for", return_value="test-arch-2"
    )

    # build the expected command to be executed in the provider
    parts = ["test-part-1", "test-part-2"]
    output = "test-output"
    manifest_image_information = "test-image-info"
    ua_token = "test-ua-token"  # noqa: S105 (hardcoded-password-string)
    http_proxy = "1.2.3.4"
    https_proxy = "5.6.7.8"
    expected_command = (
        ["snapcraft", "test"]
        + parts
        + [
            "--output",
            output,
            verbosity,
            "--debug",
            "--shell",
            "--shell-after",
            "--enable-manifest",
            "--manifest-image-information",
            manifest_image_information,
            "--build-for",
            "test-arch-2",
            "--ua-token",
            ua_token,
            "--enable-experimental-ua-services",
        ]
    )

    # set emitter mode
    emit.set_mode(emit_mode)

    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    parts_lifecycle._run_in_provider(
        project=project,
        command_name="test",
        parsed_args=argparse.Namespace(
            parts=parts,
            output=output,
            destructive_mode=False,
            use_lxd=False,
            provider=None,
            enable_manifest=True,
            manifest_image_information=manifest_image_information,
            bind_ssh=True,
            ua_token=ua_token,
            enable_experimental_ua_services=True,
            build_for=None,
            debug=True,
            shell=True,
            shell_after=True,
            http_proxy=http_proxy,
            https_proxy=https_proxy,
        ),
    )

    mock_ensure_provider_is_available.assert_called_once_with(mock_provider)
    mock_get_instance_name.assert_called_once_with(
        project_name="mytest",
        project_path=tmp_path,
        build_on="test-arch-1",
        build_for="test-arch-2",
    )
    mock_get_base_configuration.assert_called_once_with(
        alias=BuilddBaseAlias.JAMMY,
        instance_name="test-instance-name",
        http_proxy="1.2.3.4",
        https_proxy="5.6.7.8",
    )
    mock_provider.launched_environment.assert_called_with(
        project_name="mytest",
        project_path=ANY,
        base_configuration=mock_base_configuration,
        instance_name="test-instance-name",
        allow_unstable=False,
    )
    mock_prepare_instance.assert_called_with(
        instance=mock_instance, host_project_path=tmp_path, bind_ssh=True
    )
    mock_instance.execute_run.assert_called_once_with(
        expected_command, check=True, cwd=Path("/root/project")
    )
    mock_capture_logs_from_instance.assert_called_once()


def test_lifecycle_run_in_provider_try(
    mock_get_instance_name,
    mock_instance,
    mock_provider,
    mocker,
    snapcraft_yaml,
    tmp_path,
):
    """Test that "snapcraft try" mounts the host's prime dir before priming in the instance"""
    mock_base_configuration = Mock()
    mocker.patch(
        "snapcraft.parts.lifecycle.providers.get_base_configuration",
        return_value=mock_base_configuration,
    )
    mocker.patch("snapcraft.parts.lifecycle.providers.capture_logs_from_instance")
    mocker.patch("snapcraft.parts.lifecycle.providers.ensure_provider_is_available")
    mocker.patch("snapcraft.parts.lifecycle.providers.prepare_instance")
    mocker.patch(
        "snapcraft.models.project.Project.get_build_on", return_value="test-arch-1"
    )
    mocker.patch(
        "snapcraft.models.project.Project.get_build_for", return_value="test-arch-2"
    )

    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    parts_lifecycle._run_in_provider(
        project=project,
        command_name="try",
        parsed_args=argparse.Namespace(
            use_lxd=False,
            debug=False,
            bind_ssh=False,
            http_proxy=None,
            https_proxy=None,
        ),
    )

    expected_command = [
        "snapcraft",
        "try",
        "--verbosity=quiet",
        "--build-for",
        "test-arch-2",
    ]

    # Make sure the calls are made in the correct order: first the host 'prime' dir
    # is mounted, and _then_ the command is run in the instance.
    mock_instance.assert_has_calls(
        [
            call.mount(host_source=tmp_path / "prime", target=Path("/root/prime")),
            call.execute_run(expected_command, check=True, cwd=Path("/root/project")),
        ],
        any_order=False,
    )


def test_lifecycle_run_in_provider(
    mock_get_instance_name,
    mock_instance,
    mock_provider,
    mocker,
    snapcraft_yaml,
    tmp_path,
):
    """Verify snapcraft bases are handled properly when launching an instance."""
    mock_base_configuration = Mock()
    mocker.patch(
        "snapcraft.parts.lifecycle.providers.get_base_configuration",
        return_value=mock_base_configuration,
    )
    mocker.patch("snapcraft.parts.lifecycle.providers.capture_logs_from_instance")
    mocker.patch("snapcraft.parts.lifecycle.providers.ensure_provider_is_available")
    mocker.patch("snapcraft.parts.lifecycle.providers.prepare_instance")
    mocker.patch("snapcraft.models.project.Project.get_build_on")
    mocker.patch("snapcraft.models.project.Project.get_build_for")

    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    parts_lifecycle._run_in_provider(
        project=project,
        command_name="test",
        parsed_args=argparse.Namespace(
            use_lxd=False,
            debug=False,
            bind_ssh=False,
            http_proxy=None,
            https_proxy=None,
        ),
    )

    mock_provider.launched_environment.assert_called_with(
        project_name="mytest",
        project_path=ANY,
        base_configuration=mock_base_configuration,
        instance_name="test-instance-name",
        allow_unstable=False,
    )


def test_lifecycle_run_in_provider_devel_base(
    emitter,
    mock_get_instance_name,
    mock_instance,
    mock_provider,
    mocker,
    snapcraft_yaml,
    tmp_path,
):
    """Verify the `devel` base is handled properly when launching an instance."""
    mocker.patch(
        "snapcraft.models.project.Project.get_effective_base", return_value="devel"
    )
    mock_base_configuration = Mock()
    mocker.patch(
        "snapcraft.parts.lifecycle.providers.get_base_configuration",
        return_value=mock_base_configuration,
    )
    mocker.patch("snapcraft.parts.lifecycle.providers.capture_logs_from_instance")
    mocker.patch("snapcraft.parts.lifecycle.providers.ensure_provider_is_available")
    mocker.patch("snapcraft.parts.lifecycle.providers.prepare_instance")
    mocker.patch("snapcraft.models.project.Project.get_build_on")
    mocker.patch("snapcraft.models.project.Project.get_build_for")

    project = Project.unmarshal(snapcraft_yaml(base="core22"))
    parts_lifecycle._run_in_provider(
        project=project,
        command_name="test",
        parsed_args=argparse.Namespace(
            use_lxd=False,
            debug=False,
            bind_ssh=False,
            http_proxy=None,
            https_proxy=None,
        ),
    )

    emitter.assert_progress(
        "Running snapcraft with a devel instance is for testing purposes only.",
        permanent=True,
    )


def test_get_build_plan_single_element_matching(snapcraft_yaml, mocker, new_dir):
    """Test get_build_plan with a single matching element."""
    mocker.patch("craft_platforms.DebianArchitecture.from_host", return_value="arm64")
    yaml_data = {
        "base": "core22",
        "architectures": [{"build-on": "arm64", "build-for": "arm64"}],
    }

    snapcraft_yaml_data = snapcraft_yaml(**yaml_data)

    assert parts_lifecycle.get_build_plan(
        snapcraft_yaml_data, parsed_args=argparse.Namespace(build_for=None)
    ) == [("arm64", "arm64")]


def test_get_build_plan_build_for_all(snapcraft_yaml, mocker, new_dir):
    """Test get_build_plan with `build-for: all`."""
    mocker.patch("craft_platforms.DebianArchitecture.from_host", return_value="arm64")
    yaml_data = {
        "base": "core22",
        "architectures": [{"build-on": "arm64", "build-for": "all"}],
    }

    snapcraft_yaml_data = snapcraft_yaml(**yaml_data)

    assert parts_lifecycle.get_build_plan(
        snapcraft_yaml_data, parsed_args=argparse.Namespace(build_for=None)
    ) == [("arm64", "all")]


def test_get_build_plan_with_matching_elements(snapcraft_yaml, mocker, new_dir):
    """The build plan should only contain builds where `build-on` matches
    the host architecture.
    """
    mocker.patch("craft_platforms.DebianArchitecture.from_host", return_value="arm64")
    yaml_data = {
        "base": "core22",
        "architectures": [
            {"build-on": "arm64", "build-for": "amd64"},
            {"build-on": "arm64", "build-for": "arm64"},
            {"build-on": "armhf", "build-for": "armhf"},
        ],
    }

    snapcraft_yaml_data = snapcraft_yaml(**yaml_data)

    assert parts_lifecycle.get_build_plan(
        snapcraft_yaml_data, parsed_args=argparse.Namespace(build_for=None)
    ) == [
        ("arm64", "amd64"),
        ("arm64", "arm64"),
    ]


def test_get_build_plan_list_without_matching_element(snapcraft_yaml, mocker, new_dir):
    """The build plan should be empty when no build has a `build-on` that matches
    the host architecture.
    """
    mocker.patch("craft_platforms.DebianArchitecture.from_host", return_value="arm64")
    yaml_data = {
        "base": "core22",
        "architectures": ["ppc64el", "armhf"],
    }

    snapcraft_yaml_data = snapcraft_yaml(**yaml_data)

    assert (
        parts_lifecycle.get_build_plan(
            snapcraft_yaml_data, parsed_args=argparse.Namespace(build_for=None)
        )
        == []
    )


def test_get_build_plan_list_with_matching_element_and_env_var(
    snapcraft_yaml, mocker, monkeypatch, new_dir
):
    """The build plan should be filtered down when `SNAPCRAFT_BUILD_FOR` is defined."""
    mocker.patch("craft_platforms.DebianArchitecture.from_host", return_value="arm64")
    yaml_data = {
        "base": "core22",
        "architectures": [
            {"build-on": "arm64", "build-for": "arm64"},
            {"build-on": "arm64", "build-for": "armhf"},
        ],
    }

    snapcraft_yaml_data = snapcraft_yaml(**yaml_data)

    assert parts_lifecycle.get_build_plan(
        snapcraft_yaml_data, parsed_args=argparse.Namespace(build_for="arm64")
    ) == [("arm64", "arm64")]


def test_get_build_plan_list_without_matching_element_and_build_for_arg(
    snapcraft_yaml, mocker, monkeypatch, new_dir
):
    """The build plan should be empty when no plan has a matching `build_for`
    matching `SNAPCRAFT_BUILD_FOR.`"""
    mocker.patch("craft_platforms.DebianArchitecture.from_host", return_value="arm64")
    yaml_data = {
        "base": "core22",
        "architectures": [
            {"build-on": "arm64", "build-for": "arm64"},
            {"build-on": "arm64", "build-for": "armhf"},
        ],
    }

    snapcraft_yaml_data = snapcraft_yaml(**yaml_data)

    assert (
        parts_lifecycle.get_build_plan(
            snapcraft_yaml_data, parsed_args=argparse.Namespace(build_for="amd64")
        )
        == []
    )


@pytest.mark.slow
def test_patch_elf(snapcraft_yaml, mocker, new_dir):
    """Patch binaries if the ``enable-patchelf`` build attribute is defined."""
    run_patchelf_mock = mocker.patch("snapcraft.elf._patcher.Patcher._run_patchelf")
    shutil.copy("/bin/true", "elf.bin")
    callbacks.register_post_step(parts_lifecycle.patch_elf, step_list=[Step.PRIME])

    mocker.patch(
        "snapcraft.elf.elf_utils.get_dynamic_linker",
        return_value="/snap/core22/current/lib64/ld-linux-x86-64.so.2",
    )
    mocker.patch(
        "snapcraft.elf._patcher.Patcher.get_proposed_rpath",
        return_value=["/snap/core22/current/lib/x86_64-linux-gnu"],
    )
    mocker.patch("snapcraft.elf._patcher.Patcher.get_current_rpath", return_value=[])

    # don't load dependencies in a unit test
    mocker.patch.object(ElfFile, "load_dependencies")

    yaml_data = {
        "base": "core22",
        "confinement": "classic",
        "parts": {
            "p1": {
                "plugin": "dump",
                "source": ".",
                "build-attributes": ["enable-patchelf"],
            }
        },
    }
    project = Project.unmarshal(snapcraft_yaml(**yaml_data))

    parts_lifecycle._run_command(
        "pack",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=1,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            destructive_mode=True,
            shell=False,
            shell_after=False,
            use_lxd=False,
            enable_manifest=False,
            ua_token=None,
            parts=["p1"],
        ),
    )

    assert run_patchelf_mock.mock_calls == [
        call(
            patchelf_args=[
                "--set-interpreter",
                "/snap/core22/current/lib64/ld-linux-x86-64.so.2",
            ],
            elf_file_path=new_dir / "prime/elf.bin",
        )
    ]


@pytest.mark.slow
def test_patch_elf_with_override_prime(snapcraft_yaml, mocker, new_dir, emitter):
    """Patch binaries with `enable-patchelf`` and override-prime defined"""
    run_patchelf_mock = mocker.patch("snapcraft.elf._patcher.Patcher._run_patchelf")
    shutil.copy("/bin/true", "elf.bin")
    callbacks.register_post_step(parts_lifecycle.patch_elf, step_list=[Step.PRIME])

    mocker.patch(
        "snapcraft.elf.elf_utils.get_dynamic_linker",
        return_value="/snap/core22/current/lib64/ld-linux-x86-64.so.2",
    )
    mocker.patch(
        "snapcraft.elf._patcher.Patcher.get_proposed_rpath",
        return_value=["/snap/core22/current/lib/x86_64-linux-gnu"],
    )
    mocker.patch("snapcraft.elf._patcher.Patcher.get_current_rpath", return_value=[])

    # don't load dependencies in a unit test
    mocker.patch.object(ElfFile, "load_dependencies")

    yaml_data = {
        "base": "core22",
        "confinement": "classic",
        "parts": {
            "p1": {
                "plugin": "dump",
                "source": ".",
                "build-attributes": ["enable-patchelf"],
                "override-prime": "craftctl default",
            }
        },
    }
    project = Project.unmarshal(snapcraft_yaml(**yaml_data))

    parts_lifecycle._run_command(
        "pack",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=1,
        parsed_args=argparse.Namespace(
            directory=None,
            output=None,
            debug=False,
            destructive_mode=True,
            shell=False,
            shell_after=False,
            use_lxd=False,
            enable_manifest=False,
            ua_token=None,
            parts=["p1"],
        ),
    )

    # Simple verification that our expected message is being printed
    emitter.assert_progress(
        "Warning: 'enable-patchelf' feature will not apply to files primed "
        "by parts that use the 'override-prime' keyword. It's not possible "
        "to track file changes in the prime directory.",
        permanent=True,
    )

    # TODO: This is not working as expected, the patchelf should be called once
    # craft-parts fixed the issue with the override-prime
    run_patchelf_mock.assert_not_called()


@pytest.mark.parametrize("build_for", ["amd64", "arm64", "all"])
def test_lifecycle_write_metadata(
    build_for, snapcraft_yaml, project_vars, new_dir, mocker
):
    """Metadata, the manifest, and snap/snapcraft.yaml are written."""
    yaml_data = {
        "base": "core22",
        "architectures": [{"build-on": "amd64", "build-for": build_for}],
    }
    project = Project.unmarshal(snapcraft_yaml(**yaml_data))
    mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.pack.pack_snap")
    mock_write_metadata = mocker.patch("snapcraft.meta.snap_yaml.write")
    mock_write_manifest = mocker.patch("snapcraft.meta.manifest.write")

    parsed_args = argparse.Namespace(
        debug=False,
        destructive_mode=True,
        use_lxd=False,
        enable_manifest=True,
        ua_token=None,
        parts=[],
        manifest_image_information=None,
    )

    parts_lifecycle._run_command(
        "prime",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=parsed_args,
    )

    assert mock_write_metadata.mock_calls == [
        call(project, new_dir / "prime", arch=build_for)
    ]
    assert mock_write_manifest.mock_calls == [
        call(
            project,
            new_dir / "prime",
            arch=build_for,
            parts=mocker.ANY,
            start_time=mocker.ANY,
            image_information="{}",
            primed_stage_packages=[],
            project_file="snap/snapcraft.yaml",
        )
    ]
    source = new_dir / "snap" / "snapcraft.yaml"
    packed = new_dir / "prime" / "snap" / "snapcraft.yaml"
    assert packed.read_bytes() == source.read_bytes()


@pytest.mark.usefixtures("enable_partitions_feature", "project_vars")
def test_lifecycle_write_component_metadata(
    snapcraft_yaml, new_dir, mocker, stub_component_data
):
    """Component metadata should be written during the lifecycle."""
    yaml_data = snapcraft_yaml(base="core22", components=stub_component_data)
    project = Project.unmarshal(snapcraft_yaml(**yaml_data))
    mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.pack.pack_snap")
    mock_write = mocker.patch("snapcraft.meta.component_yaml.write")

    parsed_args = argparse.Namespace(
        debug=False,
        destructive_mode=True,
        use_lxd=False,
        enable_manifest=True,
        ua_token=None,
        parts=[],
        manifest_image_information=None,
    )

    parts_lifecycle._run_command(
        "prime",
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=parsed_args,
    )

    assert mock_write.mock_calls == [
        call(
            project=ANY,
            component_name="foo",
            component_prime_dir=new_dir / "partitions/component/foo/prime",
        ),
        call(
            project=ANY,
            component_name="bar-baz",
            component_prime_dir=new_dir / "partitions/component/bar-baz/prime",
        ),
    ]

    # assert the project data is intact, even if though the instance changed
    assert mock_write.mock_calls[0].kwargs["project"].marshal() == project.marshal()


@pytest.mark.usefixtures("enable_partitions_feature", "project_vars")
@pytest.mark.parametrize("step", ["pack", "snap"])
def test_lifecycle_pack_components(
    step, snapcraft_yaml, new_dir, mocker, stub_component_data
):
    """Pack components as part of the lifecycle."""
    yaml_data = snapcraft_yaml(base="core22", components=stub_component_data)
    project = Project.unmarshal(snapcraft_yaml(**yaml_data))
    mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.meta.component_yaml.write")
    mocker.patch("snapcraft.pack.pack_snap")
    mock_pack = mocker.patch("snapcraft.pack.pack_component")

    parsed_args = argparse.Namespace(
        debug=False,
        destructive_mode=True,
        use_lxd=False,
        enable_manifest=True,
        ua_token=None,
        parts=[],
        manifest_image_information=None,
        output=None,
    )

    parts_lifecycle._run_command(
        step,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=parsed_args,
    )

    assert mock_pack.mock_calls == [
        call(
            directory=new_dir / "partitions/component/foo/prime",
            compression="xz",
            output_dir=new_dir,
        ),
        call(
            directory=new_dir / "partitions/component/bar-baz/prime",
            compression="xz",
            output_dir=new_dir,
        ),
    ]


@pytest.mark.usefixtures("enable_partitions_feature", "project_vars")
@pytest.mark.parametrize("step", ["pack", "snap"])
@pytest.mark.parametrize("output", ["dir", "dir/file"])
def test_lifecycle_pack_components_with_output(
    output, step, snapcraft_yaml, new_dir, mocker, stub_component_data
):
    """Pack components when `--output` is passed with a directory or filename."""
    Path(new_dir / "dir").mkdir()
    yaml_data = snapcraft_yaml(base="core22", components=stub_component_data)
    project = Project.unmarshal(snapcraft_yaml(**yaml_data))
    mocker.patch("snapcraft.parts.PartsLifecycle.run")
    mocker.patch("snapcraft.meta.component_yaml.write")
    mocker.patch("snapcraft.pack.pack_snap")
    mock_pack = mocker.patch("snapcraft.pack.pack_component")

    parsed_args = argparse.Namespace(
        debug=False,
        destructive_mode=True,
        use_lxd=False,
        enable_manifest=True,
        ua_token=None,
        parts=[],
        manifest_image_information=None,
        output=output,
    )

    parts_lifecycle._run_command(
        step,
        project=project,
        parse_info={},
        assets_dir=Path(),
        start_time=datetime.now(),
        parallel_build_count=8,
        parsed_args=parsed_args,
    )

    assert mock_pack.mock_calls == [
        call(
            directory=new_dir / "partitions/component/foo/prime",
            compression="xz",
            output_dir=new_dir / "dir",
        ),
        call(
            directory=new_dir / "partitions/component/bar-baz/prime",
            compression="xz",
            output_dir=new_dir / "dir",
        ),
    ]


@pytest.mark.parametrize(
    "cmd", ["pull", "build", "stage", "prime", "pack", "snap", "clean"]
)
def test_lifecycle_warn_on_multiple_builds(
    cmd, mocker, snapcraft_yaml, new_dir, emitter
):
    """Warn if multiple snaps will be built in the same environment."""
    mocker.patch("snapcraft.parts.lifecycle._is_manager", return_value=False)
    mocker.patch("craft_platforms.DebianArchitecture.from_host", return_value="arm64")
    snapcraft_yaml(
        base="core22",
        architectures=[
            {"build-on": "arm64", "build-for": "arm64"},
            {"build-on": "arm64", "build-for": "armhf"},
        ],
    )

    mocker.patch("snapcraft.parts.lifecycle._run_command")

    parts_lifecycle.run(
        cmd,
        parsed_args=argparse.Namespace(
            destructive_mode=False,
            use_lxd=False,
            provider=None,
            ua_token=None,
            build_for=None,
        ),
    )

    emitter.assert_message(
        "Warning: Snapcraft is building multiple snaps in the same "
        "environment which may result in unexpected behavior."
    )
    emitter.assert_message(
        "For more information, check out: "
        "https://documentation.ubuntu.com/snapcraft/stable/explanation/architectures/#core22"
    )
