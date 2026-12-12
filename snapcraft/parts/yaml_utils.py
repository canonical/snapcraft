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

"""YAML utilities for Snapcraft."""

import hashlib
import os
import re
import select
import selectors
import signal
import subprocess
import time
from collections.abc import Hashable
from dataclasses import dataclass
from pathlib import Path
from typing import Any, NoReturn, TextIO, cast

import craft_application.errors
import craft_cli
import yaml
import yaml.constructor
import yaml.error
import yaml.resolver
from craft_parts import ProjectVar, ProjectVarInfo

from snapcraft import const, errors, utils
from snapcraft.extensions import apply_extensions
from snapcraft.models import GrammarAwareProject

from . import grammar

_CORE_PART_KEYS = ["build-packages", "build-snaps"]
_CORE_PART_NAME = "snapcraft/core"


@dataclass
class _SnapProject:
    project_file: Path
    assets_dir: Path = Path("snap")


_PROJECT_FILE_ENV = "SNAPCRAFT_PROJECT_FILE"
_PROJECT_FILE_VARIANT = re.compile(r"^snapcraft-.+\.yaml$")
_PROJECT_VARIANT_HOOK_NAME = "project-variant"
_PROJECT_VARIANT_HOOK_TIMEOUT = 5
# After the hook exits, wait this long for a stopped child to close its pipes.
_HOOK_PIPE_SETTLE = 0.2
# A selected path is one short line. Further stdout is rejected, but still drained.
_HOOK_STDOUT_LIMIT = 4096
# A failed hook keeps the end of its standard error for the diagnostic.
_HOOK_STDERR_TAIL = 8192

_SNAP_PROJECT_FILES = [
    _SnapProject(project_file=Path("snapcraft.yaml")),
    _SnapProject(project_file=Path("snap/snapcraft.yaml")),
    _SnapProject(
        project_file=Path("build-aux/snap/snapcraft.yaml"),
        assets_dir=Path("build-aux/snap"),
    ),
    _SnapProject(project_file=Path(".snapcraft.yaml")),
]


def _check_duplicate_keys(node: yaml.Node) -> None:
    mappings = set()

    for key_node, _ in node.value:
        try:
            if key_node.value in mappings:
                raise yaml.constructor.ConstructorError(
                    "while constructing a mapping",
                    node.start_mark,
                    f"found duplicate key {key_node.value!r}",
                    node.start_mark,
                )
            mappings.add(key_node.value)
        except TypeError:
            # Ignore errors for malformed inputs that will be caught later.
            pass


def _dict_constructor(
    loader: yaml.Loader, node: yaml.MappingNode
) -> dict[Hashable, Any]:
    _check_duplicate_keys(node)

    # Necessary in order to make yaml merge tags work
    loader.flatten_mapping(node)
    value = loader.construct_pairs(node)

    try:
        return dict(value)
    except TypeError as type_error:
        raise yaml.constructor.ConstructorError(
            "while constructing a mapping",
            node.start_mark,
            "found unhashable key",
            node.start_mark,
        ) from type_error


class _SafeLoader(yaml.SafeLoader):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

        self.add_constructor(
            yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _dict_constructor
        )


def safe_load(filestream: TextIO) -> dict[str, Any]:
    """Safe load and parse YAML-formatted file to a dictionary.

    :returns: A dictionary containing the yaml data.

    :raises SnapcraftError: if the file could not be loaded and parsed.
    """
    try:
        return yaml.safe_load(filestream)
    except yaml.error.YAMLError as err:
        raise errors.SnapcraftError(f"snapcraft.yaml parsing error: {err!s}") from err


def get_base(filestream: TextIO) -> str | None:
    """Get the effective base from a snapcraft.yaml file.

    :param filename: The YAML file to load.

    :returns: Effective base of the project or None if the base cannot be determined.

    :raises SnapcraftError: If the yaml could not be loaded.
    """
    data = safe_load(filestream)
    return get_base_from_yaml(data)


def get_base_from_yaml(data: dict[str, Any]) -> str | None:
    """Get the effective base from a dictionary of yaml data.

    :param data: The YAML data to load.

    :returns: Effective base of the project or None if the base cannot be determined.

    :raises SnapcraftError: If the yaml could not be loaded.
    """
    return utils.get_effective_base(
        base=data.get("base"),
        build_base=data.get("build-base"),
        project_type=data.get("type"),
        name=data.get("name"),
    )


def load(filestream: TextIO) -> dict[str, Any]:
    """Load and parse a YAML-formatted file.

    :param filename: The YAML file to load.

    :returns: A dictionary of the yaml data.

    :raises SnapcraftError: if loading didn't succeed.
    :raises MissingBase: if there isn't a base in the project file.
    :raises MaintenanceBase: if the base is not supported.
    """
    build_base = get_base(filestream)

    if build_base is None:
        raise errors.MissingBase()
    if build_base in const.ESM_BASES:
        raise errors.MaintenanceBase(build_base)

    filestream.seek(0)

    try:
        return yaml.load(
            filestream,
            Loader=_SafeLoader,  # noqa: S506 Probable unsafe use of yaml.load()
        )
    except yaml.error.YAMLError as err:
        raise errors.SnapcraftError(f"snapcraft.yaml parsing error: {err!s}") from err


def apply_yaml(
    yaml_data: dict[str, Any], build_on: str, build_for: str
) -> dict[str, Any]:
    """Apply Snapcraft logic to yaml_data.

    Extensions are applied and advanced grammar is processed.
    The architectures data is reduced to architectures in the current build plan.

    :param yaml_data: The project YAML data.
    :param build_on: Architecture the snap project will be built on.
    :param build_for: Target architecture the snap project will be built to.

    :return: A dictionary of yaml data with snapcraft logic applied.
    """
    # validate project grammar
    GrammarAwareProject.validate_grammar(yaml_data)

    # Special Snapcraft Part
    core_part = {k: yaml_data.pop(k) for k in _CORE_PART_KEYS if k in yaml_data}
    if core_part:
        core_part["plugin"] = "nil"
        yaml_data["parts"][_CORE_PART_NAME] = core_part

    apply_extensions(yaml_data, arch=build_on, target_arch=build_for)

    # process grammar after extensions, which may append to 'assumes'
    if assumes := yaml_data.get("assumes"):
        craft_cli.emit.debug("Processing grammar for 'assumes'.")
        yaml_data["assumes"] = grammar.process_assumes(
            assumes=assumes, arch=build_on, target_arch=build_for
        )

    if "parts" in yaml_data:
        yaml_data["parts"] = grammar.process_parts(
            parts_yaml_data=yaml_data["parts"], arch=build_on, target_arch=build_for
        )

    if any(
        b.startswith("core22")
        for b in (
            yaml_data.get("base", ""),
            yaml_data.get("build-base", ""),
            yaml_data.get("name", ""),
        )
    ):
        # replace all architectures with the architectures in the current build plan
        yaml_data["architectures"] = [{"build-on": build_on, "build-for": build_for}]
    else:
        # replace all platforms with the platform in the current build plan
        yaml_data["platforms"] = {
            build_for: {"build-on": build_on, "build-for": build_for}
        }

    return yaml_data


def get_snap_project(
    project_dir: Path | None = None, *, run_hook: bool = True
) -> _SnapProject:
    """Find the snapcraft.yaml to load.

    When ``SNAPCRAFT_PROJECT_FILE`` is unset, the ``project-variant`` hook
    beside the default project file may print a path. Snapcraft assigns
    that variable.

    :param project_dir: The directory to search for the project yaml file. If not
    provided, the current working directory is used.
    :param run_hook: When false, do not run ``project-variant``. A set
        ``SNAPCRAFT_PROJECT_FILE`` is still used.

    :raises ProjectDirectoryMissingError: if the project directory does not exist.
    :raises ProjectDirectoryTypeError: if the project directory is not a directory.
    :raises ProjectFileMissingError: if the project file is not found.
    :raises SnapcraftError: if the selected project file is not the default
        project file or a snapcraft-<name>.yaml project variant in the same
        directory, or the project-variant hook fails.
    """
    if project_dir:
        if not project_dir.exists():
            raise craft_application.errors.ProjectDirectoryMissingError(project_dir)
        if not project_dir.is_dir():
            raise craft_application.errors.ProjectDirectoryTypeError(project_dir)
    else:
        project_dir = Path.cwd()

    for snap_project in _SNAP_PROJECT_FILES:
        try:
            (project_dir / snap_project.project_file).resolve(strict=True)
        except FileNotFoundError:
            continue
        except NotADirectoryError:
            raise craft_application.errors.ProjectDirectoryTypeError(
                snap_project.project_file,
                details="The 'snap' name is reserved for the project directory.",
                resolution="Rename or remove the file named 'snap'.",
            )

        return _with_project_file_override(project_dir, snap_project, run_hook=run_hook)

    raise craft_application.errors.ProjectFileMissingError(
        f"Project file 'snapcraft.yaml' not found in '{project_dir}'.",
        details="The project file could not be found.",
        resolution="Ensure the project file exists.",
        retcode=os.EX_NOINPUT,
    )


def _with_project_file_override(
    project_dir: Path, snap_project: _SnapProject, *, run_hook: bool = True
) -> _SnapProject:
    """Return ``snap_project`` or the file selected by ``SNAPCRAFT_PROJECT_FILE``.

    The variable is ignored when unset or blank. The ``project-variant``
    hook beside the default project file may then print a path, which
    Snapcraft assigns to the variable. A set value is a path relative to
    the project directory. It must be the default project file, or a
    ``snapcraft-<name>.yaml`` project variant in the same directory. The
    default project file's ``assets_dir`` is preserved.
    """
    selected = os.getenv(_PROJECT_FILE_ENV)
    if selected is not None and selected.strip():
        return _project_from_selected(project_dir, snap_project, selected.strip())

    if not run_hook:
        return snap_project

    hook = _find_project_variant_hook(project_dir, snap_project)
    if hook is None:
        return snap_project

    default_dir = project_dir / snap_project.project_file.parent
    before = _variant_file_hashes(default_dir)
    printed = _run_project_variant_hook(hook, project_dir)
    project = _project_from_selected(project_dir, snap_project, printed, from_hook=True)
    # The hook may choose an existing project variant. It must not rewrite one.
    if _variant_file_hashes(default_dir) != before:
        raise errors.SnapcraftError(
            "The project-variant hook changed a snapcraft-<name>.yaml project variant.",
            resolution=("Keep those files unchanged and print a path to one of them."),
        )
    os.environ[_PROJECT_FILE_ENV] = printed
    return project


def _project_from_selected(
    project_dir: Path,
    snap_project: _SnapProject,
    selected: str,
    *,
    from_hook: bool = False,
) -> _SnapProject:
    """Return the project file named by ``selected``."""
    variant = Path(selected)
    default = snap_project.project_file
    default_dir = project_dir / default.parent
    candidate = project_dir / variant

    if (
        variant.is_absolute()
        or ".." in variant.parts
        or not _is_allowed_project_filename(candidate.name, default.name)
        or not _is_in_directory(candidate.parent, default_dir)
    ):
        _reject_project_file_value(selected, default, from_hook=from_hook)

    try:
        resolved = candidate.resolve(strict=True)
    except FileNotFoundError:
        raise _missing_project_file(selected, from_hook=from_hook) from None
    except OSError:
        _reject_project_file_value(selected, default, from_hook=from_hook)

    if resolved.parent != default_dir.resolve() or not resolved.is_file():
        _reject_project_file_value(selected, default, from_hook=from_hook)

    return _SnapProject(
        project_file=Path(os.path.relpath(candidate, project_dir)),
        assets_dir=snap_project.assets_dir,
    )


def _missing_project_file(selected: str, *, from_hook: bool) -> errors.SnapcraftError:
    """Return the error for a project file that is not on disk."""
    if from_hook:
        return errors.SnapcraftError(
            f"The project-variant hook printed {selected!r}, which does not exist.",
            resolution="Print a path to a file beside the default project file.",
        )
    return errors.SnapcraftError(
        f"{_PROJECT_FILE_ENV} {selected!r} does not exist.",
        resolution=(f"Create that file, or unset {_PROJECT_FILE_ENV}."),
    )


def _reject_project_file_value(
    selected: str, default: Path, *, from_hook: bool = False
) -> NoReturn:
    """Raise because ``selected`` is not an allowed project file."""
    if from_hook:
        raise errors.SnapcraftError(
            f"The project-variant hook printed {selected!r}. It must be "
            f"the default project file {default.as_posix()!r} or a "
            "snapcraft-<name>.yaml project variant in the same directory.",
            resolution=(
                "Print the default project file or a snapcraft-<name>.yaml "
                "project variant beside it."
            ),
        )
    raise errors.SnapcraftError(
        f"{_PROJECT_FILE_ENV} {selected!r} must be the default project "
        f"file {default.as_posix()!r} or a snapcraft-<name>.yaml "
        "project variant in the same directory.",
        resolution=(
            f"Unset {_PROJECT_FILE_ENV} or set it to a path from the "
            "project directory: the default project file or a "
            "snapcraft-<name>.yaml project variant beside it."
        ),
    )


def _is_allowed_project_filename(candidate_name: str, default_name: str) -> bool:
    """Whether ``candidate_name`` is the default project file or a variant file."""
    return (
        candidate_name == default_name
        or _PROJECT_FILE_VARIANT.fullmatch(candidate_name) is not None
    )


def _is_in_directory(path: Path, directory: Path) -> bool:
    """Whether ``path`` resolves to ``directory``."""
    try:
        return path.resolve(strict=True) == directory.resolve(strict=True)
    except OSError:
        return False


def _find_project_variant_hook(
    project_dir: Path, snap_project: _SnapProject
) -> Path | None:
    """Return the project-variant hook beside the default project file."""
    candidate = (
        project_dir / snap_project.project_file.parent / _PROJECT_VARIANT_HOOK_NAME
    )
    if not candidate.is_file():
        return None
    root = project_dir.resolve()
    try:
        resolved = candidate.resolve(strict=True)
    except OSError as err:
        raise errors.SnapcraftError(
            f"The project-variant hook could not be resolved: {err.strerror}."
        ) from err
    if not resolved.is_relative_to(root):
        raise errors.SnapcraftError(
            "The project-variant hook must stay inside the project.",
            resolution="Point the hook at a file inside the project.",
        )
    return resolved


class _HookCapture:
    """One hook pipe, with a bound on the bytes Snapcraft retains."""

    def __init__(self, fd: int, *, limit: int, tail: bool) -> None:
        self.fd = fd
        self.limit = limit
        self.tail = tail
        self.data = bytearray()
        self.overflowed = False


def _run_project_variant_hook(hook: Path, project_dir: Path) -> str:
    """Run ``hook`` and return the single path it prints."""
    try:
        process = subprocess.Popen(  # noqa: S603 hook path is inside the project
            [os.fspath(hook)],
            cwd=project_dir,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            start_new_session=True,
        )
    except OSError as err:
        raise errors.SnapcraftError(
            f"The project-variant hook could not be run: {err.strerror}."
        ) from err

    stdout_pipe = process.stdout
    stderr_pipe = process.stderr
    if stdout_pipe is None or stderr_pipe is None:
        raise errors.SnapcraftError("The project-variant hook could not be run.")

    captures = (
        _HookCapture(stdout_pipe.fileno(), limit=_HOOK_STDOUT_LIMIT, tail=False),
        _HookCapture(stderr_pipe.fileno(), limit=_HOOK_STDERR_TAIL, tail=True),
    )
    for capture in captures:
        os.set_blocking(capture.fd, False)
    try:
        timed_out = _wait_for_project_variant_hook(process, captures)
        if not timed_out:
            _warn_for_leftover_hook_processes(process, captures)
    finally:
        stdout_pipe.close()
        stderr_pipe.close()
        if process.poll() is None:
            _stop_hook_process(process)

    stdout, stderr = captures
    if timed_out:
        _raise_hook_failure(
            "The project-variant hook timed out after "
            f"{_PROJECT_VARIANT_HOOK_TIMEOUT} seconds.",
            bytes(stderr.data),
        )
    if process.returncode != 0:
        _raise_hook_failure(
            f"The project-variant hook failed with exit code {process.returncode}.",
            bytes(stderr.data),
        )
    if stdout.overflowed:
        raise errors.SnapcraftError(
            "The project-variant hook must print one path.",
            resolution=(
                "Print a path relative to the project root and no other output."
            ),
        )
    return _parse_project_variant_hook_output(bytes(stdout.data))


def _wait_for_project_variant_hook(
    process: subprocess.Popen[bytes],
    captures: tuple[_HookCapture, ...],
) -> bool:
    """Read ``captures`` until ``process`` exits. Return True on timeout."""
    deadline = time.monotonic() + _PROJECT_VARIANT_HOOK_TIMEOUT
    selector = selectors.DefaultSelector()
    for capture in captures:
        selector.register(capture.fd, selectors.EVENT_READ, capture)
    try:
        while process.poll() is None:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                _stop_hook_process(process)
                _drain_hook_pipes(
                    captures, deadline=time.monotonic() + _HOOK_PIPE_SETTLE
                )
                return True
            if not selector.get_map():
                time.sleep(min(0.05, remaining))
                continue
            events = selector.select(timeout=min(0.1, remaining))
            for key, _mask in events:
                if not _read_hook_fd(key.data):
                    selector.unregister(key.fd)
    finally:
        selector.close()
    return False


def _warn_for_leftover_hook_processes(
    process: subprocess.Popen[bytes],
    captures: tuple[_HookCapture, ...],
) -> None:
    """Warn when the hook exits and leaves a child holding its pipes."""
    deadline = time.monotonic() + _HOOK_PIPE_SETTLE
    stopped = False
    if any(_hook_pipe_has_writer(capture.fd) for capture in captures):
        # Stop in-group children before reading. A child that keeps writing
        # would otherwise hold this drain open.
        _stop_hook_process(process)
        stopped = True
    while time.monotonic() < deadline:
        _drain_hook_pipes(captures, deadline=deadline)
        if not any(_hook_pipe_has_writer(capture.fd) for capture in captures):
            break
        time.sleep(0.01)
    if not stopped:
        return
    if any(_hook_pipe_has_writer(capture.fd) for capture in captures):
        craft_cli.emit.warning(
            "The project-variant hook left a process running. "
            "Snapcraft did not wait for it."
        )
        return
    craft_cli.emit.warning(
        "The project-variant hook left a child running. Snapcraft stopped it."
    )


def _drain_hook_pipes(captures: tuple[_HookCapture, ...], *, deadline: float) -> None:
    """Read hook pipes until they go idle or ``deadline`` passes.

    Retained bytes stay within each capture's limit. Nothing is written to
    Snapcraft's own stderr: that write can block when stderr is a full pipe
    and would stop the hook timeout from being checked.
    """
    for capture in captures:
        while time.monotonic() < deadline and _read_hook_fd(capture):
            if not _hook_fd_is_readable(capture.fd):
                break


def _read_hook_fd(capture: _HookCapture) -> bool:
    """Read one ready chunk. Return False at end of file."""
    try:
        chunk = os.read(capture.fd, 4096)
    except BlockingIOError:
        return True
    if not chunk:
        return False
    _retain_hook_output(capture, chunk)
    return True


def _retain_hook_output(capture: _HookCapture, chunk: bytes) -> None:
    """Keep ``chunk`` without letting the capture grow without bound."""
    if capture.tail:
        capture.data.extend(chunk)
        excess = len(capture.data) - capture.limit
        if excess > 0:
            del capture.data[:excess]
        return
    if capture.overflowed:
        return
    room = capture.limit - len(capture.data)
    if len(chunk) <= room:
        capture.data.extend(chunk)
        return
    capture.data.extend(chunk[:room])
    capture.overflowed = True


def _hook_fd_is_readable(fd: int) -> bool:
    """Return True when ``fd`` has data waiting."""
    poller = select.poll()
    poller.register(fd, select.POLLIN)
    return bool(poller.poll(0))


def _hook_pipe_has_writer(fd: int) -> bool:
    """Return True when some process still holds the write end of ``fd``."""
    poller = select.poll()
    poller.register(fd, select.POLLHUP)
    events = poller.poll(0)
    if not events:
        return True
    return (events[0][1] & select.POLLHUP) == 0


def _stop_hook_process(process: subprocess.Popen[bytes]) -> None:
    """Stop the hook and any process still in its process group."""
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        if process.poll() is None:
            process.kill()
    if process.poll() is None:
        process.wait()


def _raise_hook_failure(message: str, stderr: bytes) -> NoReturn:
    """Raise because the project-variant hook failed, keeping its standard error."""
    text = stderr.decode("utf-8", errors="replace").strip()
    raise errors.SnapcraftError(message, details=text or None)


def _parse_project_variant_hook_output(stdout: bytes) -> str:
    """Return the one relative path printed by the project-variant hook."""
    try:
        text = stdout.decode("utf-8")
    except UnicodeDecodeError:
        raise errors.SnapcraftError(
            "The project-variant hook must print one path."
        ) from None
    if text.endswith("\n"):
        text = text[:-1]
        if text.endswith("\r"):
            text = text[:-1]
    if not text or "\0" in text or "\n" in text or "\r" in text:
        raise errors.SnapcraftError(
            "The project-variant hook must print one path.",
            resolution=(
                "Print a path relative to the project root and no other output."
            ),
        )
    return text


def _variant_file_hashes(directory: Path) -> dict[str, bytes]:
    """Return the SHA-256 of each snapcraft-<name>.yaml file in ``directory``."""
    try:
        candidates = list(directory.iterdir())
    except OSError as err:
        raise _variant_read_error(directory, err) from err

    hashes: dict[str, bytes] = {}
    for path in candidates:
        try:
            if _PROJECT_FILE_VARIANT.fullmatch(path.name) and path.is_file():
                hashes[path.name] = hashlib.sha256(path.read_bytes()).digest()
        except OSError as err:
            raise _variant_read_error(path, err) from err
    return hashes


def _variant_read_error(path: Path, err: OSError) -> errors.SnapcraftError:
    """Return the error for a project variant that could not be read."""
    detail = err.strerror or str(err)
    return errors.SnapcraftError(
        f"Could not read project variant {path.as_posix()!r}: {detail}."
    )


def extract_parse_info(yaml_data: dict[str, Any]) -> dict[str, list[str]]:
    """Remove parse-info data from parts.

    :param yaml_data: The project YAML data.

    :return: The extracted parse info for each part.
    """
    parse_info: dict[str, list[str]] = {}

    if "parts" in yaml_data:
        for name, data in yaml_data["parts"].items():
            if "parse-info" in data:
                parse_info[name] = data.pop("parse-info")

    return parse_info


def process_yaml(project_file: Path) -> dict[str, Any]:
    """Process yaml data from file into a dictionary.

    :param project_file: Path to project.

    :raises SnapcraftError: if the project yaml file cannot be loaded.
    :raises MissingBase: if there isn't a base in the project file.
    :raises MaintenanceBase: if the base is not supported.

    :return: The processed YAML data.
    """
    try:
        with open(project_file, encoding="utf-8") as yaml_file:
            yaml_data = load(yaml_file)
    except OSError as err:
        msg = err.strerror
        if err.filename:
            msg = f"{msg}: {err.filename!r}."
        # Casting as a str as OSError should always contain an error message
        raise errors.SnapcraftError(cast(str, msg)) from err

    return yaml_data


def create_project_vars(project: dict[str, Any]) -> ProjectVarInfo:
    """Create project variables for the version, grade, and each component's version.

    :param project: The project data.

    :returns: The project variables.
    """
    # always create project vars for the top-level version and grade
    project_vars: dict[str, Any] = {
        "version": ProjectVar(
            value=project.get("version"),
            part_name=project.get("adopt-info"),
        ).marshal(),
        "grade": ProjectVar(
            value=project.get("grade"),
            part_name=project.get("adopt-info"),
        ).marshal(),
    }

    # if components are defined, create a project var for each component's version
    # (which are different than the top-level version)
    if components := project.get("components"):
        project_vars["components"] = {}
        for name, component in components.items():
            project_vars["components"][name] = {}
            project_vars["components"][name]["version"] = ProjectVar(
                value=component.get("version"),
                part_name=component.get("adopt-info"),
            ).marshal()

    craft_cli.emit.debug(f"Created project variables {project_vars}.")
    return ProjectVarInfo.unmarshal(project_vars)
