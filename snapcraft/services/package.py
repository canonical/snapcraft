# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2023-2024 Canonical Ltd.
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

"""Snapcraft Package service."""

from __future__ import annotations

import os
import pathlib
import shutil
from typing import Literal, cast

import yaml
from craft_application import PackageService, util
from craft_application.services.package import PackageFileEntry, package_file
from craft_application.util import strtobool
from craft_cli import emit
from typing_extensions import override

from snapcraft import const, errors, linters, models, pack
from snapcraft.errors import SnapcraftPrecreationEscapesPrimeError
from snapcraft.linters import LinterStatus
from snapcraft.meta import component_yaml, snap_yaml
from snapcraft.models import ContentPlug
from snapcraft.parts import extract_metadata as extract
from snapcraft.parts import update_metadata as update
from snapcraft.parts.setup_assets import (
    MediatedIconAsset,
    get_mediated_gui_assets,
    get_mediated_icon_asset,
    materialize_missing_hooks,
    provision_hooks,
    setup_assets,
    validate_command_chains,
)
from snapcraft.services import Lifecycle
from snapcraft.utils import get_component_name, process_version


class Package(PackageService):
    """Package service subclass for Snapcraft."""

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._package_output_dir: str | None = None
        self._mediated_icon_asset: MediatedIconAsset | None = None

    @package_file("meta/snap.yaml", partition_re="default")
    def _get_snap_yaml(self, partition: str | None = None) -> str:  # noqa: ARG002
        """Generate the mediated snap metadata file."""
        return util.dump_yaml(self.metadata.marshal())

    # The mediation partition name here is the artifact key from get_artifacts(),
    # which in Snapcraft is the bare component name instead of the fully qualified
    # partition name. Lifecycle.get_prime_dir and _prime_dir_for are also keyed
    # by bare component name.
    @package_file("meta/component.yaml", partition_re=r"(?!default$)[a-z0-9][a-z0-9-]*")
    def _get_component_yaml(self, partition: str | None = None) -> str:
        """Generate mediated component metadata files."""
        component_name = get_component_name(partition)
        if component_name is None:
            raise ValueError("Component metadata requires a component partition.")
        return component_yaml.get_str(self._project, component_name)

    @package_file("snap/manifest.yaml", partition_re="default")
    def _get_manifest_yaml(
        self,
        partition: str | None = None,  # noqa: ARG002
    ) -> str | Literal[False]:
        """Generate mediated manifest metadata when build-info is enabled."""
        if not strtobool(os.getenv("SNAPCRAFT_BUILD_INFO", "n")):
            return False

        lifecycle_service = cast(Lifecycle, self._services.lifecycle)
        return util.dump_yaml(lifecycle_service.generate_manifest().marshal())

    @package_file("meta/gadget.yaml", partition_re="default")
    def _get_gadget_yaml(
        self,
        partition: str | None = None,  # noqa: ARG002
    ) -> str | Literal[False] | None:
        """Generate mediated gadget metadata for core24+ gadget snaps.

        Returns ``False`` (leave existing file untouched) when this project
        should not be mediated (core22 snaps use the legacy copy path in
        ``setup_assets``) or when the project is not a gadget snap.
        """
        if self._project.type != const.ProjectType.GADGET:
            return False

        return self._read_project_metadata_file(
            "gadget.yaml",
            required=True,
            error_message="gadget.yaml is required for gadget snaps",
        )

    @package_file("meta/kernel.yaml", partition_re="default")
    def _get_kernel_yaml(
        self,
        partition: str | None = None,  # noqa: ARG002
    ) -> str | Literal[False] | None:
        """Generate mediated kernel metadata for core24+ kernel snaps.

        Returns ``False`` (leave existing file untouched) when this project
        should not be mediated (core22 snaps use the legacy copy path in
        ``setup_assets``) or when the project is not a kernel snap.
        """
        if self._project.type != const.ProjectType.KERNEL:
            return False

        return self._read_project_metadata_file("kernel.yaml")

    @override
    def setup(self) -> None:
        """Application-specific service setup."""
        from snapcraft.services import (  # noqa: PLC0415 (import-outside-top-level)
            Project,
        )

        super().setup()
        self._project_service = cast(Project, self._services.get("project"))
        build_plan = self._services.get("build_plan").plan()
        # The build plan will be empty if the project can't build on the host arch.
        # This may happen in commands that don't run the lifecycle, so we have to check
        # if the build plan exists first.
        if build_plan:
            self._build_for = build_plan[0].build_for
            self._platform = build_plan[0].platform

    @override
    def set_output_dir(self, path: pathlib.Path | str | None) -> None:
        """Follow the requested output dir so artifact paths match legacy packing."""
        self._package_output_dir = None if path is None else str(path)
        super().set_output_dir(pathlib.Path() if path is None else pathlib.Path(path))

    @property
    def _project(self) -> models.Project:
        """Get the project.

        This can be replaced with an upstream helper after
        https://github.com/canonical/craft-application/issues/878 is completed.
        """
        return cast(models.Project, self._project_service.get())

    @override
    def _extra_project_updates(self) -> bool:
        """Update the project from parse-info data and precreate prime targets.

        :returns: Whether the project or the prime directory was changed. A True
            value forces a repack, so it must not be returned unconditionally.
        """
        original_project = self._project.marshal()
        project_info = self._services.lifecycle.project_info
        extracted_metadata = extract.extract_lifecycle_metadata(
            self._project.adopt_info,
            self._project_service.get_parse_info(),
            project_info.work_dir,
            partitions=project_info.partitions,
        )
        update.update_from_extracted_metadata(
            self._project,
            metadata_list=extracted_metadata,
            assets_dir=self._get_assets_dir(),
            prime_dir=project_info.prime_dir,
        )

        prime_changed = False
        # precreate content targets and layout sources when using core26+
        # and bare base snaps
        if self._project.get_effective_base() not in ("core22", "core24"):
            prime_changed = self._precreate_layout_targets()
            prime_changed = self._precreate_plug_targets() or prime_changed

        return prime_changed or self._project.marshal() != original_project

    def _precreate_layout_targets(self) -> bool:
        """Create layout targets ahead of time for snapd to avoid ENOENT errors.

        :returns: Whether any target was created in the prime directory.
        """
        if self._project.layout is None:
            return False

        emit.debug("Pre-creating layout targets inside of snap")

        created = False
        for src, layout in self._project.layout.items():
            result = self._parse_layout_target(src, layout)
            if result is None:
                continue
            path, ltype = result

            file = self._maybe_get_target_in_snap(path)
            if file is None:
                continue

            to_create = self._concat_with_prime_dir(file)
            created = created or not to_create.exists()

            match ltype:
                case "bind" | "tmpfs":
                    emit.debug(
                        f"Layout target directory {path!r} maps to {str(file)!r} inside of the snap"
                    )
                    emit.debug(f"Creating {str(file)!r} in the prime directory")
                    to_create.mkdir(0o0755, parents=True, exist_ok=True)
                case "bind-file":
                    emit.debug(
                        f"Layout target file {path!r} maps to {str(file)!r} inside of the snap"
                    )
                    emit.debug(f"Creating {str(file)!r} in the prime directory")
                    to_create.parent.mkdir(0o0755, parents=True, exist_ok=True)
                    to_create.touch(0o0644)

        return created

    def _precreate_plug_targets(self) -> bool:
        """Create plug targets ahead of time for snapd to avoid ENOENT errors.

        :returns: Whether any target was created in the prime directory.
        """
        if self._project.plugs is None:
            return False

        emit.debug("Pre-creating plug targets inside of snap")

        plug_targets = []
        for name, plug in self._project.plugs.items():
            if isinstance(plug, ContentPlug) and plug.interface == "content":
                plug_targets.append(plug.target)
            elif name == "content":
                plug_targets.append(cast("dict[str, str]", plug)["target"])

        created = False
        for target in plug_targets:
            file = self._maybe_get_target_in_snap(target)
            if file is None:
                continue

            to_create = self._concat_with_prime_dir(file)
            created = created or not to_create.exists()

            emit.debug(
                f"Plug target directory {target!r} maps to {str(file)!r} inside of the snap"
            )
            emit.debug(f"Creating {str(file)!r} in the prime directory")
            to_create.mkdir(0o0755, parents=True, exist_ok=True)

        return created

    @staticmethod
    def _parse_layout_target(
        src: str, layout: dict[Literal["symlink", "bind", "bind-file", "type"], str]
    ) -> tuple[str, Literal["bind", "bind-file", "tmpfs"]] | None:
        """Extracts the layout type and its str-path.

        Below is an example of possible layout formats and what this method will
        do with each.

        layouts:
            # Returns (<bind-mount sourcedir>, "bind")
            <path>:
                bind: <bind-mount sourcedir>

            # Returns (<bind-mount sourcefile>, "bind-file")
            <path>:
                bind-file: <bind-mount sourcefile>

            # Returns (<path>, "tmpfs")
            <path>:
                type: tmpfs

            # Returns None
            <path>:
                symlink: <link-target>

        This method will also return None for malformed layouts, though these should
        always be caught by the project model validation before getting here.

        :returns: A tuple of (str-path, layout-type). The returned path is neither sanitized
            nor validated.
        """
        key, value = next(iter(layout.items()))

        match key:
            case "type":
                if value == "tmpfs":
                    return (src, "tmpfs")
                return None
            case "bind" | "bind-file":
                return (value, key)
            case _:
                return None

    @staticmethod
    def _maybe_get_target_in_snap(path: str) -> pathlib.Path | None:
        """Determine the path to create inside of a snap, if any, based on a layout or plug target.

        Paths beginning with "/" or "$SNAP" will end up in the final artifact, as will relative
        paths that do not begin with a variable (e.g. "foo", but not "$SNAP_DATA/foo").

        If the path is only "/" or "$SNAP", this is just the snap root and should always
        exist (no-op).

        :param path: String path to investigate
        :returns: A Path object that needs to be created, or None if nothing needs to be done.
        """
        # Make explicit references to the snap root ($SNAP) relative
        if path.startswith("$SNAP/"):
            path = path.removeprefix("$SNAP/")

        # Beginning with "/" is equivalent to beginning with "$SNAP". So likewise, make these relative too
        while path.startswith("/"):
            path = path.removeprefix("/")

        # At this point, if the string is empty, it was just a reference to the snap root. This should
        # always exist, so we can return early
        if not path:
            return None

        # If any $s remain, this is a special path that shouldn't be handled
        if "$" in path:
            return None

        return pathlib.Path(path)

    def _concat_with_prime_dir(self, path: pathlib.Path) -> pathlib.Path:
        """Concatenate a path onto the prime directory.

        :returns: Concatenated path
        :raises SnapcraftPrecreationEscapesPrimeError: When the resulting path is no longer relative
            to the prime directory."""

        prime_dir = self._services.lifecycle.prime_dir

        result = prime_dir / path
        if not result.resolve().is_relative_to(prime_dir):
            raise SnapcraftPrecreationEscapesPrimeError(path)

        return result

    def _pack_components(self, dest: pathlib.Path) -> dict[str, pathlib.Path]:
        component_map: dict[str, pathlib.Path] = {}

        if self._project.components is not None:
            for component_name, component in self._project.components.items():
                if compression := component.compression:
                    emit.debug(
                        f"Using {compression!r} compression for {component_name!r}."
                    )
                else:
                    compression = self._project.compression
                    emit.debug(
                        f"Using the snap's {compression!r} compression for {component_name!r}."
                    )

                filename = pack.pack_component(
                    cast(Lifecycle, self._services.lifecycle).get_prime_dir(
                        component_name
                    ),
                    compression=compression,
                    output_dir=dest,
                )
                component_map[component_name] = pathlib.Path(filename)

        return component_map

    def _component_artifact_path(self, component_name: str) -> pathlib.Path:
        """Return the expected output path for a component artifact."""
        if self._project.components is None:
            raise ValueError("Project does not define components.")

        component = self._project.components[component_name]
        filename = f"{self._project.name}+{component_name}"
        if component.version is not None:
            filename += f"_{component.version}"
        filename += ".comp"
        return pathlib.Path(pack._get_directory(self._get_output_dir())) / filename

    def _get_output_dir(self) -> str | None:
        """Return the requested pack output in the legacy pack_snap format."""
        if self._package_output_dir is None:
            return None
        return self._package_output_dir

    def _get_partition_assets_dir(self, component_name: str | None) -> pathlib.Path:
        """Return the project assets directory for a mediated artifact."""
        assets_dir = self._get_assets_dir()
        if component_name is None:
            return assets_dir

        return assets_dir / "component" / component_name

    @override
    def _prime_dir_for(self, partition_name: str | None) -> pathlib.Path:
        """Return the prime directory for the requested artifact.

        Component artifacts are keyed by component name in Snapcraft, while
        craft-application's default implementation expects full partition names.
        """
        if partition_name in (None, "default"):
            return self._services.lifecycle.prime_dir

        return cast(Lifecycle, self._services.lifecycle).get_prime_dir(
            get_component_name(partition_name)
        )

    @override
    def _gen_extra_assets(
        self, partition_name: str | None = None
    ) -> list[tuple[str | bytes | None | pathlib.Path, pathlib.Path]]:
        """Generate mediated hook and GUI assets for the requested artifact."""
        normalized_partition = get_component_name(partition_name)
        prime_dir = self._prime_dir_for(normalized_partition)
        assets_dir = self._get_partition_assets_dir(normalized_partition)

        assets: list[tuple[str | bytes | None | pathlib.Path, pathlib.Path]] = []
        project_hooks_dir = assets_dir / "hooks"
        if project_hooks_dir.is_dir():
            for hook in project_hooks_dir.iterdir():
                if hook.is_file():
                    assets.append((hook, prime_dir / "meta" / "hooks" / hook.name))

        if normalized_partition is None:
            if strtobool(os.getenv("SNAPCRAFT_BUILD_INFO", "n")):
                project_file = self._services.get("project").resolve_project_file_path()
                # Copy the project file into the snap as snap/snapcraft.yaml.
                assets.append((project_file, prime_dir / "snap" / "snapcraft.yaml"))

            gui_project_dir = assets_dir / "gui"
            gui_meta_dir = prime_dir / "meta" / "gui"
            if gui_project_dir.is_dir():
                for gui_asset in gui_project_dir.iterdir():
                    if gui_asset.is_file():
                        assets.append((gui_asset, gui_meta_dir / gui_asset.name))

            assets.extend(
                get_mediated_gui_assets(
                    self._project,
                    assets_dir=assets_dir,
                    prime_dir=prime_dir,
                    icon=self._mediated_icon_asset,
                )
            )

        return assets

    def _pack_snap(
        self, prime_dir: pathlib.Path, output_path: pathlib.Path
    ) -> pathlib.Path:
        """Pack the main snap artifact."""
        return pathlib.Path(
            pack.pack_snap(
                prime_dir,
                output=str(output_path),
                compression=self._project.compression,
                name=self._project.name,
                version=process_version(self._project.version),
                target=self._platform,
            )
        )

    def _run_lint_checks(self, prime_dir: pathlib.Path) -> None:
        """Run configured linters and stop packaging on errors."""
        issues = linters.run_linters(prime_dir, lint=self._project.lint)
        status = linters.report(issues, intermediate=True)

        if status in (LinterStatus.ERRORS, LinterStatus.FATAL):
            raise errors.LinterError("Linter errors found", exit_code=status)

    @override
    def get_artifacts(self) -> dict[str | None, pathlib.Path]:
        """Return the declared output artifacts for mediated packaging."""
        output_dir = self._get_output_dir()
        main_artifact = pathlib.Path(pack._get_directory(output_dir)) / cast(
            str,
            pack._get_filename(
                output_dir,
                self._project.name,
                process_version(self._project.version),
                self._platform,
            ),
        )
        artifacts: dict[str | None, pathlib.Path] = {None: main_artifact}
        for component_name in self._project.get_component_names():
            artifacts[component_name] = self._component_artifact_path(component_name)
        return artifacts

    @override
    def _pack(self, *, name: str | None = None, path: pathlib.Path) -> None:
        """Pack mediated artifacts."""
        self._run_lint_checks(self._services.lifecycle.prime_dir)

        if name in (None, "default"):
            prime_dir = self._services.lifecycle.prime_dir
            self._pack_snap(prime_dir=prime_dir, output_path=path)
            return

        if name not in self._project.get_component_names():
            raise ValueError(f"Unexpected artifact name: {name!r}")

        component_prime_dir = cast(Lifecycle, self._services.lifecycle).get_prime_dir(
            name
        )
        compression = self._project.compression
        if self._project.components and self._project.components[name].compression:
            compression = self._project.components[name].compression

        pack.pack_component(
            component_prime_dir,
            compression=compression,
            output_dir=path.parent,
        )

    @override
    def pack(self, prime_dir: pathlib.Path, dest: pathlib.Path) -> list[pathlib.Path]:
        """Create one or more packages as appropriate.

        :param prime_dir: Path to the directory to pack.
        :param dest: Directory into which to write the package(s).
        :returns: A list of paths to created packages.
        """
        self._run_lint_checks(prime_dir)

        snap_file = self._pack_snap(prime_dir=prime_dir, output_path=dest)
        component_map = self._pack_components(dest)
        self._resource_map = component_map

        return [snap_file] + list(component_map.values())

    def _get_assets_dir(self) -> pathlib.Path:
        """Return a snapcraft assets directory.

        Asset directories can exist in:

        - <PROJECT_ROOT>/snap
        - <PROJECT_ROOT>/build-aux/snap
        """
        project_dir = self._services.lifecycle.project_info.project_dir
        for asset_reldir in ("snap", "build-aux/snap"):
            asset_dir = project_dir / asset_reldir
            if asset_dir.exists():
                return asset_dir

        # This is for backwards compatibility with setup_assets(...)
        return project_dir / "snap"

    def _read_project_metadata_file(
        self,
        filename: str,
        *,
        required: bool = False,
        error_message: str | None = None,
    ) -> str | None:
        """Read a top-level project metadata file if it exists."""
        metadata_path = self._services.lifecycle.project_info.project_dir / filename
        if metadata_path.exists():
            return metadata_path.read_text(encoding="utf-8")

        if required:
            raise errors.SnapcraftError(error_message or f"{filename} is required")

        return None

    @override
    def _write_asset(
        self, source: str | bytes | None | pathlib.Path, destination: pathlib.Path
    ) -> None:
        """Write a mediated asset while preserving hook executability.

        Unchanged assets are not rewritten because their modification time is
        used to detect stale artifacts in ``_app_needs_repack``.
        """
        if not self._asset_changed(source, destination, None):
            emit.debug(f"Mediated file {str(destination)!r} is unchanged")
        elif isinstance(source, pathlib.Path):
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(source, destination)
        else:
            super()._write_asset(source, destination)

        if (
            destination.is_file()
            and destination.parent.name == "hooks"
            and destination.parent.parent.name in {"meta", "snap"}
        ):
            destination.chmod(0o755)

    @override
    def _package_file_changed(
        self, package_file: PackageFileEntry, partition_name: str | None
    ) -> bool:
        """Check if a package file differs from its primed copy.

        The manifest's start time is different on every invocation, so it is
        ignored to prevent rewriting an otherwise unchanged manifest.
        """
        if package_file.method_name != self._get_manifest_yaml.__name__:
            return super()._package_file_changed(package_file, partition_name)

        content = self._get_manifest_yaml(partition_name)
        if content is False:
            return False

        destination = self._prime_dir_for(partition_name) / package_file.relative_path
        if not destination.is_file():
            return True

        try:
            expected = yaml.safe_load(content)
            actual = yaml.safe_load(destination.read_text(encoding="utf-8"))
        except yaml.YAMLError:
            return True

        if not isinstance(expected, dict) or not isinstance(actual, dict):
            return expected != actual

        expected.pop("snapcraft-started-at", None)
        actual.pop("snapcraft-started-at", None)
        return expected != actual

    @override
    def _app_needs_repack(self, partition: str | None = None) -> bool:
        """Check if mediated files in prime were updated after the artifact.

        write_metadata() materializes mediated files into prime before the repack
        check runs, possibly in an earlier invocation such as ``snapcraft prime``,
        so comparing them with their sources can't detect changes. Since mediated
        files are only rewritten when their content changes, a mediated file (or a
        parent directory, for added or removed files) newer than the artifact means
        that the artifact is stale.
        """
        artifact_mtime = self.get_artifacts()[partition].stat().st_mtime_ns
        prime_dir = self._prime_dir_for(partition)

        paths = {
            prime_dir / entry.relative_path for entry in self._package_files(partition)
        }
        paths.update(
            destination for _, destination in self._gen_extra_assets(partition)
        )
        hooks_dir = prime_dir / "meta" / "hooks"
        if hooks_dir.is_dir():
            paths.update(hooks_dir.iterdir())
        paths.update({path.parent for path in paths})

        return any(
            path.exists() and path.stat().st_mtime_ns > artifact_mtime for path in paths
        )

    @override
    def _materialize_extra_assets(self, partition_name: str | None = None) -> None:
        """Materialize mediated hook and GUI assets, including hook provisioning."""
        super()._materialize_extra_assets(partition_name)
        normalized_partition = get_component_name(partition_name)
        prime_dir = self._prime_dir_for(normalized_partition)
        provision_hooks(prime_dir, overwrite=False)

        if normalized_partition is None:
            hooks = self._project.hooks
        else:
            if self._project.components is None:
                raise ValueError("Project does not define components.")

            hooks = self._project.components[normalized_partition].hooks

        materialize_missing_hooks(hooks, prime_dir)

    @override
    def write_metadata(self, path: pathlib.Path) -> None:
        """Write the project metadata to metadata.yaml in the given directory.

        :param path: The path to the prime directory.
        """
        lifecycle_service = cast(Lifecycle, self._services.lifecycle)
        for package in self._package_files(None):
            if not self._package_file_changed(package, None):
                continue

            generator = getattr(self, package.method_name)
            content = generator(None)
            if content is False:
                continue

            self._write_asset(content, path / package.relative_path)

        assets_dir = self._get_assets_dir()
        setup_assets(
            self._project,
            assets_dir=assets_dir,
            project_dir=self._services.lifecycle.project_info.project_dir,
            prime_dirs=lifecycle_service.prime_dirs,
            copy_hooks_and_gui=False,
        )
        self._mediated_icon_asset = get_mediated_icon_asset(
            self._project,
            assets_dir=assets_dir,
            prime_dir=lifecycle_service.prime_dir,
        )
        validate_command_chains(self._project, prime_dir=lifecycle_service.prime_dir)

        # These assets are mediated, but we create them here so they
        # will be part of primed tree contents.
        self._materialize_extra_assets(None)

        for component in self._project.get_component_names():
            self._materialize_package_files(component)
            self._materialize_extra_assets(component)

    @property
    def metadata(self) -> snap_yaml.SnapMetadata:
        """Get the metadata model for this project."""
        return snap_yaml.get_metadata_from_project(
            self._project,
            self._services.lifecycle.prime_dir,
            arch=self._build_for,
        )
