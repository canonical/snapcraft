.. meta::
    :description: How Snapcraft chooses the project file, including SNAPCRAFT_PROJECT_FILE and the project-variant hook.

.. _reference-project-files:

Project files
=============

Snapcraft loads one project file for a build. The file it finds without any selection
is the default project file.


Default project file
--------------------

Snapcraft searches the project root and uses the first file that exists:

#. ``snapcraft.yaml``
#. ``snap/snapcraft.yaml``
#. ``build-aux/snap/snapcraft.yaml``
#. ``.snapcraft.yaml``

For core22, hooks and icons are read from the directory of that file. For
``build-aux/snap/snapcraft.yaml``, the directory is ``build-aux/snap``. For the other
three files, the directory is ``snap``.

For core24 and newer, hooks and icons are read from the first of these directories
that exists:

#. ``snap/``
#. ``build-aux/snap/``

If neither directory exists, Snapcraft uses ``snap/``. On both bases, local keys
are read from ``snap/keys/``. When the default project file is
``build-aux/snap/snapcraft.yaml``, they are read from ``build-aux/snap/keys/``.


.. _reference-snapcraft-project-file:

SNAPCRAFT_PROJECT_FILE
----------------------

``SNAPCRAFT_PROJECT_FILE`` selects the project file. The value is a path relative to the
project root. It must name the default project file, or a ``snapcraft-<name>.yaml``
project variant in the same directory.

.. code-block:: bash

    export SNAPCRAFT_PROJECT_FILE=build-aux/snap/snapcraft-fips.yaml

If the variable is unset or blank, Snapcraft runs the ``project-variant`` hook when
that hook is present. A blank value is treated as unset. With no hook, Snapcraft
keeps the default project file. To select that file while a hook is present, set
``SNAPCRAFT_PROJECT_FILE`` to its path.

The path cannot be absolute and cannot contain ``..``. If the path is a symlink, the
file it resolves to must stay in the default project file's directory.

A managed build receives ``SNAPCRAFT_PROJECT_FILE`` when you set it on the host. If you
leave it unset, Snapcraft runs the ``project-variant`` hook before it starts the
build and passes the chosen path into the build.

``snapcraft remote-build`` reads the variable on the workstation while it prepares
the upload. The Launchpad build does not receive the variable. That build loads the
default project file unless the project contains a ``project-variant`` hook.

When ``SNAPCRAFT_BUILD_INFO`` is set, Snapcraft packs the selected file as
``snap/snapcraft.yaml``. ``snapcraft-project-file`` in the manifest records
the selected path from the project root, such as
``build-aux/snap/snapcraft-fips.yaml``.


.. _reference-project-variant-hook:

project-variant hook
--------------------

If ``SNAPCRAFT_PROJECT_FILE`` is unset, Snapcraft runs an executable named
``project-variant`` in the same directory as the default project file. The hook prints
one path relative to the project root, and an optional newline. Snapcraft assigns that
path to ``SNAPCRAFT_PROJECT_FILE``. Later lookups in the same build read the variable and
do not run the hook again.

The hook is not a snap hook. Place it beside the default project file, not in
``snap/hooks/``. Snapcraft does not pack this file into the snap.

.. code-block:: text

    build-aux/snap/
    ├── project-variant
    ├── snapcraft-fips.yaml
    └── snapcraft.yaml

Snapcraft executes the hook directly, with no arguments. The working directory is the
project root. Standard input is ``/dev/null``. Snapcraft stops the hook after 5
seconds. A non-zero exit status fails the build, and Snapcraft includes the
hook's standard error in the error details. If the hook is a symlink, the resolved
file must stay inside the project.

The printed path follows the same rules as ``SNAPCRAFT_PROJECT_FILE``.

Before the hook runs, Snapcraft records the SHA-256 digest of every
``snapcraft-<name>.yaml`` file beside the default project file. After the hook
returns, those files must be unchanged. The hook can print the path of the default
project file. That file is not part of the digest check.

The hook can read the build environment. When ``SNAPCRAFT_IMAGE_INFO`` is set, the
hook can use that value when it chooses the path.

A set ``SNAPCRAFT_PROJECT_FILE`` skips the hook. Snapcraft runs the hook at startup.
``snapcraft version``, help, and shell completion do not.
