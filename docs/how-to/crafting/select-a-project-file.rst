.. meta::
    :description: Select the default project file or a snapcraft-<name>.yaml project variant for a build.

.. _how-to-select-a-project-file:

Select a project file
=====================

A project can contain more than one project file. Snapcraft loads the
:ref:`default project file <reference-project-files>`. Use this guide to load that
file, or a ``snapcraft-<name>.yaml`` project variant in the same directory.


Set the project file
--------------------

``SNAPCRAFT_PROJECT_FILE`` is a path from the project root.

.. code-block:: bash

    export SNAPCRAFT_PROJECT_FILE=build-aux/snap/snapcraft-fips.yaml
    snapcraft pack

``build-aux/snap/snapcraft-fips.yaml`` sits next to the default project file,
``build-aux/snap/snapcraft.yaml``.

To build the default project file when a ``project-variant`` hook is present, set
the variable to that file. Unsetting it runs the hook:

.. code-block:: bash

    export SNAPCRAFT_PROJECT_FILE=build-aux/snap/snapcraft.yaml

A local build uses ``SNAPCRAFT_PROJECT_FILE`` on the machine where you run Snapcraft.
A managed build, such as LXD or Multipass, receives the variable from that machine.
``snapcraft remote-build`` also reads it there, while it prepares the upload. The
build that Launchpad runs does not receive the variable. That build loads the
default project file unless the project contains a ``project-variant`` hook.


Add a project-variant hook
--------------------------

Use a hook when the build cannot set ``SNAPCRAFT_PROJECT_FILE``. A Launchpad build is
one of those builds.

Place an executable named ``project-variant`` in the same directory as the default
project file. The hook prints one path relative to the project root.

.. code-block:: bash
    :caption: build-aux/snap/project-variant

    #!/bin/sh
    printf '%s\n' build-aux/snap/snapcraft-fips.yaml

Make the file executable:

.. code-block:: bash

    chmod +x build-aux/snap/project-variant

The hook prints the path of a file that is already beside the default project file.
It leaves every ``snapcraft-<name>.yaml`` file unchanged. Commands that load the
project run the hook, while ``snapcraft version``, help, and shell completion do not.

For the full rules, see :ref:`reference-project-files`.
