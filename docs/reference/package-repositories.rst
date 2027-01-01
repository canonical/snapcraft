.. _reference-package-repositories:

Package repositories
====================

When building a snap and constructing a part, package dependencies are listed as either
package names or snaps for the snap's build environment. This is covered in
:ref:`how-to-manage-dependencies`.

For a default Snapcraft installation, the build environment is invariably some version
of Ubuntu. Consequently, dependencies are listed using their APT package names and are
retrieved from the set of repositories officially supported by the distribution.

Using the ``package-repositories`` key, it's possible to add your own APT repositories
as sources for the ``build-packages`` and ``stage-packages`` keys, including those
listed on a Personal Package Archive (PPA), which serves personally hosted non-standard
packages.

For more information on how to configure package repositories, see :external+craft-archives:doc:`reference/repo_properties` in the Craft Archives documentation.


Architecture-specific repositories
----------------------------------

The ``package-repositories`` key supports :ref:`advanced grammar
<reference-advanced-grammar>`, so you can add repositories only when building on or for
certain architectures.

The following example adds the Ubuntu ports archive only when the snap is built on
AMD64 for ARM64, such as when cross-compiling. Project variables such as
``$CRAFT_ARCH_BUILD_FOR`` are expanded after the grammar is processed.

.. code-block:: yaml
    :caption: snapcraft.yaml

    package-repositories:
      - on amd64 to arm64:
        - type: apt
          architectures: [$CRAFT_ARCH_BUILD_FOR]
          formats: [deb, deb-src]
          components: [main]
          suites: [resolute, resolute-updates, resolute-backports]
          key-id: F6ECB3762474EDA9D21B7022871920D1991BC93C
          url: http://ports.ubuntu.com/ubuntu-ports
