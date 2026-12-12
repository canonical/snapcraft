.. meta::
    :description: Learn about the new features, changes, and fixes introduced in Snapcraft 9.3.

.. _release-9.3:

Snapcraft 9.3 release notes
===========================

08 December 2026

Learn about the new features, changes, and fixes introduced in Snapcraft 9.3.


Requirements and compatibility
------------------------------

See :ref:`reference-system-requirements` for information on the minimum hardware and
installed software.


What's new
----------

Snapcraft 9.3 brings the following features, integrations, and improvements.

Experimental KDE neon 6 support for core26
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The :ref:`KDE neon 6 extension <reference-kde-neon-extensions>` now has experimental
support for core26 snaps. Kvantum theming is bundled with the content snap for KDE
Frameworks 6, so apps render correctly in LXQt environments without an extra content
plug. Projects that use PySide6 can opt in by declaring the ``kde-pyside6-core26-sdk``
snap in a part's ``build-snaps``.

To enable experimental extensions, see :ref:`how-to-enable-experimental-extensions`.


Select a project file
~~~~~~~~~~~~~~~~~~~~~

Snapcraft can load the default project file or a ``snapcraft-<name>.yaml`` project
variant in the same directory. Set ``SNAPCRAFT_PROJECT_FILE`` to a path from the project
root, or add a ``project-variant`` executable beside the default project file. The
hook prints the path when the variable is unset. A managed build receives the
variable from the host. A Launchpad build does not, so the hook selects the file
during that build. When ``SNAPCRAFT_BUILD_INFO`` is set, the selected file is
packed as ``snap/snapcraft.yaml``. ``snap/manifest.yaml`` records the selected
path from the project root in ``snapcraft-project-file``.

See :ref:`how-to-select-a-project-file`.


Minor features
--------------

Snapcraft 9.3 brings the following minor changes.

Updated patchelf to 0.19
~~~~~~~~~~~~~~~~~~~~~~~~

Snapcraft uses patchelf to patch binaries in classic snaps. Snapcraft updated its
bundled copy of patchelf from version 0.9 to 0.19. This update fixes a number of issues
with patching binaries.

Pause progressive releases
~~~~~~~~~~~~~~~~~~~~~~~~~~

Progressive releases can now be paused by passing the ``--pause`` flag to the
:ref:`release command <ref_commands_release>`. The
:ref:`how-to-manage-revisions-and-releases` details this flag's usage.


Performance improvements
------------------------

Snapcraft 9.3 includes the following performance improvements.

Faster configure hook runs
~~~~~~~~~~~~~~~~~~~~~~~~~~

The configure hook now imports fewer modules and runs about five times faster. This
prevents the configure hook for Snapcraft itself from timing out in slower environments
like emulated RISC-V 64-bit systems.

Faster stage and prime filtering
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Previously, the stage and prime steps slowed down quadratically as the number of
excluded files and directories grew. This filtering now scales linearly with the size of
the snap's payload. For projects that exclude tens of thousands of files, this can speed
up the stage and prime steps by several orders of magnitude.

Faster binary patching
~~~~~~~~~~~~~~~~~~~~~~

With the patchelf update, Snapcraft now patches binaries with half as many patchelf
calls. This cuts the time spent patching by up to 35%.


Backwards-incompatible changes
------------------------------

The following changes are incompatible with previous versions of Snapcraft.

KDE neon 6 changes for core22 and core24
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The KDE Neon 6 extension no longer connects to the ``gtk-2-themes`` plug for
core22 and core24 snaps. GTK2 themes aren't usable by Qt6 applications and the
GTK2 theme folders they expose inside the confinement could break the GTK3 platform
theme.

Core24 snaps no longer get the ``/usr/share/libdrm`` and ``/usr/share/drirc.d``
layouts from the extension. If the application needs them, add the layouts
in your project file. To add the libdrm layout, for example, you'd declare:

.. code-block:: yaml

    layout:
      /usr/share/libdrm:
        bind: $SNAP/kf6/usr/share/libdrm

The extension no longer connects the ``lxqt-support`` content snap and the
``/usr/share/Kvantum`` layout was removed. To keep Kvantum theming on core22 and core24,
declare an ``lxqt-support-<base>`` content plug and the ``/usr/share/Kvantum`` layout in
your project file.

Finally, core22 and core24 snaps no longer get the ``libglx-dev``, ``libgl-dev``, and
``libglvnd-dev`` build packages from the extension. If your build requires them,
add them to your part's :ref:`build-packages <PartSpec.build_packages>` key.

Fixed bugs and issues
---------------------

The following issues have been resolved in Snapcraft 9.3.

.. _release-notes-fixes-9.3.0:

Snapcraft 9.3.0
~~~~~~~~~~~~~~~

- `snapcraft#6330 <https://github.com/canonical/snapcraft/issues/6330>`__ snapcraft's
  rust plugin stopped auto-provisioning rustup
- `snapcraft#6381 <https://github.com/canonical/snapcraft/issues/6381>`__ lxd
  randomly fails with ``Failed to run: /snap/lxd/current/sbin/lxd forkstart``
- `snapcraft#6501 <https://github.com/canonical/snapcraft/issues/6501>`__ Misleading
  'unable to determine source type' error when packing from inside the snap/ directory
- `snapcraft#6577 <https://github.com/canonical/snapcraft/pull/6577>`__ fix(confdb):
  align schema template and models with snapd
- `snapcraft#6608 <https://github.com/canonical/snapcraft/issues/6608>`__
  Trying to pack an armhf snap on arm64 doesn't work
- `craft-cli#378 <https://github.com/canonical/craft-cli/issues/378>`__ Broken pipe
  when trimming lines (head)
- `craft-parts#496 <https://github.com/canonical/craft-parts/issues/496>`__ part
  ``build-snaps`` channel change doesn't work without a ``clean``
- `craft-parts#1460 <https://github.com/canonical/craft-parts/issues/1460>`__
  ``organize`` with mapping like ``{app: app/app}`` when ``app`` is a directory not
  working as expected.
- `craft-parts#1632 <https://github.com/canonical/craft-parts/pull/1632>`__ fix: wait
  for snapd to be ready between store query retries
- `craft-parts#1751 <https://github.com/canonical/craft-parts/issues/1751>`__
  ``stage-packages`` is nondeterministic
- `craft-providers#250 <https://github.com/canonical/craft-providers/issues/250>`__
  bases: command output is not logged nor shown on error
- `craft-providers#447 <https://github.com/canonical/craft-providers/issues/447>`__
  Base instance does not stop when setup fails
- `craft-providers#757 <https://github.com/canonical/craft-providers/issues/757>`__
  craft-providers leaves base lxd instance running on error
- `craft-providers#1044 <https://github.com/canonical/craft-providers/issues/1044>`__
  snapd fails to start in ``ubuntu@20.04`` bases on hosts running Linux 7.0.0+
- `LP#2161202 <https://bugs.launchpad.net/snapcraft/+bug/2161202>`__ rust plugin not
  working on core24


Contributors
------------

We would like to express a big thank you to all the people who contributed to
this release.

:literalref:`@alesancor1 <https://github.com/alesancor1>`,
:literalref:`@artivis <https://github.com/artivis>`,
:literalref:`@bepri <https://github.com/bepri>`,
:literalref:`@carlcsaposs-canonical <https://github.com/carlcsaposs-canonical>`,
:literalref:`@cmatsuoka <https://github.com/cmatsuoka>`,
:literalref:`@dangertoaster <https://github.com/dangertoaster>`,
:literalref:`@Deep-Axe <https://github.com/Deep-Axe>`,
:literalref:`@gaborbk-canonical <https://github.com/gaborbk-canonical>`,
:literalref:`@gcomneno <https://github.com/gcomneno>`,
:literalref:`@GreyViperTooth <https://github.com/GreyViperTooth>`,
:literalref:`@Harsh23Kashyap <https://github.com/Harsh23Kashyap>`,
:literalref:`@jahn-junior <https://github.com/jahn-junior>`,
:literalref:`@james-garner-canonical <https://github.com/james-garner-canonical>`,
:literalref:`@Kyuyrii <https://github.com/Kyuyrii>`,
:literalref:`@lczyk <https://github.com/lczyk>`,
:literalref:`@lengau <https://github.com/lengau>`,
:literalref:`@medubelko <https://github.com/medubelko>`,
:literalref:`@mr-cal <https://github.com/mr-cal>`,
:literalref:`@ScarlettGatelyMoore <https://github.com/ScarlettGatelyMoore>`,
:literalref:`@seung-waedet <https://github.com/seung-waedet>`,
:literalref:`@Shahzeb-DataEngineer <https://github.com/Shahzeb-DataEngineer>`,
:literalref:`@sidalit <https://github.com/sidalit>`,
:literalref:`@smethnani <https://github.com/smethnani>`,
:literalref:`@st3v3nmw <https://github.com/st3v3nmw>`,
:literalref:`@steinbro <https://github.com/steinbro>`,
:literalref:`@Tessstarkbankai <https://github.com/Tessstarkbankai>`,
:literalref:`@tigarmo <https://github.com/tigarmo>`,
and :literalref:`@upils <https://github.com/upils>`
