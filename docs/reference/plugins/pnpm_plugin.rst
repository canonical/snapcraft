.. _reference-pnpm-plugin:

pnpm plugin
===========

The pnpm plugin builds Node.js projects that use `pnpm <https://pnpm.io/>`_ to manage
their dependencies.


Keys
----

This plugin provides the following unique keys for core22 and higher snaps.


pnpm-version
~~~~~~~~~~~~

**Type**: string

**Default**: ``latest``

The version of pnpm to install. The value is an npm version or dist-tag.


pnpm-build-script
~~~~~~~~~~~~~~~~~

**Type**: string

The name of a script in the project's ``package.json`` to run after the dependencies
are installed. If the key isn't set, no script is run.


Dependencies
------------

For core22 and higher snaps, this plugin installs:

* ``nodejs``
* ``npm``


How it works
------------

During the build step, the plugin performs the following actions:

#. Install the version of pnpm declared by the ``pnpm-version`` key with npm. pnpm is
   installed outside of the part's install directory, so it isn't included in the snap.
#. Install the project's dependencies with ``pnpm install``.
#. If ``pnpm-build-script`` is set, run that script with ``pnpm run``.
#. Pack the project with ``pnpm pack``.
#. Install the resulting package into the part's install directory with npm.
