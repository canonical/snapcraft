#!/usr/bin/env python3
#
# -*- Mode:Python; indent-tabs-mode:nil; tab-width:4 -*-
#
# Copyright 2025 Canonical Ltd.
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

"""Creation of schema for snapcraft.yaml."""

if __name__ == "__main__":
    import json

    import pydantic

    from snapcraft.models.project import SnapcraftProject

    schema = pydantic.TypeAdapter(SnapcraftProject).json_schema()

    # The root-level 'assumes' key supports advanced grammar, so its entries
    # can be grammar clauses instead of plain strings.
    for project in schema["$defs"].values():
        if assumes := project.get("properties", {}).get("assumes"):
            assumes["items"] = {}

    print(json.dumps(schema, indent="  "))
