"""Update App code/metadata while retaining its installed [config] values."""

import argparse
import json
import os
from pathlib import Path
import re
import shutil

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib


def update_app(source, destination):
    source, destination = Path(source).resolve(), Path(destination).resolve()
    if source == destination or destination.is_relative_to(source):
        raise ValueError("App source and destination must be separate directories")
    incoming = (source / "app.toml").read_text(encoding="utf-8")
    manifest = tomllib.loads(incoming)
    current = destination / "app.toml"
    if current.exists():
        previous = tomllib.loads(current.read_text(encoding="utf-8"))
        if previous["id"] != manifest["id"]:
            raise ValueError("App identity changed")
        values = dict(manifest.get("config", {}))
        old_values = previous.get("config", {})
        removed = old_values.keys() - values.keys()
        if removed:
            raise ValueError(
                "Installed settings removed from new schema: "
                + ", ".join(sorted(removed))
            )
        values.update(old_values)
        if values:
            table = (
                "[config]\n"
                + "".join(
                    key
                    + " = "
                    + json.dumps(value, ensure_ascii=False, allow_nan=False)
                    + "\n"
                    for key, value in values.items()
                )
                + "\n"
            )
            incoming, count = re.subn(
                r"(?ms)^\[config\][^\n]*\n.*?(?=^\[|\Z)", lambda match: table, incoming
            )
            if count != 1:
                raise ValueError("Expected one App config table")

    # Keep the existing manifest intact until the replacement has been prepared.
    def ignore(directory, names):
        return ["app.toml"] if Path(directory).resolve() == source else []

    shutil.copytree(source, destination, dirs_exist_ok=True, ignore=ignore)
    pending = destination / ".app.toml.update"
    pending.write_text(incoming, encoding="utf-8")
    os.replace(pending, current)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--destination", required=True, type=Path)
    args = parser.parse_args()
    update_app(args.source, args.destination)
