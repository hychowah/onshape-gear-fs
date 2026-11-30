"""Assemble the Onshape Feature Studio from the fragments in featurescript/."""

import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "featurescript"
OUTPUT = ROOT / "gear.fs"


def assemble():
    names = (SOURCE / "order.txt").read_text(encoding="utf-8").splitlines()
    available = {path.name for path in SOURCE.glob("*.fs")}
    if len(names) != len(set(names)):
        raise ValueError("Duplicate fragment in featurescript/order.txt")
    if set(names) != available:
        raise ValueError(f"Manifest and source files differ: {sorted(set(names) ^ available)}")
    return b"\n".join((SOURCE / name).read_bytes() for name in names)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="fail if gear.fs needs rebuilding")
    args = parser.parse_args()
    try:
        studio = assemble()
        if args.check:
            if not OUTPUT.is_file() or OUTPUT.read_bytes() != studio:
                sys.exit("gear.fs is missing or stale. Run python3 tools/build_featurescript.py")
        else:
            with TemporaryDirectory(dir=ROOT) as scratch:
                staged = Path(scratch) / OUTPUT.name
                staged.write_bytes(studio)
                staged.replace(OUTPUT)
    except (OSError, ValueError) as error:
        sys.exit(str(error))


if __name__ == "__main__":
    main()
