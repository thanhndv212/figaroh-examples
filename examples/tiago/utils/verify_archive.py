"""Check TIAGo protocol inputs and recording provenance without downloading bags."""

import argparse
import csv
import re
from pathlib import Path

import yaml
from figaroh.data.protocol import Protocol

DATA = Path(__file__).resolve().parents[1] / "data"


def source_hashes(source):
    """Include nested bag and camera mappings and secondary mocap_sha256."""
    if isinstance(source, dict):
        for key, value in source.items():
            if key == "sha256" or key.endswith("_sha256"):
                yield str(value)
            else:
                yield from source_hashes(value)
    elif isinstance(source, list):
        for item in source:
            yield from source_hashes(item)


def verify_archive(manifest, data=DATA):
    """Check declared sources against canonical records and report gaps."""
    with manifest.open(newline="", encoding="utf-8") as stream:
        rows = csv.DictReader(stream)
        if not {"status", "sha256"}.issubset(rows.fieldnames or []):
            raise ValueError(f"{manifest}: expected status and sha256 columns")
        canonical = {row["sha256"] for row in rows if row["status"] == "canonical"}

    protocols = sorted(data.rglob("protocol.yaml"))
    if not protocols:
        raise ValueError(f"{data}: no protocol.yaml files found")

    checked = set()
    gaps = []
    for path in protocols:
        try:
            Protocol.load(path).verify(path.parent)
        except ValueError as error:
            raise ValueError(f"{path}: {error}") from error

        # Core Protocol retains processed files and roles only.
        for session in yaml.safe_load(path.read_text(encoding="utf-8"))["sessions"]:
            label = f"{path.relative_to(data)} / {session['id']}"
            hashes = set(source_hashes(session.get("source")))
            if not hashes:
                gaps.append(label)
            for digest in hashes:
                if not re.fullmatch("[0-9a-f]{64}", digest) or digest not in canonical:
                    raise ValueError(
                        f"{path} / {session['id']}: {digest} is not a canonical "
                        f"SHA-256 in {manifest}"
                    )
            checked.update(hashes)
    if not checked:
        raise ValueError(f"{data}: no recording hashes declared")
    return len(protocols), len(checked), gaps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path, help="TIAGo archive MANIFEST.csv")
    args = parser.parse_args()
    try:
        protocols, sources, gaps = verify_archive(args.manifest)
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    print(f"Verified {protocols} protocols and {sources} unique recording hashes.")
    for label in gaps:
        print(f"No source hash declared: {label}")


if __name__ == "__main__":
    main()
