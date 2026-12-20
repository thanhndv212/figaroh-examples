"""Verify archive provenance without requiring a dataset checkout in CI."""

import hashlib

import pytest
import yaml

from examples.tiago.utils.verify_archive import verify_archive


@pytest.fixture
def archive(tmp_path):
    manifest = tmp_path / "MANIFEST.csv"
    manifest.write_text(
        f"status,sha256\ncanonical,{'a'*64}\ncanonical,{'b'*64}\nduplicate,{'c'*64}\n"
    )
    (tmp_path / "sample.csv").write_bytes(b"sample")
    session = {
        "id": "run",
        "role": "training",
        "files": {"sample.csv": hashlib.sha256(b"sample").hexdigest()},
        "source": {"bag": {"sha256": "a" * 64}, "mocap_sha256": "b" * 64},
    }
    protocol = {
        "name": "study",
        "version": 1,
        "sessions": [session, {"id": "legacy", "role": "validation"}],
    }
    (tmp_path / "protocol.yaml").write_text(yaml.safe_dump(protocol))
    return manifest


def test_nested_records_and_legacy_gap(archive):
    assert verify_archive(archive, archive.parent) == (1, 2, ["protocol.yaml / legacy"])


@pytest.mark.parametrize("digest", ["a", "b"])
def test_requires_canonical_hash(archive, digest):
    archive.write_text(archive.read_text().replace(digest * 64, "c" * 64))
    with pytest.raises(ValueError, match=digest * 64):
        verify_archive(archive, archive.parent)


def test_checks_processed_files(archive):
    (archive.parent / "sample.csv").write_bytes(b"modified")
    with pytest.raises(ValueError, match="sample.csv"):
        verify_archive(archive, archive.parent)
