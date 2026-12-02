import importlib.util
from pathlib import Path
import subprocess

import pytest

_path = Path(__file__).parents[1] / "tools/retire_branches.py"
_spec = importlib.util.spec_from_file_location("retire_branches", _path)
module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(module)


def git(path, *args):
    return subprocess.check_output(["git", "-C", str(path), *args], text=True, stderr=subprocess.DEVNULL).strip()


@pytest.fixture
def repository(tmp_path):
    remote = tmp_path / "remote.git"
    subprocess.run(["git", "init", "--bare", "-q", str(remote)], check=True)
    checkout = tmp_path / "wolf"
    subprocess.run(["git", "clone", "-q", str(remote), str(checkout)], check=True)
    git(checkout, "config", "user.name", "Test")
    git(checkout, "config", "user.email", "test@example.invalid")
    git(checkout, "switch", "-c", "master")
    git(checkout, "commit", "--allow-empty", "-m", "integration")
    master = git(checkout, "rev-parse", "HEAD")
    git(checkout, "switch", "-c", "ros1-noetic")
    git(checkout, "commit", "--allow-empty", "-m", "unique historical work")
    tip = git(checkout, "rev-parse", "HEAD")
    git(checkout, "push", "origin", "master", "ros1-noetic")
    git(checkout, "switch", "master")
    record = {
        "name": "wolf", "remote": str(remote), "integration_commit": master,
        "branches": [{"name": "ros1-noetic", "tip": tip, "archive_tag": "archive/2026-12-02/ros1-noetic"}],
    }
    return checkout, record


def test_dry_run_changes_no_remote_refs(repository):
    checkout, record = repository
    before = module.remote_refs(checkout)
    assert module.retire(checkout, record)["state"] == "planned"
    assert module.remote_refs(checkout) == before


def test_atomic_retirement_preserves_unique_history_and_is_repeatable(repository):
    checkout, record = repository
    branch = record["branches"][0]
    assert module.retire(checkout, record, apply=True)["state"] == "complete"
    refs = module.remote_refs(checkout)
    assert "refs/heads/ros1-noetic" not in refs
    assert refs[f"refs/tags/{branch['archive_tag']}"] == branch["tip"]
    assert refs["refs/heads/master"] == record["integration_commit"]
    assert module.retire(checkout, record, apply=True)["branches"] == 0


def test_changed_tip_is_never_deleted(repository):
    checkout, record = repository
    git(checkout, "switch", "ros1-noetic")
    git(checkout, "commit", "--allow-empty", "-m", "concurrent work")
    git(checkout, "push", "origin", "ros1-noetic")
    before = module.remote_refs(checkout)
    with pytest.raises(module.RetirementError, match="changed since review"):
        module.retire(checkout, record, apply=True)
    assert module.remote_refs(checkout) == before


def test_archive_collision_is_never_overwritten(repository):
    checkout, record = repository
    tag = record["branches"][0]["archive_tag"]
    git(checkout, "push", "origin", f"master:refs/tags/{tag}")
    before = module.remote_refs(checkout)
    with pytest.raises(module.RetirementError, match="different tip"):
        module.retire(checkout, record, apply=True)
    assert module.remote_refs(checkout) == before


def test_integration_branch_cannot_be_retired(repository):
    checkout, record = repository
    record["branches"][0]["name"] = "master"
    with pytest.raises(module.RetirementError, match="invalid retirement record"):
        module.retire(checkout, record, apply=True)


def test_later_manifest_commit_preserves_reviewed_integration(repository):
    checkout, record = repository
    git(checkout, "commit", "--allow-empty", "-m", "record retirement manifest")
    git(checkout, "push", "origin", "master")
    assert module.retire(checkout, record, apply=True)["state"] == "complete"


def test_rewritten_integration_cannot_discard_reviewed_work(repository):
    checkout, record = repository
    git(checkout, "switch", "--orphan", "replacement")
    git(checkout, "commit", "--allow-empty", "-m", "unrelated replacement")
    git(checkout, "push", "--force", "origin", "replacement:master")
    before = module.remote_refs(checkout)
    with pytest.raises(module.RetirementError, match="lost the reviewed commit"):
        module.retire(checkout, record, apply=True)
    assert module.remote_refs(checkout) == before


@pytest.mark.parametrize("multiple", [False, True])
def test_push_destinations_must_match_the_reviewed_remote(repository, tmp_path, multiple):
    checkout, record = repository
    other = tmp_path / "other.git"
    subprocess.run(["git", "init", "--bare", "-q", str(other)], check=True)
    before = module.remote_refs(checkout)
    if multiple:
        git(checkout, "config", "--add", "remote.origin.pushurl", record["remote"])
    git(checkout, "config", "--add", "remote.origin.pushurl", str(other))
    with pytest.raises(module.RetirementError, match="push destination"):
        module.retire(checkout, record, apply=True)
    assert module.remote_refs(checkout) == before
    assert git(other, "for-each-ref") == ""
