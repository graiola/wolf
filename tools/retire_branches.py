#!/usr/bin/env python3
"""Archive reviewed branch tips and retire them with atomic, leased Git pushes.

The default changes no remote refs. The manifest binds a reviewed integration
ancestor and every retired tip, so concurrent development is never discarded.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import subprocess
from typing import Any


class RetirementError(RuntimeError):
    """The reviewed branch state no longer matches the remote."""


def git(checkout: Path, *arguments: str) -> str:
    result = subprocess.run(
        ["git", "-C", str(checkout), *arguments], capture_output=True,
        text=True, timeout=60, check=False,
    )
    if result.returncode:
        raise RetirementError(result.stderr.strip() or f"git {' '.join(arguments)} failed")
    return result.stdout.strip()


def canonical_remote(value: str) -> str:
    return value.removesuffix(".git").replace("git@github.com:", "https://github.com/")


def remote_refs(checkout: Path) -> dict[str, str]:
    return {
        ref: sha
        for line in git(checkout, "ls-remote", "--heads", "--tags", "origin").splitlines()
        for sha, ref in [line.split("\t", 1)]
    }


def validate_record(checkout: Path, record: dict[str, Any]) -> list[dict[str, str]]:
    """Validate the entire repository before allowing its first mutation."""
    if canonical_remote(git(checkout, "remote", "get-url", "origin")) != canonical_remote(record["remote"]):
        raise RetirementError(f"origin does not match the reviewed repository: {checkout}")
    push_urls = git(checkout, "remote", "get-url", "--push", "--all", "origin").splitlines()
    if len(push_urls) != 1 or canonical_remote(push_urls[0]) != canonical_remote(record["remote"]):
        raise RetirementError(f"push destination does not match the reviewed repository: {checkout}")
    integration = record.get("integration_branch", "master")
    git(checkout, "check-ref-format", f"refs/heads/{integration}")
    refs = remote_refs(checkout)
    reviewed = record["integration_commit"]
    current = refs.get(f"refs/heads/{integration}")
    if re.fullmatch(r"[0-9a-f]{40}", reviewed) is None or current is None:
        raise RetirementError(f"integration branch is invalid or unpublished: {checkout}/{integration}")
    if current != reviewed:
        # A manifest committed after the modernization naturally advances master.
        # Accept descendants, but reject rewrites that lose the reviewed work.
        git(checkout, "fetch", "--no-tags", "origin", reviewed, current)
        try:
            git(checkout, "merge-base", "--is-ancestor", reviewed, current)
        except RetirementError as exc:
            raise RetirementError(f"integration branch lost the reviewed commit: {checkout}/{integration}") from exc
    pending = []
    seen: set[str] = set()
    for branch in record["branches"]:
        name, tip, archive = branch["name"], branch["tip"], branch["archive_tag"]
        if name == integration or name in seen or re.fullmatch(r"[0-9a-f]{40}", tip) is None:
            raise RetirementError(f"invalid retirement record: {name}")
        git(checkout, "check-ref-format", f"refs/heads/{name}")
        git(checkout, "check-ref-format", f"refs/tags/{archive}")
        if not archive.startswith("archive/"):
            raise RetirementError(f"archive tag must start with archive/: {archive}")
        seen.add(name)
        head = refs.get(f"refs/heads/{name}")
        archived = refs.get(f"refs/tags/{archive}")
        if archived not in {None, tip}:
            raise RetirementError(f"archive tag already records a different tip: {archive}")
        if head is None and archived == tip:
            continue
        if head != tip:
            raise RetirementError(f"branch changed since review: {name}; expected {tip}, observed {head}")
        pending.append({**branch, "existing_archive": archived or ""})
    return pending


def retire(checkout: Path, record: dict[str, Any], *, apply: bool = False) -> dict[str, Any]:
    pending = validate_record(checkout, record)
    if not apply or not pending:
        return {"repository": record["name"], "state": "planned" if pending else "complete", "branches": len(pending)}
    # Fetch only reviewed commits that this checkout does not have. No working
    # tree, local branch, untracked file or unrelated remote ref is changed.
    for branch in pending:
        git(checkout, "fetch", "--no-tags", "origin", f"refs/heads/{branch['name']}")
    pending = validate_record(checkout, record)
    if not pending:
        return {"repository": record["name"], "state": "complete", "branches": 0}
    leases = []
    updates = []
    for branch in pending:
        head, archive = f"refs/heads/{branch['name']}", f"refs/tags/{branch['archive_tag']}"
        leases.extend([
            f"--force-with-lease={head}:{branch['tip']}",
            f"--force-with-lease={archive}:{branch['existing_archive']}",
        ])
        updates.extend([f"{branch['tip']}:{archive}", f":{head}"])
    git(checkout, "push", "--atomic", *leases, "origin", *updates)
    remaining = validate_record(checkout, record)
    if remaining:
        raise RetirementError(f"remote retirement verification failed: {record['name']}")
    git(checkout, "fetch", "--prune", "origin")
    return {"repository": record["name"], "state": "complete", "branches": len(pending)}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=Path(__file__).resolve().parents[1] / "docs/branch-retirement.json")
    parser.add_argument("--checkouts-root", type=Path, required=True, help="directory containing clones named like each repository")
    parser.add_argument("--apply", action="store_true", help="archive and delete the exact reviewed remote branches")
    args = parser.parse_args(argv)
    try:
        records = json.loads(args.manifest.read_text())["repositories"]
        # A stale repository fails the whole dry-run before any repository push.
        for record in records:
            validate_record(args.checkouts_root / record["name"], record)
        for record in records:
            print(json.dumps(retire(args.checkouts_root / record["name"], record, apply=args.apply), sort_keys=True))
    except (OSError, ValueError, KeyError, RetirementError, subprocess.TimeoutExpired) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
