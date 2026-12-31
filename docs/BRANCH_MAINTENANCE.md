# Repository ref maintenance

`master` is the integration branch for the coordinated ROS 2 Jazzy WoLF
distribution. Component changes belong in their owning repository; publish and
review them before selecting their immutable gitlinks in this meta-repository.

The [reviewed ref-maintenance configuration](branch-retirement.json) is input
to `tools/retire_branches.py`. It binds exact repository URLs, integration
ancestry, branch tips and recovery tags. It is an operation input, not a
claim that remote branches have already been removed. Before applying it,
inspect the current remote refs and preserve any unpublished work. Never use
this utility to delete unrelated Tactix branches.

From a machine with ordinary authenticated Git push access, place the affected
clones under one directory, named `wolf`, `wolf_planner`, `wolf-setup`, etc.:

```bash
python3 wolf/tools/retire_branches.py --checkouts-root /path/to/checkouts
python3 wolf/tools/retire_branches.py --checkouts-root /path/to/checkouts --apply
```

The first command changes no remote refs; it may fetch objects to verify
ancestry. The second uses one atomic push per repository,
with an expected-tip lease for each archived tag and retired branch. Changed
tips, archive collisions and integration rewrites that lose the reviewed work
stop the operation. Later integration commits are allowed.
Both the fetch URL and the single effective push URL must match the reviewed
repository; a different or additional push destination is rejected.
Repeated execution recognizes already completed retirements. Working trees,
local branches and unpublished files are preserved. Remote branch deletion
requires a transport that supports ref deletion; source publication through a
limited connector does not itself perform it.

Recover an archived branch explicitly from its tag:

```bash
git switch -c recovered-experiment archive/2026-12-02/branch-name
```

Re-review the exact manifest if branch tips or integration ancestry change.
