# Branch maintenance

`master` is the supported ROS 2 integration branch in the WoLF repositories.
Development uses short-lived task branches. Distribution-specific and legacy
experiment branches are retired only after useful changes have been reviewed
and the coordinated ROS 2 candidate has been published.

## Reconciliation decisions

The supported graph keeps the numerical/controller feature work and the Jazzy
description lineage. Description master-only clean-model fixes are merged into
the shared Harmonic design. The experimental multi-controller change is
superseded by one reusable quadruped system with model-owned effort bounds.
Older meta-repository branches primarily select obsolete dependency graphs;
their ROS 1/navigation/runtime-provider paths are removed from the supported
graph. The existing meta-repository master license is retained. Historical
terrain, gait and estimator experiments remain recoverable at their exact
archived tips without becoming supported runtime dependencies.

Unrelated Tactix branches and local unpublished work are outside this retirement
manifest. A manifest is a reviewed operation plan; it is not evidence that the
remote ref deletions have already been applied. Query the actual refs with the
default command below to see planned versus completed retirements.
The current modernization branches are retained while installed runtime and
physics qualification remain open; they are not historical retirement targets.

Retirement preserves each old tip as `archive/2026-12-02/<branch>` before
removing its branch name. These tags are historical recovery points, not
supported ROS 1 or old-distribution release lanes. The reviewed manifest binds
the exact branch tips and a reviewed modernization commit that must remain an
ancestor of the integration branch. This lets a subsequent commit record the
retirement manifest without a self-referencing commit hash.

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

Recover an old branch explicitly from its archive tag:

```bash
git switch -c recovered-experiment archive/2026-12-02/branch-name
```

Do not restore retired dependencies into the supported source graph as a side
effect of inspecting historical work. Update the reviewed manifest when new
branch tips or a rewritten integration history make an old retirement stale.
