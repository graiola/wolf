# Installed 50a20f5 Gazebo matrix

The installed Jazzy/Harmonic runtime at `50a20f5a7a2b94b082f2c2aee906d0f483507412`
ran all 33 live simulations with harness `9e4df0b66c95a3a429f19c96374cbe25de2f3c97`,
CPU set 0–15 and ROS domain 194. The [verdict](../50a20f5-installed-matrix-verdict.json)
identifies the image ID and all nine component revisions. The
[trial results](../50a20f5-installed-matrix-results.jsonl) record exact commands,
process statuses, evidence hashes and gate measurements from offline regrading.

The live runner recorded all 33 attempts. Thirty-two containers exited zero.
The missed-touchdown arm trial exited one after stand-up failed. The original
host grader could not write into the root-owned recording directories, then
stopped during the first sweep without emitting its final verdict. The offline
regrade used host-owned output directories and the same checks. It recorded
19 passes, 10 failures and four cases still pending required mesh grades.
All nine required swept-mesh grades remain outstanding, including five cases
that already failed other gates.

The following observations localize specific failures for follow-up.

- Four coupled trials missed the 10 ms ordinary MPC deadline once each. Their
  maxima were 10.964 ms (default stationary), 13.299 ms (default clock),
  10.471 ms (adaptive process restart) and 11.204 ms (adaptive clock).
- Several walking trials exceeded the false-support fraction. The default
  moving-arm trial had zero continuous confirmed-support time before lowering,
  below the required 60 ms.
- The default support-loss trial reached IDLE after 98 ms. At one of the 25
  compared Gazebo heartbeats the rear-right foot also lost contact, so the
  left-front loss was not isolated throughout the scored interval.
- In the missed-touchdown arm trial, STANDING_UP lasted 750 ms before ANOMALY.
  During those 188 aligned heartbeats, both rear feet had Gazebo contact
  and neither was classified as in contact by the estimator. This happened
  before the walking command and before the intended recess encounter.
- The stationary arm trial recorded 88% comparable contact coverage in the
  graded stance window. Comparable samples agreed across all four feet.

## Recorded artifacts

`recorded-traces.tar.zst` contains Gazebo trial traces, solver timing CSVs,
launch and probe logs, exact per-attempt receipts and provenance. Verify and
extract from this directory:

```bash
sha256sum -c SHA256SUMS
tar --zstd -xf recorded-traces.tar.zst
```

The complete host-local bundle is under
`/mnt/steam-ssd/tactix-evidence/wolf-50a20f5-20270102`. It includes the raw
Gazebo contact, force and pose streams, meshes used for scoring, original
runner logs and offline grading outputs. Verify its three files with
`sha256sum -c full-local-bundle.sha256`, using that directory as the working
directory and passing the absolute path to this manifest.

The [native matrix instructions](../../../README.md#installed-qualification-matrix)
describe an installed rerun. The release gate remains open until the runtime
failures are fixed and an installed matrix passes all gates.
