# Spot + Kinova coupled qualification

`paired-tracking-diagnostics.jsonl` records development overlays.
`ceea6e4-supported-stop-overlays.jsonl` records the first simultaneous walks
to complete the supported stop and the full physical mesh replay.

`ceea6e4-installed-trials.jsonl` records the clean Jazzy/Harmonic application.
Use the top-level qualification README to reproduce the runs. The installed
receipts retain scenario names, the image and source revisions, tool hashes,
limits, stability and solver timing. The coupled trot grader used the 350 ms
nominal swing defined in the corresponding planner configuration.

The CEE build completed the held and moving-tool walks. Its geometric contact
comparison reported excess false support during swing, and the waist reference
crossed the 0.1 mm lowering threshold on the transition into stand-down. The
first adaptive clock trial ended before ACTIVE after the controller spawner took
longer than the Gazebo initial joint hold. The arm reached its mechanical stops
before the first stand-up. The controller stayed IDLE and the request timed out.
The default clock and both policy dropout trials completed.

`d85ef27-contact-handoff-overlays.jsonl` and its aligned traces record the
contact and mid-trot stand-down repeats for both planners with confirmed
liftoff and light touchdown. These overlays ran while the application
image was building. The 350 ms gait, per-foot contact limits and stand-down
grading rules are the same as in the installed comparisons.
