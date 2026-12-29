# Working on Silverhand Autopilot

This repository owns the CET observer and trip request, the Linux virtual gamepad host, and the numerical simulator. Keep all live steering, pedals and handbrake commands inside the single trip lease. The observer can read game state and show status. Native AutoDrive, model spawning, camera manipulation, dialog playback and vehicle handling edits belong outside this product.

- Read README.md, PunchCard.md and Continuation.md before changing driving policy.
- Preserve tap-time 3D destination, vehicle and epoch ownership. A cancellation ends the trip. Do not turn a failed destination into a free roam ride.
- Preserve manual and focus vetoes, generation fences, braking-only marker loss, measured parking and fail-closed stale input. Add a disarmed test for each protocol change.
- Keep game resources, lane graphs, local configs, recordings, personal paths and private evidence outside version control and release archives.
- Run `python3 -B check.py` with liblua5.4 present, `python3 -B build.py` and the SHA-256 check in dist/. Check archive contents against the explicit build list.
- Record simulation, replay and gameplay separately. Use a separate private installation for authorized live testing. Never transfer scores across controller revisions.
