# Engineering handoff

## Alpha 8

Keep the full release pair together for supervised Hoon testing. Use Vehicle Dynamics Beta 2 on Street. Start the virtual pad before launching the game with `standby.py`. Run `python3 -B test_standby.py` in addition to the main test suite. Confirm neutral controls after leaving a trip. Record a start refusal separately from a moving trip and a missed stop. Keep the previous host and its CET script together when rolling back. Disable Vehicle Dynamics for Alpha 7.

## Earlier releases

## Public experimental alpha

[Silverhand Autonomous Driver](https://www.nexusmods.com/cyberpunk2077/mods/42838) uses the alpha.7 driver. Nexus file 197906 matched the tagged ZIP after download. The six description links and the rendered emphasis were checked after correcting two broken tags. SHA-256 `0dad859c5528b982cfb2eea62989be906b579771a4bf0c89ae4e32569c7e176e`. The earlier private archive differs in documentation and licensing only. Keep the two separate. The graph remains user supplied. Keep future test packages private until independently validated. Preserve previous downloads and rollback packages.

## Community handoff

The [source project](https://github.com/Realboyblue/silverhand-autopilot) welcomes forks and pull requests under [MIT](LICENSE). The original RoadPilot repository stays private. Existing private build notes refer to lab packages and gameplay, separate from source availability. Keep raw evidence, decoded records, user configuration and unfinished Full Send packages out of public releases.

COMM-01 through COMM-05 are tracked in [PunchCard](PunchCard.md#community-development). Review any new refs and content before exposing them. The initial audit covered two branches, eight tags, full commit and tag metadata and every reachable file version through `934ee4c`. The reviewed matches were Git identifiers and checksums, generic paths, runtime token construction and citations. The final review at `ce8ae76` covered 15 commits and 213 distinct text blobs. Anonymous GitHub API reads confirmed public visibility, matching main, enabled issues and pull requests, and zero releases.

For COMM-06, check [issues](https://github.com/Realboyblue/silverhand-autopilot/issues) and [pull requests](https://github.com/Realboyblue/silverhand-autopilot/pulls) during routine maintenance. Prefer the approach with stronger evidence, regardless of authorship. Retain required notices and run the relevant disarmed tests from [CONTRIBUTING.md](CONTRIBUTING.md). Verify manual veto, physical arrival and rollback in an isolated installation before making player-facing claims.

## Full Send · alpha.7 · private gameplay evaluation

Source preview `ce8ae76`, driver `934ee4c`. No binary release. The private evaluation paired the Hoon with experimental high-gear assistance. Two diagnostics ended at rest after the map pin cleared. The older probe reports the new response as invalid. Production frames on the 753 m run reported profile 4 for 668 samples. The second run has partial frame capture and a complete trip log. Do not reuse either as stock or public Handling evidence. Keep the processing limits and takeover gate. Investigate in-gear acceleration and frame stalls before further power changes.

COMM-04 · Verified all seven outgoing modular links on the [legacy listing](https://www.nexusmods.com/cyberpunk2077/mods/42418) including this source preview. No changes to legacy downloads or permissions.

## Previous private build · 1fc2055 · v1.0.0-alpha.6.2

- Use matched stage062.py, begin062, safe062 and disarm062. ZIP SHA-256 `13e9d559a77a327781938e608f0043989254348b943fc377f523daa3e96e3d73`. Keep the earlier independent packages. No public distribution.
- Private evidence autopilot07 (east), 08 (queue), 09 (queue) and 10 (queue). See PunchCard for separate outcomes. Alpha.6.1 moved into a feasible in-lane position early as a lead masked a parallel destination. That build released before arrival with a 316/71/157 ms hitch cluster. Reproduced expiry in the disarmed codec with modeled wall intervals. Alpha.6.2 preserves neutral ownership on an adjacent live survey and current brake-only decision. Silence, takeover and motion limits unchanged. Run test_survey_lease, test_lease_lifecycle, test_clearance and test_paired_yield.
- The last run survived 150/76/110 and 173/58/167 ms frame groups. The precise earlier sequence remains a replay. Next prioritize a distinct moving queue and a longer open road. Keep the 7.9 m urban miss uncredited. Avoid repeating this city loop for marginal timing changes.

## Isolated validation · December 29

- Private alpha.6 source `c639874`, archive SHA-256 `7f596ebd8b13614abffae139b7a00cc276061ca5b03c3aa290bd671b6ab99fd1`. Use matching stage06.py, begin06, safe06 and disarm06. Do not mix scan protocols. Keep the separate alpha.5 archive, package05 and host05 intact.
- Alpha.5 `6f52dfd` live Hoon evidence in private lab autopilot05 (Grip queue) and autopilot06 (Arcade east/u01/u02). Vertical support and a stop 7.9 m short do not earn u02 credit. No relaxation of arrival radius.
- A small heading error cut a nominal 280 m survey to 82 m of usable path on east. Align with the measured road tangent and verify the actual footprint. At the queue the normal path turned the tail toward a stationary neighbour. A single rear-quarter allowance still checks every other actor. Compare test_clearance and test_grade_curtain before changing sweep geometry.

## Version 1.0.0-alpha.5 · historical build notes

- Private lab ZIP SHA-256 `8630ffd804a96cc64a191c891f737eeda80c310ec779d8fd7e27b4cb5e4e4f52`. The original private stage and begin/safe/disarm helpers remain pinned to alpha.4. Use the separate `stage05.py`, `begin05`, `safe05` and `disarm05` for alpha.5 only. Never mix versions. Both require exclusive lab ownership.
- Use the scoped results in the lab. The preliminary fast scan on short surveys cost two parallel stops. After restricting the change to the long survey, all 22 rows matched the original reference exactly.

- Keep alpha.4 at `6b53c52` for the first isolated Hoon run with Grip and Autonomous. Wait for exclusive GPU and input. No game or pad was started during the competing game. Keep the existing rollback and launch interlocks.
- Full Send cars were losing the long view every fourth tick at 54 ms. The observer now advances that long-range scan after 135 ms across three ticks. The 150 ms freshness rule and pad timeouts are unchanged. The host and CET must come from the same ZIP.
- Use `PYTHONPATH=solo:independent python3 -B -m unittest test_delivery test_paired_yield test_survey_lease test_upset`. Pass local intervals to `rollout.run(..., intervals=...)` to exercise the watchdog without importing poses. Keep recordings and results under the private lab's `split/autopilot-review/delivery05`.
- Watch the first post-pass return. A preliminary version chased the diagonal scan to the far verge and lost its reference after three passes. The fresh selection completed that timed replay. Handling projections include only planar forces. Pursuit exercises model moving actors, with no native wanted-state simulation. The dialogue escape cue also covers combat ending.

## Version 1.0.0-alpha.4

Source lineage is Project Silverhand / RoadPilot silverhand-independent at 8aacabc. This is a separate codebase with a new CET ID and bindings. The production planner and feedback paths are retained. Only the lab speed override and pedal-lock experiment were removed from the driving policy. No external presentation code is assembled.

### Current private build

- Alpha.4 has no gameplay score. Recheck the same Hoon destination with Grip and Autonomous selected, then the standalone Stock case. Only use an isolated game session with exclusive input and no competing game. Never let automation start over a player’s game.
- In `Planner.paired_yield` a fresh ordinary car in the target corridor can buy an earlier gap. Only the Full Send car speed request changes. Active commitments, rear traffic, pedestrians, police, pavement checks and handoff still constrain the result. The last approach in alpha.3 allowed a reserved actor to stay beside the car. A replay using snapshots and the original directed route produced an earlier speed cap at 105 and 90 m remaining. Only the proposed cap was evaluated there.
- In `engine.drive` a valid long frame on a continuing forward trip can submit one silent survey before replanning. With 178/134/136 ms frames and a synthetic 50 ms replan, the previous host lost the first observation. The revised host sends it without authorizing movement. The disarmed pad resumed only after two new decisions. Original timeouts and takeover checks remain. The timing reconstruction cannot establish that the actual car would finish.
- Run `PYTHONPATH=solo:independent python3 -B -m unittest test_paired_yield test_parallel_stop test_survey_lease test_lease_lifecycle`. Observe the live lane change, final offset, surface proof and neutral acknowledgement separately. Preserve a failed approach even if the car later reroutes.

### Where to start

- `independent/observer.lua` captures frames, sweeps, surface surveys and a parked destination preview. `solo/trip.lua` owns CET hotkeys and lifecycle. `build.py` combines them with a single ordered dispatcher.
- `solo/engine.py` owns one trip. `solo/routes.py`, `independent/network.py` and `solo/departure.py` select directed routes and parked manoeuvres. `independent/corridor.py` and `independent/lattice.py` test support and swept actors. `independent/pilot.py` supplies steering and pedals. `solo/style.py` applies profile and vehicle limits.
- `independent/transport.py` and `independent/pad.py` implement local ownership. At 85 ms stale motion becomes neutral. Paired, live slow-frame surveys may keep a trip silent under the 600 ms freshness limit and 1.8 s absolute no-command bound. Resuming requires a new generation and two fresh decisions. A neutral probe needs the same physical goal and actuator acknowledgement.
- The Pro changes include a 164 m high-speed reset where supported, measured brake pressure timing, a scoped return around a diverging lead, inward bevel recovery, stopped route retries, an upset response and a single resurvey after a qualifying skid. The failed trajectory stays failed.

### Full Send kerb recovery in alpha.3

In the alpha.2 reconstruction, all three rear arcs cleared the measured rear checks. The first forward survey beyond the stopped car also stood in for the path back from the proposed reverse pose. Traffic changed the edge stop label to a body stop, suppressing finer measurements. No candidate could verify a forward exit.

For a stopped Full Send car in this situation, `Corridor.ask` alternates the ordinary rear and forward sweep with 15 strips around the current station. `Pilot.can_back` requires fresh support in both directions and checks the inward arc first. `Planner.successor` now assesses the surveyed return from the projected reverse pose at one metre intervals. The car can still stay stopped when evidence expires or a sweep fails. Retest with Stock handling and track the actual direction, reverse distance, contact and renewed progress. A manual escape gives no autonomous credit.

### Parallel stops in alpha.2

The alpha.1 Full Send diagnostic reached the original pin gate but found no usable support at the first judgment. It abandoned that approach and failed to make progress. The subsequent standalone run on Stock stopped short of this check. Look for `checking parallel stop` followed by measured `same_deck` and the acknowledged neutral handoff. A reroute, timeout or manual takeover is still a failed attempt.

For a qualifying stopped car, `Pilot.at_rest` rejects outstanding requests and starts a single 1.2 second hold. `terminal.parallel_sections` computes the footprint and pin stations. `Corridor.ask` reserves an ordinary road pair and issues up to seven terminal pairs per batch. An interruption discards prior proof and rest time while retaining the original deadline. Release still requires fresh traffic, connected road support and the original physical gate. Keep the trip, progress, freshness and takeover limits intact.

### Test and reproduce

Run `python3 -B check.py -v`. For focused tests use `PYTHONPATH=solo:independent python3 -B -m unittest test_pinched_exit test_parallel_stop test_standalone test_pro_integration test_lease_lifecycle test_survey_lease test_skid test_upset test_rolling_sight test_extend_flank`. The older 12-row recovery test now checks 18 road rows through 164 m for the high-speed fixture. The separate low-speed case still requests 86 m.

For a synthetic numerical drive, run `PYTHONPATH=solo:independent python3 -B -c "from scenarios import fixture; from rollout import run; print(run(fixture(2,'clear'),'johnny'))"`. The rollout uses simulated surfaces, traffic, sensor timing, delayed controls, and a numerical vehicle model. It does not predict real game outcomes reliably enough to award gameplay credit. Keep the next experiment tied to the failed decision before introducing training.

### Host and local graph

`launch.py` is the supervised entry point. An existing isolated lab can instead run `python3 -B independent/pad.py OUTER INNER --trip` and `python3 -B solo/engine.py` using absolute script paths and the same private working directory. Direct mode repeats the game window ID and uses `--trip-window`. The low-level pad expects the lab's future Unix timestamp in `end`, the host display and authority, and a nested display :91 with `auth` for nested mode. Both processes use `game/` and `lanes.json` relative to the private work directory, overridable through SILVERHAND_GAME and SILVERHAND_LANES. A lab-only `recording` marker plus an existing `logs/` directory enables per-trip capture. Keep it absent in ordinary use. The lab supervisor must stop both processes on exit.

The graph is a JSON object with a lanes array. Each record has an integer id, flags, group, width in metres, points as ordered XYZ triples, incoming lane IDs, exits as arrays of target ID, metadata, sharp-turn flag, source station and target station, plus optional polygon XY pairs. See synthetic constructors in independent/test_network.py. Only use trusted geometry matching the installed game. The network loader checks continuity before linking. Geometry cannot prove present clearance.

### Companion contract

CET exports `GetMod('SilverhandAutopilot').isDriving(vehicleIdString)`. After host acknowledgement, optional listeners receive `onDriveEvent(event)` in their own protected calls. Each event carries v=1, controller=independent, trip token, string vehicle hash, profile, handling metadata and kind. A start is followed by optional blocked, clear, collision, recovery, combat, escape or pass cues and ends with arrival or stop. A cancelled pending request can send stop without start. The collision cue is a simultaneous health and velocity change. Escape marks the end of observed threat flags. Neither cue establishes a scored outcome.

Handling v1 supplies profile metadata via `getResponse(id)`. No certified numeric response is available. Preserve measured local braking limits and stock numerical assumptions. Only the exact SilverhandDriverModelsStandIn tag can exclude a seated stand-in from traffic queries. An unavailable tag lookup retains the actor.

A separate Handling 0.1.1 RC1 trial in Performance Grip with Auto scope observed activity in 84 of 273 native AutoDrive frames and zero of 243 frames outside native AutoDrive, including takeover. This checks native scope only. The independent controller was tested in alpha.3 below. No acceleration, grip or brake coefficients can be inferred from those counts.

The next task is the private gameplay matrix in PunchCard.md. Keep this package private until it passes and the graph requirement can be met by intended users.

## Optional source utility

See [the graph converter](tools/graph/README.md) for preparing your own local cache from three matching decoded records. Only the converter and synthetic fixtures are in this repository. The player ZIP is unchanged. Use an authorized source for all inputs.

## Standalone field result for alpha.2

A matched Hoon start and pin with other modules absent stopped beside a curved kerb. The 1,747 m route stalled after 595 m. A replacement could not be found and the controller handed back on its progress deadline after 69.77 s. Native AutoDrive was inactive and vehicle health unchanged. No arrival. The terminal resurvey was never reached. All devices and temporary files were removed after the run and the private installation hash check passed.

A separate manual forward-left move after controller shutdown cleared the location with about 7 m of displacement and no health loss. The saved support, pose and sweep observations belong in the private evidence store. Use a physically checked departure from a narrow edge, with all support and contact constraints present. No credit for moving under manual control. Do not combine the first two revisions into a single arrival score.

## Full Send with Performance Grip in alpha.3

One private Hoon trip with the released 0.1.1 beta in Autonomous scope. Native AutoDrive stayed off and the original pin remained. Grip responded in 3,296 of 4,738 active samples, then zero of 296 following handback. Keep Stock numerical predictions. No measured vehicle health change.

The car drove past the prior stall with different traffic. At the parallel stop it missed the pin by 7.624 m horizontally. A moving car on the target side stayed alongside until too late for a safe change. The controller was 2.62 m to the wrong side of its reference. The pin lay 5 m to the other side. The rest decision correctly refused credit. The car took a 1,572 m reroute. The host recorded 132 reacquisitions, a late decision, lease expiry and handback at 17.67 m/s with 282 m remaining. An operator braked afterwards. The 2,942 m drive took 263.106 s with 39 s below 0.5 m/s and a 109.8 km/h peak. Failed journey. No proof of a kerb escape.

Prioritize a safe slot behind live adjacent traffic early enough to complete the lateral transition to the original pin. Keep the physical stop, actor sweep, stale input and neutral handoff gates unchanged. Diagnose the final expiry separately. The game trace records several long frames but lacks complete wall-clock decision timing.
