# Silverhand Autopilot acceptance ledger

## Alpha 8

- [x] Use the Hoon with Street, Vehicle Dynamics 0.5.0 Beta 2 and native AutoDrive off. Keep stock available without Vehicle Dynamics.
- [x] Confirm immediate keyboard takeover using an automated Space press during a supervised drive. Retain clean removal and rollback to Alpha 7 with the original host.
- [x] Check brief stall recovery in gameplay. One 5.29 km ride arrived after two pauses. Another car trip stopped 3.74 m from the destination and failed the arrival test.
- [ ] Investigate requests that do not engage after an arrival. Keep shorter and longer routes in the sample. Require nine unfamiliar arrivals out of ten on a single version before calling it stable.

## Public alpha.7

- [x] Published [Silverhand Autonomous Driver](https://www.nexusmods.com/cyberpunk2077/mods/42838) separately with the tested alpha.7 runtime, MIT license, setup limits, takeover and sanitized reporting instructions. 460 disarmed tests passed. All 26 runtime and example config entries matched the private evaluation.
- [ ] Verify stock gameplay, successive moving passes, slip recovery, real wanted clearance and 9/10 unfamiliar first attempts on one freeze. The second private Hoon stop had no local support rows at handoff. Keep it outside acceptance.

## Community development

- [x] COMM-01 · Audited both branches and eight tags through `934ee4c`. All 207 distinct files across 14 commits were text. Review of identities, file types, credentials, paths, licenses and data found no personal saves, private captures, binary packages or restricted game resources.
- [x] COMM-01 · Anonymous GitHub API requests returned HTTP 200 for the [public standalone repository](https://github.com/Realboyblue/silverhand-autopilot), main at [ce8ae76](https://github.com/Realboyblue/silverhand-autopilot/commit/ce8ae76fe6a4e4603c087a5f5ca653788afd84fa) and the empty releases list. Both issues and pull requests were enabled. The original RoadPilot repository stays private.
- [x] COMM-02 · Original code and documentation carry [MIT](LICENSE). [Converter provenance](tools/graph/README.md) preserves the external format references.
- [x] COMM-03 · [Contribution guide](CONTRIBUTING.md) covers pull requests, tests, packaging, installation and CET integration. The tracker accepted five labeled issues.
- [x] COMM-04 · [README](README.md#help-build-the-driver) links all four related Nexus pages. Autopilot remains source-only. No Full Send binary was uploaded.
- [x] COMM-05 · Opened [offline summaries](https://github.com/Realboyblue/silverhand-autopilot/issues/1) for first contributions and [successive overtakes](https://github.com/Realboyblue/silverhand-autopilot/issues/2), [high-speed turns and drift](https://github.com/Realboyblue/silverhand-autopilot/issues/3), [routing](https://github.com/Realboyblue/silverhand-autopilot/issues/4) and [pursuit exits](https://github.com/Realboyblue/silverhand-autopilot/issues/5) for help. These remain open engineering tasks.
- [ ] COMM-06 · During normal maintenance review reports and patches, compare alternatives, validate changes before merge and repeat release checks before publishing.

## Full Send · alpha.7 · private diagnostics

- [x] Two Hoon trips with experimental handling reached their pins. 753 m in 31.18 s with 135.87 km/h peak and 1.54 m horizontal miss. 535 m in 30.32 s with 116.32 km/h peak and 1.81 m horizontal miss. Native actuation remained off. No observed health loss. Stock was restored and temporary input removed.
- [ ] The first peak is only 2.03 km/h above the earlier observed 133.84. No demonstrated sustained high-speed advantage. Ten reacquisitions on the first drive. Keep the 9/10 unfamiliar-route gate separate, and verify successive moving passes, controlled slides and real pursuit clearance.

## Full Send · alpha.6.2 · 1fc2055

- [x] Isolated gameplay, Hoon with Handling 0.1.1 Grip, original 1747 m city pin. One first-approach arrival in 133.797 s, peak 111.25 km/h, 1748 m travelled, no reroute. 55 reacquisitions, longest recorded frame 228 ms. No pin change, native actuation or observed vehicle health loss. Same-deck support confirmed by resurvey at 3.837 m horizontal error. Stationary for 5.68 s after release.
- [x] Across a 93° heading change over three seconds, 43.2 km/h entry, minimum 19.6, exit 44.1. One stopped lead passed, zero confirmed moving passes on this revision.
- [ ] This is one familiar diagnostic run. Traffic differed. Neither repeatability, 9/10 unfamiliar journeys, sustained moving passes, the simulated 190 km/h, slides nor wanted clearance established.

## Full Send · alpha.6.1 · f1e7597

- [x] Offline. When moving leads blocked a parallel stop, the earlier in-lane shift raised first-attempt completions from 5 to 15 in 36 synthetic approaches, retaining all five previous successes. All other cases required another approach. In 22 separate traffic/timing variants both had 15 completions, 5 retries and 2 simulated overlaps.
- [ ] Gameplay. Grip city, 0/1. After 637 m at 61.90 s, the pad expired on mixed hitches. Peak 116.74 km/h. External braking after release. Never reached the revised terminal maneuver. No arrival credit.

## Gameplay · c639874 · Full Send Hoon with Handling 0.1.1

- [x] Badlands Arcade 777 m, pin 24 m farther along the same road. 31.83 s, peak 133.84 km/h, 19.5 s above 100. Aligned long rays in 70 samples. No 190 km/h in gameplay.
- [x] Grip city, same pin as alpha.5. One moving pass confirmed by PassMonitor on recorded actor positions. The car ahead changed from 30 m ahead to 14 m behind, moving about 5 m/s alongside. No evidence of a chain of same-lane passes.
- [ ] Both trips recorded arrival. City took 259.24 s over 3343 m. Supported parallel stop missed at 4.09 m, prompting a 1593 m detour. Final ordinary stop 2.37 m horizontally, neutral and stationary, local support diagnostic false. No unqualified support claim. Zero native control frames or observed health loss. A different traffic mix cannot establish that the new rear-quarter escape caused the improvement.
- [ ] Neither was an unfamiliar acceptance trial. Preserve the city evidence with 137 reacquisitions.

## Gameplay · 6f52dfd · Full Send Hoon with Handling 0.1.1

- [x] Focused alpha.5 runs, 2/4 strict arrivals. Arcade east 31.66 s, peak 128.1 km/h, 18.9 s above 100. Arcade u01 60.17 s, peak 109.2, about 90° of heading change in 3 s from 42.6 through 23.2 to 43.2 km/h. Neutral handoff after marker loss.
- [ ] Grip queue stalled between stopped cars with 648 m remaining. Arcade u02 stopped 7.9 m from the requested pin. No verified same-lane moving pass. No native actuation or recorded health loss in these four drives.
- [ ] Keep the 190.18 km/h straight simulation result separate. These familiar diagnostic drives carry no unfamiliar-journey credit.

## 1.0.0-alpha.5 · private lab build

- [x] Simulated 1.15 km straight at 54 ms per frame, Stock. Alpha.4 took 42.66 s and peaked at 117.25 km/h. Revised Full Send took 34.24 s and peaked at 190.18 km/h. The moving queue took 43.90 s and 41.04 s respectively, three passes and zero contacts in both.
- [x] Recorded interval sequence in simulation. Retained the alpha.4 results on 22 additional approaches. 15 completed, 5 retried and 2 had body overlap. Two opposing bends produced separate Hoon rotations with about 5° maximum sideslip.
- [x] Ten simulated graph routes, validation seeds 48950–48959. Both revisions reached all pins without contact when allowed to finish. Alpha.4 exceeded the initial 76 s window once at 77.342 s. Alpha.5 took 74.86 s on that route. No moving passes in this group.
- [x] With the recorded interval sequence, simulated clear Stock time went from 43.94 to 40.55 s. Queued Stock changed only from 45.80 to 45.69 s. Two rear pursuit proxies took 33.77 s each. No wanted-level outcome.
- [ ] Live alpha.4 paired approach and telemetry recovery. Test the new build on comparable city, highway and moving traffic routes. Score Stock separately from Handling.
- [ ] Verify physical contacts, pedestrian avoidance, takeover, parking, sustained drift, native wanted clearance with pin retention and motorcycles. Require 9/10 unfamiliar gameplay arrivals on one frozen revision.

## 1.0.0-alpha.4 · private

- [x] Compare against the unmodified alpha.3 controller on synthetic parallel approaches. Fourteen cases comprise seven mirrored setups. Full Send completed 12/14 at 40 ms, 8/14 at 55 ms and 10/14 with recorded frame intervals. Alpha.3 completed 0/14 in each set. Late gaps still forced retries.
- [x] With 22 further varied approaches and recorded frame intervals, completion rose from 2 to 15. Overlaps between simulated vehicle bodies dropped from 10 to 2. The other 5 cases retried. Both previous successes were retained. These are focused simulations with scripted actors and a Stock vehicle model, with no in-game arrival credit.
- [x] Reproduce a delayed decision during consecutive long frames. Preserve neutral output and all manual vetoes during the gap.
- [ ] Live validation pending. Check the first approach without an unnecessary reroute. Verify stable parking, takeover and sustained progress through irregular frame times. Score new journeys only on one frozen candidate. Keep the driver private.

## 1.0.0-alpha.3

| Check | Result |
| --- | --- |
| Offline regression | 435 passing, including five focused kerb recovery tests |
| Stationary survey | The shipped Lua routine returned all 15 strips in five frames with simulated ray queries |
| Simulated vehicle | Mirrored narrowing kerbs, one measured retreat and over 19 m of forward progress with delayed controls. A tighter verge or stale rows prevented departure |
| Standalone gameplay | Stock remains untested on this revision. Retest the narrowing kerb and the parallel stop separately |
| Full Send with Grip 0.1.1 | Failed after 2,942 m in 263.106 s. Missed the first approach by 7.624 m laterally, then handed back during the reroute. No native actuation. |
| Public distribution | Held pending live results and a practical graph prerequisite |

## 1.0.0-alpha.2

| Check | Result |
| --- | --- |
| Offline regression | 430 passing, including seven focused parallel stop tests |
| Survey timing | Synthetic two-batch case covered eight stations in 0.88 s at 80 ms per tick. The Lua observer also processed both requests with stubbed queries |
| Safety checks | Missing support, wrong deck, divider, stale traffic, motion and interruption cannot grant arrival |
| Standalone gameplay | Failed before reaching the terminal. Standalone Full Send, Stock Hoon. 595 m, 69.77 s, 112.74 km/h peak, 527.39 m remaining, no net progress beside a kerb. No arrival resurvey exercised. |
| Public distribution | Held pending live validation and a practical graph prerequisite |

## 1.0.0-alpha.1

| Check | Result |
| --- | --- |
| Source lineage | Independent controller frozen at RoadPilot 8aacabc, followed by this standalone split |
| Automated checks | 423 passing, including synthetic car and motorcycle rollouts, Lua callbacks, simulated pad timing and isolated ZIP imports |
| Local packaging | Explicit file list, byte reproducibility test, SHA-256 verified |
| Optional modules installed | Full Send on Stock failed. A stopped car inside the 4 m gate had no usable support rows, rerouted immediately and then timed out without progress |
| Public distribution | Held pending live results and a practical lane graph prerequisite |

The parent project recorded a queue diagnostic on 8aacabc that ended at rest 3.82 m from its marker after 1,748 m and 122.98 s without recorded health loss. A later attempt ended in takeover. Both predate this split. Damage alone cannot count contacts. Neither run qualifies this version.

## Gameplay validation

Use a clean private profile and a backup. Log the revision, game build, graph identity, vehicle, profile, route class, original pin miss in XY and Z, elapsed time, distance, damage, interventions, contact evidence and result privately. Keep first attempts including failures. Publish only aggregate or synthetic evidence after review.

- [ ] With companion mods absent, confirm parked activation, mode persistence, start refusal while moving or under native AutoDrive, car destination, bike destination and free roam leg changes.
- [ ] Confirm second tap, steering, braking, Space, focus loss, map or overlay, player exit, new marker, changed vehicle, inactive host and stopped observer all end authority. Check neutral output and no automatic restart.
- [ ] Verify original marker retained through combat visibility loss. Test same-deck stops, pin clearance at rest and downhill release. Require stationary neutral acknowledgement. A held brake on a slope needs takeover.
- [ ] Sample blocked lanes, crossing pedestrians, oncoming cars, rear closures, short departures, no inbound road, unsupported decks, narrow splits, a hill and a straight after a hitch. Inspect recovery from fresh observation only.
- [ ] Repeat with optional listeners individually and together. Observe one terminal event per trip and no secondary actuators. Confirm restoration after cancellation and after shutdown.
- [ ] Exit, verify host processes, Unix socket and virtual input are gone, then restore the previous test profile. Verify the original installation remained unchanged.
