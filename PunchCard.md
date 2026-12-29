# Silverhand Autopilot acceptance ledger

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
