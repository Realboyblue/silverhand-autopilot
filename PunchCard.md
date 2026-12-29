# Silverhand Autopilot acceptance ledger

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
