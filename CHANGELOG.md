# Changelog

## 1.0.0-alpha.8 · Experimental

- Added optional Street integration for the Hoon with a compatible Vehicle Dynamics release.
- Adjusted small steering corrections and corner approaches in Full Send.
- A short interruption can now suspend input while the driver checks whether the same trip can safely continue. Longer gaps and loss of control still end the trip.
- Stock driving remains available without a handling mod. Keep a local lane graph and stay ready to take over.

## 1.0.0-alpha.7 · public experimental alpha

- Move Full Send long-range traffic scans ahead at lower frame rates and spread terrain queries across lighter frames. Keep the observation expiry and manual override intact.
- Allow a swept flank beside slow rolling traffic when distant actors cannot enter the local pass. Keep all tracks in collision checks.
- Recognize the optional experimental handling response. Retain stock operation.

## 1.0.0-alpha.6.2 · private lab build

- A current brake-only decision immediately after a valid moving recovery survey can confirm the continuing trip. Controls stay neutral through the interruption. The 85 ms neutral deadline and 600 ms silence limit remain in force.

## 1.0.0-alpha.6.1 · private lab build

- Full Send can start aligning within its lane while following moving traffic toward a parallel stop. Retain the original destination, lane envelope, stopping room checks and parking proof.

## 1.0.0-alpha.6 · private lab build

- Full Send cars align long-range rays with a fresh road tangent on a shallow heading mismatch. Credit only the space measured by those rays.
- Survey stationary traffic sooner at low frame rates and test a low-speed exit past a confirmed ordinary car behind one door.

## 1.0.0-alpha.5 · private lab build

- Full Send cars refresh the forward scan earlier at low frame rates. A settled passing line can use the longer view when the whole vehicle fits inside the observed corridor.
- After clearing a queue, prefer a supported straight path over a diagonal crossing toward the opposite verge. Maintain open-road pace when every observed pursuing unit is behind and falling back.
- A clean Hoon rotation can rearm for a later bend after measured straight running. A lost signal or aborted pulse blocks rearming on that leg.
- Optional Handling v1 activity is checked against the mounted car. Measured thrust can increase the braking reserve.
- Offline only. This version has no gameplay score.

## 1.0.0-alpha.4 · 2026-12-29 · private

- Full Send can make room for a parallel stop by dropping behind a moving car alongside. A second car closing in the target lane can extend the wait. The normal road, traffic and parking checks still apply. Precision and Johnny retain their previous tactical decisions.
- During a short series of long frames, the host can send a neutral observation before a costly replan. The pad still requires fresh decisions before resuming. A lost marker, stale telemetry, manual takeover or a missed deadline can still end a ride.
- Offline checks only. Keep a hand on the brake. The previous build missed a parallel destination and released control in motion during a reroute.

## 1.0.0-alpha.3 · 2026-12-29

- Preserve the request for finer ground measurements when traffic also prevents a Full Send car from restarting beside a narrowing kerb. The car can now survey the path from a potential reverse position back toward the lane.
- Prefer a verified reverse arc that turns the nose inward. Require fresh rear and forward observations and sweep each metre of the proposed return. Keep the existing limits on reverse attempts, progress, manual takeover and arrival.
- Added simulated departures on both sides, obstruction and stale-data checks, and a Lua survey timing test. Gameplay validation is pending.

## 1.0.0-alpha.2 · 2026-12-29

- A Full Send car at rest near its original pin can hold the brake for one stationary survey of a parallel stop when road evidence is missing. The observer samples both the stopped footprint and the pin within its usual batch size.
- The survey has a fixed 1.2 second budget. A hitch discards old clearance and rest timing. Arrival still requires the same road surface, physical rest, a clear sweep and an acknowledged neutral handoff. Precision, Johnny and motorcycle policy are unchanged.
- Added synthetic regressions and exercised the shipped Lua survey routine offline. The corrected stop awaits a live retest.

## 1.0.0-alpha.1 · 2026-12-29

- Split the independent Project Silverhand controller at 8aacabc into a standalone CET observer and Linux host. Added a configurable launcher and reproducible package.
- Kept the production routing, body sweeps, stopping-distance model, profile-specific planning, bike handling, short departures, high-speed survey reset, brake measurement and skid recovery. Removed lab-only pedal lock and reduced stopping-sight overrides.
- Added optional version 1 driving events and a vehicle-specific driving query. Removed embedded voice, model, handling and legacy settings dependencies.
- Kept numerical simulation and synthetic protocol checks in source. Gameplay qualification of this split is pending.
