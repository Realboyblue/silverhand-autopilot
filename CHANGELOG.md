# Changelog

## 1.0.0-alpha.2 · 2026-12-29

- A Full Send car at rest near its original pin can hold the brake for one stationary survey of a parallel stop when road evidence is missing. The observer samples both the stopped footprint and the pin within its usual batch size.
- The survey has a fixed 1.2 second budget. A hitch discards old clearance and rest timing. Arrival still requires the same road surface, physical rest, a clear sweep and an acknowledged neutral handoff. Precision, Johnny and motorcycle policy are unchanged.
- Added synthetic regressions and exercised the shipped Lua survey routine offline. The corrected stop awaits a live retest.

## 1.0.0-alpha.1 · 2026-12-29

- Split the independent Project Silverhand controller at 8aacabc into a standalone CET observer and Linux host. Added a configurable launcher and reproducible package.
- Kept the production routing, body sweeps, stopping-distance model, profile-specific planning, bike handling, short departures, high-speed survey reset, brake measurement and skid recovery. Removed lab-only pedal lock and reduced stopping-sight overrides.
- Added optional version 1 driving events and a vehicle-specific driving query. Removed embedded voice, model, handling and legacy settings dependencies.
- Kept numerical simulation and synthetic protocol checks in source. Gameplay qualification of this split is pending.
