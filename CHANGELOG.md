# Changelog

## 1.0.0-alpha.1 · 2026-12-29

- Split the independent Project Silverhand controller at 8aacabc into a standalone CET observer and Linux host. Added a configurable launcher and reproducible package.
- Kept the production routing, body sweeps, stopping-distance model, profile-specific planning, bike handling, short departures, high-speed survey reset, brake measurement and skid recovery. Removed lab-only pedal lock and reduced stopping-sight overrides.
- Added optional version 1 driving events and a vehicle-specific driving query. Removed embedded voice, model, handling and legacy settings dependencies.
- Kept numerical simulation and synthetic protocol checks in source. Gameplay qualification of this split is pending.
