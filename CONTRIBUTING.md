# Contributing to Silverhand Autopilot

Fork it, improve it, or replace a component with a better one. Start with a [small offline task](https://github.com/Realboyblue/silverhand-autopilot/issues/1), [browse the issues](https://github.com/Realboyblue/silverhand-autopilot/issues) or send a focused pull request directly. Reports with a minimal synthetic example are welcome.

## Reproduce and test

Use Python 3.11+ on Linux with libX11 and liblua5.4. From the repository root, these checks need no game, virtual pad or lane data. Lua checks skip without the shared library.

```sh
PYTHONPATH=solo:independent python3 -B -m unittest test_standalone.Events test_paired_yield
python3 -B check.py
(cd tools/graph && python3 -B -m unittest test_graph)
```

For a local test package, run `python3 -B build.py` and then `(cd dist && sha256sum -c *.zip.sha256)`. Keep CET and the host from the same build. Follow [installation and rollback](README.md#install-and-launch) on an isolated profile. A live installation requires a compatible private graph. The [optional converter](tools/graph/README.md) takes already decoded records supplied with permission. There is no published Autopilot binary.

## Where to extend it

- **Planning** — Add a synthetic case to [scenarios](solo/scenarios.py). Use [rollout.run](solo/rollout.py) to compare [routing](solo/routes.py), [trajectory selection](independent/lattice.py) or [control](independent/pilot.py) on matched seeds. Vary the frame intervals. Keep moving overtakes distinct from stopped obstacles.
- **CET** — Query `GetMod('SilverhandAutopilot').isDriving(tostring(car:GetEntityID().hash))` when the mod is present. It becomes true after the matching host acknowledgement. [Trip code](solo/trip.lua) calls optional `onDriveEvent(event)` functions on SilverhandDriverModels, SilverhandPersonality and SilverhandHandling. New listener names need an explicit dispatch change and a [stubbed test](solo/test_standalone.py).
- **Events** — Filter for `v == 1`, `controller == 'independent'` and the string `vehicle` and `trip` identifiers. Fields also include `profile`, `handling` and `kind`. Handle `start`, optional `blocked`, `clear`, `pass`, `collision`, `recovery`, `combat` or `escape` cues, then `arrival` or `stop`. A pending request may emit only `stop`. Delivery is best effort. Discard stale state if the vehicle or trip changes. Escape means observed danger ended.
- **Handling** — The optional `SilverhandHandling.getResponse(id)` table needs `version == 1` and matching `vehicleId`. Missing or unknown profiles fall back to stock. A profile name alone gives no guaranteed grip or braking performance.

## Send the change

Explain the failure or opportunity, your implementation, how you tested it and any remaining failures. Label results as simulation, replay or gameplay. Keep manual takeover, the single input owner, expiry, pedestrian checks, physical support and original destination gates intact. Include a disarmed regression for behavior changes. Maintainers review issues and pull requests during normal maintenance, evaluate alternatives on technical merit, reproduce results before merging and validate builds separately before publication.

Share aggregate results and synthetic fixtures only. Keep credentials, local paths, configs, saves, logs, recordings, extracted game files, graphs and binaries out of commits and public reports. Preserve attribution and required notices. Contribute code you can share under [MIT](LICENSE). No separate personal credit or ownership transfer is requested.
