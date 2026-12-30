# Silverhand Autonomous Driver

**[Source, forks and pull requests](https://github.com/Realboyblue/silverhand-autopilot) · [Report a driving failure](https://github.com/Realboyblue/silverhand-autopilot/issues)**

**Experimental alpha 1.0.0-alpha.7 for Linux/Proton developers. You must supply a matching local lanes.json.** The download contains no map. The [graph converter](https://github.com/Realboyblue/silverhand-autopilot/tree/main/tools/graph) needs three already decoded traffic records from your own installation. There is no automatic export. If you lack this data, you can still test the simulator from source.

**Hold Space to brake and take over.** Use a separate test profile and back up saves first. A lost window, stalled frame or manual input can release control while moving. Keep braking until parked. A cancelled trip needs a fresh request.

## What drives the car

Mark a street on the map or clear the pin for a tour. The SilverhandAutopilot CET script observes the vehicle, traffic and ground. A separate Python host plans a route and sends steering, pedal and handbrake inputs through a virtual gamepad. Leave native AutoDrive off.

- Precision keeps a conservative pace and line.
- Johnny is the default, with quicker cornering and more freedom to pass.
- Full Send hunts for open road, including shoulders and opposing lanes. It can accept light side contact. It attempts to avoid pedestrians and unsupported ground. Expect collisions, stalled overtakes, failed reversals, pin refusals and missed destinations, especially around stacked roads.

## What has actually worked

In two Cyberpunk 2077 2.51 Hoon tests using an experimental handling preset, Full Send stopped within 2 m of each pin. The 753 m drive took 31.18 seconds and peaked at 135.87 km/h. The 535 m drive took 30.32 seconds. The test preset is separate from the public Handling beta and is excluded here. These results do not establish stock performance. Successive moving passes, controlled drifting, police escape and 9 out of 10 unfamiliar arrivals remain unverified on this build.

## Manual installation

1. Use Cyber Engine Tweaks, Linux/Proton under X11, Python 3.11+, libX11, xprop, joystick support, writable /dev/uinput and the matching local lane graph. Disconnect other pads. Disable the combined Project Silverhand and other driving controllers. Native Windows and Wayland-only setups are untested.
2. Extract outside the game. Copy only bin into your test game root. Keep the SilverhandAutopilot host folder outside the game. Copy host.example.toml to host.local.toml there. Set game, lanes and a fresh private work directory. Run python3 -B launch.py check from that folder.
3. Bind Start / Stop and the profile selector in CET. Close the overlay. Find the game window ID with xwininfo and run python3 -B launch.py run --window 0x12345 using your own ID. Wait for neutral and ready. Focus the game, park in the driver's seat, choose a profile and tap Start / Stop once. See README.md for nested displays and camera bindings.
4. To remove, park, release, stop the host with Ctrl+C and exit the game. Remove only bin/x64/plugins/cyber_engine_tweaks/mods/SilverhandAutopilot and your dedicated host and work folders after checking their contents. Preserve shared dependencies, saves and the graph. Restore your backed-up profile or matching prior CET and host together.

## Optional companions

[Who's Driving?](https://www.nexusmods.com/cyberpunk2077/mods/42823) supplies driver visuals. [Johnny Personality](https://www.nexusmods.com/cyberpunk2077/mods/42825) adds commentary. [Performance Handling](https://www.nexusmods.com/cyberpunk2077/mods/42826) can change vehicle response. Each has separate requirements. Start with Stock and add one at a time.

## Help improve the driver

Submit the build, game and CET versions, graph variant, vehicle, profile, handling and other mods. Give start and pin landmarks, traffic, steps, expected and observed behavior, takeover and repeat count. For telemetry, type a short table of relative time, speed, gear, pedal and outcome. Remove names, IDs, paths and precise coordinates. Never upload raw logs, settings, credentials, saves, graphs or game files. The normal launcher does not record a trip history.

Forks, alternative planners, pull requests and technical critiques are welcome. Original code is MIT licensed. Keep the license notice. Derived from Project Silverhand by Realboyblue and contributors. Unofficial mod.
