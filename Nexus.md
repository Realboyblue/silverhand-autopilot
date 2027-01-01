# Silverhand Autonomous Driver

Pick a street, hand Johnny the wheel and see how he handles Night City. Choose Precision for a calmer ride or Full Send if you can live with a few scratches. **This Linux experiment needs a local road map and a separate controller program.**

**[Source, forks and pull requests](https://github.com/Realboyblue/silverhand-autopilot) · [Report a driving failure](https://github.com/Realboyblue/silverhand-autopilot/issues)**

**Experimental alpha 1.0.0-alpha.8 for Linux/Proton developers. You must supply a matching local lanes.json.** The download contains no map. The [graph converter](https://github.com/Realboyblue/silverhand-autopilot/tree/main/tools/graph) needs three already decoded traffic records from your own installation. There is no automatic export. If you lack this data, you can still test the simulator from source.

**Hold Space to brake and take over.** Use a separate test profile and back up saves first. A lost window, stalled frame or manual input can release control while moving. Keep braking until parked. A cancelled trip needs a fresh request.

## What drives the car

Mark a street on the map or clear the pin for a tour. The SilverhandAutopilot CET script observes the vehicle, traffic and ground. A separate Python host plans a route and sends steering, pedal and handbrake inputs through a virtual gamepad. Leave native AutoDrive off.

- Precision keeps a conservative pace and line.
- Johnny is the default, with quicker cornering and more freedom to pass.
- Full Send hunts for open road, including shoulders and opposing lanes. It can accept light side contact. It attempts to avoid pedestrians and unsupported ground. Expect collisions, stalled overtakes, failed reversals, pin refusals and missed destinations, especially around stacked roads.

## Try Street in the Hoon

Stock handling still works on its own. To use the same handling you get behind the wheel, install [Vehicle Dynamics Beta 2](https://www.nexusmods.com/cyberpunk2077/mods/43006) with Street selected. Remove Performance Handling and other force mods. Leave native AutoDrive off. Keep older versions of the driver and Vehicle Dynamics separate.

If the game briefly stalls, Johnny lets go of the controls, checks the car and destination, and can continue once he has fresh information. A longer stall or missing information can end your ride. If a second trip does not start, hold Space, park, stop the host and restart the game and host. **Never run two hosts.**

## What to expect

A supervised Hoon trip covered 5.29 km on Street and reached the pin after two interruptions. On another route Johnny drove 5.04 km but missed the arrival check, stopping 3.74 m from the pin. A request after a shorter ride never engaged. This is a small test on Cyberpunk 2077 2.51 under Proton, not an arrival guarantee. Keep a hand near the brake.

[Watch an earlier stock Hoon drive](https://youtu.be/LYhmgNIojNY) · This Alpha 7 clip used a test controller started before Proton. The course videos are development previews. They show practice runs on a closed course.

## Manual installation

1. Use Cyber Engine Tweaks, Linux/Proton under X11, Python 3.11+, libX11, xprop, joystick support, writable /dev/uinput and the matching local lane graph. Disconnect other pads. Disable the combined Project Silverhand and other driving controllers. Native Windows and Wayland-only setups are untested.
2. Extract outside the game. Copy only bin into your test game root. Keep the SilverhandAutopilot host folder outside the game. Copy host.example.toml to host.local.toml there. Set game, lanes and a fresh private work directory. Run python3 -B launch.py check from that folder.
3. **Before launching the game**, run python3 -B standby.py in that folder. Wait for the neutral controller message. Start the game, bind Start / Stop and the profile selector in CET, close its overlay and park in the driver seat.
4. Find the game window ID with xwininfo. Enter that ID at the standby prompt within ten minutes. Wait for ready, focus the game, mark a street and tap Start / Stop once. See README.md for nested displays and troubleshooting.
5. To remove, park, release, stop the host with Ctrl+C and exit the game. Remove only bin/x64/plugins/cyber_engine_tweaks/mods/SilverhandAutopilot and your dedicated host and work folders after checking their contents. Preserve shared dependencies, saves and the graph. Restore your backed-up profile or matching prior CET and host together.

## Optional companions

[Who's Driving?](https://www.nexusmods.com/cyberpunk2077/mods/42823) supplies driver visuals. [Johnny Personality](https://www.nexusmods.com/cyberpunk2077/mods/42825) adds commentary. Neither is required. [Performance Handling](https://www.nexusmods.com/cyberpunk2077/mods/42826) is an alternative to Vehicle Dynamics. Install only one handling system.

## Help improve the driver

Submit the build, game and CET versions, graph variant, vehicle, profile, handling and other mods. Give start and pin landmarks, traffic, steps, expected and observed behavior, takeover and repeat count. For telemetry, type a short table of relative time, speed, gear, pedal and outcome. Remove names, IDs, paths and precise coordinates. Never upload raw logs, settings, credentials, saves, graphs or game files. The normal launcher does not record a trip history.

Forks, alternative planners, pull requests and technical critiques are welcome. Original code is MIT licensed. Keep the license notice. Derived from Project Silverhand by Realboyblue and contributors. Unofficial mod.
