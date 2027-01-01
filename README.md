# Silverhand Autopilot

[Watch one stock Hoon trip with a test-only controller startup](https://youtu.be/LYhmgNIojNY) · [Screenshots on Nexus](https://www.nexusmods.com/cyberpunk2077/mods/42838?tab=images) · [Alpha 8 release](https://github.com/Realboyblue/silverhand-autopilot/releases/tag/v1.0.0-alpha.8)

**1.0.0-alpha.8 · Experimental Linux / Proton alpha for Cyberpunk 2077**

Choose a street destination or tour without a pin. SilverhandAutopilot handles steering, throttle, braking, passing and recovery on supported cars and motorcycles. The game side observes the vehicle and road. A Python host plans a route and sends time-limited virtual gamepad commands. No other Silverhand product is required.

**Stay ready to hold Space and take control.** A focus change, manual key, stalled observer or controller failure can release the vehicle in motion or on a slope. Heavy traffic, stacked roads, low grip and ambiguous pins can strand the planner. Full Send can use opposing lanes and shoulders, and may accept light side contact. Keep a backup and use an isolated test profile.

## Driving with Street

Stock handling is still the simplest way to start. To try Street, install [Silverhand Vehicle Dynamics](https://www.nexusmods.com/cyberpunk2077/mods/43006) **0.5.0 beta 2**, leave its profile on Street and take the Type-66 Hoon. Remove Performance Handling and any other controller or force mod from this profile. Check that the game build matches the Vehicle Dynamics guide.

Johnny chooses a line, steers and uses the pedals through the virtual gamepad. Street handles the driving forces. Native AutoDrive must stay off. There is no added power or grip for the driver. If Street cannot confirm the car and its controls, stop and check the installation. To return to stock, park, quit, and remove both parts of Vehicle Dynamics as described in its guide.

If the game briefly stalls, the driver releases its inputs. It can continue only after checking the same destination, car and fresh control data. If it disengages, hold Space and restart the trip when safe. Beta 1 cannot confirm a reset after a long frame. Do not use it for automatic recovery. Course practice bindings are for development and are not required for navigation.

## Help build the driver

**[Experimental download on Nexus](https://www.nexusmods.com/cyberpunk2077/mods/42838)** · [Source and testing](https://github.com/Realboyblue/silverhand-autopilot)

Supply a compatible lanes.json yourself. The [graph converter](https://github.com/Realboyblue/silverhand-autopilot/tree/main/tools/graph) requires already decoded records. You can build locally with `python3 -B build.py`. Live use needs a separate, compatible lane graph. [Contribute or extend the driver](CONTRIBUTING.md) without installing the game by working on synthetic tests.

Forks, improvements and alternative implementations are welcome. The [MIT license](LICENSE) covers original code and documentation. Preserve its notice when redistributing. Game assets, local traffic records, generated maps and third-party software are outside that grant.

[Browse open work](https://github.com/Realboyblue/silverhand-autopilot/issues) on overtaking, high-speed control, slides, police escape, route planning and telemetry.

**Related Nexus mods** · [Johnny Takes the Wheel](https://www.nexusmods.com/cyberpunk2077/mods/42418) · [Who's Driving?](https://www.nexusmods.com/cyberpunk2077/mods/42823) · [Johnny Personality](https://www.nexusmods.com/cyberpunk2077/mods/42825) · [Performance Handling](https://www.nexusmods.com/cyberpunk2077/mods/42826)

The original controller must stay disabled in an Autopilot test profile. The other three mods are optional. Keep Performance Handling disabled when using Street.

## Requirements

- A separate game installation or test profile with Cyber Engine Tweaks (CET) and a writable mod directory. Use a clean profile with one driving controller. Disable the legacy RoadPilot controller and other steering or automatic driving mods there.
- A trusted local **directed lane graph** matching your game, supplied separately as `lanes.json`. This preview cannot plan live rides without it. The archive includes no map data, game files or extractor.
- Linux host running Python 3.11 or newer, X11, libX11, xprop, joystick support, and user access to /dev/uinput. Disconnect other gamepads. Use the ordinary gamepad layout. The launcher targets the Steam X11 window class steam_app_1091500. Native Windows and Wayland-only operation are untested.
- For the offline source tests, use Python, libX11 and the Lua 5.4 shared library. The Lua checks skip when that library is absent. No game, graph, network service or input device is needed for tests.

## Install and launch

1. Exit the game and any old driving host. Compare the output of `sha256sum` on your ZIP with the digest on Nexus. Extract to an empty staging folder. Keep an earlier working package and config separately.
2. Copy the staged `bin` tree to the test game root. The only installed game file should be `bin/x64/plugins/cyber_engine_tweaks/mods/SilverhandAutopilot/init.lua`. Keep the staged `SilverhandAutopilot` folder outside the game. It contains the Linux host.
3. In the host folder, copy `host.example.toml` to `host.local.toml`. Set `game`, `lanes` and `work`. Paths are relative to the config file. Pick a fresh private work directory. The launcher creates it with mode 0700. Optional `settings` points to the test profile's UserSettings.json for the Q camera exception.
4. Run `python3 -B launch.py check`. This reads the graph and checks the installation path. It leaves the input device alone.
5. **Before starting Cyberpunk**, run `python3 -B standby.py` in that folder. Wait for the neutral controller message, then start the game. This gives Proton a chance to find the virtual gamepad at startup. You have ten minutes to finish connecting. Keep the terminal open and use just one controller host.
6. Bind **Autopilot | Start / Stop** and **Autopilot | Precision / Johnny / Full Send** in CET, for example to `]` and `[`. Close the overlay. Sit in a supported car, park on level ground and leave native AutoDrive off.
7. Run `xwininfo` in another terminal and click the game window. Enter its numeric window ID at the standby prompt. For a nested Xephyr game, configure both nested settings first and enter the inner game ID followed by a space and the outer Xephyr ID. Wait for **ready**, then return to the game. Keep both windows focused while driving.

The older `launch.py run --window ID` method starts after the game. Some Proton setups ignore controllers connected that late. If the car stays parked or a second trip fails to engage, hold Space, check the ride is off, then park and close the host and game before retrying with standby. Never start a second host to force engagement. A refusal to start is a failed trip request, even if the previous trip ended successfully.

## Ride and release

Park on level ground in the driver's seat. Mark an exposed road at its centre or remove the marker for free roam. Close menus, release the controls, then tap Start / Stop once. Wait for the engaged notice. A parked pin warning is advisory. No native AutoDrive request is sent. Leave native AutoDrive off.

- **Precision** uses conservative pace and line preferences. **Johnny** is the default. **Full Send** spends more of the measured road and braking distance. Cycle styles while parked before requesting a ride.
- Loose corners starts enabled. Its toggle affects the next trip. Cinematic yaw control and a model-specific rotation pulse require supporting conditions. Bikes use separate dimensions and tuning. These are driving choices only.
- Hold **Space** to brake and take over. Steering, braking, most keys, a second ride tap, focus loss, opening menus or the CET overlay, leaving the seat, or a vehicle change cancel the ride. Alt is exempt for view controls. Q is exempt only after verifying an unambiguous camera binding. Park and request a new trip after cancellation.
- A new destination cancels the old trip. A pin temporarily hidden by combat can retain its original XYZ. A pin disappearing close to the destination permits terminal braking and a stationary neutral check. Arrival requires verified rest within 4 m horizontally and 2 m vertically of the original target. If the slope warning appears, hold Space and park manually.
- On a parallel destination approach, Full Send can drop behind moving traffic in the target corridor, then move across if its path is clear. Late gaps and dense queues can still force a reroute.
- A Full Send car stopped at a narrowing road edge may briefly reverse to point back toward the lane. It checks the rear and the forward exit first. If the car stays stopped, hold Space and take over.
- A stopped Full Send car beside a parallel lane can hold the brake for up to 1.2 seconds to measure the road under the car and the original pin. Missing or conflicting ground evidence can still cause a reroute or takeover. Manual cancellation stays available throughout.
- Free roam chooses another directed leg at rest where possible. It can stop for takeover at a dead end. Trips are time-limited. The example host session ends after 3,400 seconds even if a vehicle is moving. Park and release early.

## Privacy, compatibility and removal

The host communicates locally through a Unix socket and small status files in this mod's folder. Latest vehicle pose, local entity IDs, marker coordinates, sensor samples, preference and error files can persist there. Status output can include ride identifiers and diagnostics. No upload, account, game archive or remote service is used. The regular launcher refuses a recording marker. The separate lab entry point can opt into local logs. Keep all runtime data private.

Optional SilverhandDriverModels, SilverhandPersonality and SilverhandHandling receive best-effort version 1 events. They have no actuator access through this API. With Performance Handling active on this car, Full Send accounts for measured extra thrust while estimating stopping distance. Preset names grant no extra braking or passing ability. Stock physics remains supported. Missing listeners are supported.

To remove, hold Space, park, end the ride, stop the host with Ctrl+C and exit the game. Remove only the SilverhandAutopilot CET folder, its host folder and any dedicated work folder after checking their contents. Preserve your external graph and other mods. For rollback restore your known-good matching CET and host pair while the game is closed, or use the untouched original profile. A leftover driver.sock requires confirming the old host is stopped before choosing a fresh work folder.

## Source and status

Derived from Realboyblue's Project Silverhand / RoadPilot independent driver, revision `8aacabcabe78027e109af481a5d61d42a89ea0fc`. This split retains the directed planner, production vehicle policy and numerical simulator. It contains no other product's assets or runtime. Cyberpunk 2077 is a CD PROJEKT RED game. This is an unofficial project.

From a source checkout run `python3 -B check.py`, then `python3 -B build.py` for the ZIP and SHA-256 in dist/. Use `python3 -B build.py --stage EMPTY_DIRECTORY` for just the game tree. The split has offline regression coverage. Earlier previews failed at parallel stops, beside a narrowing kerb and during a cluster of long frames. Two short Hoon diagnostics reached their pins with an experimental handling preset excluded from this download. No citywide success rate, drift, escape or maximum-speed claim is established.

## Reporting a failure

Submit the build, game and CET versions, graph variant, vehicle, profile, handling and other mods. Give start and pin landmarks, traffic, steps, expected and observed behavior, takeover and repeat count. For telemetry, type a short table of relative time, speed, gear, pedal and outcome. Remove names, IDs, paths and precise coordinates. Never upload raw logs, settings, credentials, saves, graphs or game files. The normal launcher does not record a trip history.

Forks, alternative planners, pull requests and technical critiques are welcome. Original code is MIT licensed. Keep the license notice. Derived from Project Silverhand by Realboyblue and contributors. Unofficial mod.

## Choosing Silverhand mods

Install only the features you want. Keep one driving controller and one handling system active. Each standalone project lists its own framework requirements.

| Project | Purpose | Compatibility |
| --- | --- | --- |
| [Who's Driving?](https://www.nexusmods.com/cyberpunk2077/mods/42823) | Driver appearance and seating | Optional. Use one camera and seat replacement. |
| [Johnny Personality](https://www.nexusmods.com/cyberpunk2077/mods/42825) | Trip dialogue | Optional. Works with native AutoDrive. |
| [Performance Handling](https://www.nexusmods.com/cyberpunk2077/mods/42826) | Assists native handling | Choose this or Vehicle Dynamics. |
| [Vehicle Dynamics](https://www.nexusmods.com/cyberpunk2077/mods/43006) · [source](https://github.com/Realboyblue/silverhand-vehicle-dynamics) | Jolt hybrid beta for five player cars | Remove Performance Handling and other force writers first. |
| [Autonomous Driver](https://www.nexusmods.com/cyberpunk2077/mods/42838) | Experimental Linux/Proton route planning and control | Start with stock handling. For supervised Street driving use Alpha 8 with Vehicle Dynamics Beta 2 in the Hoon. Keep older versions separate. |
| [Breakwater](https://www.nexusmods.com/cyberpunk2077/mods/43054) | Offshore circuit | Standalone. Stock cars welcome. |
| [Original Johnny Takes the Wheel](https://www.nexusmods.com/cyberpunk2077/mods/42418) | Legacy combined release | Keep it in a separate profile. |
| Night City Traffic Intelligence | Ambient traffic research | Deferred. No dependency. |

### Upgrading from the legacy release

Park, exit the game and stop the old host. Back up the current profile. Follow the removal guide for the exact legacy version before installing individual components. Keep the original archive for rollback. Avoid deleting shared framework folders.

When reporting a compatibility problem, include game and mod versions, vehicle, input device, enabled components and the steps that reproduce it. Keep saves and personal paths out of public reports.
