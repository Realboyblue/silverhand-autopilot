# Silverhand Autopilot

**Unpublished draft · private 1.0.0-alpha.3 preview**

Pick a road on the map, park and call Autopilot. Clear the pin for a free roam drive. Precision, Johnny and Full Send change how the controller approaches turns, speed and passing. Cars and bikes have separate tuning. Hold Space to take back control.

This experimental Cyberpunk 2077 mod requires Cyber Engine Tweaks, a Linux/Proton X11 host, Python 3.11+, access to a virtual gamepad and a compatible local directed lane graph. The map data is absent from this download. The CET script alone cannot drive. Use a separate test profile with one controller. Other Silverhand products are optional.

Expect blocked routes, pin refusals, collisions, sudden releases or a need for manual braking. Keep a backup. Full Send may pass on the shoulder or use an opposing lane. This revision measures the path back into the lane before a Full Send car backs away from a narrowing kerb. Kerb recovery and the earlier parallel stop correction have offline tests and still await gameplay validation.

Stage the package outside the game, copy only its bin tree into the test install, configure the separate host and bind the CET hotkeys as described in README.md. To roll back, park, release control, stop the host, exit the game and remove this mod folder. Restore the matching prior package in your test profile.

Unofficial work derived from Realboyblue's Project Silverhand independent controller. No game assets are included.
