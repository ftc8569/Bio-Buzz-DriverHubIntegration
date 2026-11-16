# Recent updates

## 2026-11-15

- Added the FTC Decode audio clip as `public/sounds/start_countdown.mp3`. The match clock now starts when the countdown clip finishes; without the clip, the generated countdown uses the existing 3-second delay.
- Made the local JVM TELEOP bridge project configurable through `robot-bridge.json`, including its FTC project folder, Gradle task, and bridge test.
- Documented the bridge protocol and its scope: a selected project must provide a compatible bridge test; this changes TELEOP control code, not the simulator's AUTO plans or physics.

## Switch the FTC project used for TELEOP

1. Stop the running JVM bridge with **Ctrl+C**.
2. Open `simulator/robot-bridge.json`.
3. Change `projectDir` to the FTC project folder. Paths are relative to the repository root. For example, if `OtherRobot` is beside `robot`:

   ```json
   "projectDir": "OtherRobot"
   ```

   An absolute Windows path is also allowed; escape each backslash in JSON:

   ```json
   "projectDir": "D:\\FTC\\OtherRobot"
   ```

4. Make sure that project has a Gradle wrapper and a bridge test that runs its own TELEOP code. If its module or test class differs from the defaults, update `gradleTask` or `bridgeTest` in the same file.
5. Confirm that the project's bridge test implements the simulator protocol: it listens on `127.0.0.1:8765`, accepts `POST /tick?robot=0|1` with URL-encoded `axes`, `buttons`, `x`, `z`, `heading`, and `dt`, then returns JSON `forward`, `strafeRight`, `turnRight`, `intakePower`, and `shooting`.
6. In a terminal, run the bridge from the simulator folder:

   ```text
   cd simulator
   npm run teleop:jvm
   ```

7. In a second terminal, start the simulator if it is not already running:

   ```text
   cd simulator
   npm run dev
   ```

   Open the local URL printed by Vite. The page should report **JVM OpMode** when the bridge is connected.

Changing the folder selects TELEOP control code only. It does not automatically adapt an arbitrary FTC OpMode, change AUTO plans, or change the simulated robot's physics and configuration.
