# BIOBUZZ Driver Hub Integration

This repository combines the browser-based BIOBUZZ simulator and the FTC Android
Studio projects:

- `simulator/` — TypeScript/Vite field simulator.
- `robot/` — current FTC Android project.
- `robot/2025-Decode/` — archived prior-season FTC project.

## Run the simulator

From `simulator/`, install dependencies with `npm ci` and start the development
server with `npm run dev`.

## Open the FTC project

Open `robot/` in Android Studio and let Gradle sync. The local Android SDK path
is intentionally not included; Android Studio can generate `local.properties`
for the machine where the project is opened.

The simulator and Android OpModes are bundled together here, but the browser
simulator does not yet execute the Android FTC OpMode.
