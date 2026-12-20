# Changelog

## 1.0.0 — 2026-12-20

First release for the Action / Eurodomest HDMI Sync Box, second generation.

- Run ESPHome on the BK7238 with automatic detection of factory ESP32 HDMI capture and matiserv v14.7 SBG2 video.
- Select UDP RAW, HDMI or the saved light color automatically in Ambilight mode.
- Validate incoming images, ignore status-only transfers and reset sampling regions when the capture grid changes.
- Apply shared color calibration, fixed-point smoothing, adaptive interpolation and scene-cut acceleration to both inputs.
- Select the render rate and available controls from the number of addressable zones.
- Support the supplied 28-zone BRG strip with a clockwise layout starting at the bottom left. Respect the configured channel order for UDP RAW input while keeping the sender's zone order.
- Keep steady light colors fixed after transitions and expose source, input FPS and average color diagnostics.
- Require a 10-second button hold for a factory reset.
