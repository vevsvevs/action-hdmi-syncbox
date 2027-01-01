# Changelog

## 1.2.0 — 2027-01-01

- Keep the 1.1.0 credentials, calibration and strip layout. Optionally set the new `udp_from` substitution to the sender's IPv4 address. The default `0.0.0.0` accepts all senders.
- Listen for UDP only with Ambilight selected, the light requested on and Wi-Fi connected. Bound socket work per loop, reopen after errors and discard stale timing on disconnect without extending the stream timeout.
- Rebuild only affected color curves, reuse identical curves and apply calibration to the last active UDP frame. Rebase scene detection after a calibration or HDMI crop change.
- Reset fractional errors on source changes. Keep steady manual and standby light free of temporal dithering. Compute optional frame diagnostics only when logging.
- Keep the render clock running through isolated timer and DMA faults. After three consecutive DMA failures, feed UART from the CPU temporarily and retry DMA on real frames with a delay of 1 to 30 seconds.
- Validate UART and SPI reservations and add configuration, calibration, timing and transport regression tests.

## 1.1.0 — 2027-01-01

- **Upgrade** — add `syncbox_web_password` to `secrets.yaml`, keep the existing API key and sign in to the web interface as `admin`. Native OTA now requires encryption with that key. Factory reset requires holding the physical button for 10 seconds.
- Correct the six channel-mixing controls. Swap values within each R/G, R/B and G/B pair to reproduce a custom 1.0.0 calibration.
- Check SBG2 integrity even during UDP playback. Reset sampling after signal loss, keep samples inside the cropped image and log all zones in strip order.
- Reject incompatible boards, undersized stock frame buffers, invalid levels, timeouts and unsupported ESPHome power controls.
- Bound UART waits, power down on a stalled output, retain throttled updates and share a single encoded frame buffer between transmitters.
- Skip idle sampling and redundant static rendering. Apply light correction to manual colors and keep long-running effects periodic.
- Add host regression tests and an automated BK7238 build.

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
