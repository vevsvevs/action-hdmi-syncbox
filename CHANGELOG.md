# Changelog

## 1.1.0 — 2027-01-01

### Updating from 1.0.0

- Update the YAML and the entire `components/hdmi_syncbox` directory together. Keep the device name, strip layout, custom UDP port and API key. Back up the key before updating. Native OTA now requires encryption with that key.
- Add a unique `syncbox_web_password` to `secrets.yaml` and sign in as `admin`. The regular web interface uses Digest authentication and has firmware uploads disabled. Factory reset requires holding the physical button for 10 seconds.
- Correct the six channel-mixing controls. To reproduce a custom 1.0.0 calibration, swap the two values in each R/G, R/B and G/B pair.

### Video and lighting

- Check stock frame boundaries and SBG2 integrity even during UDP playback. Ignore status packets and clear stale sampling data after signal loss or a change of capture format.
- Keep confirmed black bars across UDP playback and track borders in manual mode and while off without calculating zone colors. Expand the image after three matching frames and crop persistent bars after 90. Keep all samples within the visible area.
- Restore the 1.0.0 response of Inner fill after a single dark frame. Reset scene detection after crop or calibration changes and fractional errors on source changes.
- Rebuild only affected color curves, reuse identical curves and reapply calibration to the last active UDP frame. Apply light correction to manual colors and keep long-running effects periodic.
- Skip redundant static renders. Use fixed levels for steady manual and standby light. Calculate optional frame diagnostics only when logging and report zones in physical strip order.

### Networking and output

- Listen for UDP only with Ambilight selected, the light requested on and Wi-Fi connected. Optionally restrict `udp_from` to one IPv4 address. The default `0.0.0.0` accepts all senders.
- Limit socket work per loop, reopen after errors and clear stale timing and unconfirmed packets on disconnect. Keep the last active frame without extending its timeout.
- Keep the render clock running through isolated timer and DMA faults. After three consecutive DMA failures, feed UART2 from the CPU and retry DMA on real frames after 1, 2, 4, 8, 16 and then 30 seconds.
- Distinguish an ignored DMA start from a missed completion interrupt. Avoid duplicate frames, latch partial output before retrying and keep pending updates when throttled. Share one encoded buffer between transmitters.
- Bound UART waits and power down the strip until restart if UART2 stalls or DMA cannot stop.

### Validation

- Check the board, UART and SPI reservations, capture buffer size, levels, timeouts and supported power controls at configuration time.
- Add host regression tests, configuration checks and automated BK7238 builds with ESPHome 2026.11.0 and 2026.12.3.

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
