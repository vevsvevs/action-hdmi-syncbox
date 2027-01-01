# Action HDMI Syncbox

[Русская документация](README.ru.md) · [Changelog](CHANGELOG.md)

ESPHome firmware for the **second-generation Action / Eurodomest HDMI Sync Box** (LSC, article **3225765**, PCB `A4E32MGS02KR_V5`). The backlight follows the picture on an HDMI input or receives zone colors over UDP RAW from HyperHDR, Hyperion.NG or another compatible sender. You can also use the strip as an RGB light with built-in effects.

Control the box through Home Assistant or its local web interface. HDMI lighting works without a separate server.

## Preparing the firmware

You can build the firmware on a computer with ESPHome or in Home Assistant with ESPHome Device Builder. Use **ESPHome 2026.11.0 or later**. The [installation guide](https://esphome.io/install/) and [getting started guide](https://esphome.io/install/getting-started/) cover both environments.

Download the [project archive](https://github.com/vevsvevs/action-hdmi-syncbox/archive/refs/heads/main.zip) and place [hdmi_syncbox.yaml](hdmi_syncbox.yaml) in your ESPHome configuration directory. Keep the [components/hdmi_syncbox](components/hdmi_syncbox) folder at the same relative path alongside the YAML. Copy [secrets.yaml.example](secrets.yaml.example) to `secrets.yaml` or merge the missing entries into your existing file, then fill in your Wi-Fi credentials, fallback access point password and API encryption key.

### First installation

Install this firmware on the **Tuya T1-U (BK7238)** Wi-Fi module. A separate ESP32 handles HDMI capture and works with its factory firmware, so you can set up the box **without opening the case or connecting a serial cable**.

The project maintainer tested wireless installation on this model using the [UnTuyaOS3 app](https://github.com/seb5594/Home-Assistant-UnTuyaOS3-App) and [WiFi App Helper](https://github.com/seb5594/Home-Assistant-WiFi-Helper-App) in Home Assistant. For a Linux computer, the [UnTuyaOS3 documentation](https://github.com/tuya-cloudcutter/UnTuyaOS3) also covers Docker. Check that the factory firmware and your Wi-Fi adapter are compatible before starting.

If you prefer a wired installation, see matiserv’s [UART connection diagram](https://github.com/matiserv/action-hdmi-sync-box#pcb-where-to-connect-and-what-to-press) and [BK7238 installation guide](https://github.com/matiserv/action-hdmi-sync-box#step-2--esphome-on-the-bk7238). Back up the module and check the bootloader layout first. This project uses `generic-bk7238-tuya`, so the write offsets in the OpenBeken example may differ.

**Higher HDMI capture rates.** With a wired connection, you can switch to [matiserv’s ESP32 firmware](https://github.com/matiserv/action-hdmi-sync-box#step-3--custom-firmware-on-the-esp32) for capture at up to 60 FPS with a 60 Hz source. The box automatically recognizes both capture formats, so you can keep the same BK7238 firmware and YAML settings.

### Updating and connecting

If the box already runs ESPHome, replace both the YAML and the entire `components/hdmi_syncbox` directory, keeping your device name, strip layout and credentials. In Device Builder, choose **hdmi-syncbox → Install → Wirelessly**.

After installation, add the ESPHome device in Home Assistant or open its IP address in a browser. The supplied configuration encrypts the API connection but leaves the web interface and OTA updates without passwords, so keep the device on a trusted LAN.

## Using the backlight

Turn on **TV Backlight** and select **Ambilight**. When the box receives two valid UDP RAW packets within 400 ms, it gives the network source priority and pauses HDMI image processing. After one second without valid packets, the box returns to HDMI if a signal is available. Black frames still count as an active stream, so stop the sender to release priority.

When neither input is available, the strip displays its saved light color until a source returns. To keep a steady color regardless of video activity, turn off the Ambilight effect.

A short press of the physical button toggles the light. **Holding the button for 10 seconds triggers a factory reset, including saved Wi-Fi settings.**

## Strip and UDP RAW setup

For the supplied strip, select **UDP RAW** in HyperHDR, Hyperion.NG or another compatible sender. Enter the box’s IP address, set the port to **5568** and choose **28 zones** with **BRG** color order. Arrange the zones in the sender to match how you mounted the strip.

For HDMI, set the starting corner and direction with `strip_start_corner` and `strip_direction` under `substitutions` at the top of the YAML. If you replace the strip, also check the zone counts for each side and the `strip_color_order` setting before building. Use the same total zone count and color order in the UDP RAW sender.

Start at 30 or 60 FPS. If you use smoothing and color correction on the box, disable the equivalent settings on the sender to avoid processing the picture twice.

## Tuning the picture

**Ambilight brightness** controls video brightness independently of the light’s manual setting. If moving objects cause visible steps, increase **Ambilight smoothing**. Lower it if the backlight feels slow to respond. The default is 45 ms, and zero disables smoothing.

The box can respond faster to sudden changes in the picture. **Ambilight cut detection** sets the sensitivity and **Ambilight cut boost** controls how much the box shortens smoothing and interpolation during the change. Both controls range from 0 to 10, with defaults of 5 and 8 respectively. Set detection to zero to disable recognition, or boost to zero to keep normal transition timing.

**Ambilight interpolation** creates intermediate colors between frames and adapts the transition duration to the input frame rate. **Ambilight dithering** helps reproduce subtle shades at low brightness. The box selects the output rate automatically from the zone count and hides either control if the rate is too low for that feature. Smoothing remains available at every supported strip length.

**Color** settings apply to both inputs. Start with black and white levels, adjust RGB balance on a neutral white image, then fine-tune gamma and saturation. Gamma B multiplies the common gamma for blue, while channel mixing adjusts saturated colors and preserves neutral grays.

**HDMI** settings affect only the captured image. Border detection excludes persistent black bars, while sampling depth and offsets define the edge regions. Inner fill brings light from the center into dark edges, and dim on dark center reduces bright edges when the center is dark.

## Diagnostics

If the backlight stays in standby, check **Ambilight source** and **HDMI signal**. The first shows the active source, while the second indicates HDMI capture activity even when UDP takes priority. To check the HDMI zone layout, temporarily enable **HDMI section log** and inspect the zone colors in the ESPHome log.

**Input FPS** and **Average color** are disabled by default in Home Assistant. If the backlight occasionally lags despite a stable average FPS, check the sender’s Wi-Fi band and access point. Short gaps between packets can be hard to spot in an average.

## Credits and license

Thank you to **[matiserv](https://github.com/matiserv)** for the [original ESPHome component for the BK7238](https://github.com/matiserv/action-hdmi-sync-box/tree/main/esphome/components/syncbox), especially the strip driver, HDMI zone sampling and color calibration.

[MIT License](LICENSE). ESPHome and LibreTiny retain their respective licenses.
