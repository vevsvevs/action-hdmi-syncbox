"""Eurodomest / LSC HDMI Sync Box (2. gen, T1-U / BK7238) - ESPHome component."""

from math import ceil

from esphome import pins
import esphome.codegen as cg
from esphome.components import binary_sensor, libretiny, sensor, socket, switch, text_sensor
from esphome.components.libretiny.const import CONF_UART_PORT, FAMILY_BK7238
from esphome.components.light.effects import register_addressable_effect
from esphome.components.light.types import AddressableLightEffect
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.const import (
    CONF_BAUD_RATE,
    CONF_BRIGHTNESS,
    CONF_EFFECTS,
    CONF_ENABLE_PIN,
    CONF_FRAMEWORK,
    CONF_GAMMA_CORRECT,
    CONF_HARDWARE_UART,
    CONF_ID,
    CONF_INVERTED,
    CONF_LIGHT,
    CONF_LOGGER,
    CONF_NAME,
    CONF_NUMBER,
    CONF_OPTIONS,
    CONF_PLATFORM,
    PLATFORM_BK72XX,
)

CODEOWNERS = ["@vevsvevs"]
DEPENDENCIES = ["libretiny"]
AUTO_LOAD = ["sensor", "binary_sensor", "text_sensor", "socket", "switch"]

hdmi_syncbox_ns = cg.esphome_ns.namespace("hdmi_syncbox")
SyncBox = hdmi_syncbox_ns.class_("SyncBox", cg.Component)
SyncBoxVideoEffect = hdmi_syncbox_ns.class_("SyncBoxVideoEffect", AddressableLightEffect)

CONF_HDMI_SYNCBOX_ID = "hdmi_syncbox_id"
CONF_LAYOUT = "layout"
CONF_LEFT = "left"
CONF_TOP = "top"
CONF_RIGHT = "right"
CONF_BOTTOM = "bottom"
CONF_START_CORNER = "start_corner"
CONF_DIRECTION = "direction"
CONF_COLOR_ORDER = "color_order"
CONF_VIDEO = "video"
CONF_AMBILIGHT = "ambilight"
CONF_DITHERING_SWITCH = "dithering_switch"
CONF_INTERPOLATION_SWITCH = "interpolation_switch"
CONF_UDP_FROM = "udp_from"
CONF_UDP_PORT = "udp_port"
CONF_UDP_TIMEOUT = "udp_timeout"
CONF_SOURCE_TRANSITION = "source_transition"

# Conservative budget based on BK7238 measurements with 28 zones at 800 Hz.
ZONE_UPDATES_PER_SECOND = 28 * 700
MAX_RENDER_HZ = 800
MIN_DITHER_HZ = 300
MIN_INTERPOLATION_HZ = 120
CONF_ENABLED = "enabled"
CONF_SPI_MODE = "spi_mode"
CONF_FRAME_SIZE = "frame_size"
CONF_GRID_WIDTH = "grid_width"
CONF_GRID_HEIGHT = "grid_height"
CONF_PIXEL_ORDER = "pixel_order"
CONF_DEPTH = "depth"
CONF_SMOOTHING_MS = "smoothing_ms"
CONF_SATURATION = "saturation"
CONF_LETTERBOX_DETECTION = "letterbox_detection"
CONF_SIGNAL_TIMEOUT = "signal_timeout"
CONF_LOG_FRAMES = "log_frames"
CONF_INNER_MIX = "inner_mix"
CONF_INNER_DIM = "inner_dim"
CONF_INTERPOLATION = "interpolation"
CONF_INPUT_FPS = "input_fps"
CONF_HDMI_SIGNAL = "hdmi_signal"
CONF_RESET_TIME = "reset_time"
CONF_REFRESH_INTERVAL = "refresh_interval"
CONF_WHITE_BALANCE = "white_balance"
CONF_RED = "red"
CONF_GREEN = "green"
CONF_BLUE = "blue"
CONF_BLACK_LEVEL = "black_level"
CONF_WHITE_LEVEL = "white_level"
CONF_AVERAGE_COLOR = "average_color"
CORNERS = {
    "bottom_left": 0,
    "top_left": 1,
    "top_right": 2,
    "bottom_right": 3,
}
DIRECTIONS = {"clockwise": True, "counter_clockwise": False}
ORDERS = {
    "RGB": (0, 1, 2),
    "RBG": (0, 2, 1),
    "GRB": (1, 0, 2),
    "GBR": (1, 2, 0),
    "BRG": (2, 0, 1),
    "BGR": (2, 1, 0),
}


def zone_count(layout):
    return sum(layout[side] for side in (CONF_LEFT, CONF_TOP, CONF_RIGHT, CONF_BOTTOM))


def _render_rate(config):
    zones = zone_count(config[CONF_LAYOUT])
    # Each RGB bit is an 8-bit UART symbol (6N1) at 6.5 Mbaud.
    wire_us = ceil(zones * 24 * 8 / 6.5)
    period_us = wire_us + config[CONF_RESET_TIME].total_microseconds + 3
    return min(MAX_RENDER_HZ, ZONE_UPDATES_PER_SECOND // zones, 1_000_000 // period_us)


def _validate_layout(value):
    if not zone_count(value):
        raise cv.Invalid("Configure at least one addressable zone in hdmi_syncbox.layout")
    if value[CONF_BOTTOM] == 0:
        start = value[CONF_START_CORNER]
        direction = value[CONF_DIRECTION]
        ok = (start == "bottom_left" and direction == "clockwise") or (
            start == "bottom_right" and direction == "counter_clockwise"
        )
        if not ok:
            raise cv.Invalid(
                "With a 3-sided mounting (bottom: 0) the strip starts at bottom_left "
                "(clockwise) or bottom_right (counter_clockwise)."
            )
    return value


LAYOUT_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Optional(CONF_LEFT, default=7): cv.int_range(min=0, max=64),
            cv.Optional(CONF_TOP, default=14): cv.int_range(min=0, max=64),
            cv.Optional(CONF_RIGHT, default=7): cv.int_range(min=0, max=64),
            cv.Optional(CONF_BOTTOM, default=0): cv.int_range(min=0, max=64),
            cv.Optional(CONF_START_CORNER, default="bottom_left"): cv.one_of(
                *CORNERS, lower=True
            ),
            cv.Optional(CONF_DIRECTION, default="clockwise"): cv.one_of(
                *DIRECTIONS, lower=True
            ),
        }
    ),
    _validate_layout,
)

TIMEOUT = cv.All(
    cv.positive_time_period_milliseconds,
    cv.Range(min=cv.TimePeriod(milliseconds=1), max=cv.TimePeriod(milliseconds=0xFFFFFFFF)),
)

AMBILIGHT_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_SMOOTHING_MS, default=45): cv.int_range(min=0, max=500),
        cv.Optional(CONF_SATURATION, default=1.3): cv.float_range(min=0.0, max=3.0),
        cv.Optional(CONF_BRIGHTNESS, default=1.0): cv.percentage,
        cv.Optional(CONF_INTERPOLATION, default=True): cv.boolean,
        cv.Optional(CONF_BLACK_LEVEL, default=0): cv.int_range(min=0, max=200),
        cv.Optional(CONF_WHITE_LEVEL, default=255): cv.int_range(min=50, max=255),
        cv.Optional(CONF_WHITE_BALANCE, default={}): cv.Schema(
            {
                cv.Optional(CONF_RED, default=1.0): cv.float_range(min=0.0, max=2.0),
                cv.Optional(CONF_GREEN, default=1.0): cv.float_range(min=0.0, max=2.0),
                cv.Optional(CONF_BLUE, default=1.0): cv.float_range(min=0.0, max=2.0),
            }
        ),
        cv.Optional(CONF_GAMMA_CORRECT, default=1.0): cv.float_range(min=0.3, max=4.0),
    }
)

VIDEO_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_ENABLED, default=True): cv.boolean,
        cv.Optional(CONF_SPI_MODE, default=0): cv.int_range(min=0, max=3),
        cv.Optional(CONF_FRAME_SIZE, default=768): cv.int_range(min=3, max=8192),
        cv.Optional(CONF_GRID_WIDTH, default=16): cv.int_range(min=1, max=64),
        cv.Optional(CONF_GRID_HEIGHT, default=16): cv.int_range(min=1, max=64),
        cv.Optional(CONF_PIXEL_ORDER, default="RGB"): cv.one_of(*ORDERS, upper=True),
        cv.Optional(CONF_DEPTH, default=3): cv.int_range(min=1, max=8),
        cv.Optional(CONF_LETTERBOX_DETECTION, default=True): cv.boolean,
        cv.Optional(CONF_SIGNAL_TIMEOUT, default="1s"): TIMEOUT,
        cv.Optional(CONF_LOG_FRAMES, default=False): cv.boolean,
        cv.Optional(CONF_INNER_MIX, default=0.0): cv.All(cv.percentage, cv.Range(max=0.5)),
        cv.Optional(CONF_INNER_DIM, default=0.0): cv.percentage,
    }
)


SyncBoxOutputSwitch = hdmi_syncbox_ns.class_(
    "SyncBoxOutputSwitch", switch.Switch, cg.Component
)
OUTPUT_SWITCH_SCHEMA = switch.switch_schema(
    SyncBoxOutputSwitch,
    block_inverted=True,
    default_restore_mode="RESTORE_DEFAULT_ON",
    entity_category="config",
).extend(cv.COMPONENT_SCHEMA)


def _validate_settings(config):
    video = config[CONF_VIDEO]
    required = video[CONF_GRID_WIDTH] * video[CONF_GRID_HEIGHT] * 3
    if video[CONF_ENABLED] and video[CONF_FRAME_SIZE] < required:
        raise cv.Invalid(
            f"frame_size must fit the stock RGB grid (at least {required} bytes)",
            path=[CONF_VIDEO, CONF_FRAME_SIZE],
        )
    levels = config[CONF_AMBILIGHT]
    if levels[CONF_BLACK_LEVEL] >= levels[CONF_WHITE_LEVEL]:
        raise cv.Invalid(
            "white_level must be greater than black_level",
            path=[CONF_AMBILIGHT, CONF_WHITE_LEVEL],
        )

    # Remove unavailable entities before ESPHome resolves IDs and automations.
    rate = _render_rate(config)
    if rate < MIN_DITHER_HZ:
        config.pop(CONF_DITHERING_SWITCH, None)
    if rate < MIN_INTERPOLATION_HZ:
        config.pop(CONF_INTERPOLATION_SWITCH, None)
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(SyncBox),
            cv.Optional(CONF_REFRESH_INTERVAL, default="1s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(max=cv.TimePeriod(milliseconds=0x7FFFFFFF)),
            ),
            cv.Optional(CONF_AVERAGE_COLOR): text_sensor.text_sensor_schema(),
            cv.Optional(
                CONF_ENABLE_PIN, default={CONF_NUMBER: "P24", CONF_INVERTED: True}
            ): pins.gpio_output_pin_schema,
            cv.Optional(CONF_LAYOUT, default={}): LAYOUT_SCHEMA,
            cv.Optional(CONF_COLOR_ORDER, default="BRG"): cv.one_of(*ORDERS, upper=True),
            cv.Optional(CONF_RESET_TIME, default="300us"): cv.All(
                cv.positive_time_period_microseconds,
                cv.Range(
                    min=cv.TimePeriod(microseconds=1),
                    max=cv.TimePeriod(milliseconds=100),
                ),
            ),
            cv.Optional(CONF_VIDEO, default={}): VIDEO_SCHEMA,
            cv.Optional(CONF_UDP_PORT, default=5568): cv.port,
            cv.Optional(CONF_UDP_FROM, default="0.0.0.0"): cv.ipv4address,
            cv.Optional(CONF_UDP_TIMEOUT, default="1s"): TIMEOUT,
            cv.Optional(CONF_AMBILIGHT, default={}): AMBILIGHT_SCHEMA,
            cv.Optional(CONF_DITHERING_SWITCH): OUTPUT_SWITCH_SCHEMA,
            cv.Optional(CONF_INTERPOLATION_SWITCH): OUTPUT_SWITCH_SCHEMA,
            cv.Optional(CONF_SOURCE_TRANSITION, default="250ms"): cv.All(
                cv.positive_time_period_milliseconds, cv.Range(max=cv.TimePeriod(seconds=5))
            ),
            cv.Optional(CONF_INPUT_FPS): sensor.sensor_schema(
                unit_of_measurement="fps",
                accuracy_decimals=1,
            ),
            cv.Optional(CONF_HDMI_SIGNAL): binary_sensor.binary_sensor_schema(),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on([PLATFORM_BK72XX]),
    libretiny.only_on_family(supported=FAMILY_BK7238),
    _validate_settings,
    socket.consume_sockets(1, "hdmi_syncbox_raw_udp", socket.SocketType.UDP),
)


def _validate_hardware(config):
    full = fv.full_config.get()
    lights = full.get(CONF_LIGHT, [])
    if sum(light[CONF_PLATFORM] == "hdmi_syncbox" for light in lights) != 1:
        raise cv.Invalid("Configure exactly one light with platform: hdmi_syncbox")
    for light in lights:
        if light[CONF_PLATFORM] != "hdmi_syncbox" and any(
            "hdmi_syncbox_video" in effect for effect in light.get(CONF_EFFECTS, [])
        ):
            raise cv.Invalid("The hdmi_syncbox_video effect belongs on the hdmi_syncbox light")

    # Serial2.begin() configures both UART pins. The SPI slave claims all
    # four bus pins only when HDMI capture is enabled. Check native GPIOs
    # so identically numbered pins on an expander remain available.
    reserved = {0: "strip UART2", 1: "strip UART2"}
    if config[CONF_VIDEO][CONF_ENABLED]:
        reserved.update(dict.fromkeys(range(14, 18), "HDMI SPI"))
    for number, function in reserved.items():
        if pins.PIN_SCHEMA_REGISTRY.get_count(PLATFORM_BK72XX, PLATFORM_BK72XX, number):
            raise cv.Invalid(f"P{number} is reserved for the Sync Box {function}")

    # The logger selects its peripheral directly, bypassing the pin registry.
    logger = full.get(CONF_LOGGER, {})
    if logger.get(CONF_BAUD_RATE):
        uart = logger.get(CONF_HARDWARE_UART, "DEFAULT")
        if uart == "DEFAULT":
            framework = full[PLATFORM_BK72XX][CONF_FRAMEWORK]
            options = framework.get(CONF_OPTIONS, {})
            port = options.get("LT_UART_DEFAULT_PORT", framework.get(CONF_UART_PORT, 2))
            uart = f"UART{options.get('LT_UART_DEFAULT_SERIAL', port)}"
        if uart == "UART2":
            raise cv.Invalid("The strip uses UART2. Set logger.hardware_uart to UART1 or baud_rate to 0")
    return config


FINAL_VALIDATE_SCHEMA = _validate_hardware


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_udp_port(config[CONF_UDP_PORT]))
    cg.add(var.set_udp_from(int(config[CONF_UDP_FROM])))
    cg.add(var.set_udp_timeout(config[CONF_UDP_TIMEOUT]))
    rate = _render_rate(config)
    cg.add(var.set_output_limits(rate, rate >= MIN_DITHER_HZ, rate >= MIN_INTERPOLATION_HZ))
    for key in (CONF_INTERPOLATION_SWITCH, CONF_DITHERING_SWITCH):
        if key in config:
            control = await switch.new_switch(config[key])
            await cg.register_component(control, config[key])
            cg.add(control.set_output(var, key == CONF_DITHERING_SWITCH))
    cg.add(var.set_source_transition(config[CONF_SOURCE_TRANSITION]))

    pin = await cg.gpio_pin_expression(config[CONF_ENABLE_PIN])
    cg.add(var.set_enable_pin(pin))

    lay = config[CONF_LAYOUT]
    cg.add(
        var.set_sides(lay[CONF_LEFT], lay[CONF_TOP], lay[CONF_RIGHT], lay[CONF_BOTTOM])
    )
    cg.add(var.set_start_corner(CORNERS[lay[CONF_START_CORNER]]))
    cg.add(var.set_clockwise(DIRECTIONS[lay[CONF_DIRECTION]]))

    o = ORDERS[config[CONF_COLOR_ORDER]]
    cg.add(var.set_color_order(o[0], o[1], o[2]))
    cg.add(var.set_reset_time(config[CONF_RESET_TIME]))
    cg.add(var.set_refresh_interval(config[CONF_REFRESH_INTERVAL]))

    if CONF_AVERAGE_COLOR in config:
        t = await text_sensor.new_text_sensor(config[CONF_AVERAGE_COLOR])
        cg.add(var.set_average_color_sensor(t))

    v = config[CONF_VIDEO]
    common = config[CONF_AMBILIGHT]
    cg.add(var.set_video_enabled(v[CONF_ENABLED]))
    cg.add(var.set_spi_mode(v[CONF_SPI_MODE]))
    cg.add(var.set_frame_size(v[CONF_FRAME_SIZE]))
    cg.add(var.set_grid(v[CONF_GRID_WIDTH], v[CONF_GRID_HEIGHT]))
    # Convert wire order to RGB channel indices.
    po = ORDERS[v[CONF_PIXEL_ORDER]]
    inv = [0, 0, 0]
    for pos, chan in enumerate(po):
        inv[chan] = pos
    cg.add(var.set_pixel_order(inv[0], inv[1], inv[2]))
    cg.add(var.set_depth(v[CONF_DEPTH]))
    cg.add(var.set_smoothing_ms(common[CONF_SMOOTHING_MS]))
    cg.add(var.set_saturation(common[CONF_SATURATION]))
    cg.add(var.set_video_brightness(common[CONF_BRIGHTNESS]))
    cg.add(var.set_letterbox_detection(v[CONF_LETTERBOX_DETECTION]))
    cg.add(var.set_signal_timeout(v[CONF_SIGNAL_TIMEOUT]))
    cg.add(var.set_log_frames(v[CONF_LOG_FRAMES]))
    cg.add(var.set_inner_mix(v[CONF_INNER_MIX]))
    cg.add(var.set_inner_dim(v[CONF_INNER_DIM]))
    cg.add(var.set_interpolation(common[CONF_INTERPOLATION]))
    cg.add(var.set_video_levels(common[CONF_BLACK_LEVEL], common[CONF_WHITE_LEVEL]))
    wb = common[CONF_WHITE_BALANCE]
    cg.add(var.set_white_balance(wb[CONF_RED], wb[CONF_GREEN], wb[CONF_BLUE]))
    cg.add(var.set_video_gamma(common[CONF_GAMMA_CORRECT]))

    if v[CONF_ENABLED]:
        # Enable SPI slave DMA in the Beken SDK.
        cg.add_platformio_option(
            "custom_options.sys_config#h",
            ["CFG_USE_SPI=1", "CFG_USE_SPI_DMA_SLAVE=1"],
        )
        cg.add_define("HDMI_SYNCBOX_VIDEO")

    if CONF_INPUT_FPS in config:
        s = await sensor.new_sensor(config[CONF_INPUT_FPS])
        cg.add(var.set_input_fps_sensor(s))
    if CONF_HDMI_SIGNAL in config:
        b = await binary_sensor.new_binary_sensor(config[CONF_HDMI_SIGNAL])
        cg.add(var.set_signal_sensor(b))


# The effect enables source selection. The light keeps its saved color for standby.
@register_addressable_effect(
    "hdmi_syncbox_video",
    SyncBoxVideoEffect,
    "Ambilight",
    {
        cv.GenerateID(CONF_HDMI_SYNCBOX_ID): cv.use_id(SyncBox),
    },
)
async def hdmi_syncbox_video_effect_to_code(config, effect_id):
    parent = await cg.get_variable(config[CONF_HDMI_SYNCBOX_ID])
    effect = cg.new_Pvariable(effect_id, config[CONF_NAME])
    cg.add(effect.set_parent(parent))
    return effect
