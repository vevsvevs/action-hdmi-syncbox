#include "hdmi_syncbox.h"
#include "strip_dither.h"

#ifdef USE_BK72XX

#include <Arduino.h>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <new>

#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif
#include "esphome/core/application.h"
#include "esphome/core/log.h"

extern "C" {
#include "rtos_pub.h"
#include "arm_arch.h"
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
#include "general_dma.h"
#include "general_dma_pub.h"
#include "semphr.h"
#endif
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
#include "bk_timer.h"
#include "bk_timer_pub.h"
#endif
#ifdef HDMI_SYNCBOX_VIDEO
#include "spi_pub.h"
// The SDK header guards these prototypes with CFG_USE_SPI_DMA_SLAVE.
int bk_spi_slave_dma_init(UINT32 rate, UINT32 mode);
int bk_spi_slave_dma_xfer(struct spi_message *msg);
#endif
}

namespace esphome::hdmi_syncbox {

#ifdef ESPHOME_LOG_TAG
ESPHOME_LOG_TAG(TAG, "hdmi_syncbox");
#else
static const char *const TAG = "hdmi_syncbox";
#endif

// UART2 uses one 6N1 symbol per strip bit. The board inverts P0.

static const uint8_t UART_BIT1 = 0x20;  // Inverted output high for six bit times.
static const uint8_t UART_BIT0 = 0x3E;  // Inverted output high for two bit times.
static const uint32_t UART_BAUD = 6500000;
static const uint8_t LUM_DARK = 30;
// BK7238 UART2 FIFO status register, bit 17 indicates an empty TX FIFO.
static const uint32_t UART2_FIFO_STATUS_REG = 0x00802208;
static constexpr uint32_t UART2_FIFO_PORT_REG = 0x0080220C;
static constexpr uint32_t UART_TX_FIFO_EMPTY_BIT = 1U << 17;
static constexpr uint32_t UART_TX_WRITE_READY_BIT = 1U << 20;
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
// The SDK uses GDMA 0 for memcpy and the SPI slave uses GDMA 1 and 3.
static constexpr uint32_t STRIP_DMA_CHANNEL = GDMA_CHANNEL_4;
static StaticSemaphore_t strip_dma_done_storage;
static SemaphoreHandle_t strip_dma_done = nullptr;
static StaticSemaphore_t strip_wire_mutex_storage;
static SemaphoreHandle_t strip_wire_mutex = nullptr;
static TaskHandle_t strip_worker_task = nullptr;

static void strip_dma_finished(UINT32) {
  BaseType_t higher_priority_task_woken = pdFALSE;
  xSemaphoreGiveFromISR(strip_dma_done, &higher_priority_task_woken);
  if (higher_priority_task_woken != pdFALSE)
    ::vTaskSwitchContext();
}
#endif

// Read the RTOS clock without sharing Arduino micros()'s rollover state
// between the strip task and the ESPHome task.
static uint32_t strip_wire_micros() {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  const InterruptLock lock;
  const auto read_counter = []() -> uint32_t {
    REG_WRITE(TIMER0_2_READ_CTL, TIMER0_2_READ_OP_BIT);
    for (unsigned attempt = 0; attempt < 1000; ++attempt) {
      if ((REG_READ(TIMER0_2_READ_CTL) & TIMER0_2_READ_OP_BIT) == 0)
        return REG_READ(TIMER0_2_READ_VALUE);
    }
    return 0U;
  };
  uint32_t tick = xTaskGetTickCountFromISR();
  const bool pending = (REG_READ(TIMER0_2_CTL) & TIMERCTL0_INT_BIT) != 0;
  uint32_t ticks = read_counter();
  if (pending) {
    tick++;
  } else if ((REG_READ(TIMER0_2_CTL) & TIMERCTL0_INT_BIT) != 0) {
    tick++;
    ticks = read_counter();
  }
  return tick * (portTICK_PERIOD_MS * 1000U) + ticks / 26U;
#else
  return micros();
#endif
}

static bool wait_strip_uart(uint32_t flag) {
  // Timekeeping may be suspended during a CPU write. Bound the poll itself.
  for (unsigned attempt = 0; attempt < 10000; ++attempt)
    if ((REG_READ(UART2_FIFO_STATUS_REG) & flag) != 0)
      return true;
  return false;
}
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
// Timer 0 serves the RTOS clock and timer 2 is reserved for SDK calibration.
// Timer 1 is available on this build with BLE disabled.
static constexpr uint32_t STRIP_TIMER_CHANNEL = BKTIMER1;
static volatile uint32_t strip_timer_ticks = 0;
#if CFG_GENERAL_DMA
// A temporary DMA pause must not stop the output clock or reset the renderer.
static TaskHandle_t volatile strip_timer_worker = nullptr;
#endif

static void strip_timer_tick(UINT8) {
  strip_timer_ticks = strip_timer_ticks + 1U;
  BaseType_t higher_priority_task_woken = pdFALSE;
#if CFG_GENERAL_DMA
  if (strip_timer_worker != nullptr)
    vTaskNotifyGiveFromISR(strip_timer_worker, &higher_priority_task_woken);
#endif
  App.wake_loop_isrsafe(&higher_priority_task_woken);
  if (higher_priority_task_woken != pdFALSE)
    ::vTaskSwitchContext();
}
#endif
// A border row or column must be dark across its full width or height.
static const uint8_t LUM_BAR = 12;
static const float MIX_KNEE = 16.0f;  // Minimum center brightness for inner fill.
static const float MIX_TAU_US = 200000.0f;
static const int MIX_MIN_CELLS = 4;
static const uint8_t SPI_THREAD_PRIORITY = 1;

#ifdef HDMI_SYNCBOX_VIDEO
static void hdmi_syncbox_spi_task(void *arg) { static_cast<SyncBox *>(arg)->spi_task_(); }
#endif

void SyncBox::setup() {
  if (this->enable_pin_ != nullptr)
    this->enable_pin_->setup();
  // The strip enable pin is active low.
  this->set_enable(false);

  Serial2.begin(UART_BAUD, SERIAL_6N1);
  this->setup_strip_dma_();
  this->uart_ready_ = true;
  this->last_tx_end_us_ = strip_wire_micros();
  if (this->log_frames_)
    this->last_stats_ms_ = millis();

  this->build_sequence_();
  const size_t channels = this->seq_.size() * 3;
  this->raw_rgb_.resize(channels + 1);
  this->raw_packet_.resize(channels + 1);
  this->video_levels_.resize(channels);
  this->scene_cut_.reserve(channels);
#ifdef HDMI_SYNCBOX_VIDEO
  if (this->video_enabled_) {
    this->mix_v_.resize(this->seq_.size());
    this->mix_d_.resize(this->seq_.size());
    this->rx_buf_ = new (std::nothrow) uint8_t[capture_capacity(this->frame_size_)];
    const size_t pixel_bytes = size_t(this->stock_w_) * this->stock_h_ * 3U;
    this->frame_buf_ = new (std::nothrow) uint8_t[std::max(pixel_bytes, SBG2_PIXELS)];
    if (this->rx_buf_ == nullptr || this->frame_buf_ == nullptr) {
      delete[] this->rx_buf_;
      delete[] this->frame_buf_;
      this->rx_buf_ = this->frame_buf_ = nullptr;
      ESP_LOGE(TAG, "Insufficient memory for HDMI capture");
      this->status_set_warning();
      return;
    }

    UINT32 mode = 0;
    if (this->spi_mode_ & 0x01)
      mode |= SPI_CPHA;
    if (this->spi_mode_ & 0x02)
      mode |= SPI_CPOL;
    int r = bk_spi_slave_dma_init(1000000, mode);
    if (r != 0) {
      ESP_LOGE(TAG, "SPI slave DMA init failed (%d)", r);
      this->status_set_warning();
    } else {
      // Rearm SPI DMA before the next capture, even while Wi-Fi is busy.
      // Beken assigns higher priority to smaller numbers.
      OSStatus st = rtos_create_thread((beken_thread_t *) &this->spi_thread_, SPI_THREAD_PRIORITY, "hdmi_sync_spi",
                                       hdmi_syncbox_spi_task, 4096, this);
      this->spi_started_ = (st == kNoErr);
      if (!this->spi_started_) {
        ESP_LOGE(TAG, "Could not create the SPI thread (%d)", (int) st);
        this->status_set_warning();
      }
    }
    if (!this->spi_started_) {
      delete[] this->rx_buf_;
      delete[] this->frame_buf_;
      this->rx_buf_ = this->frame_buf_ = nullptr;
    }
  }
#endif
}

void SyncBox::dump_config() {
  ESP_LOGCONFIG(TAG,
                "HDMI Sync Box:\n"
                "  Sides L/T/R/B: %u/%u/%u/%u (total %u), start corner %u, %s\n"
                "  Strip colour order: %u%u%u, reset %u us\n"
                "  Video: %s, SPI mode %u, stock %u B, grid %ux%u, depth %u\n"
                "  Saturation %.2f, video brightness %.2f, letterbox %s",
                this->sides_[0], this->sides_[1], this->sides_[2], this->sides_[3], this->total_segments(),
                this->start_corner_, this->clockwise_ ? "clockwise" : "counter-clockwise",
                this->order_[0], this->order_[1], this->order_[2], (unsigned) this->reset_us_,
                YESNO(this->video_enabled_), this->spi_mode_, this->frame_size_, this->stock_w_, this->stock_h_,
                this->depth_, this->color_.saturation(), this->video_brightness_, YESNO(this->letterbox_));
  ESP_LOGI(TAG, "Strip: %u zones, automatic render clock %u Hz, dithering available: %s, interpolation available: %s",
           this->total_segments(), this->render_rate_hz_, YESNO(this->dithering_available_),
           YESNO(this->interpolation_available_));
  ESP_LOGCONFIG(TAG, "  Smoothing %.0f ms", this->smoothing_ms_);
  ESP_LOGCONFIG(TAG, "  Strip transport: %s", this->strip_dma_configured_ ? "UART2 DMA" : "UART2 CPU");
  LOG_PIN("  Enable pin: ", this->enable_pin_);
  ESP_LOGCONFIG(TAG,
                "  Strip refresh every %u ms\n"
                "  Picture calibration: levels %u..%u, white balance R/G/B %.2f/%.2f/%.2f, gamma %.2f\n"
                "  Inner fill: %.0f %%",
                (unsigned) this->refresh_interval_ms_, this->color_.black(), this->color_.white(), this->color_.balance(0),
                this->color_.balance(1), this->color_.balance(2), this->color_.gamma(), this->inner_mix_ * 100.0f);
  ESP_LOGCONFIG(TAG, "  Dim on dark centre: %.0f %%", this->inner_dim_ * 100.0f);
#ifdef HDMI_SYNCBOX_VIDEO
  ESP_LOGCONFIG(TAG, "  SPI thread: %s", this->spi_started_ ? "running" : "NOT running");
#endif
}

void SyncBox::set_enable(bool on) {
  if (this->enable_pin_ != nullptr)
    this->enable_pin_->digital_write(on);
  this->enabled_ = on;
}

void SyncBox::set_mode(SyncBoxMode mode) {
  if (mode == this->mode_)
    return;
  this->mode_ = mode;
  this->raw_activity_.reset();
  this->close_raw_socket_();
}

bool SyncBox::uses_animation() const {
  return this->mode_ == MODE_LIGHT && this->light_ != nullptr && this->light_->is_effect_active();
}

bool SyncBox::uses_manual_light() const {
  return this->mode_ == MODE_LIGHT ? !this->uses_animation() : this->source_ == AmbilightSource::MANUAL;
}

bool SyncBox::uses_output_dithering() const {
  return this->dithering_available_ && this->light_->get_dithering() &&
         (!this->uses_manual_light() || this->light_->is_transitioning());
}

const char *SyncBox::get_source() const {
  if (!this->uart_ready_ || this->light_ == nullptr || !this->light_->is_on())
    return "Off";
  if (this->mode_ != MODE_VIDEO)
    return this->light_->is_effect_active() ? "Effect" : "Light";
  if (this->source_ == AmbilightSource::UDP)
    return "HyperHDR / UDP";
  if (this->source_ == AmbilightSource::HDMI)
    return "HDMI";
  return "Light (Ambilight standby)";
}

void SyncBox::close_raw_socket_() {
  this->raw_socket_.reset();
  this->raw_open_attempted_ = this->raw_drain_pending_ = false;
}

void SyncBox::open_raw_socket_(uint32_t now) {
  if (this->raw_open_attempted_ && now - this->raw_retry_ms_ < 5000)
    return;
  this->raw_open_attempted_ = true;
  this->raw_retry_ms_ = now;
  struct sockaddr_storage address {};
  auto *addr = reinterpret_cast<struct sockaddr *>(&address);
  const auto len = socket::set_sockaddr(addr, sizeof(address), "0.0.0.0", this->raw_port_);
  auto sock = socket::socket_udp_loop_monitored(AF_INET, IPPROTO_UDP);
  if (!sock || len == 0 || sock->setblocking(false) < 0 || sock->bind(addr, len) < 0) {
    ESP_LOGW(TAG, "Cannot listen for raw RGB UDP on port %u; will retry", this->raw_port_);
    return;
  }
  this->raw_socket_ = std::move(sock);
}

bool SyncBox::poll_raw_(uint32_t now) {
  const bool armed = this->mode_ == MODE_VIDEO && this->light_ != nullptr && this->light_->is_requested_on();
#ifdef USE_WIFI
  const bool connected = armed && wifi::global_wifi_component->is_connected();
#else
  constexpr bool connected = false;
#endif
  this->raw_activity_.update(now, this->raw_timeout_ms_, armed, connected);
  if (!connected) {
    if (this->raw_socket_ || this->raw_open_attempted_)
      this->close_raw_socket_();
    return false;
  }
  if (!this->raw_socket_)
    this->open_raw_socket_(now);
  if (!this->raw_socket_ || (!this->raw_drain_pending_ && !this->raw_socket_->ready()))
    return false;

  // If the budget runs out, resume without waiting for another readiness
  // notification. One extra byte detects truncated oversized datagrams.
  this->raw_drain_pending_ = true;
  uint32_t received = 0;
  for (unsigned attempt = 0; attempt < 12; ++attempt) {
    sockaddr_in peer{};
    socklen_t len = sizeof(peer);
    const auto size = this->raw_socket_->recvfrom(this->raw_packet_.data(), this->raw_packet_.size(),
                                                 reinterpret_cast<sockaddr *>(&peer), &len);
    if (size < 0) {
      const int error = errno;
      if (error == EINTR)
        continue;
      this->raw_drain_pending_ = false;
      if (error != EAGAIN && error != EWOULDBLOCK) {
        ESP_LOGW(TAG, "UDP read failed (%d), will retry", error);
        this->raw_socket_.reset();
        this->raw_retry_ms_ = now;
      }
      break;
    }
    if (!accept_packet(size, this->video_levels_.size(), convert_big_endian(peer.sin_addr.s_addr), this->raw_sender_))
      continue;

    this->raw_packet_.swap(this->raw_rgb_);
    ++received;
  }
  if (received != 0)
    this->raw_activity_.received(now, strip_wire_micros(), received);
  if (!this->raw_socket_)
    this->raw_activity_.update(now, this->raw_timeout_ms_, armed, false);
  return received != 0 && this->raw_activity_.active();
}

bool SyncBox::update_source_(uint32_t now) {
  const auto next = select_ambilight_source(this->mode_ == MODE_VIDEO, this->signal_ && this->hdmi_target_ready_,
                                            this->raw_activity_.active());
  if (next == this->source_)
    return false;
  // After UDP expires, the SPI task needs one fresh frame. Hold the last
  // output briefly instead of flashing the standby color between streams.
  if (this->source_ == AmbilightSource::UDP && this->mode_ == MODE_VIDEO &&
      next == AmbilightSource::MANUAL && this->hdmi_activity_.recently_confirmed(now))
    return false;

  this->source_ = next;
  // Do not carry interpolation or fractional output errors across sources.
  {
    const InterruptLock lock;
    this->strip_worker_generation_++;
    this->strip_frame_pending_ = this->strip_frame_force_ = false;
  }
  this->output_active_ = false;
  if (this->light_ != nullptr && this->light_->is_on())
    this->light_->begin_source_transition(this->uses_animation() ? 0 : this->source_transition_us_);
  return true;
}

void SyncBox::start_strip_timer_(uint32_t period_us) {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  const InterruptLock lock;
  // Preserve the prescaler shared with the RTOS timer and leave an occupied channel alone.
  constexpr uint32_t busy_or_prescaled =
      (1U << STRIP_TIMER_CHANNEL) | (TIMERCTLA_CLKDIV_MASK << TIMERCTLA_CLKDIV_POSI);
  if ((REG_READ(TIMER0_2_CTL) & busy_or_prescaled) != 0)
    return;
  if (!this->strip_timer_initialized_) {
    timer_param_t config{};
    config.channel = STRIP_TIMER_CHANNEL;
    config.div = 1;
    config.period = period_us;
    config.t_Int_Handler = strip_timer_tick;
    if (bk_timer_ctrl(CMD_TIMER_INIT_PARAM_US, &config) != BK_TIMER_SUCCESS)
      return;
    this->strip_timer_initialized_ = true;
  } else {
    // Reinitializing can acknowledge pending interrupts on the shared RTOS clock.
    REG_WRITE(REG_TIMERCTLA_PERIOD_ADDR(STRIP_TIMER_CHANNEL), period_us * 26U);
  }
  uint32_t channel = STRIP_TIMER_CHANNEL;
  if (bk_timer_ctrl(CMD_TIMER_UNIT_ENABLE, &channel) != BK_TIMER_SUCCESS) {
    // The SDK initializer can already have started the channel.
    bk_timer_ctrl(CMD_TIMER_UNIT_DISABLE, &channel);
    return;
  }
  this->strip_timer_running_ = true;
#if CFG_GENERAL_DMA
  this->strip_worker_enabled_ = strip_worker_task != nullptr && this->strip_dma_configured_;
  strip_timer_worker = this->strip_worker_enabled_ ? strip_worker_task : nullptr;
#endif
#else
  (void) period_us;
#endif
}

void SyncBox::stop_strip_timer_() {
  this->cancel_strip_queue_();
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  if (this->strip_timer_running_) {
    uint32_t channel = STRIP_TIMER_CHANNEL;
    bk_timer_ctrl(CMD_TIMER_UNIT_DISABLE, &channel);
    this->strip_timer_running_ = false;
  }
#endif
}

bool SyncBox::update_strip_clock_() {
  if (this->light_ != nullptr)
    this->light_->update_transition_default();
  const bool smooth = this->source_ != AmbilightSource::MANUAL &&
                      this->smoothing_ms_ > 0.0f;
  const bool active = this->light_ != nullptr && this->light_->is_on() &&
                      (this->uses_output_dithering() || smooth ||
                       (this->interpolation_ && this->input_frame_period_() != 0));
  const uint32_t period = active ? (1000000U + this->render_rate_hz_ / 2) / this->render_rate_hz_ : 0;
  if (period == this->strip_output_period_us_)
    return false;

  this->stop_strip_timer_();
  this->strip_output_period_us_ = period;
  if (period != 0) {
    this->start_strip_timer_(period);
    this->strip_output_due_(micros(), true);
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
    // Arm the worker timeout even if the very first timer interrupt is lost.
    if (this->strip_worker_enabled_)
      xTaskNotifyGive(strip_worker_task);
#endif
  }
  return true;
}

bool SyncBox::strip_output_due_(uint32_t now, bool first) {
  uint32_t tick = 0, grace = 0;
#if defined(USE_LIBRETINY_VARIANT_BK7238) && !CFG_SUPPORT_BLE
  if (this->strip_timer_running_) {
    tick = strip_timer_ticks;
    grace = portTICK_PERIOD_MS * 1000U;
  }
#endif
  return this->strip_schedule_.due(now, this->strip_output_period_us_, first, tick, grace);
}

void SyncBox::render_output_(bool clock_changed) {
  if (this->light_ == nullptr || !this->light_->is_on()) {
    this->output_active_ = false;
    return;
  }

  const uint32_t now = micros();
  const bool first = !this->output_active_;
  const bool force = first || clock_changed;
  if (!this->strip_output_due_(now, force))
    return;
  this->output_active_ = true;

  if (this->uses_animation())
    this->light_->render_animation(force);
  else
    this->light_->render_manual(force);
}

uint32_t SyncBox::input_frame_period_() const {
  if (this->source_ == AmbilightSource::HDMI)
    return this->hdmi_cadence_.period();
  return this->source_ == AmbilightSource::UDP ? this->raw_activity_.period() : 0U;
}

void SyncBox::set_dithering(bool enabled) {
  enabled = enabled && this->dithering_available_;
  if (this->light_ == nullptr || this->light_->get_dithering() == enabled)
    return;
  this->light_->set_dithering(enabled);
  // Smoothing can keep the worker running even when dithering changes.
  if (this->light_->is_on())
    this->light_->refresh();
}

void SyncBox::set_interpolation(bool enabled) {
  enabled = enabled && this->interpolation_available_;
  if (this->interpolation_ == enabled)
    return;
  this->interpolation_ = enabled;
  if (this->light_ != nullptr && this->source_ != AmbilightSource::MANUAL)
    this->light_->refresh();
}

VideoTiming SyncBox::output_timing() const {
  if (!this->uses_video_brightness())
    return {};
  const uint32_t period = this->interpolation_ ? this->input_frame_period_() : 0U;
  return video_timing(this->smoothing_ms_, period, this->first_video_frame_, this->scene_cut_frame_, this->cut_boost_);
}

void SyncBox::set_video_brightness(float b) {
  if (!std::isfinite(b))
    return;
  b = clamp(b, 0.0f, 1.0f);
  if (b == this->video_brightness_)
    return;
  this->video_brightness_ = b;
  if (this->light_ != nullptr && this->uses_video_brightness())
    this->light_->refresh();
}

void SyncBox::prepare_udp_frame_() {
  if (this->color_.prepare())
    this->scene_cut_.reset();
  // UDP zones already follow the strip. Resolve channel positions once per frame
  // so calibration still addresses logical R, G and B.
  uint8_t pos[3]{};
  for (uint8_t i = 0; i < 3; ++i)
    pos[this->order_[i]] = i;
  for (size_t i = 0; i < this->video_levels_.size(); i += 3) {
    float r = this->color_.level(0, this->raw_rgb_[i + pos[0]]);
    float g = this->color_.level(1, this->raw_rgb_[i + pos[1]]);
    float b = this->color_.level(2, this->raw_rgb_[i + pos[2]]);
    this->color_.tune(r, g, b);
    this->video_levels_[i] = r;
    this->video_levels_[i + 1] = g;
    this->video_levels_[i + 2] = b;
  }
}

void SyncBox::publish_video_target_(bool source_changed) {
  if (this->light_ == nullptr || !this->light_->is_on())
    return;
  const auto &levels = this->video_levels_;
  this->first_video_frame_ = source_changed;
  this->scene_cut_frame_ = this->scene_cut_.observe(levels, source_changed, this->cut_detection_);
  this->light_->push_video_f(levels, source_changed);
  if (this->scene_cut_frame_ && this->log_frames_)
    ESP_LOGD(TAG, "Ambilight cut detected (%s)", this->get_source());
}

void SyncBox::build_sequence_() {
  // Walk each side once, reversing both the side order and the zone indices.
  this->seq_.clear();
  this->seq_.reserve(this->total_segments());
  for (unsigned offset = 0; offset < 4; ++offset) {
    const uint8_t side = (this->start_corner_ + (this->clockwise_ ? offset : 3 - offset)) % 4;
    const uint8_t count = this->sides_[side];
    for (uint8_t i = 0; i < count; ++i)
      this->seq_.push_back({side, static_cast<uint8_t>(this->clockwise_ ? i : count - 1 - i)});
  }
}

void SyncBox::setup_strip_dma_() {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  if ((REG_READ(GENER_DMA4_REG20_CONF) & GDMA_X_DMA_EN) != 0) {
    ESP_LOGW(TAG, "Strip DMA channel is busy; using CPU transmission");
    return;
  }
  strip_dma_done = xSemaphoreCreateBinaryStatic(&strip_dma_done_storage);
  if (strip_dma_done == nullptr) {
    ESP_LOGW(TAG, "Cannot allocate strip DMA semaphore, using CPU transmission");
    return;
  }
  GDMACFG_TPYES_ST config{};
  config.channel = STRIP_DMA_CHANNEL;
  // The encoded frame is word-aligned, with four UART symbols per source word.
  config.srcdat_width = 32;
  config.dstdat_width = 8;
  config.srcptr_incr = 1;
  config.dst_start_addr = reinterpret_cast<void *>(UART2_FIFO_PORT_REG);
  config.src_module = GDMA_X_SRC_DTCM_RD_REQ;
  config.dst_module = GDMA_X_DST_UART2_TX_REQ;
  config.fin_handler = strip_dma_finished;
  gdma_ctrl(CMD_GDMA_CFG_TYPE4, &config);

  GDMA_CFG_ST channel{};
  channel.channel = STRIP_DMA_CHANNEL;
  gdma_ctrl(CMD_GDMA_CFG_WORK_MODE, &channel);
  gdma_ctrl(CMD_GDMA_CFG_SRCADDR_LOOP, &channel);
  this->strip_dma_configured_ = true;
#if !CFG_SUPPORT_BLE
  const size_t strip_channels = this->total_segments() * 3U;
  this->tx_buf_.reserve(strip_channels * 8U);
  this->strip_pending_levels_.reserve(strip_channels);
  this->strip_sent_colors_.reserve(strip_channels);
  this->strip_report_colors_.reserve(strip_channels);
  strip_wire_mutex = xSemaphoreCreateMutexStatic(&strip_wire_mutex_storage);
  const UBaseType_t priority = std::min<UBaseType_t>(uxTaskPriorityGet(nullptr) + 1U, configMAX_PRIORITIES - 1);
  if (strip_wire_mutex == nullptr ||
      xTaskCreate([](void *box) { static_cast<SyncBox *>(box)->strip_worker_loop_(); }, "hdmi_sync_tx", 768, this,
                  priority, &strip_worker_task) != pdPASS)
    ESP_LOGW(TAG, "Could not start strip output task; using main-loop transmission");
#endif
#endif
}

SyncBox::DmaResult SyncBox::write_strip_dma_(const uint8_t *frame, size_t bytes) {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  // Only retry our own channel. Never claim one that was busy at setup.
  if (!this->strip_dma_configured_)
    return DmaResult::SKIPPED;
  const bool probe = this->strip_dma_health_.paused();
  if (probe) {
    const uint32_t now = millis();
    if (!this->strip_dma_health_.due(now))
      return DmaResult::SKIPPED;
    // A different peripheral might have claimed an idle channel.
    if ((REG_READ(GENER_DMA4_REG20_CONF) & GDMA_X_DMA_EN) != 0 ||
        REG_READ(GENER_DMA4_REG21_DST_START_ADDR) != UART2_FIFO_PORT_REG) {
      const InterruptLock lock;
      this->strip_dma_health_.failure(now);
      return DmaResult::SKIPPED;
    }
  }

  GDMA_CFG_ST channel{};
  channel.channel = STRIP_DMA_CHANNEL;
  // Clear a late interrupt before draining any token left by its handler.
  gdma_ctrl(CMD_GDMA_CLR_FIN_INT_STATUS, &channel);
  xSemaphoreTake(strip_dma_done, 0);
  if (probe) {
    // Reuse the existing callback, task and buffer for one real frame.
    channel.param = 1;
    gdma_ctrl(CMD_GDMA_CFG_FIN_INT_ENABLE, &channel);
  }
  channel.param = reinterpret_cast<uintptr_t>(frame);
  gdma_ctrl(CMD_GDMA_SET_SRC_START_ADDR, &channel);
  channel.param = bytes;
  gdma_ctrl(CMD_GDMA_SET_TRANS_LENGTH, &channel);
  channel.param = 1;
  gdma_ctrl(CMD_GDMA_SET_DMA_ENABLE, &channel);
  const auto active = []() { return (REG_READ(GENER_DMA4_REG20_CONF) & GDMA_X_DMA_EN) != 0; };
  const bool started = active();

  // Keep the frame buffer and power state valid until DMA has fed the UART.
  // The main task sleeps here; interrupts and the other tasks can keep running.
  const uint32_t wire_ms = (bytes * 8000U + UART_BAUD - 1) / UART_BAUD;
  const bool notified = xSemaphoreTake(strip_dma_done, pdMS_TO_TICKS(wire_ms + 6U)) == pdTRUE;
  const InterruptLock lock;
  const bool stopped = !active();
  if (notified && stopped) {
    this->strip_dma_health_.success();
    return DmaResult::COMPLETE;
  }

  // An ignored START also leaves EN clear. A short transfer may have finished
  // before the first read, with FIN still pending or a late ISR token.
  const bool transferred = stopped && (started || gdma_ctrl(CMD_GDMA_GET_FIN_INT_STATUS, &channel) != 0 ||
                                       xSemaphoreTake(strip_dma_done, 0) == pdTRUE);
  channel.param = 0;
  if (!stopped) {
    gdma_ctrl(CMD_GDMA_SET_DMA_ENABLE, &channel);
    // Never touch the FIFO or reuse the shared buffer while DMA is active.
    for (unsigned attempt = 0; active(); ++attempt)
      if (attempt == 255)
        return DmaResult::STUCK;
  }
  this->strip_dma_health_.failure(millis());
  if (this->strip_dma_health_.paused())
    gdma_ctrl(CMD_GDMA_CFG_FIN_INT_ENABLE, &channel);
  gdma_ctrl(CMD_GDMA_CLR_FIN_INT_STATUS, &channel);
  // A missed interrupt counts as a fault even if all bytes reached UART.
  // Resending that complete frame would add a needless second latch.
  return transferred ? DmaResult::COMPLETE : DmaResult::PARTIAL;
#else
  (void) frame;
  (void) bytes;
  return DmaResult::SKIPPED;
#endif
}

void SyncBox::cancel_strip_queue_() {
  const InterruptLock lock;
  if (!this->strip_worker_enabled_)
    return;
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA && !CFG_SUPPORT_BLE
  strip_timer_worker = nullptr;
#endif
  this->strip_worker_enabled_ = false;
  this->strip_frame_pending_ = false;
  this->strip_frame_force_ = false;
  this->strip_worker_generation_++;
}

void SyncBox::queue_strip_levels(std::vector<uint16_t> &levels, uint32_t interpolation_us, uint32_t smoothing_us,
                                  bool dither, bool force) {
  if (!this->enabled_) {
    this->set_enable(true);
    delayMicroseconds(2000);
  }
  const InterruptLock lock;
  this->strip_pending_levels_.swap(levels);
  this->strip_frame_duration_ = interpolation_us;
  this->strip_frame_smoothing_us_ = smoothing_us;
  this->strip_frame_dither_ = dither;
  this->strip_frame_pending_ = true;
  this->strip_frame_force_ |= force;
}

bool SyncBox::copy_worker_output(std::vector<float> &levels) const {
  const InterruptLock lock;
  if (!this->last_output_from_worker_)
    return false;
  const auto &colors = this->strip_colors_pending_ ? this->strip_sent_colors_ : this->strip_report_colors_;
  if (colors.size() != levels.size())
    return false;
  std::copy(colors.begin(), colors.end(), levels.begin());
  return true;
}

void SyncBox::strip_worker_loop_() {
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  std::vector<uint16_t> levels;
  StripTransition transition;
  std::vector<int8_t> errors;
  std::vector<uint8_t> colors, report;
  const size_t channels = this->total_segments() * 3U;
  levels.reserve(channels);
  transition.reserve(channels);
  errors.reserve(channels);
  colors.reserve(channels);
  report.reserve(channels);
  uint32_t generation = 0;
  bool dither = false;
  TickType_t wait = portMAX_DELAY;

  while (true) {
    const bool timed_out = ulTaskNotifyTake(pdTRUE, wait) == 0;
    bool force = false, retarget = false;
    uint32_t interpolation_us = 0, smoothing_us = 0;
    {
      const InterruptLock lock;
      if (!this->strip_worker_enabled_) {
        wait = portMAX_DELAY;
        continue;
      }
      wait = strip_wait_ticks(this->strip_output_period_us_, portTICK_PERIOD_MS * 1000U);
      if (generation != this->strip_worker_generation_) {
        generation = this->strip_worker_generation_;
        transition.reset();
        errors.clear();
      }
      if (this->strip_frame_pending_) {
        levels.swap(this->strip_pending_levels_);
        interpolation_us = this->strip_frame_duration_;
        smoothing_us = this->strip_frame_smoothing_us_;
        dither = this->strip_frame_dither_;
        retarget = true;
        this->strip_frame_pending_ = false;
        force = this->strip_frame_force_;
        this->strip_frame_force_ = false;
      }
    }
    if (timed_out)
      App.wake_loop_threadsafe();
    const uint32_t now = strip_wire_micros();
    if (retarget)
      transition.retarget(levels, now, interpolation_us, smoothing_us);
    else
      transition.advance(now);
    if (transition.size() == 0)
      continue;
    if (errors.size() != transition.size()) {
      errors.assign(transition.size(), 0);
      colors.assign(transition.size(), 0);
      force = true;
    }
    bool changed = false;
    for (size_t i = 0; i < transition.size(); ++i) {
      const uint8_t level = strip_output_level(transition.level(i), dither, errors[i]);
      changed |= colors[i] != level;
      colors[i] = level;
    }
    if (!force && !changed)
      continue;

    xSemaphoreTake(strip_wire_mutex, portMAX_DELAY);
    bool current;
    {
      const InterruptLock lock;
      current = this->strip_worker_enabled_ && generation == this->strip_worker_generation_;
    }
    if (current && this->write_strip_frame_(colors.data(), colors.size())) {
      report = colors;
      const InterruptLock lock;
      if (generation == this->strip_worker_generation_) {
        this->strip_sent_colors_.swap(report);
        this->strip_colors_pending_ = true;
        this->last_output_from_worker_ = true;
      }
    }
    xSemaphoreGive(strip_wire_mutex);
  }
#endif
}

void SyncBox::consume_strip_output_() {
  bool paused, pending;
  {
    const InterruptLock lock;
    paused = this->strip_dma_health_.paused();
    pending = this->strip_colors_pending_;
    if (pending) {
      this->strip_sent_colors_.swap(this->strip_report_colors_);
      this->strip_colors_pending_ = false;
    }
  }
  if (paused != this->strip_dma_pause_reported_) {
    this->strip_dma_pause_reported_ = paused;
    if (paused)
      ESP_LOGW(TAG, "Three consecutive strip DMA failures, using CPU until DMA recovers");
    else
      ESP_LOGI(TAG, "Strip DMA recovered");
  }
  if (pending)
    this->update_average_(this->strip_report_colors_.data(), this->strip_report_colors_.size() / 3U, true);
}

void SyncBox::encode_strip_frame_(const uint8_t *rgb, size_t channels, std::vector<uint8_t> &frame) const {
  frame.resize(channels * 8U);
  size_t offset = 0;
  for (size_t i = 0; i < channels; i += 3) {
    for (uint8_t channel : this->order_) {
      const uint8_t color = rgb[i + channel];
      for (int bit = 7; bit >= 0; --bit)
        frame[offset++] = (color & (1U << bit)) ? UART_BIT1 : UART_BIT0;
    }
  }
}

// The main loop and the worker share the encoded buffer under strip_wire_mutex.
bool SyncBox::write_strip_frame_(const uint8_t *rgb, size_t channels) {
  if (!this->uart_ready_)
    return false;
  this->encode_strip_frame_(rgb, channels, this->tx_buf_);
  const int32_t since = static_cast<int32_t>(strip_wire_micros() - this->last_tx_end_us_);
  if (since < static_cast<int32_t>(this->reset_us_))
    delayMicroseconds(this->reset_us_ - std::max<int32_t>(since, 0) + 1U);

  const auto dma = this->write_strip_dma_(this->tx_buf_.data(), this->tx_buf_.size());
  if (dma == DmaResult::STUCK) {
    this->uart_ready_ = false;
    return false;
  }
  if (dma != DmaResult::COMPLETE) {
    if (dma == DmaResult::PARTIAL) {
      // Latch the partial DMA transfer before retrying the complete frame.
      if (!wait_strip_uart(UART_TX_FIFO_EMPTY_BIT)) {
        this->uart_ready_ = false;
        return false;
      }
      delayMicroseconds(this->reset_us_ + 3);
    }
    const InterruptLock lock;
    for (uint8_t symbol : this->tx_buf_) {
      if (!wait_strip_uart(UART_TX_WRITE_READY_BIT)) {
        this->uart_ready_ = false;
        return false;
      }
      REG_WRITE(UART2_FIFO_PORT_REG, symbol);
    }
  }
  if (!wait_strip_uart(UART_TX_FIFO_EMPTY_BIT)) {
    this->uart_ready_ = false;
    return false;
  }
  delayMicroseconds(3);
  this->last_tx_end_us_ = strip_wire_micros();
  this->last_tx_ms_ = millis();
  if (this->log_frames_)
    this->frames_out_ = this->frames_out_ + 1U;
  return true;
}

void SyncBox::transmit(const uint8_t *rgb, size_t num_leds, bool light_on) {
  if (!this->uart_ready_ || num_leds == 0)
    return;

  this->cancel_strip_queue_();
  {
    const InterruptLock lock;
    this->strip_colors_pending_ = false;
    this->last_output_from_worker_ = false;
  }
  if (!light_on)
    this->output_active_ = false;

  if (light_on && !this->enabled_) {
    this->set_enable(true);
    delayMicroseconds(2000);
  }

#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  if (strip_worker_task != nullptr)
    xSemaphoreTake(strip_wire_mutex, portMAX_DELAY);
#endif
  const bool sent = this->write_strip_frame_(rgb, num_leds * 3U);
#if defined(USE_LIBRETINY_VARIANT_BK7238) && CFG_GENERAL_DMA
  if (strip_worker_task != nullptr)
    xSemaphoreGive(strip_wire_mutex);
#endif
  if (sent)
    this->update_average_(rgb, num_leds, light_on);

  if (!light_on && this->enabled_)
    this->set_enable(false);
}

void SyncBox::loop() {
  if (!this->uart_ready_) {
    this->stop_strip_timer_();
    this->close_raw_socket_();
    this->skip_hdmi_ = true;
    this->set_enable(false);
    ESP_LOGE(TAG, "DMA or UART2 stalled, strip powered down. Restart the box to retry");
    this->mark_failed();
    return;
  }
  const uint32_t now = millis();
  const bool received_udp_frame = this->poll_raw_(now);
  bool received_hdmi_frame = false;
#ifdef HDMI_SYNCBOX_VIDEO
  // Keep the crop current during manual light and standby. Do not compute
  // zone colors, run the filters or write to the strip just to track bars.
  const bool borders_only = this->mode_ != MODE_VIDEO && !this->log_frames_ && !this->log_sections_;
  const bool skip = this->raw_activity_.active() || (borders_only && !this->letterbox_);
  uint32_t captures;
  bool frame_ready;
  {
    const InterruptLock lock;
    this->skip_hdmi_ = skip;
    captures = this->frames_total_;
    frame_ready = this->frame_ready_;
  }
  const bool activity = captures != this->last_hdmi_count_;
  this->last_hdmi_count_ = captures;
  const bool sig = this->hdmi_activity_.update(now, activity, this->signal_timeout_ms_);
  const bool signal_changed = sig != this->signal_;
  if (signal_changed) {
    this->signal_ = sig;
    ESP_LOGD(TAG, "Signal from the video chip: %s", sig ? "present" : "none");
  }
  if (signal_changed && !sig)
    this->grid_detected_ = false;
  if (skip)
    this->crop_tracker_.reset();
  if (skip || borders_only || !this->grid_detected_)
    this->hdmi_target_ready_ = false;
  if (frame_ready) {
    if (!skip) {
      this->process_frame_(borders_only);
      if (!borders_only) {
        this->hdmi_target_ready_ = true;
        received_hdmi_frame = true;
        this->log_stats_();
      }
    }
    const InterruptLock lock;
    this->frame_ready_ = false;
  }
#ifdef USE_BINARY_SENSOR
  if (this->signal_sensor_ != nullptr && (signal_changed || !this->signal_sensor_->has_state()))
    this->signal_sensor_->publish_state(sig);
#endif
#endif
  const bool source_changed = this->update_source_(now);
  const bool clock_changed = this->update_strip_clock_();
  if (this->source_ == AmbilightSource::MANUAL) {
    this->render_output_(clock_changed);
  } else if (this->light_ != nullptr) {
    this->output_active_ = false;
    const bool udp = this->source_ == AmbilightSource::UDP;
    // A settings change may reuse an established frame, never a candidate
    // during the brief handoff to HDMI. This does not refresh the timeout.
    const bool retune = udp && this->raw_activity_.active() && this->color_.dirty();
    if (source_changed || retune || (udp ? received_udp_frame : received_hdmi_frame)) {
      if (udp)
        this->prepare_udp_frame_();
      this->publish_video_target_(source_changed);
    } else if (clock_changed) {
      this->light_->refresh();
    } else if (!this->uses_strip_worker() && this->strip_output_period_us_ != 0 &&
               this->strip_output_due_(micros(), false)) {
      this->light_->refresh_video_output();
    } else {
      this->light_->refresh_transition();
    }
  }
#ifdef USE_SENSOR
  if (this->input_fps_sensor_ != nullptr) {
    const uint32_t period = this->input_frame_period_();
    const bool estimate_changed = (period == 0) != (this->input_fps_sensor_->state == 0.0f);
    if (source_changed || !this->input_fps_sensor_->has_state() || estimate_changed ||
        now - this->last_input_fps_ms_ >= 10000U) {
      this->last_input_fps_ms_ = now;
      const float fps = period == 0 ? 0.0f : std::round(10000000.0f / period) * 0.1f;
      if (!this->input_fps_sensor_->has_state() || fps != this->input_fps_sensor_->state)
        this->input_fps_sensor_->publish_state(fps);
    }
  }
#endif
  this->consume_strip_output_();

  // Periodically resend static colors in case the strip lost power.
  if (this->refresh_interval_ms_ != 0 && this->light_ != nullptr && this->light_->is_on() &&
      (int32_t) (now - this->last_tx_ms_) >= (int32_t) this->refresh_interval_ms_)
    this->light_->refresh();

#ifdef USE_TEXT_SENSOR
  if (this->avg_sensor_ != nullptr && this->avg_dirty_ && (uint32_t) (now - this->avg_published_ms_) >= 2000) {
    const Color c = this->avg_color_;
    const int dr = abs((int) c.r - this->avg_published_.r), dg = abs((int) c.g - this->avg_published_.g),
              db = abs((int) c.b - this->avg_published_.b);
    const bool black = (c.r | c.g | c.b) == 0;
    const bool was_black = (this->avg_published_.r | this->avg_published_.g | this->avg_published_.b) == 0;
    if (dr + dg + db >= 6 || black != was_black || !this->avg_sensor_->has_state()) {
      char buf[8];
      snprintf(buf, sizeof(buf), "#%02X%02X%02X", c.r, c.g, c.b);
      this->avg_sensor_->publish_state(buf);
      this->avg_published_ = c;
      this->avg_published_ms_ = now;
    }
    this->avg_dirty_ = false;
  }
#endif
}

void SyncBox::update_average_(const uint8_t *rgb, size_t num_leds, bool light_on) {
  Color c = Color::BLACK;
  if (light_on && num_leds > 0) {
    uint32_t r = 0, g = 0, b = 0;
    for (size_t i = 0; i < num_leds; i++) {
      r += rgb[i * 3];
      g += rgb[i * 3 + 1];
      b += rgb[i * 3 + 2];
    }
    c = Color((uint8_t) (r / num_leds), (uint8_t) (g / num_leds), (uint8_t) (b / num_leds));
  }
  if (c.r != this->avg_color_.r || c.g != this->avg_color_.g || c.b != this->avg_color_.b) {
    this->avg_color_ = c;
    this->avg_dirty_ = true;
  }
}

#ifdef HDMI_SYNCBOX_VIDEO
void SyncBox::spi_task_() {
  struct spi_message msg{};
  const size_t stock_size = this->frame_size_;
  msg.recv_buf = this->rx_buf_;
  msg.recv_len = capture_capacity(stock_size);
  uint8_t marker = 0xA5;
  while (true) {
    marker ^= 0xFF;
    prepare_capture(this->rx_buf_, stock_size, marker);
    bk_spi_slave_dma_xfer(&msg);
    const uint32_t received_us = strip_wire_micros();
    CaptureFrame frame{};
    const auto status = parse_capture(this->rx_buf_, stock_size, marker, this->stock_w_, this->stock_h_, frame);
    if (status != CaptureStatus::IMAGE) {
      if (status == CaptureStatus::INVALID)
        this->frames_partial_ = this->frames_partial_ + 1U;
      continue;
    }

    // Only validated images count as activity, even during UDP playback.
    {
      const InterruptLock lock;
      this->frames_total_ = this->frames_total_ + 1U;
      if (this->skip_hdmi_)
        continue;
      if (this->frame_ready_) {
        this->frames_dropped_ = this->frames_dropped_ + 1U;
        continue;
      }
    }
    // A single producer owns the slot until it publishes frame_ready_.
    memcpy(this->frame_buf_, frame.pixels, frame.bytes());
    {
      const InterruptLock lock;
      if (this->skip_hdmi_)
        continue;
      this->frame_w_ = frame.width;
      this->frame_h_ = frame.height;
      this->frame_sbg2_ = frame.sbg2;
      this->hdmi_received_us_ = received_us;
      this->frame_ready_ = true;
    }
    this->enable_loop_soon_any_context();
  }
}

void SyncBox::update_crop_(const uint8_t *rows, const uint8_t *cols, const uint8_t *cols_mid) {
  // Row and column peaks distinguish black bars from dim scenes.
  const int W = this->grid_w_, H = this->grid_h_;
  // Limit cropping to a quarter of the image per side.
  const int max_v = H / 4, max_h = W / 4;
  bool any_bright = false;
  for (int y = 0; y < H; y++)
    if (rows[y] >= LUM_DARK)
      any_bright = true;
  if (!any_bright)
    return;  // Preserve crop on a black screen.
  int top = 0, bot = 0, left = 0, right = 0;
  while (top <= max_v && top < H && rows[top] < LUM_BAR)
    top++;
  while (bot <= max_v && bot < H && rows[H - 1 - bot] < LUM_BAR)
    bot++;
  if (top > max_v)
    top = 0;
  if (bot > max_v)
    bot = 0;
  while (left <= max_h && left < W && cols[left] < LUM_BAR)
    left++;
  while (right <= max_h && right < W && cols[W - 1 - right] < LUM_BAR)
    right++;
  // Use the middle rows to avoid horizontal blur at the top and bottom edges.
  const auto refine = [&](int n, bool from_left) {
    if (n == 0 || n > max_h)
      return n;
    const auto at = [&](int i) { return (int) cols_mid[from_left ? i : W - 1 - i]; };
    for (int k = 0; k < 3 && n < max_h && at(n) < LUM_BAR; k++)
      n++;
    if (n < max_h && n + 1 < W && at(n) * 2 < at(n + 1))
      n++;  // Partially lit boundary column.
    return n;
  };
  left = refine(left, true);
  right = refine(right, false);
  if (left > max_h || right > max_h) {
    left = right = 0;
  } else {
    // Asymmetric dark areas may be part of the picture.
    const int d = left > right ? left - right : right - left;
    left = right = d > 1 ? 0 : std::min(left, right);
  }
  const Crop cand{(uint8_t) left, (uint8_t) top, (uint8_t) (W - 1 - right), (uint8_t) (H - 1 - bot)};
  if (this->crop_tracker_.observe(this->crop_, cand)) {
    this->scene_cut_.reset();
    const auto &crop = this->crop_;
    ESP_LOGI(TAG, "Crop: x %u..%u, y %u..%u", crop.x0, crop.x1, crop.y0, crop.y1);
  }
}

void SyncBox::cell_range_(uint8_t side, uint8_t index, uint8_t &xa, uint8_t &xb, uint8_t &ya, uint8_t &yb) const {
  const int cx0 = this->crop_.x0, cx1 = this->crop_.x1, cy0 = this->crop_.y0, cy1 = this->crop_.y1;
  const int cw = cx1 - cx0 + 1, ch = cy1 - cy0 + 1;
  const int n = this->sides_[side];
  const int d = this->depth_;
  const int off = this->side_offset_[side];

  auto span = [](int base, int total, int count, int i, bool reverse, int &a, int &b) {
    const int k = reverse ? (count - 1 - i) : i;
    a = base + k * total / count;
    b = base + ((k + 1) * total - 1) / count;
  };

  int a = 0, b = 0, x0 = 0, x1 = 0, y0 = 0, y1 = 0;
  switch (side) {
    case SIDE_LEFT:  // Bottom to top
      span(cy0, ch, n, index, true, a, b);
      y0 = a;
      y1 = b;
      x0 = cx0 + off;
      x1 = x0 + d - 1;
      break;
    case SIDE_TOP:  // Left to right
      span(cx0, cw, n, index, false, a, b);
      x0 = a;
      x1 = b;
      y0 = cy0 + off;
      y1 = y0 + d - 1;
      break;
    case SIDE_RIGHT:  // Top to bottom
      span(cy0, ch, n, index, false, a, b);
      y0 = a;
      y1 = b;
      x1 = cx1 - off;
      x0 = x1 - d + 1;
      break;
    default:  // Bottom, right to left
      span(cx0, cw, n, index, true, a, b);
      x0 = a;
      x1 = b;
      y1 = cy1 - off;
      y0 = y1 - d + 1;
      break;
  }
  // Large offsets or depth must never bring a cropped black bar back into the sample.
  xa = std::clamp(x0, cx0, cx1);
  xb = std::clamp(x1, cx0, cx1);
  ya = std::clamp(y0, cy0, cy1);
  yb = std::clamp(y1, cy0, cy1);
}

void SyncBox::process_frame_(bool borders_only) {
  const bool new_grid = !this->grid_detected_ || this->grid_w_ != this->frame_w_ ||
                        this->grid_h_ != this->frame_h_ || this->grid_sbg2_ != this->frame_sbg2_;
  if (new_grid) {
    this->grid_detected_ = true;
    this->grid_w_ = this->frame_w_;
    this->grid_h_ = this->frame_h_;
    this->grid_sbg2_ = this->frame_sbg2_;
    this->crop_tracker_.reset();
    this->crop_ = Crop{0, 0, uint8_t(this->grid_w_ - 1), uint8_t(this->grid_h_ - 1)};
    ESP_LOGI(TAG, "HDMI %s %ux%u", this->grid_sbg2_ ? "SBG2" : "stock", this->grid_w_, this->grid_h_);
  }
  const int W = this->grid_w_, H = this->grid_h_;
  const uint8_t *f = this->frame_buf_;
  if (this->letterbox_) {
    uint8_t rows[64] = {0}, cols[64] = {0}, cols_mid[64] = {0};
    // The center rows give the sharpest lateral boundaries.
    const int ym0 = H * 3 / 8, ym1 = H - 1 - H * 3 / 8;
    for (int y = 0; y < H; y++) {
      const uint8_t *p = f + y * W * 3;
      const bool mid = y >= ym0 && y <= ym1;
      uint8_t rm = 0;
      for (int x = 0; x < W; x++, p += 3) {
        const uint8_t l = std::max(p[0], std::max(p[1], p[2]));
        if (l > rm)
          rm = l;
        if (l > cols[x])
          cols[x] = l;
        if (mid && l > cols_mid[x])
          cols_mid[x] = l;
      }
      rows[y] = rm;
    }
    this->update_crop_(rows, cols, cols_mid);
  }
  if (borders_only)
    return;

  // Discard transient samples after a pause without forgetting the crop.
  if (new_grid || !this->hdmi_target_ready_) {
    this->scene_cut_.reset();
    std::fill(this->mix_v_.begin(), this->mix_v_.end(), 0.0f);
    std::fill(this->mix_d_.begin(), this->mix_d_.end(), 0.0f);
    this->hdmi_cadence_ = {};
  }
  const uint8_t ir = this->grid_sbg2_ ? 0 : this->pix_order_[0];
  const uint8_t ig = this->grid_sbg2_ ? 1 : this->pix_order_[1];
  const uint8_t ib = this->grid_sbg2_ ? 2 : this->pix_order_[2];

  if (this->color_.prepare())
    this->scene_cut_.reset();
  this->hdmi_cadence_.observe(this->hdmi_received_us_);
  const size_t n = this->seq_.size();
  const float mix = this->inner_mix_, dim = this->inner_dim_;
  const bool mix_on = mix > 0.0f || dim > 0.0f;
  const auto period = this->hdmi_cadence_.period();
  const float mix_att = std::min(1.0f, (period == 0 ? 100000U : period) / MIX_TAU_US);
  for (size_t s = 0; s < n; s++) {
    uint8_t xa, xb, ya, yb;
    this->cell_range_(this->seq_[s].side, this->seq_[s].index, xa, xb, ya, yb);
    uint32_t r = 0, g = 0, b = 0;
    for (int y = ya; y <= yb; y++) {
      for (int x = xa; x <= xb; x++) {
        const uint8_t *p = f + (y * W + x) * 3;
        r += p[ir];
        g += p[ig];
        b += p[ib];
      }
    }
    const int cnt = (xb - xa + 1) * (yb - ya + 1);
    float fr = this->color_.average(0, r, cnt);
    float fg = this->color_.average(1, g, cnt);
    float fb = this->color_.average(2, b, cnt);
    this->color_.tune(fr, fg, fb);
    // Add only the missing light from the inner region, preserving edge detail.
    if (mix_on) {
      float &vs = this->mix_v_[s];
      uint8_t ixa = xa, ixb = xb, iya = ya, iyb = yb;
      if (!this->inner_range_(this->seq_[s].side, ixa, ixb, iya, iyb)) {
        vs = this->mix_d_[s] = 0.0f;
      } else {
        uint32_t mr = 0, mg = 0, mb = 0;
        for (int y = iya; y <= iyb; y++) {
          const uint8_t *p = f + (y * W + ixa) * 3;
          for (int x = ixa; x <= ixb; x++, p += 3) {
            mr += this->color_.rounded(0, p[ir]);
            mg += this->color_.rounded(1, p[ig]);
            mb += this->color_.rounded(2, p[ib]);
          }
        }
        const float inv = 1.0f / (float) ((iyb - iya + 1) * (ixb - ixa + 1));
        float m_r = (float) mr * inv, m_g = (float) mg * inv, m_b = (float) mb * inv;
        this->color_.tune(m_r, m_g, m_b);
        const float vm = std::max(m_r, std::max(m_g, m_b)), ve = std::max(fr, std::max(fg, fb));
        const float fill = inner_fill_level(vs, vm, mix_att);
        const float lift = mix * (fill - MIX_KNEE) - ve;
        if (lift > 0.0f) {
          const float k = lift / vm;
          fr += k * m_r;
          fg += k * m_g;
          fb += k * m_b;
        }
        // When the center is darker, reduce edge brightness without changing its hue.
        float &vd = this->mix_d_[s];
        if (vm >= vd)
          vd = vm;
        else
          vd += (vm - vd) * mix_att;
        if (dim > 0.0f && vd < ve) {
          const float k = 1.0f - dim * (ve - vd) / ve;
          fr *= k;
          fg *= k;
          fb *= k;
        }
      }
    }
    float *levels = &this->video_levels_[s * 3];
    levels[0] = fr;
    levels[1] = fg;
    levels[2] = fb;
  }
}

Color SyncBox::section_color_(size_t index) const {
  const float *rgb = this->video_levels_.data() + index * 3;
  const auto level = [this](float v) { return static_cast<uint8_t>(v * this->video_brightness_ + 0.5f); };
  return Color(level(rgb[0]), level(rgb[1]), level(rgb[2]));
}

void SyncBox::log_stats_() {
  if (!this->log_frames_ && !this->log_sections_)
    return;
  const uint32_t captured = this->frames_total_;
  const uint32_t count = captured - this->last_log_frames_;
  if (count < 60)
    return;
  this->last_log_frames_ = captured;
  if (this->log_frames_) {
    const uint32_t now = millis();
    const uint32_t sent = this->frames_out_;
    const float per_second = 1000.0f / std::max<uint32_t>(1, now - this->last_stats_ms_);
    const uint8_t *f = this->frame_buf_;
    const Color first = this->section_color_(0);
    ESP_LOGI(TAG,
             "frames: %u ok, %u partial, %u dropped; video %.1f fps, strip %.1f fps; pixel0=%02X%02X%02X; "
             "seg0=%02X%02X%02X",
             (unsigned) captured, (unsigned) this->frames_partial_, (unsigned) this->frames_dropped_,
             count * per_second, (sent - this->stats_frames_out_) * per_second, f[0], f[1], f[2],
             first.r, first.g, first.b);
    this->stats_frames_out_ = sent;
    this->last_stats_ms_ = now;
  }
  if (this->log_sections_)
    this->log_sections_line_();
}

// Log every zone in wire order, keeping each line within the ESPHome log buffer.
void SyncBox::log_sections_line_() {
  constexpr char SIDES[] = "LTRB";
  constexpr size_t BATCH = 16;
  ESP_LOGI(TAG, "Crop x %u..%u y %u..%u, inner %.0f%%", this->crop_.x0, this->crop_.x1, this->crop_.y0,
           this->crop_.y1, this->inner_mix_ * 100.0f);
  for (size_t start = 0; start < this->seq_.size(); start += BATCH) {
    char buf[11 * BATCH + 1];
    size_t pos = 0;
    for (size_t i = start; i < std::min(start + BATCH, this->seq_.size()); ++i) {
      const auto &zone = this->seq_[i];
      const Color c = this->section_color_(i);
      pos += snprintf(buf + pos, sizeof(buf) - pos, "%c%02u:%02X%02X%02X ", SIDES[zone.side], zone.index,
                      c.r, c.g, c.b);
    }
    ESP_LOGI(TAG, "Zones %u+: %s", (unsigned) start, buf);
  }
}

// Extend the edge sample toward the center along the same zone.
bool SyncBox::inner_range_(uint8_t side, uint8_t &xa, uint8_t &xb, uint8_t &ya, uint8_t &yb) const {
  const int cx0 = this->crop_.x0, cx1 = this->crop_.x1, cy0 = this->crop_.y0, cy1 = this->crop_.y1;
  const int cw = cx1 - cx0 + 1, ch = cy1 - cy0 + 1;
  int a, b;
  switch (side) {
    case SIDE_LEFT:
      a = xb + 1;
      b = cx0 + cw / 2 - 1;
      break;
    case SIDE_RIGHT:
      a = cx1 - cw / 2 + 1;
      b = xa - 1;
      break;
    case SIDE_TOP:
      a = yb + 1;
      b = cy0 + ch / 2 - 1;
      break;
    default:  // SIDE_BOTTOM
      a = cy1 - ch / 2 + 1;
      b = ya - 1;
      break;
  }
  if (b - a + 1 < MIX_MIN_CELLS)
    return false;
  if (side == SIDE_LEFT || side == SIDE_RIGHT) {
    xa = (uint8_t) a;
    xb = (uint8_t) b;
  } else {
    ya = (uint8_t) a;
    yb = (uint8_t) b;
  }
  return true;
}

#endif

void SyncBoxLight::setup() {
  if (this->num_leds_ == 0 && this->parent_ != nullptr)
    this->num_leds_ = this->parent_->total_segments();
  RAMAllocator<uint8_t> allocator;
  if (this->num_leds_ == 0 || !this->strip_colors_.allocate(allocator, this->num_leds_)) {
    ESP_LOGE(TAG, "Could not allocate the strip buffer");
    this->num_leds_ = 0;
    if (this->parent_ != nullptr)
      this->parent_->set_light(nullptr);
    this->mark_failed();
    return;
  }
  this->accessor_ = &this->strip_colors_;
  const size_t channels = this->num_leds_ * 3;
  this->output_rgb_.assign(channels, 0);
  this->strip_target_levels_.resize(channels);
  this->fallback_transition_.reserve(channels);
  this->vid_f_.assign(channels, 0.0f);
  this->dith_err_.assign(channels, 0);
  this->rendered_.assign(channels, 0.0f);
  this->fade_from_.assign(channels, 0.0f);
}

void SyncBoxLight::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Sync Box LED strip:\n"
                "  Sections: %u\n"
                "  Max refresh rate: %u us",
                this->num_leds_, (unsigned) this->max_refresh_rate_);
}

std::unique_ptr<light::LightTransformer> SyncBoxLight::create_default_transition() {
  // The hub applies brightness to each target before quantizing the output.
  return LightOutput::create_default_transition();
}

void SyncBoxLight::setup_state(light::LightState *state) {
  AddressableLight::setup_state(state);
  this->manual_transition_ms_ = state->get_default_transition_length();
  state->add_remote_values_listener(this);
}

void SyncBoxLight::on_light_remote_values_update() {
  auto &light = *this->state_parent_;
  if (!light.remote_values.is_on()) {
    // ESPHome has already stopped the effect. Fade its last visible frame.
    if (!this->was_off_ && this->selected_effect_ != 0 && this->video_f_)
      this->start_fade_(Fade::POWER_OFF, this->manual_transition_ms_ * 1000U);
    this->expected_on_ = light.remote_values;
    this->expected_on_.set_state(true);
    this->was_off_ = true;
    return;
  }

  if (this->was_off_) {
    this->was_off_ = false;
    // HA sends color_mode even on a simple ON. ESPHome only resumes a bare ON.
    if (this->resume_effect_ && this->selected_effect_ != 0 && light.get_current_effect_index() == 0 &&
        light.remote_values == this->expected_on_) {
      light.make_call().set_effect(this->selected_effect_).set_publish(false).set_save(false).perform();
    }
    // Starting an effect cancels ESPHome's transition. Blend the actual frames
    // so the same power curve applies to HDMI, UDP and addressable effects.
    if (light.get_current_effect_index() != 0 || this->fade_ == Fade::POWER_OFF)
      this->start_fade_(Fade::POWER_ON, this->manual_transition_ms_ * 1000U);
  }
  this->selected_effect_ = light.get_current_effect_index();
}

void SyncBoxLight::update_state(light::LightState *state) {
  if (this->strip_colors_.color_data == nullptr)
    return;
  this->manual_dirty_ = true;
  AddressableLight::update_state(state);
  this->update_transition_default();
}

void SyncBoxLight::update_transition_default() {
  if (this->state_parent_ == nullptr || this->parent_ == nullptr)
    return;
  const uint32_t duration = this->parent_->uses_manual_light() ? this->manual_transition_ms_ : 0U;
  if (this->state_parent_->get_default_transition_length() != duration)
    this->state_parent_->set_default_transition_length(duration);
}

void SyncBoxLight::write_state(light::LightState *state) {
  if (this->parent_ == nullptr || this->strip_colors_.color_data == nullptr || state == nullptr)
    return;
  if (!state->current_values.is_on() && this->fade_ != Fade::POWER_OFF && !state->remote_values.is_on() &&
      this->parent_->is_enabled())
    this->turn_off_strip_();
}

void SyncBoxLight::turn_off_strip_() {
  this->reset_precision();
  std::fill(this->vid_f_.begin(), this->vid_f_.end(), 0.0f);
  std::fill(this->output_rgb_.begin(), this->output_rgb_.end(), 0);
  this->parent_->transmit(this->output_rgb_.data(), this->num_leds_, false);
}

void SyncBoxLight::render_manual(bool force) {
  if (!force && !this->manual_dirty_ && !this->refresh_pending_ && this->fade_ == Fade::NONE &&
      !this->is_transitioning())
    return;
  this->manual_dirty_ = false;
  const auto color = this->normal_color();
  for (size_t i = 0; i < this->vid_f_.size(); i += 3)
    std::copy(color.begin(), color.end(), this->vid_f_.begin() + i);
  const bool first = !this->video_f_;
  this->video_f_ = true;
  this->write_precision_(force || first);
}

void SyncBoxLight::render_animation(bool force) {
  if (this->strip_colors_.color_data == nullptr)
    return;
  this->manual_dirty_ = true;
  std::copy_n(this->strip_colors_.color_data, this->vid_f_.size(), this->vid_f_.begin());
  const bool first = !this->video_f_;
  this->video_f_ = true;
  if (this->fade_ == Fade::SOURCE)
    this->fade_ = Fade::NONE;
  this->write_precision_(force || first);
}

void SyncBoxLight::write_precision_(bool force) {
  if (!this->is_on() || this->parent_ == nullptr || this->output_rgb_.empty())
    return;
  const uint32_t now = micros();
  if (this->max_refresh_rate_ != 0 && now - this->last_refresh_ < this->max_refresh_rate_) {
    this->refresh_pending_ = true;
    this->force_pending_ |= force;
    return;
  }
  force |= this->force_pending_;
  this->refresh_pending_ = this->force_pending_ = false;
  this->last_refresh_ = now;
  const auto &state = this->state_parent_->current_values;
  const bool video = this->parent_->uses_video_brightness();
  const float gain = (video ? this->parent_->video_brightness() : state.get_brightness()) * state.get_state();
  const bool dither = this->parent_->uses_output_dithering();
  const bool use_worker = this->parent_->uses_strip_worker();
  this->strip_target_levels_.resize(this->vid_f_.size());
  float blend = 1.0f;
  if (this->fade_ != Fade::NONE) {
    const uint32_t elapsed = now - this->fade_start_us_;
    if (elapsed < this->fade_duration_us_) {
      blend = static_cast<float>(elapsed) / this->fade_duration_us_;
      if (this->power_fading_()) {
        // Same smoothstep curve as ESPHome's LightTransformer.
        blend = blend * blend * blend * (blend * (blend * 6.0f - 15.0f) + 10.0f);
      }
    } else if (this->fade_ == Fade::POWER_OFF) {
      this->turn_off_strip_();
      return;
    } else {
      this->fade_ = Fade::NONE;
    }
  }
  const bool fading_off = this->fade_ == Fade::POWER_OFF;
  for (size_t i = 0; i < this->vid_f_.size(); ++i) {
    float target = fading_off ? 0.0f : std::clamp(this->vid_f_[i] * gain, 0.0f, 255.0f);
    if (!std::isfinite(target))
      target = 0.0f;
    if (!video)
      target = 255.0f * this->state_parent_->gamma_correct_lut(target * this->light_correction_[i % 3] / 255.0f);
    float v = blend < 1.0f ? this->fade_from_[i] + (target - this->fade_from_[i]) * blend : target;
    v = std::isfinite(v) ? std::clamp(v, 0.0f, 255.0f) : 0.0f;
    this->rendered_[i] = v;
    this->strip_target_levels_[i] = static_cast<uint16_t>(v * 256.0f + 0.5f);
  }
  // Source and power fades already generate intermediate targets in this task.
  const auto timing = this->fade_ == Fade::NONE ? this->parent_->output_timing() : VideoTiming{};
  if (use_worker) {
    this->fallback_transition_.reset();
    this->parent_->queue_strip_levels(this->strip_target_levels_, timing.interpolation_us, timing.smoothing_us,
                                      dither, force);
    return;
  }

  this->fallback_transition_.retarget(this->strip_target_levels_, now, timing.interpolation_us, timing.smoothing_us);
  bool changed = false;
  for (size_t i = 0; i < this->vid_f_.size(); ++i) {
    const uint16_t target = this->fallback_transition_.level(i);
    this->rendered_[i] = target / 256.0f;
    const uint8_t level = strip_output_level(target, dither, this->dith_err_[i]);
    changed |= this->output_rgb_[i] != level;
    this->output_rgb_[i] = level;
  }
  if (force || changed)
    this->parent_->transmit(this->output_rgb_.data(), this->num_leds_, true);
}

void SyncBoxLight::push_video_f(const std::vector<float> &levels, bool force) {
  if (!this->is_on() || levels.size() != this->vid_f_.size())
    return;
  this->vid_f_ = levels;
  const bool first = !this->video_f_;
  this->video_f_ = true;
  this->write_precision_(force || first);
}

void SyncBoxLight::reset_precision() {
  this->video_f_ = false;
  this->refresh_pending_ = this->force_pending_ = false;
  this->fade_ = Fade::NONE;
  this->fallback_transition_.reset();
  std::fill(this->dith_err_.begin(), this->dith_err_.end(), 0);
}

void SyncBoxLight::begin_source_transition(uint32_t duration_us) {
  this->fallback_transition_.reset();
  std::fill(this->dith_err_.begin(), this->dith_err_.end(), 0);
  if (this->fade_ == Fade::POWER_OFF)
    return;
  if (this->fade_ == Fade::POWER_ON) {
    // UDP can take over from HDMI or standby partway through power-up.
    // Continue from the visible colors without extending the power transition.
    const uint32_t elapsed = micros() - this->fade_start_us_;
    if (this->video_f_ && elapsed < this->fade_duration_us_)
      this->start_fade_(Fade::POWER_ON, this->fade_duration_us_ - elapsed);
    return;
  }
  this->start_fade_(Fade::SOURCE, this->video_f_ ? duration_us : 0U);
}

void SyncBoxLight::start_fade_(Fade fade, uint32_t duration_us) {
  this->fade_ = duration_us == 0 ? Fade::NONE : fade;
  if (duration_us == 0)
    return;
  if (!this->video_f_)
    std::fill(this->fade_from_.begin(), this->fade_from_.end(), 0.0f);
  else if (!this->parent_->copy_worker_output(this->fade_from_))
    this->fade_from_ = this->rendered_;
  this->fade_start_us_ = micros();
  this->fade_duration_us_ = duration_us;
}

void SyncBoxLight::refresh_transition() {
  if (this->refresh_pending_ ||
      (this->fade_ != Fade::NONE && micros() - this->last_refresh_ >= (this->power_fading_() ? 1000U : 16000U)))
    this->write_precision_(false);
}

void SyncBoxLight::refresh() {
  if (this->video_f_)
    this->write_precision_();
}

}  // namespace esphome::hdmi_syncbox

#endif  // USE_BK72XX
