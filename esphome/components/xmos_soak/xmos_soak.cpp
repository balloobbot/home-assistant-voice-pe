#include "xmos_soak.h"

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cmath>
#include <cstring>
#include <esp_heap_caps.h>

namespace esphome::xmos_soak {

static const char *const TAG = "xmos_soak";

static const uint8_t RESID_DFU = 240;
static const uint8_t RESID_CONF = 241;
static const uint8_t READ_BIT = 0x80;
static const uint8_t DFU_GETSTATE = 5;
static const uint8_t DFU_GETVERSION = 88;
static const uint8_t CONF_VNR = 0x00;
static const uint8_t CONF_CHANNEL_0_STAGE = 0x30;
static const uint8_t CONF_CHANNEL_1_STAGE = 0x40;
static const uint8_t CONF_AEC_REF_GAIN = 0x50;
static const uint8_t CONF_AEC_REF_CHANNELS = 0x51;
static const uint8_t CONF_AGC_MODE = 0x52;
static const uint8_t CONF_AGC_MIN_GAIN = 0x53;
static const uint8_t CONF_AGC_ADAPT = 0x54;
static const uint8_t CONF_AGC_LOSS_CONTROL = 0x56;
static const uint8_t CONF_IC_FAST_RATIO = 0x57;
static const uint8_t CONF_AGC_UPPER = 0x58;
static const uint8_t CONF_IC_RESETS = 0x5A;
static const uint8_t CONF_MIC_CLEANER = 0x5B;
static const uint8_t CONF_MIC_CLEANER_TICKS = 0x5E;
static const uint8_t CONF_MIC_CLEANER_HOLD = 0x5F;
static const uint8_t CONF_FLASH_STATUS = 0x60;

void XmosSoak::setup() {
  this->microphone_->add_data_callback([this](const microphone::AudioCapture &capture) { this->on_audio_(capture); });
  this->last_poll_ = millis();
  // The first status line comes 5 s after the setup
  this->last_status_ = millis() - this->status_interval_ + 5000;
}

void XmosSoak::on_audio_(const microphone::AudioCapture &capture) {
  const uint8_t channels = capture.stream_info.get_channels();
  const uint8_t bytes = capture.stream_info.get_bits_per_sample() / 8;
  if (channels == 0 || bytes == 0 || bytes > 4)
    return;
  const uint8_t *data = capture.data.data();
  const size_t frames = capture.data.size() / (channels * bytes);
  const int socket = this->capture_socket_.load(std::memory_order_acquire);
  if (socket >= 0 && channels == 2 && bytes == 4)
    this->send_capture_(socket, data, frames);
  for (size_t frame = 0; frame < frames; frame++) {
    for (uint8_t channel = 0; channel < 2 && channel < channels; channel++) {
      const uint8_t *p = data + (frame * channels + channel) * bytes;
      // Sign-extend to 32 bits, then keep 24 bits: the sum of 1600 squares fits in 64 bits
      int32_t sample = 0;
      memcpy(reinterpret_cast<uint8_t *>(&sample) + (4 - bytes), p, bytes);
      sample >>= 8;
      this->sum_[channel] += static_cast<int64_t>(sample) * sample;
      const int32_t magnitude = sample < 0 ? -sample : sample;
      if (magnitude > this->peak_[channel])
        this->peak_[channel] = magnitude;
    }
    if (++this->frames_ == BLOCK_FRAMES) {
      const uint32_t index = this->blocks_written_.load(std::memory_order_relaxed);
      Block &block = this->ring_[index % RING_SIZE];
      block.end_ms = millis();
      for (uint8_t channel = 0; channel < 2; channel++) {
        // Levels are in units of a 16 bit sample
        block.rms[channel] = sqrtf(static_cast<float>(this->sum_[channel]) / BLOCK_FRAMES) / 256.0f;
        block.peak[channel] = this->peak_[channel] >> 8;
        this->sum_[channel] = 0;
        this->peak_[channel] = 0;
      }
      this->frames_ = 0;
      this->blocks_written_.store(index + 1, std::memory_order_release);
    }
  }
}

void XmosSoak::send_capture_(int socket, const uint8_t *data, size_t frames) {
  while (frames > 0) {
    const size_t count = frames < CAPTURE_FRAMES ? frames : CAPTURE_FRAMES;
    const uint32_t now = millis();
    memcpy(this->capture_packet_, &this->capture_frame_, 4);
    memcpy(this->capture_packet_ + 4, &now, 4);
    memcpy(this->capture_packet_ + 8, data, count * 8);
    // The network stack refuses a packet when its buffers are full. The I2S driver holds the next audio
    // for longer than these retries take.
    int tries = 0;
    while (::sendto(socket, this->capture_packet_, 8 + count * 8, MSG_DONTWAIT,
                    reinterpret_cast<struct sockaddr *>(&this->capture_address_), sizeof(this->capture_address_)) < 0) {
      if (++tries > 15) {
        this->capture_errors_.fetch_add(1, std::memory_order_relaxed);
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(2));
    }
    this->capture_frame_ += count;
    data += count * 8;
    frames -= count;
  }
}

void XmosSoak::set_capture(const std::string &host, uint16_t port) {
  const int old = this->capture_socket_.exchange(-1, std::memory_order_acq_rel);
  if (old >= 0) {
    // The microphone task can still be in a send
    delay(50);
    ::close(old);
    ESP_LOGI(TAG, "Capture stopped: %" PRIu32 " frames, %" PRIu32 " send errors, t=%" PRIu32, this->capture_frame_,
             this->capture_errors_.load(std::memory_order_relaxed), millis());
  }
  if (port == 0)
    return;
  const int socket = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (socket < 0) {
    ESP_LOGW(TAG, "E capture: no socket");
    return;
  }
  this->capture_address_.sin_family = AF_INET;
  this->capture_address_.sin_port = htons(port);
  this->capture_address_.sin_addr.s_addr = inet_addr(host.c_str());
  this->capture_frame_ = 0;
  this->capture_errors_.store(0, std::memory_order_relaxed);
  this->capture_socket_.store(socket, std::memory_order_release);
  ESP_LOGI(TAG, "Capture started to %s:%u, t=%" PRIu32, host.c_str(), port, millis());
}

void XmosSoak::log_levels_() {
  const uint32_t written = this->blocks_written_.load(std::memory_order_acquire);
  if (written - this->blocks_read_ > RING_SIZE - 2) {
    const uint32_t skip = written - this->blocks_read_ - BLOCKS_PER_LINE;
    this->blocks_lost_ += skip;
    this->blocks_read_ += skip;
  }
  if (written - this->blocks_read_ < BLOCKS_PER_LINE)
    return;
  char line[400];
  int pos = snprintf(line, sizeof(line), "M %" PRIu32, this->blocks_read_);
  int32_t peak[2] = {0, 0};
  uint32_t end_ms = 0;
  for (uint8_t channel = 0; channel < 2; channel++) {
    pos += snprintf(line + pos, sizeof(line) - pos, channel == 0 ? " a=" : " b=");
    for (uint8_t i = 0; i < BLOCKS_PER_LINE; i++) {
      const Block &block = this->ring_[(this->blocks_read_ + i) % RING_SIZE];
      pos += snprintf(line + pos, sizeof(line) - pos, "%s%.2f", i ? "," : "", block.rms[channel]);
      if (block.peak[channel] > peak[channel])
        peak[channel] = block.peak[channel];
      end_ms = block.end_ms;
    }
  }
  this->blocks_read_ += BLOCKS_PER_LINE;
  ESP_LOGD(TAG, "%s pa=%" PRId32 " pb=%" PRId32 " t=%" PRIu32 " lost=%" PRIu32, line, peak[0], peak[1], end_ms,
           this->blocks_lost_);
}

bool XmosSoak::read_(uint8_t resource, uint8_t command, uint8_t *payload, uint8_t len, bool quiet) {
  uint8_t response[20];
  const uint8_t request[] = {resource, static_cast<uint8_t>(command | READ_BIT), static_cast<uint8_t>(len + 1)};
  // The chip answers "wait" (1) or "retry" (64) while the value is not ready
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    auto error = this->voice_kit_->write(request, sizeof(request));
    if (error == i2c::ERROR_OK)
      error = this->voice_kit_->read(response, len + 1);
    if (error != i2c::ERROR_OK) {
      this->i2c_errors_++;
      ESP_LOGW(TAG, "E read resource=%u cmd=0x%02X i2c_error=%d", resource, command, error);
      return false;
    }
    if (response[0] == 0) {
      memcpy(payload, response + 1, len);
      return true;
    }
    if (response[0] != 1 && response[0] != 64)
      break;
    delay(5);
  }
  if (!quiet) {
    this->status_errors_++;
    ESP_LOGW(TAG, "E read resource=%u cmd=0x%02X status=%u", resource, command, response[0]);
  }
  return false;
}

bool XmosSoak::write_(uint8_t command, const uint8_t *payload, uint8_t len) {
  uint8_t request[20] = {RESID_CONF, command, len};
  memcpy(request + 3, payload, len);
  const auto error = this->voice_kit_->write(request, len + 3);
  if (error != i2c::ERROR_OK) {
    this->i2c_errors_++;
    ESP_LOGW(TAG, "E write cmd=0x%02X i2c_error=%d", command, error);
    return false;
  }
  return true;
}

void XmosSoak::log_agc_() {
  uint8_t agc[16];
  uint8_t vnr = 0;
  if (!this->read_(RESID_CONF, CONF_AGC_MODE, agc, sizeof(agc))) {
    // Firmware before 1.3.110 does not have the command
    this->skip_polls_ = 15;
    return;
  }
  this->read_(RESID_CONF, CONF_VNR, &vnr, 1);
  float gain, limiter;
  uint32_t held;
  memcpy(&gain, agc + 4, 4);
  memcpy(&limiter, agc + 8, 4);
  memcpy(&held, agc + 12, 4);
  // Commands that only some images have
  char extra[200] = "";
  int pos = 0;
  float floor;
  uint8_t flag;
  if (this->has_gain_controls_ && this->read_(RESID_CONF, CONF_AGC_MIN_GAIN, reinterpret_cast<uint8_t *>(&floor), 4) &&
      this->read_(RESID_CONF, CONF_AGC_ADAPT, &flag, 1))
    pos += snprintf(extra + pos, sizeof(extra) - pos, " floor=%.1f adapt=%u", floor, flag);
  if (this->has_loss_control_ && this->read_(RESID_CONF, CONF_AGC_LOSS_CONTROL, &flag, 1))
    pos += snprintf(extra + pos, sizeof(extra) - pos, " loss=%u", flag);
  float ic_fast, agc_upper;
  uint32_t ic_resets;
  if (this->has_ic_test_ && this->read_(RESID_CONF, CONF_IC_FAST_RATIO, reinterpret_cast<uint8_t *>(&ic_fast), 4) &&
      this->read_(RESID_CONF, CONF_IC_RESETS, reinterpret_cast<uint8_t *>(&ic_resets), 4) &&
      this->read_(RESID_CONF, CONF_AGC_UPPER, reinterpret_cast<uint8_t *>(&agc_upper), 4))
    pos += snprintf(extra + pos, sizeof(extra) - pos, " ic_fast=%.2f ic_resets=%" PRIu32 " agc_upper=%.2f", ic_fast,
                    ic_resets, agc_upper);
  // The longest run time of the two microphone canceller since the last poll, in microseconds
  uint32_t cleaner_ticks;
  if (this->has_mic_cleaner_ && this->read_(RESID_CONF, CONF_MIC_CLEANER, &flag, 1) &&
      this->read_(RESID_CONF, CONF_MIC_CLEANER_TICKS, reinterpret_cast<uint8_t *>(&cleaner_ticks), 4))
    pos += snprintf(extra + pos, sizeof(extra) - pos, " cleaner=%u cleaner_us=%" PRIu32, flag, cleaner_ticks / 100);
  if (this->has_hold_ && this->read_(RESID_CONF, CONF_MIC_CLEANER_HOLD, &flag, 1))
    snprintf(extra + pos, sizeof(extra) - pos, " hold=%u hold_enabled=%u", flag, this->hold_enabled_);
  ESP_LOGD(TAG, "P t=%" PRIu32 " mode=%u gain=%.1f limiter=%.4f held=%" PRIu32 " vnr=%u%s", millis(), agc[0], gain,
           limiter, held, vnr, extra);
}

void XmosSoak::log_status() {
  uint8_t version[3] = {0, 0, 0};
  uint8_t dfu_state = 255;
  uint8_t stage[2] = {255, 255};
  uint8_t flash[5] = {0, 0, 0, 0, 0};
  float ref_gain = NAN;
  // 255: the image has no such command
  uint8_t ref_channels = 255;
  const bool version_ok = this->read_(RESID_DFU, DFU_GETVERSION, version, 3);
  this->read_(RESID_DFU, DFU_GETSTATE, &dfu_state, 1);
  this->read_(RESID_CONF, CONF_CHANNEL_0_STAGE, &stage[0], 1);
  this->read_(RESID_CONF, CONF_CHANNEL_1_STAGE, &stage[1], 1);
  this->read_(RESID_CONF, CONF_AEC_REF_GAIN, reinterpret_cast<uint8_t *>(&ref_gain), 4);
  this->read_(RESID_CONF, CONF_AEC_REF_CHANNELS, &ref_channels, 1, true);
  const bool flash_ok = this->read_(RESID_CONF, CONF_FLASH_STATUS, flash, 5);
  uint8_t probe[4];
  this->has_gain_controls_ = this->read_(RESID_CONF, CONF_AGC_MIN_GAIN, probe, 4, true);
  this->has_loss_control_ = this->read_(RESID_CONF, CONF_AGC_LOSS_CONTROL, probe, 1, true);
  this->has_ic_test_ = this->read_(RESID_CONF, CONF_IC_RESETS, probe, 4, true);
  this->has_mic_cleaner_ = this->read_(RESID_CONF, CONF_MIC_CLEANER, probe, 1, true);
  this->has_hold_ = this->read_(RESID_CONF, CONF_MIC_CLEANER_HOLD, probe, 1, true);
  ESP_LOGI(TAG,
           "S t=%" PRIu32 " version=%u.%u.%u%s dfu_state=%u stage0=%u stage1=%u ref_gain=%.4f ref_channels=%u flash_ok=%u sr1=0x%02X "
           "sr2=0x%02X jedec=%02X%02X%02X gain_controls=%u loss_control=%u failed=%u i2c_errors=%" PRIu32 " status_errors=%" PRIu32
           " heap=%" PRIu32 " heap_min=%" PRIu32 " internal=%" PRIu32 " internal_min=%" PRIu32 " blocks=%" PRIu32,
           millis(), version[0], version[1], version[2], version_ok ? "" : "?", dfu_state, stage[0], stage[1],
           ref_gain, ref_channels, flash_ok, flash[0], flash[1], flash[2], flash[3], flash[4], this->has_gain_controls_,
           this->has_loss_control_, this->voice_kit_->is_failed(),
           this->i2c_errors_, this->status_errors_, static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_DEFAULT)),
           static_cast<uint32_t>(heap_caps_get_minimum_free_size(MALLOC_CAP_DEFAULT)),
           static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
           static_cast<uint32_t>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)),
           this->blocks_written_.load(std::memory_order_relaxed));
}

void XmosSoak::loop() {
  this->log_levels_();
  if (this->paused_)
    return;
  const uint32_t now = millis();
  if (now - this->last_poll_ >= this->poll_interval_) {
    this->last_poll_ = now;
    if (this->skip_polls_ > 0) {
      this->skip_polls_--;
    } else {
      this->log_agc_();
    }
  }
  if (now - this->last_status_ >= this->status_interval_) {
    this->last_status_ = now;
    this->log_status();
  }
}

void XmosSoak::set_paused(bool paused) {
  this->paused_ = paused;
  ESP_LOGI(TAG, "Polls %s", paused ? "paused" : "on");
}

void XmosSoak::set_stages(uint8_t channel_0, uint8_t channel_1) {
  this->voice_kit_->set_channel_0_stage(static_cast<voice_kit::PipelineStages>(channel_0));
  this->voice_kit_->set_channel_1_stage(static_cast<voice_kit::PipelineStages>(channel_1));
  this->voice_kit_->write_pipeline_stages();
  ESP_LOGI(TAG, "Stages written: channel 0 = %u, channel 1 = %u, t=%" PRIu32, channel_0, channel_1, millis());
}

void XmosSoak::write_agc(uint8_t mode, bool reset) {
  uint8_t payload[16] = {mode, static_cast<uint8_t>(reset ? 1 : 0)};
  const bool ok = this->write_(CONF_AGC_MODE, payload, sizeof(payload));
  ESP_LOGI(TAG, "AGC write: mode %u, reset %u, ok %u, t=%" PRIu32, mode, reset, ok, millis());
}

void XmosSoak::write_ref_gain(float gain) {
  const bool ok = this->write_(CONF_AEC_REF_GAIN, reinterpret_cast<const uint8_t *>(&gain), 4);
  ESP_LOGI(TAG, "Reference gain write: %.4f, ok %u, t=%" PRIu32, gain, ok, millis());
}

void XmosSoak::write_u8(uint8_t command, uint8_t value) {
  const bool ok = this->write_(command, &value, 1);
  ESP_LOGI(TAG, "Write: command 0x%02X = %u, ok %u, t=%" PRIu32, command, value, ok, millis());
}

void XmosSoak::write_float(uint8_t command, float value) {
  const bool ok = this->write_(command, reinterpret_cast<const uint8_t *>(&value), 4);
  ESP_LOGI(TAG, "Write: command 0x%02X = %.4f, ok %u, t=%" PRIu32, command, value, ok, millis());
}

void XmosSoak::hold(bool hold) {
  // A command has several end events. Only the first one after a hold sends the release.
  if (hold ? !this->hold_enabled_ : !this->held_)
    return;
  if (this->paused_ || !this->has_hold_)
    return;
  this->held_ = hold;
  const uint8_t value = hold;
  const bool ok = this->write_(CONF_MIC_CLEANER_HOLD, &value, 1);
  ESP_LOGI(TAG, "HOLD %u ok=%u t=%" PRIu32, value, ok, millis());
}

void XmosSoak::set_hold_enabled(bool enabled) {
  if (!enabled)
    this->hold(false);
  this->hold_enabled_ = enabled;
  ESP_LOGI(TAG, "Hold of the canceller %s, t=%" PRIu32, enabled ? "enabled" : "disabled", millis());
}

void XmosSoak::force_update() {
  this->paused_ = true;
  ESP_LOGW(TAG, "Forced XMOS update. Polls stay off until the ESP32 restarts.");
  this->voice_kit_->start_dfu_update();
}

void XmosSoak::mark(const std::string &text) { ESP_LOGI(TAG, "MARK %s t=%" PRIu32, text.c_str(), millis()); }

}  // namespace esphome::xmos_soak
