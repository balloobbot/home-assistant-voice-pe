#pragma once

#include "esphome/components/microphone/microphone.h"
#include "esphome/components/voice_kit/voice_kit.h"
#include "esphome/core/component.h"

#include <atomic>
#include <string>

namespace esphome::xmos_soak {

// One block is 100 ms at 16 kHz
static const uint32_t BLOCK_FRAMES = 1600;
static const uint8_t BLOCKS_PER_LINE = 10;
static const uint8_t RING_SIZE = 64;

struct Block {
  uint32_t end_ms;
  float rms[2];
  int32_t peak[2];
};

class XmosSoak : public Component {
 public:
  void setup() override;
  void loop() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

  void set_voice_kit(voice_kit::VoiceKit *voice_kit) { this->voice_kit_ = voice_kit; }
  void set_microphone(microphone::Microphone *microphone) { this->microphone_ = microphone; }
  void set_poll_interval(uint32_t interval) { this->poll_interval_ = interval; }
  void set_status_interval(uint32_t interval) { this->status_interval_ = interval; }

  // The chip must get no other request during a firmware download
  void set_paused(bool paused);
  void set_stages(uint8_t channel_0, uint8_t channel_1);
  void write_agc(uint8_t mode, bool reset);
  void write_ref_gain(float gain);
  void write_u8(uint8_t command, uint8_t value);
  void write_float(uint8_t command, float value);
  void force_update();
  void mark(const std::string &text);
  void log_status();

 protected:
  bool read_(uint8_t resource, uint8_t command, uint8_t *payload, uint8_t len, bool quiet = false);
  bool write_(uint8_t command, const uint8_t *payload, uint8_t len);
  void on_audio_(const microphone::AudioCapture &capture);
  void log_levels_();
  void log_agc_();

  voice_kit::VoiceKit *voice_kit_{nullptr};
  microphone::Microphone *microphone_{nullptr};
  uint32_t poll_interval_{2000};
  uint32_t status_interval_{60000};
  uint32_t last_poll_{0};
  uint32_t last_status_{0};
  uint32_t i2c_errors_{0};
  uint32_t status_errors_{0};
  uint8_t skip_polls_{0};
  bool paused_{false};
  bool has_gain_controls_{false};
  bool has_loss_control_{false};

  // Written by the microphone task
  Block ring_[RING_SIZE];
  std::atomic<uint32_t> blocks_written_{0};
  int64_t sum_[2]{0, 0};
  int32_t peak_[2]{0, 0};
  uint32_t frames_{0};

  // Read by the main loop
  uint32_t blocks_read_{0};
  uint32_t blocks_lost_{0};
};

}  // namespace esphome::xmos_soak
