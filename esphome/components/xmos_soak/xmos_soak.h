#pragma once

#include "esphome/components/microphone/microphone.h"
#include "esphome/components/voice_kit/voice_kit.h"
#include "esphome/core/component.h"

#include <atomic>
#include <lwip/sockets.h>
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
  // Hold or release the two microphone canceller. A hold keeps its coefficients as they are, so that it
  // does not learn the voice of a command. The chip ends a hold by itself after 20 s.
  void hold(bool hold);
  // Off: hold() sends no hold, to compare the canceller with and without the hold on one build
  void set_hold_enabled(bool enabled);
  void force_update();
  void mark(const std::string &text);
  // Sends the frames of both channels as they come from the chip to a UDP port. Port 0 stops it.
  void set_capture(const std::string &host, uint16_t port);
  void log_status();

 protected:
  bool read_(uint8_t resource, uint8_t command, uint8_t *payload, uint8_t len, bool quiet = false);
  bool write_(uint8_t command, const uint8_t *payload, uint8_t len);
  void on_audio_(const microphone::AudioCapture &capture);
  void send_capture_(int socket, const uint8_t *data, size_t frames);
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
  bool has_ic_test_{false};
  bool has_mic_cleaner_{false};
  bool has_hold_{false};
  bool hold_enabled_{true};
  bool held_{false};

  // Written by the microphone task
  Block ring_[RING_SIZE];
  std::atomic<uint32_t> blocks_written_{0};
  int64_t sum_[2]{0, 0};
  int32_t peak_[2]{0, 0};
  uint32_t frames_{0};

  // Capture: a packet is the index of its first frame, millis(), then frames of 2 x 32 bits
  static const size_t CAPTURE_FRAMES = 174;
  std::atomic<int> capture_socket_{-1};
  std::atomic<uint32_t> capture_errors_{0};
  struct sockaddr_in capture_address_ {};
  uint32_t capture_frame_{0};
  uint8_t capture_packet_[8 + CAPTURE_FRAMES * 8];

  // Read by the main loop
  uint32_t blocks_read_{0};
  uint32_t blocks_lost_{0};
};

}  // namespace esphome::xmos_soak
