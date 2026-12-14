#include "voice_kit.h"

#include "esphome/core/application.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cinttypes>
#include <cstring>

namespace esphome {
namespace voice_kit {

static const char *const TAG = "voice_kit";

void VoiceKit::setup() {
  ESP_LOGCONFIG(TAG, "Setting up Voice Kit...");

  // The echo canceller filter is in the RAM of the XMOS chip. Do not reset the chip here, so the filter stays
  // when only the ESP32 restarts. read_version_() resets the chip when it does not answer.
  this->reset_pin_->setup();
  this->reset_pin_->digital_write(false);
  this->read_version_();
}

void VoiceKit::reset_xmos_() {
  this->reset_pin_->digital_write(true);
  delay(1);
  this->reset_pin_->digital_write(false);
}

void VoiceKit::read_version_() {
  if (!this->dfu_get_version_()) {
    if (++this->version_read_tries_ >= VERSION_READ_TRIES) {
      if (this->reset_done_) {
        this->failure_reason_ = LOG_STR("The XMOS chip does not answer on I2C, also after a reset");
        this->mark_failed(this->failure_reason_);
        return;
      }
      ESP_LOGW(TAG, "No answer from the XMOS chip. Resetting it");
      this->reset_done_ = true;
      this->version_read_tries_ = 0;
      this->reset_xmos_();
    }
    this->set_timeout(VERSION_READ_INTERVAL_MS, [this]() { this->read_version_(); });
    return;
  }
  this->version_read_tries_ = 0;
  // No configuration command comes before the version check. So an update can replace XMOS firmware that has a
  // defect in a configuration command.
  if (!this->versions_match_() && this->firmware_bin_is_valid_()) {
    ESP_LOGW(TAG, "Expected XMOS version: %u.%u.%u; found: %u.%u.%u. Updating...", this->firmware_bin_version_major_,
             this->firmware_bin_version_minor_, this->firmware_bin_version_patch_, this->firmware_version_major_,
             this->firmware_version_minor_, this->firmware_version_patch_);
    this->start_dfu_update();
  } else {
#ifdef USE_VOICE_KIT_STATE_CALLBACK
    // An update attempt failed, and the chip has the expected version after the reset
    if (this->update_attempts_ > 0) {
      this->state_callback_.call(DFU_COMPLETE, 100.0f, UPDATE_OK);
    }
#endif
    this->update_attempts_ = 0;
    // The chip starts with stage AEC (1) on channel 1. Another value shows that the chip kept its state.
    const PipelineStages stage_before_write = this->read_pipeline_stage(MICROPHONE_CHANNEL_1);
    ESP_LOGD(TAG, "Channel 1 stage before the write: %u", stage_before_write);
    this->write_pipeline_stages();
    // After a reset the chip has the AGC defaults, and this component sends no AGC command. A chip that kept its
    // state can have the AGC values of the last ESP32 firmware run.
    if (stage_before_write != PIPELINE_STAGE_AEC) {
      this->write_agc_defaults_();
    }
    this->agc_adapt_ = true;
    this->agc_loss_control_ = false;
  }
}

bool VoiceKit::retry_dfu_update_() {
  if (this->update_attempts_ >= DFU_MAX_ATTEMPTS) {
    return false;
  }
  ESP_LOGW(TAG, "Update attempt %u of %u failed: %s", this->update_attempts_, DFU_MAX_ATTEMPTS,
           LOG_STR_ARG(this->failure_reason_));
  // Only a reset brings the DFU state machine of the chip to idle from each of its states.
  // The version check then starts the update again at the first block.
  this->dfu_update_status_ = UPDATE_OK;
  this->reset_xmos_();
  this->set_timeout(VERSION_READ_INTERVAL_MS, [this]() { this->read_version_(); });
  return true;
}

void VoiceKit::dump_config() {
  ESP_LOGCONFIG(TAG, "Voice Kit:");
  LOG_I2C_DEVICE(this);
  LOG_PIN("  Reset Pin: ", this->reset_pin_);
  if (this->firmware_version_major_ || this->firmware_version_minor_ || this->firmware_version_patch_) {
    ESP_LOGCONFIG(TAG, "  XMOS firmware version: %u.%u.%u", this->firmware_version_major_,
                  this->firmware_version_minor_, this->firmware_version_patch_);
  }
}

void VoiceKit::loop() {
  switch (this->dfu_update_status_) {
    case UPDATE_IN_PROGRESS:
    case UPDATE_REBOOT_PENDING:
    case UPDATE_VERIFY_NEW_VERSION:
      this->dfu_update_status_ = this->dfu_update_send_block_();
      break;

    case UPDATE_COMMUNICATION_ERROR:
    case UPDATE_TIMEOUT:
    case UPDATE_FAILED:
    case UPDATE_BAD_STATE:
      if (this->retry_dfu_update_()) {
        break;
      }
#ifdef USE_VOICE_KIT_STATE_CALLBACK
      this->state_callback_.call(DFU_ERROR, this->bytes_written_ * 100.0f / this->firmware_bin_length_,
                                 this->dfu_update_status_);
#endif
      this->mark_failed(this->failure_reason_);
      break;

    default:
      break;
  }
}

uint8_t VoiceKit::read_vnr() {
  const uint8_t vnr_req[] = {CONFIGURATION_SERVICER_RESID,
                             CONFIGURATION_SERVICER_RESID_VNR_VALUE | CONFIGURATION_COMMAND_READ_BIT, 2};
  uint8_t vnr_resp[2];

  auto error_code = this->write(vnr_req, sizeof(vnr_req));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Request status failed");
    return 0;
  }
  error_code = this->read(vnr_resp, sizeof(vnr_resp));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Failed to read VNR");
    return 0;
  }
  return vnr_resp[1];
}

PipelineStages VoiceKit::read_pipeline_stage(MicrophoneChannels channel) {
  uint8_t channel_register = CONFIGURATION_SERVICER_RESID_CHANNEL_0_PIPELINE_STAGE | CONFIGURATION_COMMAND_READ_BIT;
  if (channel == MICROPHONE_CHANNEL_1) {
    channel_register = CONFIGURATION_SERVICER_RESID_CHANNEL_1_PIPELINE_STAGE | CONFIGURATION_COMMAND_READ_BIT;
  }

  const uint8_t stage_req[] = {CONFIGURATION_SERVICER_RESID, channel_register, 2};

  uint8_t stage_resp[2];

  auto error_code = this->write(stage_req, sizeof(stage_req));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Failed to read stage");
  }
  error_code = this->read(stage_resp, sizeof(stage_resp));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Failed to read stage");
  }

  return static_cast<PipelineStages>(stage_resp[1]);
}

bool VoiceKit::firmware_has_agc_commands_() {
  return this->firmware_version_major_ > 1 || (this->firmware_version_major_ == 1 && this->firmware_version_minor_ >= 4);
}

bool VoiceKit::agc_commands_available_() {
  return this->dfu_update_status_ == UPDATE_OK && !this->is_failed() && this->firmware_has_agc_commands_();
}

bool VoiceKit::write_agc_value_(ConfCommands command, const uint8_t *value, uint8_t len) {
  if (!this->agc_commands_available_()) {
    return false;
  }

  uint8_t req[3 + sizeof(float)] = {CONFIGURATION_SERVICER_RESID, command, len};
  memcpy(&req[3], value, len);

  if (this->write(req, 3 + len) != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Failed to write AGC command 0x%02X", command);
    return false;
  }
  return true;
}

bool VoiceKit::read_agc_value_(ConfCommands command, uint8_t *value, uint8_t len) {
  if (!this->agc_commands_available_()) {
    return false;
  }

  const uint8_t req[] = {CONFIGURATION_SERVICER_RESID, static_cast<uint8_t>(command | CONFIGURATION_COMMAND_READ_BIT),
                         static_cast<uint8_t>(len + 1)};
  uint8_t resp[1 + sizeof(float)];

  // The first AGC read after a reset of the chip starts the AGC reports. The chip has the value one frame later.
  for (uint8_t attempt = 0; attempt < 2; attempt++) {
    if (this->write(req, sizeof(req)) != i2c::ERROR_OK || this->read(resp, len + 1) != i2c::ERROR_OK) {
      break;
    }
    if (resp[0] == CTRL_DONE) {
      memcpy(value, &resp[1], len);
      return true;
    }
    if (resp[0] != CTRL_SERVICER_RETRY) {
      break;
    }
    delay(AGC_RETRY_DELAY_MS);
  }
  ESP_LOGE(TAG, "Failed to read AGC command 0x%02X", command);
  return false;
}

void VoiceKit::write_agc_defaults_() {
  if (!this->firmware_has_agc_commands_()) {
    return;
  }
  ESP_LOGD(TAG, "The XMOS chip kept its state. Writing the AGC defaults");
  this->write_agc_adapt(true);
  this->write_agc_loss_control(false);
  this->write_agc_max_gain(AGC_DEFAULT_MAX_GAIN);
  this->write_agc_min_gain(AGC_DEFAULT_MIN_GAIN);
}

bool VoiceKit::write_agc_adapt(bool adapt) {
  const uint8_t value = adapt;
  if (!this->write_agc_value_(CONFIGURATION_SERVICER_RESID_AGC_ADAPT, &value, sizeof(value))) {
    return false;
  }
  this->agc_adapt_ = adapt;
  return true;
}

bool VoiceKit::write_agc_loss_control(bool loss_control) {
  const uint8_t value = loss_control;
  if (!this->write_agc_value_(CONFIGURATION_SERVICER_RESID_AGC_LOSS_CONTROL, &value, sizeof(value))) {
    return false;
  }
  this->agc_loss_control_ = loss_control;
  return true;
}

bool VoiceKit::write_agc_gain_(ConfCommands command, float gain) {
  uint8_t value[sizeof(float)];
  memcpy(value, &gain, sizeof(float));
  return this->write_agc_value_(command, value, sizeof(value));
}

optional<bool> VoiceKit::read_agc_flag_(ConfCommands command) {
  uint8_t value;
  if (!this->read_agc_value_(command, &value, sizeof(value))) {
    return {};
  }
  return value != 0;
}

optional<float> VoiceKit::read_agc_gain_(ConfCommands command) {
  uint8_t value[sizeof(float)];
  if (!this->read_agc_value_(command, value, sizeof(value))) {
    return {};
  }
  float gain;
  memcpy(&gain, value, sizeof(float));
  return gain;
}

std::string VoiceKit::read_flash_status() {
  if (!this->agc_commands_available_()) {
    ESP_LOGW(TAG, "The flash status read needs XMOS firmware 1.4.0 and no update in progress");
    return "Not available";
  }

  // Status byte, status register 1, status register 2, JEDEC ID
  const uint8_t req[] = {CONFIGURATION_SERVICER_RESID,
                         CONFIGURATION_SERVICER_RESID_FLASH_STATUS | CONFIGURATION_COMMAND_READ_BIT, 6};
  uint8_t resp[6];

  if (this->write(req, sizeof(req)) != i2c::ERROR_OK || this->read(resp, sizeof(resp)) != i2c::ERROR_OK ||
      resp[0] != CTRL_DONE) {
    ESP_LOGE(TAG, "Failed to read the XMOS flash status");
    return "Read failed";
  }

  // The quad enable bit is bit 1 of status register 2. The XMOS chip cannot boot without it.
  char result[64];
  snprintf(result, sizeof(result), "SR1 0x%02X, SR2 0x%02X, QE %s, ID %02X %02X %02X", resp[1], resp[2],
           (resp[2] & 0x02) ? "on" : "off", resp[3], resp[4], resp[5]);
  ESP_LOGI(TAG, "XMOS flash status: %s", result);
  return result;
}

bool VoiceKit::dfu_write_(DfuCommands command, const uint8_t *payload, uint8_t len) {
  uint8_t req[3 + 2] = {DFU_CONTROLLER_SERVICER_RESID, command, len};
  memcpy(&req[3], payload, len);
  return this->write(req, 3 + len) == i2c::ERROR_OK;
}

bool VoiceKit::dfu_read_state_(uint8_t *state) {
  const uint8_t req[] = {DFU_CONTROLLER_SERVICER_RESID,
                         DFU_CONTROLLER_SERVICER_RESID_DFU_GETSTATE | DFU_COMMAND_READ_BIT, 2};
  uint8_t resp[2];

  if (this->write(req, sizeof(req)) != i2c::ERROR_OK || this->read(resp, sizeof(resp)) != i2c::ERROR_OK ||
      resp[0] != CTRL_DONE) {
    return false;
  }
  *state = resp[1];
  return true;
}

bool VoiceKit::dfu_upload_head_(DfuIntAltSetting alt, uint8_t *data, uint16_t *len) {
  const uint8_t alt_payload[] = {alt};
  const uint8_t zero_payload[] = {0, 0};
  // Status byte, 2 bytes of length, MAX_XFER bytes of data
  const uint8_t req[] = {DFU_CONTROLLER_SERVICER_RESID,
                         DFU_CONTROLLER_SERVICER_RESID_DFU_UPLOAD | DFU_COMMAND_READ_BIT, MAX_XFER + 3};
  uint8_t resp[MAX_XFER + 3];
  uint8_t state;

  // Set alternate brings the DFU state machine to idle from each state. The transfer block is only a number in
  // the RAM of the chip: it selects the block of the image that an upload gives.
  if (!this->dfu_write_(DFU_CONTROLLER_SERVICER_RESID_DFU_SETALTERNATE, alt_payload, sizeof(alt_payload))) {
    return false;
  }
  delay(DFU_REQUEST_INTERVAL_MS);
  if (!this->dfu_write_(DFU_CONTROLLER_SERVICER_RESID_DFU_TRANSFERBLOCK, zero_payload, sizeof(zero_payload)) ||
      this->write(req, sizeof(req)) != i2c::ERROR_OK || this->read(resp, sizeof(resp)) != i2c::ERROR_OK ||
      resp[0] != CTRL_DONE) {
    return false;
  }
  delay(DFU_REQUEST_INTERVAL_MS);
  *len = encode_uint16(resp[2], resp[1]);
  memcpy(data, &resp[3], MAX_XFER);

  // A full block leaves the state machine in upload idle with the transfer block at 1. Abort is only valid there:
  // in idle it gives the error state.
  if (!this->dfu_read_state_(&state)) {
    return false;
  }
  if (state == DFU_INT_DFU_UPLOAD_IDLE) {
    if (!this->dfu_write_(DFU_CONTROLLER_SERVICER_RESID_DFU_ABORT, zero_payload, 1)) {
      return false;
    }
    delay(DFU_REQUEST_INTERVAL_MS);
  }
  return this->dfu_write_(DFU_CONTROLLER_SERVICER_RESID_DFU_TRANSFERBLOCK, zero_payload, sizeof(zero_payload));
}

std::string VoiceKit::run_preflash_check() {
  if (this->dfu_update_status_ != UPDATE_OK || this->is_failed() || !this->version_read_()) {
    ESP_LOGW(TAG, "Pre-flash check: not possible during an update or without an answer from the XMOS chip");
    return "Not available";
  }

  uint8_t factory[MAX_XFER];
  uint8_t upgrade[MAX_XFER];
  uint16_t factory_len = 0;
  uint16_t upgrade_len = 0;
  uint8_t state = 0xFF;
  const uint8_t factory_alt[] = {DFU_INT_ALTERNATE_FACTORY};

  bool ok = this->dfu_upload_head_(DFU_INT_ALTERNATE_FACTORY, factory, &factory_len) &&
            this->dfu_upload_head_(DFU_INT_ALTERNATE_UPGRADE, upgrade, &upgrade_len);
  // The chip starts with the factory alternate setting, and each update sets the upgrade setting first
  ok = this->dfu_write_(DFU_CONTROLLER_SERVICER_RESID_DFU_SETALTERNATE, factory_alt, sizeof(factory_alt)) && ok;
  delay(DFU_REQUEST_INTERVAL_MS);
  ok = this->dfu_read_state_(&state) && ok;
  if (!ok) {
    ESP_LOGE(TAG, "Pre-flash check: I2C command failed (DFU state %u)", state);
    return "FAIL: I2C command failed";
  }

  const bool factory_found = factory_len == MAX_XFER && memcmp(factory, XMOS_IMAGE_TAG, sizeof(XMOS_IMAGE_TAG)) == 0;
  const bool upgrade_found = upgrade_len == MAX_XFER && memcmp(upgrade, XMOS_IMAGE_TAG, sizeof(XMOS_IMAGE_TAG)) == 0;
  const bool factory_is_bin = factory_found && this->firmware_bin_length_ >= MAX_XFER &&
                              memcmp(factory, this->firmware_bin_, MAX_XFER) == 0;
  const bool upgrade_is_bin = upgrade_found && this->firmware_bin_length_ >= MAX_XFER &&
                              memcmp(upgrade, this->firmware_bin_, MAX_XFER) == 0;

  ESP_LOGI(TAG, "Pre-flash check: XMOS firmware %u.%u.%u, DFU state %u", this->firmware_version_major_,
           this->firmware_version_minor_, this->firmware_version_patch_, state);
  char head[format_hex_pretty_size(32)];
  ESP_LOGI(TAG, "  Factory image: %u bytes read, head %s", factory_len, format_hex_pretty_to(head, factory, 32, ' '));
  ESP_LOGI(TAG, "  Upgrade image: %u bytes read, head %s", upgrade_len, format_hex_pretty_to(head, upgrade, 32, ' '));
  ESP_LOGI(TAG, "  Factory image found: %s. Same head as the image in this firmware: %s", YESNO(factory_found),
           YESNO(factory_is_bin));
  ESP_LOGI(TAG, "  Upgrade image found: %s. Same head as the image in this firmware: %s", YESNO(upgrade_found),
           YESNO(upgrade_is_bin));

  const bool pass = factory_found && state == DFU_INT_DFU_IDLE;
  char result[96];
  snprintf(result, sizeof(result), "%s: factory image %s, upgrade image %s, DFU state %u",
           pass ? "PASS" : "FAIL", factory_found ? "found" : "NOT FOUND", upgrade_found ? "found" : "none", state);
  if (pass) {
    ESP_LOGI(TAG, "Pre-flash check: %s", result);
  } else {
    ESP_LOGE(TAG, "Pre-flash check: %s. Do not update the XMOS chip", result);
  }
  return result;
}

void VoiceKit::write_pipeline_stages() {
  // Older XMOS firmware gives noise on a channel with the echo reference stage
  if ((this->channel_0_stage_ == PIPELINE_STAGE_REF || this->channel_1_stage_ == PIPELINE_STAGE_REF) &&
      !this->firmware_has_agc_commands_()) {
    ESP_LOGE(TAG, "The echo reference stage needs XMOS firmware 1.4.0");
    return;
  }

  // Write channel 0 stage
  uint8_t stage_set[] = {CONFIGURATION_SERVICER_RESID, CONFIGURATION_SERVICER_RESID_CHANNEL_0_PIPELINE_STAGE, 1,
                               this->channel_0_stage_};

  auto error_code = this->write(stage_set, sizeof(stage_set));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Failed to write channel 0 stage");
  }

  // Write channel 1 stage
  stage_set[1] = CONFIGURATION_SERVICER_RESID_CHANNEL_1_PIPELINE_STAGE;
  stage_set[3] = this->channel_1_stage_;

  error_code = this->write(stage_set, sizeof(stage_set));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Failed to write channel 1 stage");
  }
}

void VoiceKit::start_dfu_update() {
  if (this->firmware_bin_ == nullptr || !this->firmware_bin_length_) {
    ESP_LOGE(TAG, "Firmware invalid");
    return;
  }

  ESP_LOGI(TAG, "Starting update from %u.%u.%u...", this->firmware_version_major_, this->firmware_version_minor_,
           this->firmware_version_patch_);
#ifdef USE_VOICE_KIT_STATE_CALLBACK
  this->state_callback_.call(DFU_START, 0, UPDATE_OK);
#endif

  this->update_attempts_++;
  if (!this->dfu_set_alternate_()) {
    ESP_LOGE(TAG, "Set alternate request failed");
    this->failure_reason_ = LOG_STR("XMOS update: set alternate command failed");
    this->dfu_update_status_ = UPDATE_COMMUNICATION_ERROR;
    return;
  }

  this->bytes_written_ = 0;
  this->last_progress_ = 0;
  this->last_ready_ = millis();
  this->update_start_time_ = millis();
  this->dfu_update_status_ = this->dfu_update_send_block_();
}

VoiceKitUpdaterStatus VoiceKit::dfu_update_send_block_() {
  i2c::ErrorCode error_code = i2c::NO_ERROR;
  uint8_t dfu_dnload_req[MAX_XFER + 6] = {240, 1, 130,  // resid, cmd_id, payload length,
                                          0, 0};        // additional payload length (set below)
                                                        // followed by payload data with null terminator
  if (this->dfu_update_status_ != UPDATE_VERIFY_NEW_VERSION && millis() > this->last_ready_ + DFU_TIMEOUT_MS) {
    ESP_LOGE(TAG, "DFU timed out (state %u, status %u)", this->dfu_state_, this->dfu_status_);
    this->failure_reason_ = LOG_STR("XMOS update: the chip was not ready for 1 s");
    return UPDATE_TIMEOUT;
  }

  if (this->bytes_written_ < this->firmware_bin_length_) {
    if (!this->dfu_check_if_ready_()) {
      return UPDATE_IN_PROGRESS;
    }

    // read a maximum of MAX_XFER bytes into buffer (real read size is returned)
    auto bufsize = this->load_buf_(&dfu_dnload_req[5], MAX_XFER, this->bytes_written_);
    ESP_LOGVV(TAG, "size = %u, bytes written = %u, bufsize = %u", this->firmware_bin_length_, this->bytes_written_,
              bufsize);

    if (bufsize > 0 && bufsize <= MAX_XFER) {
      // write bytes to XMOS
      dfu_dnload_req[3] = (uint8_t) bufsize;
      error_code = this->write(dfu_dnload_req, sizeof(dfu_dnload_req) - 1);
      if (error_code != i2c::ERROR_OK) {
        ESP_LOGE(TAG, "DFU download request failed");
        this->failure_reason_ = LOG_STR("XMOS update: I2C write of a block failed");
        return UPDATE_COMMUNICATION_ERROR;
      }
      this->bytes_written_ += bufsize;
    }

    uint32_t now = millis();
    if ((now - this->last_progress_ > 1000) or (this->bytes_written_ == this->firmware_bin_length_)) {
      this->last_progress_ = now;
      float percentage = this->bytes_written_ * 100.0f / this->firmware_bin_length_;
      ESP_LOGD(TAG, "Progress: %0.1f%%", percentage);
#ifdef USE_VOICE_KIT_STATE_CALLBACK
      this->state_callback_.call(DFU_IN_PROGRESS, percentage, UPDATE_IN_PROGRESS);
#endif
    }
    return UPDATE_IN_PROGRESS;
  } else {  // writing the main payload is done; work out what to do next
    switch (this->dfu_update_status_) {
      case UPDATE_IN_PROGRESS:
        if (!this->dfu_check_if_ready_()) {
          return UPDATE_IN_PROGRESS;
        }
        memset(&dfu_dnload_req[3], 0, MAX_XFER + 2);
        // send empty download request to conclude DFU download
        error_code = this->write(dfu_dnload_req, sizeof(dfu_dnload_req) - 1);
        if (error_code != i2c::ERROR_OK) {
          ESP_LOGE(TAG, "Final DFU download request failed");
          this->failure_reason_ = LOG_STR("XMOS update: I2C write of the last block failed");
          return UPDATE_COMMUNICATION_ERROR;
        }
        return UPDATE_REBOOT_PENDING;

      case UPDATE_REBOOT_PENDING:
        if (!this->dfu_check_if_ready_()) {
          return UPDATE_REBOOT_PENDING;
        }
        ESP_LOGI(TAG, "Done in %.0f seconds -- rebooting XMOS SoC...",
                 float(millis() - this->update_start_time_) / 1000);
        if (!this->dfu_reboot_()) {
          this->failure_reason_ = LOG_STR("XMOS update: reboot command failed");
          return UPDATE_COMMUNICATION_ERROR;
        }
        // The chip starts the new firmware with the AGC defaults
        this->agc_adapt_ = true;
        this->agc_loss_control_ = false;
        this->last_progress_ = millis();
        return UPDATE_VERIFY_NEW_VERSION;

      case UPDATE_VERIFY_NEW_VERSION:
        if (millis() > this->last_progress_ + 200) {
          this->last_progress_ = millis();
          if (!this->dfu_get_version_()) {
            return this->dfu_wait_for_new_version_(LOG_STR("XMOS update: no answer for 10 s after the reboot"));
          }
        } else {
          return UPDATE_VERIFY_NEW_VERSION;
        }
        if (!this->versions_match_()) {
          return this->dfu_wait_for_new_version_(
              LOG_STR("XMOS update: the chip reports another version after the reboot"));
        }
        ESP_LOGI(TAG, "Update complete");
        this->update_attempts_ = 0;
#ifdef USE_VOICE_KIT_STATE_CALLBACK
        this->state_callback_.call(DFU_COMPLETE, 100.0f, UPDATE_OK);
#endif
        this->write_pipeline_stages();
        return UPDATE_OK;

      default:
        ESP_LOGW(TAG, "Unknown state");
        return UPDATE_BAD_STATE;
    }
  }
  return UPDATE_BAD_STATE;
}

VoiceKitUpdaterStatus VoiceKit::dfu_wait_for_new_version_(const LogString *reason) {
  // The last ready state is from just before the reboot command
  if (millis() - this->last_ready_ < DFU_REBOOT_TIMEOUT_MS) {
    return UPDATE_VERIFY_NEW_VERSION;
  }
  ESP_LOGE(TAG, "Update failed");
  this->failure_reason_ = reason;
  return UPDATE_FAILED;
}

uint32_t VoiceKit::load_buf_(uint8_t *buf, const uint8_t max_len, const uint32_t offset) {
  if (offset >= this->firmware_bin_length_) {
    ESP_LOGE(TAG, "Invalid offset");
    return 0;
  }

  uint32_t buf_len = this->firmware_bin_length_ - offset;
  if (buf_len > max_len) {
    buf_len = max_len;
  }

  memcpy(buf, &this->firmware_bin_[offset], buf_len);
  return buf_len;
}

bool VoiceKit::version_read_() {
  return this->firmware_version_major_ || this->firmware_version_minor_ || this->firmware_version_patch_;
}

bool VoiceKit::versions_match_() {
  return this->firmware_bin_version_major_ == this->firmware_version_major_ &&
         this->firmware_bin_version_minor_ == this->firmware_version_minor_ &&
         this->firmware_bin_version_patch_ == this->firmware_version_patch_;
}

bool VoiceKit::dfu_get_status_() {
  const uint8_t status_req[] = {DFU_CONTROLLER_SERVICER_RESID,
                                DFU_CONTROLLER_SERVICER_RESID_DFU_GETSTATUS | DFU_COMMAND_READ_BIT, 6};
  uint8_t status_resp[6];

  auto error_code = this->write(status_req, sizeof(status_req));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Request status failed");
    return false;
  }

  error_code = this->read(status_resp, sizeof(status_resp));
  if (error_code != i2c::ERROR_OK || status_resp[0] != CTRL_DONE) {
    ESP_LOGE(TAG, "Read status failed");
    return false;
  }
  this->status_last_read_ms_ = millis();
  this->dfu_status_next_req_delay_ = encode_uint24(status_resp[4], status_resp[3], status_resp[2]);
  this->dfu_state_ = status_resp[5];
  this->dfu_status_ = status_resp[1];
  ESP_LOGVV(TAG, "status_resp: %u %u - %ums", status_resp[1], status_resp[5], this->dfu_status_next_req_delay_);
  return true;
}

bool VoiceKit::dfu_get_version_() {
  const uint8_t version_req[] = {DFU_CONTROLLER_SERVICER_RESID,
                                 DFU_CONTROLLER_SERVICER_RESID_DFU_GETVERSION | DFU_COMMAND_READ_BIT, 4};
  uint8_t version_resp[4];

  auto error_code = this->write(version_req, sizeof(version_req));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGW(TAG, "Request version failed");
    return false;
  }

  error_code = this->read(version_resp, sizeof(version_resp));
  if (error_code != i2c::ERROR_OK || version_resp[0] != CTRL_DONE) {
    ESP_LOGW(TAG, "Read version failed");
    return false;
  }

  ESP_LOGI(TAG, "DFU version: %u.%u.%u", version_resp[1], version_resp[2], version_resp[3]);
  this->firmware_version_major_ = version_resp[1];
  this->firmware_version_minor_ = version_resp[2];
  this->firmware_version_patch_ = version_resp[3];

  return true;
}

bool VoiceKit::dfu_reboot_() {
  const uint8_t reboot_req[] = {DFU_CONTROLLER_SERVICER_RESID, DFU_CONTROLLER_SERVICER_RESID_DFU_REBOOT, 1, 0};

  auto error_code = this->write(reboot_req, sizeof(reboot_req));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "Reboot request failed");
    return false;
  }
  return true;
}

bool VoiceKit::dfu_set_alternate_() {
  const uint8_t setalternate_req[] = {DFU_CONTROLLER_SERVICER_RESID, DFU_CONTROLLER_SERVICER_RESID_DFU_SETALTERNATE, 1,
                                      DFU_INT_ALTERNATE_UPGRADE};  // resid, cmd_id, payload length, payload data

  auto error_code = this->write(setalternate_req, sizeof(setalternate_req));
  if (error_code != i2c::ERROR_OK) {
    ESP_LOGE(TAG, "SetAlternate request failed");
    return false;
  }
  return true;
}

bool VoiceKit::dfu_check_if_ready_() {
  // millis() counts whole milliseconds. One more than the delay that the chip asked for makes sure that the full
  // delay has passed: the chip goes to its error state on an early status request.
  if (millis() - this->status_last_read_ms_ > this->dfu_status_next_req_delay_) {
    if (!this->dfu_get_status_()) {
      return false;
    }
    ESP_LOGVV(TAG, "DFU state: %u, status: %u, delay: %" PRIu32, this->dfu_state_, this->dfu_status_,
              this->dfu_status_next_req_delay_);

    if ((this->dfu_state_ == DFU_INT_DFU_IDLE) || (this->dfu_state_ == DFU_INT_DFU_DNLOAD_IDLE) ||
        (this->dfu_state_ == DFU_INT_DFU_MANIFEST_WAIT_RESET)) {
      this->last_ready_ = millis();
      return true;
    }
  }
  return false;
}

}  // namespace voice_kit
}  // namespace esphome
