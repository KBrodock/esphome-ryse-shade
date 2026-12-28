#pragma once

#include "esphome/core/component.h"
#include "esphome/core/optional.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/components/cover/cover.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/sensor/sensor.h"

#ifdef USE_ESP32

#include <esp_gap_ble_api.h>
#include <esp_gattc_api.h>

namespace esphome {
namespace ryse_shade {

namespace espbt = esphome::esp32_ble_tracker;

/// RYSE SmartShade driven directly by the ESP32 over an encrypted, bonded BLE link.
///
/// Flow per connection:
///   CONNECT      -> ask the stack to encrypt (pairs + bonds the first time, reuses the bond after)
///   SEARCH_CMPL  -> cache RX/TX/CCCD handles, register for notifications
///   AUTH_CMPL ok -> enable notifications on the encrypted link, read state, ask for position
///   AUTH failed / timeout -> drop the link, back off, retry (press PAIR on the shade to bond)
class RyseShade : public cover::Cover, public ble_client::BLEClientNode, public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;
  void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) override;
  cover::CoverTraits get_traits() override;

  void set_invert_position(bool invert) { this->invert_position_ = invert; }
  void set_pairing_timeout(uint32_t ms) { this->pairing_timeout_ms_ = ms; }
  void set_retry_delay(uint32_t ms) { this->retry_delay_ms_ = ms; }
  void set_closed_threshold(uint8_t pct) { this->closed_threshold_pct_ = pct; }
  void set_firmware_sensor(text_sensor::TextSensor *sens) { this->firmware_sensor_ = sens; }
  void set_battery_sensor(sensor::Sensor *sens) { this->battery_sensor_ = sens; }
  void set_battery_interval(uint32_t ms) { this->battery_interval_ms_ = ms; }

  /// Turn the BLE connection on or off (off frees the shade for the phone app, e.g. firmware updates).
  void set_link_enabled(bool enabled);
  bool is_link_enabled() const { return !this->user_disabled_; }

  /// True once the link is encrypted and the shade's characteristics are usable.
  bool is_ready() const { return this->ready_; }
  /// Ask the shade to report its current position (answer arrives as a notification).
  void request_position();

 protected:
  void control(const cover::CoverCall &call) override;

  void reset_session_();
  void try_start_session_();
  void schedule_retry_(const char *why);
  bool write_tx_(const uint8_t *data, uint16_t len);
  bool send_position_(uint8_t raw);
  void start_info_();
  void read_rx_();
  void handle_rx_(const uint8_t *data, uint16_t len);
  uint8_t to_raw_(float position) const;
  float from_raw_(uint8_t raw) const;
  const char *addr_() { return this->parent_->address_str(); }

  // Configuration
  bool invert_position_{false};
  uint32_t pairing_timeout_ms_{30000};
  uint32_t retry_delay_ms_{10000};
  uint8_t closed_threshold_pct_{0};  // < this % open is reported as closed (0 = off)

  // GATT handles (kept after the parent releases its service cache)
  uint16_t rx_handle_{0};
  uint16_t tx_handle_{0};
  uint16_t cccd_handle_{0};
  uint16_t notify_value_{1};
  esp_gatt_write_type_t tx_write_type_{ESP_GATT_WRITE_TYPE_RSP};
  text_sensor::TextSensor *firmware_sensor_{nullptr};
  bool firmware_read_{false};
  // Battery %: the value byte of the shade's 0x08 reply to the 0x04 device-info request
  sensor::Sensor *battery_sensor_{nullptr};
  uint32_t battery_interval_ms_{6 * 60 * 60 * 1000};
  uint32_t battery_due_ms_{0};
  bool needs_info_() const {
    return (this->firmware_sensor_ != nullptr && !this->firmware_read_) || this->battery_sensor_ != nullptr;
  }
  // Firmware read, mirroring the phone app: 0x06 (hello) -> 0x04 (device info) -> after the shade's
  // 0x08 reply, read RX; the shade only then sends the 0x12 version report.
  enum InfoStep : uint8_t { INFO_IDLE, INFO_SEND_HELLO, INFO_SEND_REQUEST, INFO_WAIT_REPLY, INFO_WAIT_VERSION };
  InfoStep info_step_{INFO_IDLE};
  uint32_t info_deadline_ms_{0};
  uint8_t info_attempts_{0};
  bool user_disabled_{false};

  // Session state
  bool link_up_{false};
  bool search_done_{false};
  bool handles_ready_{false};
  bool encrypted_{false};
  bool ready_{false};
  bool state_read_sent_{false};     // initial RX read issued this session
  bool start_read_pending_{false};  // that read has not completed yet
  bool retry_pending_{false};
  uint32_t connect_ms_{0};
  uint32_t backoff_until_ms_{0};
  bool backoff_active_{false};
  uint32_t last_activity_ms_{0};

  // Shade state, in the shade's own scale (0 = fully open, 100 = fully closed)
  optional<uint8_t> last_raw_{};
  optional<uint8_t> target_raw_{};
  // Command acknowledgement: set when a move is sent, cleared when the shade reports motion
  // (or arrival). If nothing arrives in time the command is resent once, then given up.
  bool awaiting_ack_{false};
  uint32_t cmd_sent_ms_{0};
  uint8_t cmd_resends_{0};
  optional<uint8_t> pending_raw_{};
};

}  // namespace ryse_shade
}  // namespace esphome

#endif  // USE_ESP32
