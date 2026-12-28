#include "ryse_shade.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#ifdef USE_ESP32

#include <cmath>
#include <cstdio>

namespace esphome {
namespace ryse_shade {

static const char *const TAG = "ryse_shade";

// RYSE GATT layout (same as the official RYSE integration / ryseble library)
static const char *const SERVICE_UUID_STR = "a72f2800-b0bd-498b-b4cd-4a3901388238";
static const char *const RX_UUID_STR = "a72f2801-b0bd-498b-b4cd-4a3901388238";  // read / notify
static const char *const TX_UUID_STR = "a72f2802-b0bd-498b-b4cd-4a3901388238";  // write

// Packet bytes
static const uint8_t PKT_HEADER = 0xF5;
static const uint8_t REPORT_POSITION = 0x07;
static const uint8_t REPORT_USER_TARGET = 0x18;
static const uint8_t REPORT_DEVICE = 0x08;        // first reply to the device-info request (MAC etc.)
static const uint8_t REPORT_FIRMWARE = 0x12;      // length-prefixed ASCII, e.g. "3.6.2" (what the RYSE app shows)
static const uint8_t REPORT_FIRMWARE_AUX = 0x13;  // second version string (purpose unknown, logged only)

static const uint32_t MOTION_WATCHDOG_MS = 60000;
// The shade's first report after a command has been seen up to ~6 s late, so wait a bit longer.
static const uint32_t COMMAND_ACK_TIMEOUT_MS = 8000;
static const uint8_t COMMAND_MAX_RESENDS = 1;
static const uint32_t INFO_TIMEOUT_MS = 5000;
static const uint8_t INFO_MAX_ATTEMPTS = 3;

using namespace esphome::cover;

void RyseShade::setup() {
  auto restore = this->restore_state_();
  if (restore.has_value()) {
    restore->apply(this);
  } else {
    this->position = COVER_OPEN;
  }
  this->current_operation = COVER_OPERATION_IDLE;
}

void RyseShade::dump_config() {
  LOG_COVER("", "RYSE SmartShade", this);
  ESP_LOGCONFIG(TAG, "  Invert position: %s", this->invert_position_ ? "YES" : "NO");
  ESP_LOGCONFIG(TAG, "  Pairing timeout: %u ms", (unsigned) this->pairing_timeout_ms_);
  ESP_LOGCONFIG(TAG, "  Retry delay: %u ms", (unsigned) this->retry_delay_ms_);
  ESP_LOGCONFIG(TAG, "  Closed threshold: %u%%", (unsigned) this->closed_threshold_pct_);
}

CoverTraits RyseShade::get_traits() {
  auto traits = CoverTraits();
  traits.set_supports_position(true);
  traits.set_supports_stop(true);
  traits.set_supports_tilt(false);
  traits.set_supports_toggle(false);
  traits.set_is_assumed_state(false);
  return traits;
}

// ---------------------------------------------------------------------------
// Main loop: retries, pairing watchdog, queued commands, motion watchdog
// ---------------------------------------------------------------------------
void RyseShade::loop() {
  const uint32_t now = millis();

  if (this->user_disabled_)
    return;

  if (this->retry_pending_) {
    this->retry_pending_ = false;
    // Disabling the client closes the link and stops reconnects until we re-enable it.
    this->parent_->set_enabled(false);
    this->backoff_until_ms_ = now + this->retry_delay_ms_;
    this->backoff_active_ = true;
    return;
  }

  if (this->backoff_active_ && (int32_t) (now - this->backoff_until_ms_) >= 0) {
    this->backoff_active_ = false;
    ESP_LOGI(TAG, "[%s] Retrying connection", this->addr_());
    this->parent_->set_enabled(true);
  }

  if (this->link_up_ && !this->ready_ && this->pairing_timeout_ms_ > 0 &&
      now - this->connect_ms_ > this->pairing_timeout_ms_) {
    this->schedule_retry_("pairing/encryption did not finish in time");
    return;
  }

  if (this->ready_ && this->pending_raw_.has_value()) {
    uint8_t raw = *this->pending_raw_;
    this->pending_raw_.reset();
    ESP_LOGI(TAG, "[%s] Sending queued position %u", this->addr_(), raw);
    this->send_position_(raw);
  }

  if (this->ready_ && this->info_step_ != INFO_IDLE && (int32_t) (now - this->info_deadline_ms_) >= 0) {
    if (this->info_attempts_ < INFO_MAX_ATTEMPTS) {
      ESP_LOGD(TAG, "[%s] No device-info reply yet; asking again", this->addr_());
      this->start_info_();
    } else {
      ESP_LOGW(TAG, "[%s] Shade did not answer the device-info request after %u attempts; will try later",
               this->addr_(), (unsigned) INFO_MAX_ATTEMPTS);
      this->info_step_ = INFO_IDLE;
      this->battery_due_ms_ = now + 10 * 60 * 1000;
    }
  }

  // Periodic battery check while connected (the first one runs with the start-up requests)
  if (this->ready_ && this->battery_sensor_ != nullptr && this->info_step_ == INFO_IDLE && !this->start_read_pending_ &&
      this->current_operation == COVER_OPERATION_IDLE && (int32_t) (now - this->battery_due_ms_) >= 0) {
    this->battery_due_ms_ = now + this->battery_interval_ms_;
    this->info_attempts_ = 0;
    this->start_info_();
  }

  // A move was sent but the shade hasn't confirmed it is moving: resend once, then give up.
  if (this->awaiting_ack_ && this->ready_ && this->target_raw_.has_value() &&
      now - this->cmd_sent_ms_ > COMMAND_ACK_TIMEOUT_MS) {
    if (this->cmd_resends_ < COMMAND_MAX_RESENDS) {
      this->cmd_resends_++;
      ESP_LOGW(TAG, "[%s] No motion report %u ms after command; resending position %u", this->addr_(),
               (unsigned) COMMAND_ACK_TIMEOUT_MS, *this->target_raw_);
      this->cmd_sent_ms_ = now;
      this->last_activity_ms_ = now;
      this->send_position_(*this->target_raw_);
    } else {
      ESP_LOGW(TAG, "[%s] Shade did not act on position %u; marking idle", this->addr_(), *this->target_raw_);
      this->awaiting_ack_ = false;
      this->target_raw_.reset();
      this->current_operation = COVER_OPERATION_IDLE;
      this->publish_state();
      this->request_position();
    }
  }

  if (this->current_operation != COVER_OPERATION_IDLE && now - this->last_activity_ms_ > MOTION_WATCHDOG_MS) {
    ESP_LOGD(TAG, "[%s] No movement report for a while, marking idle", this->addr_());
    this->current_operation = COVER_OPERATION_IDLE;
    this->target_raw_.reset();
    this->publish_state();
    if (this->ready_)
      this->request_position();
  }
}

// ---------------------------------------------------------------------------
// Cover control
// ---------------------------------------------------------------------------
void RyseShade::control(const CoverCall &call) {
  optional<uint8_t> raw{};
  bool stop = false;

  if (call.get_stop()) {
    // RYSE has no stop command: re-sending the current position halts the motor.
    raw = this->last_raw_.has_value() ? *this->last_raw_ : this->to_raw_(this->position);
    stop = true;
  }
  auto pos = call.get_position();
  if (pos.has_value()) {
    raw = this->to_raw_(*pos);
    stop = false;
  }
  if (!raw.has_value())
    return;

  this->last_activity_ms_ = millis();

  if (!this->ready_) {
    ESP_LOGW(TAG, "[%s] Not connected yet; position %u queued", this->addr_(), *raw);
    this->pending_raw_ = raw;
    return;
  }

  if (!this->send_position_(*raw))
    return;

  this->awaiting_ack_ = !stop;
  this->cmd_sent_ms_ = millis();
  this->cmd_resends_ = 0;

  if (stop) {
    this->target_raw_.reset();
    this->current_operation = COVER_OPERATION_IDLE;
  } else {
    this->target_raw_ = raw;
    float target = this->from_raw_(*raw);
    if (target > this->position + 0.005f) {
      this->current_operation = COVER_OPERATION_OPENING;
    } else if (target < this->position - 0.005f) {
      this->current_operation = COVER_OPERATION_CLOSING;
    } else {
      this->current_operation = COVER_OPERATION_IDLE;
    }
  }
  this->publish_state(false);
}

// ---------------------------------------------------------------------------
// GATT client events
// ---------------------------------------------------------------------------
void RyseShade::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                    esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_CONNECT_EVT: {
      if (!this->parent_->check_addr(param->connect.remote_bda))
        break;
      this->reset_session_();
      this->link_up_ = true;
      this->connect_ms_ = millis();
      ESP_LOGI(TAG, "[%s] Connected; requesting encryption (bonds on first pairing)", this->addr_());
      esp_err_t err = this->parent_->pair();
      if (err != ESP_OK) {
        ESP_LOGW(TAG, "[%s] esp_ble_set_encryption failed: %d", this->addr_(), err);
      }
      break;
    }

    case ESP_GATTC_SEARCH_CMPL_EVT: {
      this->search_done_ = true;
      if (param->search_cmpl.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "[%s] Service discovery finished with status %d", this->addr_(), param->search_cmpl.status);
      }
      auto service = espbt::ESPBTUUID::from_raw(SERVICE_UUID_STR);
      auto *rx = this->parent_->get_characteristic(service, espbt::ESPBTUUID::from_raw(RX_UUID_STR));
      auto *tx = this->parent_->get_characteristic(service, espbt::ESPBTUUID::from_raw(TX_UUID_STR));
      if (rx == nullptr || tx == nullptr) {
        ESP_LOGW(TAG, "[%s] RYSE service not visible yet (it may be hidden until the link is encrypted)",
                 this->addr_());
        if (this->encrypted_) {
          // Bond is stored now; a fresh connection encrypts first and should see the service.
          this->schedule_retry_("service missing after encryption");
        }
        break;
      }

      this->rx_handle_ = rx->handle;
      this->tx_handle_ = tx->handle;
      this->tx_write_type_ =
          (tx->properties & ESP_GATT_CHAR_PROP_BIT_WRITE) ? ESP_GATT_WRITE_TYPE_RSP : ESP_GATT_WRITE_TYPE_NO_RSP;
      this->notify_value_ = (rx->properties & ESP_GATT_CHAR_PROP_BIT_NOTIFY) ? 1 : 2;
      auto *cccd = this->parent_->get_config_descriptor(rx->handle);
      this->cccd_handle_ = cccd != nullptr ? cccd->handle : 0;
      this->handles_ready_ = true;

      ESP_LOGD(TAG, "[%s] Handles: rx=0x%04x tx=0x%04x cccd=0x%04x", this->addr_(), this->rx_handle_,
               this->tx_handle_, this->cccd_handle_);

      esp_err_t err = this->parent_->register_for_notify(this->rx_handle_);
      if (err != ESP_OK) {
        ESP_LOGW(TAG, "[%s] register_for_notify failed: %d", this->addr_(), err);
        // No REG_FOR_NOTIFY event will arrive; we already hold every handle we need.
        this->node_state = espbt::ClientState::ESTABLISHED;
      }
      this->try_start_session_();
      break;
    }

    case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
      if (param->reg_for_notify.handle == this->rx_handle_) {
        // Handles are cached locally, so the parent may now free its service cache.
        this->node_state = espbt::ClientState::ESTABLISHED;
      }
      break;
    }

    case ESP_GATTC_WRITE_DESCR_EVT: {
      if (this->cccd_handle_ == 0 || param->write.handle != this->cccd_handle_)
        break;
      if (param->write.status == ESP_GATT_OK) {
        ESP_LOGD(TAG, "[%s] Notifications enabled", this->addr_());
      } else if (this->ready_) {
        ESP_LOGW(TAG, "[%s] Enabling notifications failed, status=0x%02x", this->addr_(), param->write.status);
      }
      if (this->ready_ && !this->state_read_sent_) {
        // Next step of the session start: read the current state. (The BLE client also writes the CCCD
        // itself, so this event can arrive twice; read only once.)
        this->state_read_sent_ = true;
        this->start_read_pending_ = true;
        this->read_rx_();
      }
      break;
    }

    case ESP_GATTC_READ_CHAR_EVT: {
      if (param->read.handle != this->rx_handle_)
        break;
      if (param->read.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "[%s] Reading state failed, status=0x%02x", this->addr_(), param->read.status);
      } else {
        this->handle_rx_(param->read.value, param->read.value_len);
      }
      if (this->ready_ && this->start_read_pending_) {
        this->start_read_pending_ = false;
        this->request_position();
        // Once per boot: read the firmware version. The first step is sent when the position request's
        // write completes (WRITE_CHAR_EVT), since the BLE stack takes one request at a time.
        if (this->needs_info_()) {
          this->info_attempts_ = 0;
          this->info_step_ = INFO_SEND_HELLO;
          this->info_deadline_ms_ = millis() + INFO_TIMEOUT_MS;
        }
      }
      break;
    }

    case ESP_GATTC_WRITE_CHAR_EVT: {
      if (param->write.handle != this->tx_handle_)
        break;
      if (param->write.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "[%s] Command write failed, status=0x%02x%s", this->addr_(), param->write.status,
                 param->write.status == ESP_GATT_INSUF_AUTHENTICATION ? " (insufficient authentication)" : "");
      }
      if (!this->ready_)
        break;
      if (this->info_step_ == INFO_SEND_HELLO) {
        this->start_info_();
      } else if (this->info_step_ == INFO_SEND_REQUEST) {
        static const uint8_t REQ[] = {PKT_HEADER, 0x02, 0x01, 0x04, 0x05};
        this->info_step_ = INFO_WAIT_REPLY;
        this->info_deadline_ms_ = millis() + INFO_TIMEOUT_MS;
        this->write_tx_(REQ, sizeof(REQ));
      }
      break;
    }

    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.handle == this->rx_handle_)
        this->handle_rx_(param->notify.value, param->notify.value_len);
      break;
    }

    case ESP_GATTC_DISCONNECT_EVT: {
      if (!this->parent_->check_addr(param->disconnect.remote_bda))
        break;
      ESP_LOGI(TAG, "[%s] Disconnected (reason 0x%02x)", this->addr_(), param->disconnect.reason);
      this->reset_session_();
      if (this->current_operation != COVER_OPERATION_IDLE) {
        this->current_operation = COVER_OPERATION_IDLE;
        this->publish_state(false);
      }
      break;
    }

    default:
      break;
  }
}

// ---------------------------------------------------------------------------
// GAP events: pairing / encryption result
// ---------------------------------------------------------------------------
void RyseShade::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  if (event != ESP_GAP_BLE_AUTH_CMPL_EVT)
    return;
  if (!this->parent_->check_addr(param->ble_security.auth_cmpl.bd_addr))
    return;

  if (!param->ble_security.auth_cmpl.success) {
    ESP_LOGW(TAG,
             "[%s] Pairing/encryption FAILED (reason 0x%02x). If this ESP32 has not bonded with the shade yet, "
             "press PAIR on the shade; it will retry automatically. If it was bonded before, the shade may have "
             "forgotten it: press 'Forget pairing', then PAIR on the shade.",
             this->addr_(), param->ble_security.auth_cmpl.fail_reason);
    this->schedule_retry_("pairing failed");
    return;
  }

  this->encrypted_ = true;
  ESP_LOGI(TAG, "[%s] Link encrypted and bonded (auth mode 0x%02x)", this->addr_(),
           param->ble_security.auth_cmpl.auth_mode);

  if (this->handles_ready_) {
    this->try_start_session_();
  } else if (this->search_done_) {
    this->schedule_retry_("service missing after encryption");
  }
  // Otherwise discovery is still running; SEARCH_CMPL will start the session.
}

// ---------------------------------------------------------------------------
// Session helpers
// ---------------------------------------------------------------------------
void RyseShade::reset_session_() {
  this->link_up_ = false;
  this->search_done_ = false;
  this->handles_ready_ = false;
  this->encrypted_ = false;
  this->ready_ = false;
  this->state_read_sent_ = false;
  this->start_read_pending_ = false;
  this->info_step_ = INFO_IDLE;
}

void RyseShade::try_start_session_() {
  if (!this->link_up_ || !this->encrypted_ || !this->handles_ready_ || this->ready_)
    return;
  this->ready_ = true;
  this->last_activity_ms_ = millis();
  ESP_LOGI(TAG, "[%s] Ready", this->addr_());

  if (this->cccd_handle_ != 0) {
    // Enable notifications now that the link is encrypted (an earlier unencrypted attempt may have been rejected).
    // WRITE_DESCR_EVT continues the start-up with a state read and a position request.
    esp_err_t err = esp_ble_gattc_write_char_descr((esp_gatt_if_t) this->parent_->get_gattc_if(),
                                                   this->parent_->get_conn_id(), this->cccd_handle_,
                                                   sizeof(this->notify_value_), (uint8_t *) &this->notify_value_,
                                                   ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
    if (err == ESP_OK)
      return;
    ESP_LOGW(TAG, "[%s] Could not write notification descriptor: %d", this->addr_(), err);
  } else {
    ESP_LOGW(TAG, "[%s] No notification descriptor found; position updates may be limited", this->addr_());
  }
  this->state_read_sent_ = true;
  this->start_read_pending_ = true;
  this->read_rx_();
}

void RyseShade::set_link_enabled(bool enabled) {
  if (enabled == !this->user_disabled_)
    return;
  this->user_disabled_ = !enabled;
  this->retry_pending_ = false;
  this->backoff_active_ = false;
  if (enabled) {
    ESP_LOGI(TAG, "[%s] BLE connection turned on; reconnecting", this->addr_());
    this->parent_->set_enabled(true);
  } else {
    ESP_LOGI(TAG, "[%s] BLE connection turned off; the shade is free for the phone app", this->addr_());
    this->pending_raw_.reset();
    this->reset_session_();
    this->parent_->set_enabled(false);
    if (this->current_operation != cover::COVER_OPERATION_IDLE) {
      this->current_operation = cover::COVER_OPERATION_IDLE;
      this->publish_state(false);
    }
  }
}

void RyseShade::schedule_retry_(const char *why) {
  if (this->retry_pending_ || this->backoff_active_ || this->user_disabled_)
    return;
  ESP_LOGW(TAG, "[%s] Dropping connection (%s); retrying in %u s", this->addr_(), why,
           (unsigned) (this->retry_delay_ms_ / 1000));
  this->reset_session_();
  this->retry_pending_ = true;
}

void RyseShade::request_position() {
  static const uint8_t PKT[] = {PKT_HEADER, 0x02, 0x01, 0x03, 0x04};
  this->write_tx_(PKT, sizeof(PKT));
}

void RyseShade::start_info_() {
  // Same sequence the RYSE app uses: 0x06 first (shade answers 0x11 with its model), then 0x04 on the
  // next WRITE_CHAR_EVT. The shade answers 0x04 with an 0x08 report, then sends 0x12 (firmware) once RX is read.
  static const uint8_t HELLO[] = {PKT_HEADER, 0x02, 0x01, 0x06, 0x07};
  this->info_attempts_++;
  ESP_LOGD(TAG, "[%s] Requesting device info (attempt %u)", this->addr_(), (unsigned) this->info_attempts_);
  this->info_step_ = INFO_SEND_REQUEST;
  this->info_deadline_ms_ = millis() + INFO_TIMEOUT_MS;
  if (!this->write_tx_(HELLO, sizeof(HELLO)))
    this->info_step_ = INFO_WAIT_REPLY;  // loop() asks again after the timeout
}

void RyseShade::read_rx_() {
  esp_err_t err = esp_ble_gattc_read_char((esp_gatt_if_t) this->parent_->get_gattc_if(),
                                          this->parent_->get_conn_id(), this->rx_handle_, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK)
    ESP_LOGW(TAG, "[%s] esp_ble_gattc_read_char failed: %d", this->addr_(), err);
}

bool RyseShade::send_position_(uint8_t raw) {
  if (raw > 100)
    raw = 100;
  const uint8_t pkt[] = {PKT_HEADER, 0x03, 0x01, 0x01, raw, (uint8_t) ((0x01 + 0x01 + raw) & 0xFF)};
  ESP_LOGI(TAG, "[%s] Set position: %u%% open", this->addr_(), (unsigned) (100 - raw));
  return this->write_tx_(pkt, sizeof(pkt));
}

bool RyseShade::write_tx_(const uint8_t *data, uint16_t len) {
  if (!this->ready_ || this->tx_handle_ == 0) {
    ESP_LOGW(TAG, "[%s] Not ready, command dropped", this->addr_());
    return false;
  }
  esp_err_t err = esp_ble_gattc_write_char((esp_gatt_if_t) this->parent_->get_gattc_if(),
                                           this->parent_->get_conn_id(), this->tx_handle_, len,
                                           const_cast<uint8_t *>(data), this->tx_write_type_, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "[%s] esp_ble_gattc_write_char failed: %d", this->addr_(), err);
    return false;
  }
  return true;
}

void RyseShade::handle_rx_(const uint8_t *data, uint16_t len) {
  char hex[3 * 20 + 1];
  size_t n = 0;
  for (uint16_t i = 0; i < len && i < 20; i++)
    n += snprintf(hex + n, sizeof(hex) - n, "%02X ", data[i]);
  hex[n > 0 ? n - 1 : 0] = '\0';
  ESP_LOGD(TAG, "[%s] RX (%u bytes): %s", this->addr_(), (unsigned) len, hex);

  if (len < 5 || data[0] != PKT_HEADER || data[2] != 0x01)
    return;
  if (data[3] == REPORT_USER_TARGET)
    return;
  if (data[3] == REPORT_DEVICE) {
    // F5 09 01 08 <battery %> <6-byte MAC> <checksum>
    const uint8_t pct = data[4];
    if (pct <= 100) {
      ESP_LOGI(TAG, "[%s] Battery: %u%%", this->addr_(), (unsigned) pct);
      if (this->battery_sensor_ != nullptr)
        this->battery_sensor_->publish_state(pct);
      this->battery_due_ms_ = millis() + this->battery_interval_ms_;
    } else {
      ESP_LOGW(TAG, "[%s] Unexpected battery value 0x%02X", this->addr_(), pct);
    }
    if (this->info_step_ == INFO_WAIT_REPLY) {
      if (this->firmware_sensor_ != nullptr && !this->firmware_read_) {
        this->info_step_ = INFO_WAIT_VERSION;
        this->info_deadline_ms_ = millis() + INFO_TIMEOUT_MS;
        this->read_rx_();
      } else {
        this->info_step_ = INFO_IDLE;
      }
    }
    return;
  }
  if (data[3] == REPORT_FIRMWARE || data[3] == REPORT_FIRMWARE_AUX) {
    // F5 <len> 01 <type> <n> <n ASCII chars> <checksum>
    const uint8_t n = data[4];
    if (n == 0 || n > 16 || 5u + n > len || data[1] < 3u + n) {
      ESP_LOGW(TAG, "[%s] Malformed version report", this->addr_());
      return;
    }
    std::string version((const char *) data + 5, n);
    if (data[3] == REPORT_FIRMWARE_AUX) {
      ESP_LOGD(TAG, "[%s] Secondary version: %s", this->addr_(), version.c_str());
      return;
    }
    ESP_LOGI(TAG, "[%s] Firmware version: %s", this->addr_(), version.c_str());
    if (this->firmware_sensor_ != nullptr)
      this->firmware_sensor_->publish_state(version);
    this->firmware_read_ = true;
    this->info_step_ = INFO_IDLE;
    return;
  }
  if (data[3] != REPORT_POSITION) {
    ESP_LOGV(TAG, "[%s] Ignoring report type 0x%02X", this->addr_(), data[3]);
    return;
  }

  const uint8_t raw = data[4];
  if (raw > 100) {
    ESP_LOGW(TAG, "[%s] Position out of range: %u", this->addr_(), raw);
    return;
  }

  this->last_activity_ms_ = millis();
  this->last_raw_ = raw;
  this->position = this->from_raw_(raw);

  // Treat "almost closed" as closed, so HA shows Closed instead of 1% open.
  // Compared in whole percent to avoid float rounding at the boundary.
  const unsigned open_pct = this->invert_position_ ? raw : 100u - raw;
  if (open_pct > 0 && open_pct < this->closed_threshold_pct_) {
    ESP_LOGD(TAG, "[%s] %u%% open is below the closed threshold; reporting closed", this->addr_(), open_pct);
    this->position = COVER_CLOSED;
  }

  // Byte 5 carries motion on longer reports (0 stopped, 1 opening, 2 closing).
  bool motion_known = false;
  if (len >= 6 && data[5] <= 2) {
    motion_known = true;
    if (data[5] == 1) {
      this->current_operation = this->invert_position_ ? COVER_OPERATION_CLOSING : COVER_OPERATION_OPENING;
    } else if (data[5] == 2) {
      this->current_operation = this->invert_position_ ? COVER_OPERATION_OPENING : COVER_OPERATION_CLOSING;
    } else {
      this->current_operation = COVER_OPERATION_IDLE;
    }
  }
  if (len >= 6 && data[5] > 2) {
    ESP_LOGD(TAG, "[%s] Unrecognised motion status 0x%02X (command may not have been accepted)", this->addr_(),
             data[5]);
  }
  // The shade has acted on the command once it reports motion, or it is already at the target.
  if (this->awaiting_ack_ &&
      ((motion_known && data[5] != 0) || (this->target_raw_.has_value() && *this->target_raw_ == raw))) {
    this->awaiting_ack_ = false;
  }
  if (!motion_known && this->target_raw_.has_value() && *this->target_raw_ == raw) {
    this->current_operation = COVER_OPERATION_IDLE;
  }
  // Status 0 (stopped) away from the target while a command is pending isn't final:
  // keep the optimistic direction until the ack timeout decides.
  if (this->awaiting_ack_ && motion_known && data[5] == 0 && this->target_raw_.has_value()) {
    this->current_operation = *this->target_raw_ < raw
                                  ? (this->invert_position_ ? COVER_OPERATION_CLOSING : COVER_OPERATION_OPENING)
                                  : (this->invert_position_ ? COVER_OPERATION_OPENING : COVER_OPERATION_CLOSING);
  }
  if (this->current_operation == COVER_OPERATION_IDLE)
    this->target_raw_.reset();

  // Only persist the position to flash once the shade has stopped.
  this->publish_state(this->current_operation == COVER_OPERATION_IDLE);
}

uint8_t RyseShade::to_raw_(float position) const {
  if (position < 0.0f)
    position = 0.0f;
  if (position > 1.0f)
    position = 1.0f;
  float p = this->invert_position_ ? position : 1.0f - position;  // shade: 0 = open, 100 = closed
  return (uint8_t) lroundf(p * 100.0f);
}

float RyseShade::from_raw_(uint8_t raw) const {
  float p = raw / 100.0f;
  return this->invert_position_ ? p : 1.0f - p;
}

}  // namespace ryse_shade
}  // namespace esphome

#endif  // USE_ESP32
