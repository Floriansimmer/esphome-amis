#include "amis.h"
#include "esphome/core/log.h"
#include "mbedtls/aes.h"

// ---------------------------------------------------------------------------
// M-Bus data record decoding (EN 13757-3)
// ---------------------------------------------------------------------------
// The decrypted payload is a sequence of records, each consisting of:
//
//   DIF  [DIFE...]  VIF  [VIFE...]  DATA
//
//   DIF  (Data Information Field): the low nibble encodes the length of the
//        following data field, bit 0x80 marks that DIFE bytes follow.
//   DIFE (DIF extension bytes): repeated while bit 0x80 is set; only the
//        final extension byte is significant.
//   VIF  (Value Information Field): defines unit/quantity of the value,
//        bit 0x80 marks that VIFE bytes follow.
//   VIFE (VIF extension bytes): same chaining as DIFE.
//
// Only the VIF/VIFE combinations the AMIS meter actually sends are decoded,
// all other records are skipped based on their length.
//
// The parsing is modeled after the VZLogger OMS implementation:
// https://github.com/volkszaehler/vzlogger/blob/master/src/protocols/MeterOMS.cpp

// VIF codes used by the meter
const uint8_t VIF_TIME = 0x6D;       // date and time
const uint8_t VIF_ENERGY_POS = 0x03; // active energy, import  -> OBIS 1.8.0
const uint8_t VIF_ENERGY_NEG = 0x83; // active energy, export  -> OBIS 2.8.0
const uint8_t VIF_REACTIVE = 0xFB;   // reactive energy/power  -> OBIS 3.8.x / 4.8.x / 3.7.x / 4.7.x
const uint8_t VIF_POWER_POS = 0x2B;  // active power, import   -> OBIS 1.7.0
const uint8_t VIF_POWER_NEG = 0xAB;  // active power, export   -> OBIS 2.7.0

const uint8_t DIF_EXTENSION = 0x80; // more DIF/VIF extension bytes follow
const uint8_t VIF_VARIABLE_LENGTH = 0x7C; // variable length VIF (unsupported)

// Data length (bytes) for each DIF low-nibble value; 0xFF marks the
// variable-length encoding which is not supported here.
const uint8_t DIF_DATA_LEN[16] = {
  // 0x0  0x1  0x2  0x3  0x4  0x5  0x6  0x7
      0,   1,   2,   3,   4,   4,   6,   8,
  // 0x8  0x9  0xA  0xB  0xC  0xD  0xE  0xF
      0,   1,   2,   3,   4, 0xFF,  6,   8,
};

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

// Converts one hex character to its 4 bit value, or -1 when invalid.
static int hex_nibble(char c)
{
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
  return -1;
}

// Converts a 32 character hex string to 16 bytes. Returns false when the
// input is not exactly 32 hex characters.
static bool hex_to_bytes(const std::string &hex, uint8_t *bytes)
{
  if (hex.length() != 32)
    return false;

  for (int i = 0; i < 16; ++i)
  {
    int hi = hex_nibble(hex[i * 2]);
    int lo = hex_nibble(hex[i * 2 + 1]);
    if (hi < 0 || lo < 0)
      return false;
    bytes[i] = (uint8_t)((hi << 4) | lo);
  }
  return true;
}

namespace esphome
{
  namespace amis
  {

    void amis::AMISComponent::setup()
    {
      ESP_LOGI(TAG, "AMIS smart meter component v%s started", AMIS_VERSION);
    }

    void amis::AMISComponent::set_power_grid_key(const std::string &power_grid_key)
    {
      if (!hex_to_bytes(power_grid_key, this->key))
        ESP_LOGE(TAG, "power_grid_key must be exactly 32 hex characters");
    }

    // -----------------------------------------------------------------------
    // Telegram receive
    // -----------------------------------------------------------------------

    void amis::AMISComponent::reset_telegram()
    {
      this->ack_found = false;
      this->header_found = false;
      this->receive_buffer_index = 0;
      this->last_read_time = 0;
      this->expect_frame_length = 0;
    }

    bool amis::AMISComponent::receive_timeout_reached()
    {
      return millis() - this->last_read_time > this->receive_timeout;
    }

    bool amis::AMISComponent::available_within_timeout()
    {
      // Data are available for reading on the UART bus?
      // Then we can start reading right away.
      if (this->available())
      {
        this->last_read_time = millis();
        return true;
      }
      // When we're not in the process of reading a telegram, then there is
      // no need to actively wait for new data to come in.
      if (!this->header_found || !this->ack_found)
      {
        return false;
      }
      // A telegram is being read. The smart meter might not deliver a telegram
      // in one go, but instead send it in chunks with small pauses in between.
      // When the UART RX buffer cannot hold a full telegram, then make sure
      // that the UART read buffer does not overflow while other components
      // perform their work in their loop. Do this by not returning control to
      // the main loop, until the read timeout is reached.
      if (this->parent_->get_rx_buffer_size() < MAX_TELEGRAM_LENGTH)
      {
        while (!this->receive_timeout_reached())
        {
          delay(5);
          if (this->available())
          {
            this->last_read_time = millis();
            return true;
          }
        }
      }
      // No new data has come in during the read timeout? Then stop reading the
      // telegram and start waiting for the next one to arrive.
      if (this->receive_timeout_reached())
      {
        ESP_LOGW(TAG, "Timeout while reading data for telegram");
        this->set_amis_online(false);
        this->reset_telegram();
      }
      return false;
    }

    void amis::AMISComponent::set_amis_online(bool state)
    {
      if (state != this->amis_online)
      {
        this->amis_online = state;
        if (this->amis_online_sensor != nullptr)
          this->amis_online_sensor->publish_state(state);
        ESP_LOGD(TAG, "AMIS %s", state ? "online" : "offline");
      }
    }

    // Debug helper: prints a byte array as hex digits. Not used in normal
    // operation, kept for diagnosing raw telegram traffic.
    void amis::AMISComponent::log_packet(const uint8_t *array, size_t length)
    {
      static const char HEX_DIGITS[] = "0123456789ABCDEF";

      const size_t max_bytes = length > MAX_LOG_PACKET_BYTES ? MAX_LOG_PACKET_BYTES : length;
      char buffer[MAX_LOG_PACKET_BYTES * 3];
      size_t n = 0;
      for (size_t i = 0; i < max_bytes; ++i)
      {
        buffer[n++] = HEX_DIGITS[array[i] >> 4];
        buffer[n++] = HEX_DIGITS[array[i] & 0x0F];
        buffer[n++] = ' ';
      }
      ESP_LOGV(TAG, "packet: %.*s", (int)n, buffer);
    }

    void amis::AMISComponent::dump_config()
    {
      // Nothing to report beyond what setup() logs.
    }

    void amis::AMISComponent::loop()
    {
      while (this->available_within_timeout())
      {
        int c = this->read();
        if (c < 0)
          break; // no byte available despite available(),
                 // stop reading and return control to the main loop
        ESP_LOGV(TAG, "Byte: %x", c);
        ESP_LOGV(TAG, "ack found: %d header found: %d", this->ack_found, this->header_found);

        // Find the start of a new telegram. The meter starts each exchange
        // with an acknowledge frame (0x10..) and the encrypted telegrams
        // itself (0x68..).
        if (!this->ack_found && !this->header_found)
        {
          if (c != 0x10 && c != 0x68)
            continue; // ignore everything else and keep looking

          this->reset_telegram();
          this->ack_found = (c == 0x10);
          this->header_found = (c == 0x68);
          ESP_LOGD(TAG, "Start byte 0x%02X found", c);
        }

        // Guard against receive buffer overflow.
        if (this->receive_buffer_index >= MAX_TELEGRAM_LENGTH)
        {
          ESP_LOGE(TAG, "Telegram exceeds the receive buffer (%d bytes)", MAX_TELEGRAM_LENGTH);
          this->reset_telegram();
          return;
        }

        // Store the byte.
        this->receive_buffer[this->receive_buffer_index] = (uint8_t)c;
        this->receive_buffer_index++;

        // A complete acknowledge frame has been received - answer it with
        // the single byte 0xE5 so the meter sends the actual telegram.
        if (this->ack_found && this->receive_buffer_index >= 5 &&
            memcmp(this->receive_buffer, "\x10\x40\xF0\x30\x16", 5) == 0)
        {
          ESP_LOGD(TAG, "acknowledge frame received, answering 0xE5");
          this->write_byte(0xE5);
          this->reset_telegram();
          continue;
        }

        // Derive the expected total frame length from the M-Bus length field:
        //   68  L  L  68 ...  CS  16  ->  total = L + 6
        if (this->header_found && this->expect_frame_length == 0 &&
            this->receive_buffer[0] == 0x68 && this->receive_buffer[3] == 0x68)
        {
          ESP_LOGD(TAG, "Frame valid, length %d", this->receive_buffer[1] + 6);
          this->expect_frame_length = this->receive_buffer[1] + 6;
        }

        // The whole telegram has been received - decode it.
        if (this->expect_frame_length != 0 && this->receive_buffer_index >= this->expect_frame_length)
        {
          ESP_LOGD(TAG, "Telegram complete, decoding");
          amis_decode();
          this->reset_telegram();
        }
      }
    }

    // -----------------------------------------------------------------------
    // Telegram decoding
    // -----------------------------------------------------------------------

    void amis::AMISComponent::amis_decode()
    {
      // The telegram must at least be long enough to contain the encrypted
      // payload; anything shorter cannot be decrypted.
      if (this->receive_buffer_index < ENCRYPTED_PAYLOAD_OFFSET + ENCRYPTED_PAYLOAD_LEN)
      {
        ESP_LOGW(TAG, "Telegram too short (%d bytes), discarding", this->receive_buffer_index);
        this->reset_telegram();
        return;
      }

      if (!this->checksum_valid())
      {
        ESP_LOGW(TAG, "Telegram checksum mismatch, discarding");
        this->reset_telegram();
        return;
      }
      ESP_LOGD(TAG, "Checksum correct, decrypting");

      this->build_iv();
      if (!this->decrypt_payload())
      {
        this->reset_telegram();
        return;
      }

      this->parse_data_records();
    }

    // M-Bus checksum: the low byte of the sum of all bytes between the fixed
    // header (index 4) and the checksum field itself.
    bool amis::AMISComponent::checksum_valid()
    {
      uint8_t sum = 0;
      for (int i = 4; i < this->receive_buffer_index - 2; ++i)
        sum += this->receive_buffer[i];
      return sum == this->receive_buffer[this->receive_buffer_index - 2];
    }

    // Assembles the 16 byte AES IV from the M-Bus fixed header: the access
    // number (2 bytes), the manufacturer ID (4 bytes), the status (2 bytes)
    // and the signature byte, repeated to fill the remaining 8 bytes.
    void amis::AMISComponent::build_iv()
    {
      this->iv[0] = this->receive_buffer[11];
      this->iv[1] = this->receive_buffer[12];
      this->iv[2] = this->receive_buffer[7];
      this->iv[3] = this->receive_buffer[8];
      this->iv[4] = this->receive_buffer[9];
      this->iv[5] = this->receive_buffer[10];
      this->iv[6] = this->receive_buffer[13];
      this->iv[7] = this->receive_buffer[14];
      for (int i = 8; i < 16; ++i)
        this->iv[i] = this->receive_buffer[15];
    }

    // Decrypts the payload from receive_buffer into decode_buffer using
    // AES-128-CBC (mbedtls). Returns false when decryption fails or the
    // plaintext does not start with the 0x2F 0x2F signature, which indicates
    // a wrong key or a corrupt frame.
    bool amis::AMISComponent::decrypt_payload()
    {
      mbedtls_aes_context ctx;
      mbedtls_aes_init(&ctx);
      mbedtls_aes_setkey_dec(&ctx, this->key, AES_KEY_BITS);
      int result = mbedtls_aes_crypt_cbc(&ctx, MBEDTLS_AES_DECRYPT, ENCRYPTED_PAYLOAD_LEN, this->iv,
                                         this->receive_buffer + ENCRYPTED_PAYLOAD_OFFSET, this->decode_buffer);
      mbedtls_aes_free(&ctx);

      if (result != 0)
      {
        ESP_LOGE(TAG, "AES decryption failed (%d)", result);
        return false;
      }
      if (this->decode_buffer[0] != 0x2F || this->decode_buffer[1] != 0x2F)
      {
        ESP_LOGW(TAG, "Decrypted payload failed the 0x2F 0x2F sanity check");
        return false;
      }
      return true;
    }

    // -----------------------------------------------------------------------
    // M-Bus data record decoding
    // -----------------------------------------------------------------------

    // Walks the decrypted payload. After the 0x2F 0x2F signature it consists
    // of a sequence of data records, see parse_data_record().
    void amis::AMISComponent::parse_data_records()
    {
      int pos = 2; // skip the 0x2F 0x2F signature
      while (pos < ENCRYPTED_PAYLOAD_LEN)
      {
        if (!this->parse_data_record(&pos))
        {
          // The record has been logged; drop the whole telegram so no
          // partially decoded values are published.
          this->reset_telegram();
          return;
        }
      }
    }

    // Parses a single data record at *pos and moves *pos past it. Logs and
    // returns false when the record uses a construct that cannot be handled
    // (variable length fields), so the caller can abort the decode.
    bool amis::AMISComponent::parse_data_record(int *pos)
    {
      const uint8_t *payload = this->decode_buffer;
      int i = *pos;

      // ----- DIF (Data Information Field) -------------------------------
      uint8_t dif = payload[i];
      if (dif == 0x0F || dif == 0x1F || (dif & 0x0F) == 0x0D)
      {
        ESP_LOGE(TAG, "Variable-length DIF (0x%02X) not supported", dif);
        return false;
      }
      uint8_t data_len = DIF_DATA_LEN[dif & 0x0F];
      if (data_len == 0)
      {
        ESP_LOGE(TAG, "DIF 0x%02X has no data, cannot advance", dif);
        return false;
      }

      // DIF extension bytes follow while bit 0x80 is set; only the final
      // extension byte is significant.
      uint8_t dife = 0;
      if (dif & DIF_EXTENSION)
      {
        while (payload[i] & DIF_EXTENSION)
          dife = payload[++i];
      }
      i++; // advance to the VIF field

      // ----- VIF (Value Information Field) ------------------------------
      uint8_t vif = payload[i];
      if (vif == VIF_VARIABLE_LENGTH)
      {
        ESP_LOGE(TAG, "Variable-length VIF (0x7C) not supported");
        return false;
      }

      // VIF extension bytes, same chaining as above.
      uint8_t vife = 0;
      if (vif & DIF_EXTENSION)
      {
        while (payload[i] & DIF_EXTENSION)
          vife = payload[++i];
      }
      i++; // advance to the data field

      this->set_amis_online(true);

      // ----- value decoding ---------------------------------------------
      switch (vif)
      {
      case VIF_TIME:
        // Date and time record (6 data bytes).
        if (!this->publish_timestamp(payload + i))
        {
          ESP_LOGW(TAG, "Meter reports invalid time, telegram discarded");
          return false;
        }
        break;

      case VIF_ENERGY_POS:
        // OBIS 1.8.0 - active energy, import (4 bytes, unit Wh).
        if (dif == 0x04)
          this->publish_energy_sensor(this->energy_a_positive_sensor, payload + i, data_len, "1.8.0");
        break;

      case VIF_ENERGY_NEG:
        // OBIS 2.8.0 - active energy, export (4 bytes, unit Wh).
        if (dif == 0x04 && vife == 0x3C)
          this->publish_energy_sensor(this->energy_a_negative_sensor, payload + i, data_len, "2.8.0");
        break;

      case VIF_REACTIVE:
        // OBIS 3.8.1 - reactive energy, import (unit varh).
        if (dif == 0x84 && dife == 0x10 && vife == 0x73)
          this->publish_energy_sensor(this->reactive_energy_a_positive_sensor, payload + i, data_len, "3.8.1");
        // OBIS 4.8.1 - reactive energy, export (unit varh).
        else if (dif == 0x84 && dife == 0x10 && vife == 0x3C)
          this->publish_energy_sensor(this->reactive_energy_a_negative_sensor, payload + i, data_len, "4.8.1");
        // OBIS 3.7.0 - reactive power, import (unit var).
        else if (dif == 0x04 && vife == 0x14)
          this->publish_power_sensor(this->reactive_instantaneous_power_a_positive_sensor, payload + i, data_len, "3.7.0");
        // OBIS 4.7.0 - reactive power, export (unit var).
        else if (dif == 0x04 && vife == 0x3C)
          this->publish_power_sensor(this->reactive_instantaneous_power_a_negative_sensor, payload + i, data_len, "4.7.0");
        break;

      case VIF_POWER_POS:
        // OBIS 1.7.0 - active power, import (4 bytes, unit W).
        if (dif == 0x04)
          this->publish_power_sensor(this->instantaneous_power_a_positive_sensor, payload + i, data_len, "1.7.0");
        break;

      case VIF_POWER_NEG:
        // OBIS 2.7.0 - active power, export (4 bytes, unit W).
        if (dif == 0x04 && vife == 0x3C)
          this->publish_power_sensor(this->instantaneous_power_a_negative_sensor, payload + i, data_len, "2.7.0");
        break;

      default:
        // Unknown record - skip it.
        break;
      }

      i += data_len;
      *pos = i;
      return true;
    }

    // Decodes the 6 byte M-Bus date/time record and publishes it as a Unix
    // timestamp. Returns false when the meter flagged the time as invalid.
    bool amis::AMISComponent::publish_timestamp(const uint8_t *data)
    {
      struct tm t;
      memset(&t, 0, sizeof(t));

      t.tm_sec = data[0] & 0x3F;
      t.tm_min = data[1] & 0x3F;
      t.tm_hour = data[2] & 0x1F;
      t.tm_mday = data[3] & 0x1F;
      t.tm_mon = data[4] & 0x0F;
      if (t.tm_mon > 0)
        t.tm_mon -= 1; // mktime() expects month 0..11
      t.tm_year = 100 + (((data[3] & 0xE0) >> 5) | ((data[4] & 0xF0) >> 1)); // years since 1900
      t.tm_isdst = (data[0] & 0x40) ? 1 : 0;

      if (data[1] & 0x80)
        return false; // meter marks the time as invalid

      time_t timestamp = mktime(&t);
      ESP_LOGD(TAG, "time=%02d-%02d-%02d %02d:%02d:%02d",
               1900 + t.tm_year, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec);
      ESP_LOGD(TAG, "timestamp=%ld", (long)timestamp);

      if (this->timestamp_sensor != nullptr)
        this->timestamp_sensor->publish_state(timestamp);
      return true;
    }

    // Reassembles up to 4 little-endian data bytes (as sent by the meter)
    // into a 32 bit value.
    uint32_t amis::AMISComponent::data_to_uint32(const uint8_t *data, uint8_t len)
    {
      uint32_t value = 0;
      for (uint8_t i = 0; i < len && i < 4; ++i)
        value |= (uint32_t)data[i] << (8 * i);
      return value;
    }

    // Publishes an energy record: the raw value is in Wh and is published
    // as kWh.
    void amis::AMISComponent::publish_energy_sensor(sensor::Sensor *sensor, const uint8_t *data, uint8_t data_len, const char *obis)
    {
      uint32_t raw = this->data_to_uint32(data, data_len);
      ESP_LOGD(TAG, "%s: %u", obis, raw);
      if (sensor != nullptr)
        sensor->publish_state(raw * 0.001);
    }

    // Publishes a power record: the raw value is in W (active) or var
    // (reactive) and is published unchanged.
    void amis::AMISComponent::publish_power_sensor(sensor::Sensor *sensor, const uint8_t *data, uint8_t data_len, const char *obis)
    {
      uint32_t raw = this->data_to_uint32(data, data_len);
      ESP_LOGD(TAG, "%s: %u", obis, raw);
      if (sensor != nullptr)
        sensor->publish_state(raw);
    }

  }
}