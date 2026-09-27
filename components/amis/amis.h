#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"

static const char *TAG = "amis";
static const char *AMIS_VERSION = "0.1.0";

// Telegram layout and crypto settings of the AMIS meter (M-Bus based):
//
//   68  L  L  68  C  A  CI  MFR(4)  ACC(2)  ST(2)  SIG   <encrypted>   CS  16
//    0  1  2   3  4  5   6   7..10   11..12  13..14  15    byte 19..
//
// The 80 bytes starting at byte 19 are encrypted with AES-128-CBC. The
// decrypted payload begins with the signature 0x2F 0x2F ("//") and is
// followed by a sequence of M-Bus data records (DIF/VIF/data).
const int ENCRYPTED_PAYLOAD_OFFSET = 19; // index of the first encrypted byte
const int ENCRYPTED_PAYLOAD_LEN = 80;    // encrypted payload size (5 AES blocks)
const int AES_KEY_BITS = 128;

const int RECEIVE_BUFFER_SIZE = 256; // UART receive buffer (bytes)
const int MAX_TELEGRAM_LENGTH = 128; // longest telegram we accept
const int MAX_LOG_PACKET_BYTES = 128;

namespace esphome
{
  namespace amis
  {

    /// Reads power data from an AMIS smart meter (Netz OÖ, Austria) over a
    /// serial-over-infrared M-Bus link and publishes it as sensors.
    ///
    /// The meter is the bus initiator: it sends one encrypted telegram per
    /// second. Before each telegram it sends a short acknowledge request
    /// (0x10 0x40 0xF0 0x30 0x16) that has to be answered with a single
    /// 0xE5 byte, otherwise it will not send the next telegram.
    ///
    /// Decryption uses mbedtls, which ships with the ESP-IDF framework.
    /// This component therefore requires `framework: {type: esp-idf}`.
    class AMISComponent : public Component, public uart::UARTDevice
    {
    public:
      void setup() override;
      void loop() override;
      void dump_config() override;

      /// Stores the AES-128 key. Expects exactly 32 hex characters.
      void set_power_grid_key(const std::string &power_grid_key);

      void set_energy_a_positive_sensor(sensor::Sensor *sensor)
      {
        this->energy_a_positive_sensor = sensor;
      }
      void set_energy_a_negative_sensor(sensor::Sensor *sensor)
      {
        this->energy_a_negative_sensor = sensor;
      }
      void set_reactive_energy_a_positive_sensor(sensor::Sensor *sensor)
      {
        this->reactive_energy_a_positive_sensor = sensor;
      }
      void set_reactive_energy_a_negative_sensor(sensor::Sensor *sensor)
      {
        this->reactive_energy_a_negative_sensor = sensor;
      }
      void set_instantaneous_power_a_positive_sensor(sensor::Sensor *sensor)
      {
        this->instantaneous_power_a_positive_sensor = sensor;
      }
      void set_instantaneous_power_a_negative_sensor(sensor::Sensor *sensor)
      {
        this->instantaneous_power_a_negative_sensor = sensor;
      }
      void set_reactive_instantaneous_power_a_positive_sensor(sensor::Sensor *sensor)
      {
        this->reactive_instantaneous_power_a_positive_sensor = sensor;
      }
      void set_reactive_instantaneous_power_a_negative_sensor(sensor::Sensor *sensor)
      {
        this->reactive_instantaneous_power_a_negative_sensor = sensor;
      }
      void set_timestamp_sensor(sensor::Sensor *sensor)
      {
        this->timestamp_sensor = sensor;
      }
      void set_amis_online_sensor(sensor::Sensor *sensor)
      {
        this->amis_online_sensor = sensor;
      }

      float get_setup_priority() const override { return setup_priority::DATA; }

    private:
      // ---------- telegram receive ----------
      /// Discards all state of the current telegram and waits for the next one.
      void reset_telegram();
      bool receive_timeout_reached();
      /// Waits for UART data, holding the CPU while a telegram is still
      /// arriving so the UART RX buffer cannot overflow.
      bool available_within_timeout();
      void set_amis_online(bool state);
      void log_packet(const uint8_t *array, size_t length);

      // ---------- telegram decoding ----------
      /// Verifies/drops/decrypts the buffered telegram and parses its records.
      void amis_decode();
      /// M-Bus checksum: low byte of the sum of bytes 4..len-3.
      bool checksum_valid();
      /// Assembles the 16 byte AES IV from the M-Bus fixed header.
      void build_iv();
      /// AES-128-CBC decrypts the payload into decode_buffer and checks the
      /// 0x2F 0x2F signature. Returns false on failure.
      bool decrypt_payload();

      // ---------- M-Bus data record decoding ----------
      /// Walks all data records of the decrypted payload.
      void parse_data_records();
      /// Parses one data record at *pos and advances *pos past it.
      /// Returns false (and logs) when the record cannot be handled.
      bool parse_data_record(int *pos);
      /// Decodes the 6 byte M-Bus date/time record; publishes Unix time.
      /// Returns false when the meter flagged the time as invalid.
      bool publish_timestamp(const uint8_t *data);
      /// Reassembles up to 4 little-endian data bytes into a uint32.
      uint32_t data_to_uint32(const uint8_t *data, uint8_t len);
      /// Publishes an energy record (raw Wh, published as kWh).
      void publish_energy_sensor(sensor::Sensor *sensor, const uint8_t *data, uint8_t data_len, const char *obis);
      /// Publishes a power record (raw W).
      void publish_power_sensor(sensor::Sensor *sensor, const uint8_t *data, uint8_t data_len, const char *obis);

      // ---------- receive state ----------
      uint8_t receive_buffer[RECEIVE_BUFFER_SIZE]; // raw bytes of the current telegram
      uint8_t decode_buffer[128]; // decrypted payload (80 bytes + slack for parsing)
      int receive_buffer_index = 0; // number of bytes already received
      int expect_frame_length = 0;  // total length of the current telegram
      bool ack_found = false;   // an acknowledge telegram (0x10...) is being read
      bool header_found = false; // an encrypted telegram (0x68...) is being read
      uint32_t last_read_time = 0; // timestamp of the last byte received
      uint32_t receive_timeout = 10000; // max gap between chunks of a telegram
      uint8_t iv[16]; // AES initialisation vector
      uint8_t key[16]; // AES-128 key
      bool amis_online = false;

      sensor::Sensor *energy_a_positive_sensor{nullptr};
      sensor::Sensor *energy_a_negative_sensor{nullptr};
      sensor::Sensor *reactive_energy_a_positive_sensor{nullptr};
      sensor::Sensor *reactive_energy_a_negative_sensor{nullptr};
      sensor::Sensor *instantaneous_power_a_positive_sensor{nullptr};
      sensor::Sensor *instantaneous_power_a_negative_sensor{nullptr};
      sensor::Sensor *reactive_instantaneous_power_a_positive_sensor{nullptr};
      sensor::Sensor *reactive_instantaneous_power_a_negative_sensor{nullptr};
      sensor::Sensor *timestamp_sensor{nullptr};
      sensor::Sensor *amis_online_sensor{nullptr};
    };

  }
}