#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include <termios.h>

namespace rh5dg2 {

// Finger order: little, ring, middle, index, thumb. Values are unscaled.
struct TouchData {
  std::array<uint16_t, 5> normal_raw{}, tangential_raw{}, direction_deg{};
  std::array<uint32_t, 5> proximity{};  // 24 significant bits.
  std::array<uint16_t, 9> palm_raw{};
};

// Decode a completed 34-register sweep; incomplete sweeps are never samples.
TouchData decode_touch_registers(const std::vector<int16_t>& words);

// Largest block read the RH5DG2 firmware answers correctly (even counts only).
inline constexpr size_t kMaxBlockWords = 32;

// A checksummed block reply carrying the known 0xAAAA/zero filler. The
// transaction itself was valid, so the session stays connected; the caller
// decides whether to fall back to per-register reads or to fault.
struct BlockReadFiller : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct SerialConfig {
  std::string port;
  int baudrate{115200};
  int hand_id{1};
  int timeout_ms{40};
  // false: block reads, split into firmware-safe chunks (default).
  // true: one transaction per register (fallback for links whose block
  // replies are unusable, e.g. checksummed 0xAAAA/zero filler).
  bool single_register_reads{false};
  int angle_write_ack{1};
  int stop_write_ack{1};
  int single_angle_write_ack{1};
  int speed_write_ack{1};
};

// configured: the device's current block/single setting.
enum class ReadMode { configured, block, single };

// Serial/RS485 device. Failed transactions disconnect and are never retried;
// a timed-out write may have executed. Recovery requires explicit connect().
// Nonstandard angle/speed/stop ACKs require exact register readback. Clearing the
// stop flag also always requires readback, including with the standard ACK.
class SerialDevice {
 public:
  explicit SerialDevice(SerialConfig config);
  ~SerialDevice();
  SerialDevice(const SerialDevice&) = delete;
  SerialDevice& operator=(const SerialDevice&) = delete;

  // Opening the port only configures it and discards stale input; no writes.
  void connect();
  void disconnect() noexcept;
  bool connected() const noexcept { return connected_.load(); }
  std::vector<int16_t> read_register(uint16_t address, size_t word_count,
                                     ReadMode mode = ReadMode::configured);
  // Selects the mode for feedback reads and write readbacks; no I/O.
  void set_single_register_reads(bool single);
  bool single_register_reads();
  void write_register(uint16_t address, const std::vector<int16_t>& values);
  TouchData read_touch();

 private:
  using Bytes = std::vector<uint8_t>;
  using Clock = std::chrono::steady_clock;

  Bytes read_bytes(uint16_t address, size_t words, ReadMode mode = ReadMode::configured);
  void close_locked() noexcept;
  int remaining_ms(Clock::time_point deadline) const;
  bool wait_fd(short events, Clock::time_point deadline);
  void drain_until_quiet();
  Bytes transact(uint8_t command, uint16_t address, const Bytes& data, size_t reply_size,
                 Clock::time_point group_deadline = Clock::time_point::max());

  SerialConfig config_;
  speed_t speed_;
  std::chrono::milliseconds timeout_;
  int fd_{-1};
  bool exclusive_{false};
  std::atomic<bool> connected_{false};
  std::mutex mutex_;
};

}  // namespace rh5dg2
