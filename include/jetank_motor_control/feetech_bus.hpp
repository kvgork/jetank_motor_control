#ifndef JETANK_MOTOR_CONTROL__FEETECH_BUS_HPP_
#define JETANK_MOTOR_CONTROL__FEETECH_BUS_HPP_

#include <algorithm>
#include <cstddef>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace jetank_motor_control
{

/// Pure status-frame parser (no I/O, unit-tested in test_feetech_parse).
///
/// Scans buf[0..n) for a status frame `FF FF id LEN ERR params... CK` with
/// LEN = expected_param_len + 2 and a valid checksum. The UART reflects our own
/// TX, and for PING and 2-byte READs the echoed instruction frame has exactly
/// the status-frame size and a valid checksum, so ANY candidate that is
/// byte-identical to `last_tx` (at any offset, not just 0) is rejected as an
/// echo. On success fills params and (optionally) *err and returns true.
inline bool parse_status_frame(
  const uint8_t * buf, size_t n, const std::vector<uint8_t> & last_tx, uint8_t id,
  size_t expected_param_len, std::vector<uint8_t> & params, uint8_t * err = nullptr)
{
  const size_t status_len = expected_param_len + 6;
  for (size_t i = 0; i + status_len <= n; ++i) {
    if (buf[i] != 0xFF || buf[i + 1] != 0xFF || buf[i + 2] != id) {
      continue;
    }
    if (buf[i + 3] != expected_param_len + 2) {
      continue;
    }
    uint32_t sum = buf[i + 2] + buf[i + 3] + buf[i + 4];  // ID + LEN + ERR
    for (size_t k = 0; k < expected_param_len; ++k) {
      sum += buf[i + 5 + k];
    }
    if (static_cast<uint8_t>(~sum & 0xFF) != buf[i + 5 + expected_param_len]) {
      continue;
    }
    // Echo of our own instruction frame (same size, valid checksum): not a reply.
    if (last_tx.size() == status_len && std::equal(last_tx.begin(), last_tx.end(), buf + i)) {
      continue;
    }
    if (err != nullptr) {
      *err = buf[i + 4];
    }
    params.assign(buf + i + 5, buf + i + 5 + expected_param_len);
    return true;
  }
  return false;
}

/// Minimal Feetech serial bus servo protocol (SCS / SCSCL family) over a POSIX
/// termios serial port. No external SDK dependency.
///
/// Protocol summary (half-duplex UART, default 1 Mbps):
///   Instruction packet: 0xFF 0xFF ID LEN INST PARAMS... CHECKSUM
///   Status packet:      0xFF 0xFF ID LEN ERR PARAMS... CHECKSUM
///   LEN      = number of params + 2
///   CHECKSUM = ~(ID + LEN + INST + sum(params)) & 0xFF
///
/// Register map / encoding for the SCS family (JeTank arm = 4x SCS15-AP + 1x
/// SCS15-S), VERIFIED on hardware 2026-06-27:
///   - positions are 16-bit BIG-endian (high byte first) — NOT little-endian
///     like the SMS/STS family. Decoding LE gives nonsense >1023 values.
///   - position range 0..1023 (10-bit) over ~300 deg, center 512.
///
/// This UART (Jetson /dev/ttyTHS1) reflects the TX bytes on the shared
/// half-duplex line, so recv_packet strips the echo and frame-syncs on a valid
/// status packet rather than trusting a fixed-offset read.
/// Bytes for registers 44..47: goal time 0, goal speed big-endian (SCS).
inline std::array<uint8_t, 4> goal_speed_bytes(uint16_t speed)
{
  return {0, 0, static_cast<uint8_t>((speed >> 8) & 0xFF), static_cast<uint8_t>(speed & 0xFF)};
}

class FeetechBus
{
public:
  FeetechBus() = default;
  ~FeetechBus();

  FeetechBus(const FeetechBus &) = delete;
  FeetechBus & operator=(const FeetechBus &) = delete;

  /// Open the serial port at the given baud rate. Returns false on failure.
  bool open(const std::string & port, int baud_rate);
  void close();
  bool is_open() const {return fd_ >= 0;}

  /// Probe a servo. Returns true if it responds to a PING.
  bool ping(uint8_t id);

  /// Whether WRITE instructions are expected to elicit a status reply.
  /// The SCS status-return level (SRM) is factory-default "reply to
  /// everything"; this driver does not (yet) reconfigure it, so the safe
  /// default is true: after a WRITE we wait (poll deadline) to consume the
  /// status packet. Set to false only when the servos are configured for
  /// no-reply mode on writes — then write_register returns immediately after
  /// TX, saving up to the reply timeout per servo per write() cycle. READ and
  /// PING always wait for their reply regardless of this flag.
  void set_expect_write_replies(bool expect) {expect_write_replies_ = expect;}
  bool expect_write_replies() const {return expect_write_replies_;}

  /// Result of the 4-byte telemetry read of registers 60..63.
  struct Telemetry
  {
    uint16_t load_raw = 0;      ///< regs 60-61, BE, sign-magnitude (decode_servo_load_percent)
    uint8_t voltage_raw = 0;    ///< reg 62, 0.1 V units
    uint8_t temperature_c = 0;  ///< reg 63, degrees C
  };

  // Status ERR byte: every call below that waits for a reply takes an optional
  // `err` out-parameter that receives the ERR byte of the status packet. It is
  // only written when a valid reply was received.
  //
  // Write calls return false ONLY on a local TX failure (the reply is optional,
  // see set_expect_write_replies). The optional `replied` out-parameter tells
  // whether a valid status reply was consumed (always false when
  // expect_write_replies is false).

  /// Enable/disable torque on a servo.
  bool set_torque(uint8_t id, bool on, uint8_t * err = nullptr, bool * replied = nullptr);

  /// Command a goal position (raw ticks, 0..4095).
  bool write_goal_position(
    uint8_t id, uint16_t ticks, uint8_t * err = nullptr, bool * replied = nullptr);

  /// Write goal time 0 + goal speed (regs 44..47, RAM, lost on a servo power
  /// cycle) and verify by read-back. 0 = full speed. Returns false on TX
  /// failure, no reply or a read-back mismatch.
  bool set_goal_speed(uint8_t id, uint16_t speed);

  /// Read the present position (raw ticks 0..1023). Returns false on timeout/error
  /// or when the decoded value is out of range (> POSITION_MAX: a corrupt frame).
  bool read_present_position(uint8_t id, uint16_t & ticks, uint8_t * err = nullptr);

  /// Read the torque-enable register (40). Returns false on timeout/error.
  bool read_torque_enable(uint8_t id, bool & enabled, uint8_t * err = nullptr);

  /// One 4-byte read of registers 60..63 (load, voltage, temperature).
  bool read_telemetry(uint8_t id, Telemetry & out, uint8_t * err = nullptr);

  /// SCS / SCSCL control-table register addresses (memory map).
  enum Register : uint8_t
  {
    REG_TORQUE_ENABLE = 40,    // 0x28
    REG_GOAL_POSITION = 42,    // 0x2A (2 bytes, BIG-endian on SCS)
    REG_GOAL_TIME = 44,        // 0x2C (2 bytes BE); 46..47 = goal speed (verified 2026-12-25)
    REG_PRESENT_POSITION = 56,  // 0x38 (2 bytes, BIG-endian on SCS)
    REG_PRESENT_LOAD = 60       // 0x3C (2 bytes BE); 62 = voltage, 63 = temperature
  };

  // SCS15: 10-bit position, 0..1023 over ~300 deg, center 512.
  static constexpr uint16_t POSITION_FULLSCALE = 1024;  // 0..1023 usable
  static constexpr uint16_t POSITION_MAX = 1023;
  static constexpr uint16_t CENTER_TICKS = 512;         // tick at 0 rad (default)
  static constexpr double SPAN_DEGREES = 300.0;         // SCS15 angular span

private:
  enum Instruction : uint8_t
  {
    INST_PING = 0x01,
    INST_READ = 0x02,
    INST_WRITE = 0x03
  };

  bool write_register(
    uint8_t id, uint8_t reg, const uint8_t * data, size_t data_len, uint8_t * err,
    bool * replied);
  bool read_register(
    uint8_t id, uint8_t reg, uint8_t length, std::vector<uint8_t> & out, uint8_t * err);

  /// Send a raw instruction packet (header/len/checksum added here). The
  /// packet is assembled in the reusable last_tx_ member buffer — no per-call
  /// heap allocation in the steady state (50 Hz read/write path).
  /// `params` must NOT alias last_tx_: the frame is built into last_tx_
  /// (clear + push_back) while reading through `params`, so a pointer into
  /// last_tx_ would be read after invalidation (asserted in debug builds).
  bool send_packet(uint8_t id, uint8_t instruction, const uint8_t * params, size_t param_len);
  /// Read a status packet body (params only, checksum verified). Returns false
  /// on timeout/framing/checksum error.
  bool recv_packet(
    uint8_t expected_id, std::vector<uint8_t> & params, uint8_t expected_param_len,
    uint8_t * err = nullptr);

  int fd_ = -1;
  /// Skip the reply-wait after WRITE instructions when false (see setter).
  bool expect_write_replies_ = true;
  /// Last instruction packet sent — send_packet builds the frame directly in
  /// this buffer (capacity reused across calls) and recv_packet uses it to
  /// strip the TX echo that this UART reflects on the shared half-duplex line.
  std::vector<uint8_t> last_tx_;
  /// RX accumulation buffer for recv_packet — reused across calls so the
  /// 50 Hz path performs no per-transaction heap allocation.
  std::vector<uint8_t> rx_buf_;
  /// Scratch buffer for instruction params / status params. Never live across
  /// a nested call that also uses it: write_register finishes with it before
  /// reusing it for the status reply, and read paths pass it only to one
  /// stage at a time. Not thread-safe — neither is the bus itself.
  std::vector<uint8_t> scratch_;
};

}  // namespace jetank_motor_control

#endif  // JETANK_MOTOR_CONTROL__FEETECH_BUS_HPP_
