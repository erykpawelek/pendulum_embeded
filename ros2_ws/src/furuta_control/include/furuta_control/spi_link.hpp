#pragma once

#include <cstdint>
#include <string>

#include "furuta_control/shared_interface/spi_interface.h"

namespace furuta_control
{

// Raspberry Pi side of the STM32 link: spidev (master) + GPIO rising-edge trigger.
// Uses only kernel ioctl APIs (spidev, GPIO uAPI v2), so no extra library is needed.
// All methods are real-time safe after open(): no allocation, no locks, only syscalls.
class SpiLink
{
public:
  struct Config
  {
    std::string spi_device = "/dev/spidev0.0";
    uint32_t spi_speed_hz = 1000000;
    std::string gpio_chip = "/dev/gpiochip4";  // Pi 5 header GPIOs live on the RP1 chip
    unsigned trigger_line = 25;
  };

  // Preventing copying and assignment
  SpiLink() = default;
  ~SpiLink() { close(); }
  SpiLink(const SpiLink &) = delete;
  SpiLink & operator=(const SpiLink &) = delete;

  // Opens spidev (mode 0, 8 bit) and requests the trigger line (rising edge, pull-down).
  // Returns false and fills error on failure.
  bool open(const Config & cfg, std::string & error);
  void close();

  // Blocks until the STM32 raises the trigger. Returns 1 on edge, 0 on timeout, -1 on error.
  // Stale queued edges are drained so one transfer always matches the newest edge.
  int wait_trigger(int timeout_ms);

  // Full-duplex 24-byte exchange. Returns true if the kernel clocked all bytes.
  bool transfer(const ControlFrame & tx, FeedbackFrame & rx);

private:
  int spi_fd_{-1};
  int line_fd_{-1};
  uint32_t speed_hz_{0};
};

}  // namespace furuta_control
