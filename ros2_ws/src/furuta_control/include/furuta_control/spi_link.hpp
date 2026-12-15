#pragma once

#include <cstdint>
#include <string>

#include "furuta_control/shared_interface/spi_interface.h"

namespace furuta_control
{

// Pi side of the STM32 link: SPI master (spidev) + trigger input (GPIO rising edge).
// Kernel ioctl APIs only (spidev, GPIO uAPI v2), no extra library.
// After open(), wait_trigger() and transfer() are RT-safe: no allocation, no locks, only syscalls.
// Wiring: docs/wiring.md. SPI mode 0, 8 bit; trigger input has the internal pull-down on.
class SpiLink
{
public:
  // Link settings (ROS parameters of the same names)
  struct Config
  {
    std::string spi_device = "/dev/spidev0.0";
    uint32_t spi_speed_hz = 1000000;
    std::string gpio_chip = "/dev/gpiochip4";  // Pi 5 header GPIOs live on the RP1 chip
    unsigned trigger_line = 25;
  };

  // Owns two file descriptors, so it is not copyable
  SpiLink() = default;
  ~SpiLink() { close(); }
  SpiLink(const SpiLink &) = delete;
  SpiLink & operator=(const SpiLink &) = delete;

  // Opens spidev (mode 0, 8 bit, speed from cfg) and requests the trigger line
  // (input, rising edge, pull-down). Returns false and fills `error` on failure.
  bool open(const Config & cfg, std::string & error);
  void close();  // idempotent

  // Blocks (poll) until the STM32 raises the trigger.
  // Returns 1 = edge, 0 = timeout (or signal), -1 = error. Queued stale edges are drained.
  int wait_trigger(int timeout_ms);

  // One full-duplex SPI_FRAME_SIZE exchange (tx out, rx in at the same time).
  // Returns true only if the kernel clocked all bytes; CRC is NOT checked here.
  bool transfer(const ControlFrame & tx, FeedbackFrame & rx);

private:
  int spi_fd_{-1};       // /dev/spidevX.Y
  int line_fd_{-1};      // GPIO line request fd (edge events are read from it)
  uint32_t speed_hz_{0}; // per-transfer clock
};

}  // namespace furuta_control
