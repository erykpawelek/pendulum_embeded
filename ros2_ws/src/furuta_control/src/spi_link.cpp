#include "furuta_control/spi_link.hpp"

#include <fcntl.h>
#include <linux/gpio.h>
#include <linux/spi/spidev.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace furuta_control
{

bool SpiLink::open(const Config & cfg, std::string & error)
{
  close();
  speed_hz_ = cfg.spi_speed_hz;

  spi_fd_ = ::open(cfg.spi_device.c_str(), O_RDWR | O_CLOEXEC);
  if (spi_fd_ < 0) {
    error = "open " + cfg.spi_device + ": " + std::strerror(errno);
    return false;
  }
  // --- SPI: mode 0, 8 bits per word, clock from config (must match the STM32 slave)
  uint8_t mode = SPI_MODE_0;
  uint8_t bits = 8;
  if (ioctl(spi_fd_, SPI_IOC_WR_MODE, &mode) < 0 ||
    ioctl(spi_fd_, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
    ioctl(spi_fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz_) < 0)
  {
    error = std::string("spidev config: ") + std::strerror(errno);
    close();
    return false;
  }

  // --- Trigger line: open the GPIO chip, request one input line with rising-edge events
  int chip_fd = ::open(cfg.gpio_chip.c_str(), O_RDWR | O_CLOEXEC);
  if (chip_fd < 0) {
    error = "open " + cfg.gpio_chip + ": " + std::strerror(errno);
    close();
    return false;
  }
  gpio_v2_line_request req;
  std::memset(&req, 0, sizeof(req));
  req.offsets[0] = cfg.trigger_line;
  req.num_lines = 1;
  std::strncpy(req.consumer, "furuta_trigger", sizeof(req.consumer) - 1);
  req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING |
    GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
  int rc = ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req);
  int saved_errno = errno;
  ::close(chip_fd);
  if (rc < 0) {
    error = "request GPIO line " + std::to_string(cfg.trigger_line) + ": " +
      std::strerror(saved_errno);
    close();
    return false;
  }
  line_fd_ = req.fd;
  return true;
}

void SpiLink::close()
{
  if (spi_fd_ >= 0) {::close(spi_fd_); spi_fd_ = -1;}
  if (line_fd_ >= 0) {::close(line_fd_); line_fd_ = -1;}
}

int SpiLink::wait_trigger(int timeout_ms)
{
  // Sleep in poll() until an edge event is readable (or timeout)
  pollfd pfd{line_fd_, POLLIN, 0};
  int rc = poll(&pfd, 1, timeout_ms);
  if (rc == 0) {return 0;}
  if (rc < 0) {return errno == EINTR ? 0 : -1;}

  // Drain every queued event; we only care that at least one edge happened.
  gpio_v2_line_event ev;
  bool got = false;
  do {
    pfd.revents = 0;
    if (read(line_fd_, &ev, sizeof(ev)) != static_cast<ssize_t>(sizeof(ev))) {return got ? 1 : -1;}
    got = true;
  } while (poll(&pfd, 1, 0) > 0);
  return 1;
}

bool SpiLink::transfer(const ControlFrame & tx, FeedbackFrame & rx)
{
  // Single spidev message: kernel toggles CS, clocks tx out and rx in simultaneously
  spi_ioc_transfer t;
  std::memset(&t, 0, sizeof(t));
  t.tx_buf = reinterpret_cast<uintptr_t>(&tx);
  t.rx_buf = reinterpret_cast<uintptr_t>(&rx);
  t.len = SPI_FRAME_SIZE;
  t.speed_hz = speed_hz_;
  t.bits_per_word = 8;
  return ioctl(spi_fd_, SPI_IOC_MESSAGE(1), &t) == static_cast<int>(SPI_FRAME_SIZE);
}

}  // namespace furuta_control
