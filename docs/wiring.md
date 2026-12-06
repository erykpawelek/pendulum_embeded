# Wiring: Raspberry Pi 5 <-> STM32F411CEU6

The Pi is the SPI master. The STM32 is the SPI slave. The STM32 also drives a
trigger line that tells the Pi when to start a transfer.

## Connections

| Signal  | Raspberry Pi 5          | STM32F411CEU6 (Black Pill)  | Direction |
| ------- | ----------------------- | --------------------------- | --------- |
| MOSI    | GPIO10, pin 19          | PA7 (SPI1_MOSI)             | Pi -> STM |
| MISO    | GPIO9, pin 21           | PA6 (SPI1_MISO)             | STM -> Pi |
| SCLK    | GPIO11, pin 23          | PA5 (SPI1_SCK)              | Pi -> STM |
| CS      | GPIO8 (CE0), pin 24     | PA4 (SPI1_NSS)              | Pi -> STM |
| Trigger | GPIO25, pin 22          | PB0 (GPIO output)           | STM -> Pi |
| GND     | GND, pin 6              | any GND                     | shared    |

6 wires in total.

## Rules

- MOSI to MOSI, MISO to MISO. Do not cross them.
- Both boards use 3.3 V logic. No level shifter needed.
- Never connect the Pi 5 V pin to the STM32.
- Power each board separately. Share only ground.
- Keep wires short (under about 15 cm). Route the ground wire close to the signal wires.
- Power off both boards before wiring.

## Raspberry Pi setup

SPI is enabled in `config.txt` with `dtparam=spi=on`.

Device nodes seen on the Pi:

```
crw-rw---- 1 root dialout 153, 1 /dev/spidev0.0
crw-rw---- 1 root dialout 153, 2 /dev/spidev0.1
crw------- 1 root root    153, 0 /dev/spidev10.0
```

The node uses `/dev/spidev0.0` (CE0 = GPIO8). It belongs to group `dialout`, so
the node's user must be in that group.

## SPI settings (decided)

- Mode 0 (CPOL=0, CPHA=0), 8 bits per word, MSB first.
- Clock 1 MHz. A 24-byte frame takes about 0.2 ms, far below the 20 ms control period.
- Both sides must use the same settings.

## Trigger (decided)

- Rising edge = data ready. PB0 idles low (push-pull output, initial low).
- The STM32 loads its TX frame first, then raises PB0.
- The Pi enables the internal pull-down on GPIO25 (libgpiod bias), so no extra resistor.

## Open decisions

- GPIO line access details (libgpiod).
- Frame layout: see `ros2_ws/src/furuta_control/include/furuta_control/shared_interface/spi_interface.h`.
