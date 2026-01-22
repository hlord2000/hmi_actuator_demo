# HMI-Actuator BLE Demo

Low-latency Bluetooth LE communication demo for nRF54L15 using Shorter Connection Intervals (SCI).

## What It Does

This demo shows ultra-low latency BLE communication between two nRF54L15 development kits:
- One device acts as **Central** (HMI controller)
- One device acts as **Peripheral** (Actuator)

Using the BLE 6.2 Shorter Connection Intervals feature, connection intervals as low as **750 microseconds** can be achieved with 2M PHY.

## Building

```bash
west build -b nrf54l15dk/nrf54l15/cpuapp samples/bluetooth/hmi_actuator_demo --sysbuild
```

## Flashing

Flash to each device using its serial number:

```bash
west flash --snr <serial_number>
```

## Usage

1. Connect to both devices via serial terminal (usually `/dev/ttyACM1` and `/dev/ttyACM3`)
2. On each device, use shell commands to configure and start:

```
demo start peripheral   # On one device
demo start central      # On the other device
```

### Shell Commands

| Command | Description |
|---------|-------------|
| `demo start central` | Start as central (HMI) |
| `demo start peripheral` | Start as peripheral (actuator) |
| `demo stop` | Stop and return to idle |
| `demo phy <1m\|2m\|coded>` | Set PHY (before starting) |
| `demo interval <us>` | Set target connection interval |
| `demo txpower <dbm>` | Set TX power (-8 to +7 dBm) |
| `demo status` | Show current configuration |
| `demo disconnect` | Disconnect current connection |

## Sample Output

### Peripheral (Actuator)

```
uart:~$ demo start peripheral
Starting as Peripheral (Actuator)
Advertising started (connectable, 1M PHY)

Connected as peripheral
Connection interval: 10000 us
RSSI: -42 dBm
PHY updated: TX LE 2M, RX LE 2M
Connection rate changed: interval 750 us, subrate 1, latency 0
RSSI: -41 dBm
RSSI: -43 dBm
```

### Central (HMI)

```
uart:~$ demo start central
Starting as Central (HMI device)
Scanning started (1M PHY)
Device found: XX:XX:XX:XX:XX:XX, connectable: 1

Connected as central
Connection interval: 10000 us
RSSI: -44 dBm
Latency service discovery completed
SCI service discovery completed
Min intervals - Local: 750 us, Remote: 750 us, Common: 750 us
Requesting connection interval: 750 us
Connection rate changed: interval 750 us, subrate 1, latency 0
Transmission Latency: 834 us
RSSI: -42 dBm
Transmission Latency: 792 us
```

## Expected Latency

| PHY | Connection Interval | Transmission Latency |
|-----|--------------------|--------------------|
| 2M | 750 us | ~800-1000 us |
| 1M | 1250 us | ~1500-2000 us |
| Coded | 2500 us | ~4000-6000 us |

Coded PHY trades latency for extended range (up to 4x distance).

## LED Behavior

- **LED0 blinking**: Disconnected / advertising / scanning
- **LED0 solid**: Connected

## Latency Measurement Pin

GPIO **P1.00** pulses when the peripheral receives a command, allowing oscilloscope-based latency measurement.

## Requirements

- 2x nRF54L15-DK development kits
- nRF Connect SDK v3.2.1 or later
