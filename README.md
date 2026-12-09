# bluenrg-ms-ex

[![CI](https://github.com/vvreutskiy/bluenrg-ms-ex/actions/workflows/ci.yml/badge.svg)](https://github.com/vvreutskiy/bluenrg-ms-ex/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/bluenrg-ms-ex.svg)](https://crates.io/crates/bluenrg-ms-ex)
[![docs.rs](https://docs.rs/bluenrg-ms-ex/badge.svg)](https://docs.rs/bluenrg-ms-ex)

Async [`bt-hci`](https://github.com/embassy-rs/bt-hci) transport for the ST **BlueNRG-MS**
BLE network coprocessor (for example the **SPBTLE-RF** module) over SPI. `no_std`, no
allocator, no runner task.

The driver puts the chip in link-layer-only (LL-only) mode. The chip is then a standard
HCI controller, and a host stack such as [`trouble-host`](https://github.com/embassy-rs/trouble)
runs on the MCU.

## Status

All items in this table were tested on a B-L475E-IOT01A board (BlueNRG-MS FW 7.3.1). The peers
were Windows (bleak) and an nRF52840-DK with the trouble examples.

| Feature | Result on the board |
|---|---|
| SPI framing, boot event, LL-only mode | 3/3 resets |
| trouble-host 0.8 init through `ExternalController` | passes |
| Peripheral: advertising, GATT read, notifications | seen and used from Windows |
| Central: scan, connect, GATT read, notifications | with the nRF52840-DK |
| TX power (`aci::SetTxPowerLevel`) | 22 dB RSSI drop from 8 dBm to -18 dBm |
| Vendor commands (`aci::GetFwBuildNumber`, `ReadConfigData`, `DeviceStandby`) | 3/3 runs: build 0x0FA6, role 2, standby, then the next command wakes the chip in about 2 ms |
| Run-time chip restart reported as `Error::Restarted` | 3/3 runs, the rebuilt stack advertises again |
| LE Secure Connections pairing as central (Just Works) | 3/3 runs, encrypted reads |
| LE Secure Connections pairing as peripheral (Just Works) | 3/3 runs: paired in about 3.1 s, encrypted read and subscribe |
| Bonding as peripheral (bond kept in RAM) | 3/3 runs: bonded in about 3.3 s; the reconnect is encrypted with the bond in about 0.3 s, no new pairing |
| Reset timeout when the chip does not boot (`Error::Timeout`), then recovery | 3/3 runs: timeout after 1149 ms, the next Reset works in 16 ms |

## Usage

```rust,ignore
use bluenrg_ms_ex::BlueNrg;
use bt_hci::controller::ExternalController;
use trouble_host::prelude::*;

// spi: embedded-hal-async SpiBus (mode 0, at most 8 MHz)
// cs, rst: OutputPin (RESET is active low; start it low)
// irq: InputPin + Wait (pull-down)
// delay: DelayNs
let controller: ExternalController<_, 10> =
    ExternalController::new(BlueNrg::new(spi, cs, irq, rst, delay));

// The chip has no own address in LL-only mode, so set a static random address.
let mut resources: HostResources<DefaultPacketPool, 1, 2> = HostResources::new();
let stack = trouble_host::new(controller, &mut resources)
    .set_random_address(address)
    .build();

// After init, optional vendor commands:
stack.command(bluenrg_ms_ex::aci::SetTxPowerLevel::from_dbm(-2)).await?;
let build = stack.command(bluenrg_ms_ex::aci::GetFwBuildNumber::new()).await?;
```

HCI Reset never goes to the chip. The driver pulses RESET, waits for the boot event,
enables LL-only mode and answers the host with a Command Complete. So each host start gives
a clean chip. If the chip does not answer within about 1 s, `read()` returns `Error::Timeout`.

Cargo feature `defmt` adds `defmt::Format` for the public types.

## B-L475E-IOT01A wiring

| Signal | Pin |
|---|---|
| SPI3 SCK / MISO / MOSI | PC10 / PC11 / PC12 (AF6) |
| CS | PD13 |
| IRQ | PE6 (EXTI6, pull-down) |
| RESET | PA8 (active low) |

## Examples

The examples are in `examples/b-l475e-iot01a`. Build them from that directory, and run them
with [probe-rs](https://probe.rs). Every example except `blinky` exits by itself with a
semihosting exit code: 0 is a pass, 1 is a fail.

| Bin | What it does |
|---|---|
| `blinky` | Blinks LED2. Checks the toolchain and the probe. |
| `boot` | Resets the chip 3 times and logs the boot event. |
| `hci` | Runs the trouble init commands and logs each result. |
| `peripheral` | Battery Service peripheral "bluenrg-ms". `TX_DBM` at build time sets the TX power. |
| `peripheral_sec` | Needs `--features security`. Battery Service with an encrypted level, at the address that trouble `ble_bas_central_sec` connects to. Passes when the peer pairs, reads and subscribes. Built with `BOND=1`: bondable, at the address that trouble `ble_bas_central_bonding` connects to; passes when the second connection reuses the bond. For the test, we erased the nRF bond before connection 1 and set its QSPI flash to single-line reads (the quad reads gave `Corrupted` on our DK). |
| `central` | Scans, connects to trouble `ble_bas_peripheral`, reads and subscribes. With `--features security` it pairs first. |
| `restart` | Resets the chip behind the driver, then rebuilds the stack. |
| `timeout` | Holds RESET low so HCI Reset times out, then checks that a second Reset works. |
| `aci` | Runs the vendor commands: firmware build number, config data, standby and wake. |
| `config` | Raw ACI/HCI diagnostic (config data, role, LeRand). It writes no flash. |

```sh
cd examples/b-l475e-iot01a
cargo run --release --bin peripheral
```

If more than one probe is connected, run probe-rs with a probe selector:

```sh
cargo build --release --bin peripheral
probe-rs run --chip STM32L475VGTx --probe 0483:3752 ../../target/thumbv7em-none-eabihf/release/peripheral
```

`tools/peer/peer.py` is a [bleak](https://github.com/hbldh/bleak) script for the PC side
(`scan`, `scan --rssi N`, `notify`). Run it with `uv run --no-project tools/peer/peer.py --help`.

## Tests

```sh
cargo test
```

The host tests use a scripted mock of the chip. They check the exact bytes on the wire.

## Known limits

- After HCI Reset the driver waits about 1 s (up to about 3 s if IRQ is stuck high) for the boot event and the LL-only reply, then `read()`
  returns `Error::Timeout`. With trouble, `run()` ends with it; check the chip power and the RESET
  and IRQ wiring, then rebuild the stack and send HCI Reset again. A chip that keeps sending other
  data in that time is not bounded.
- The chip gives 27-byte ACL packets and 1 ACL buffer, so throughput is low.
- The chip does not know the controller privacy commands 0x202E, 0x202D and 0x2029. The driver answers
  them with success, because trouble `security` stops on the error. The chip has no resolving list;
  trouble resolves addresses in the host.
- The chip rejects `LeCreateConn` while a scan is on. Wait about 200 ms after a scan ends
  (see `central.rs`).
- In LL-only mode the chip has no public address. `aci::ReadConfigData::PUBLIC_ADDRESS` reads
  FF x6. Set a static random address (see Usage).
- Bonds are kept in RAM only. They are lost at reset. The examples do not store them in flash.

## How this code was made

The code in this repository was generated with AI (Anthropic Claude), and tested on the
hardware listed above. These documents and projects were used as references:

- ST UM1865: BlueNRG-MS Bluetooth LE stack application command interface (ACI)
- ST PM0237: BlueNRG-MS programming manual
- ST STM32CubeL4 B-L475E-IOT01A BLE applications (HeartRate, P2P_LedButton)
- Zephyr `drivers/bluetooth/hci/hci_spi_st.c`
- [stm32duino/STM32duinoBLE](https://github.com/stm32duino/STM32duinoBLE)
- [tobymurray/wrist-rs](https://github.com/tobymurray/wrist-rs) (BlueNRG-2 driver)
- [danielgallagher0/bluenrg](https://github.com/danielgallagher0/bluenrg)
- [embassy-rs/trouble](https://github.com/embassy-rs/trouble),
  [embassy-rs/bt-hci](https://github.com/embassy-rs/bt-hci) and
  [embassy-rs/embassy](https://github.com/embassy-rs/embassy) (cyw43)
- [esp-rs/esp-hal](https://github.com/esp-rs/esp-hal) (esp-radio)

## License

MIT. See [LICENSE](LICENSE).
