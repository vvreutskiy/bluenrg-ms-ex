//! Central check: trouble central. Scans for `SCAN_SECS`, then connects to the trouble
//! `ble_bas_peripheral` example (nRF52840-DK). With `--features security` it pairs first (LESC Just
//! Works) and the peer is `ble_bas_peripheral_sec` (same address). It reads the battery level, waits for
//! notifications, disconnects and exits. Exit code 0 = pass, 1 = fail or timeout.
#![no_std]
#![no_main]

use core::cell::Cell;

use bluenrg_ms_ex::BlueNrg;
use bluenrg_ms_ex::aci::SetTxPowerLevel;
use bt_hci::controller::ExternalController;
use defmt::{error, info};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, dma, interrupt, peripherals};
use embassy_time::{Delay, Duration, Instant, Timer};
use trouble_host::prelude::*;
use {defmt_rtt as _, panic_probe as _};

const TIMEOUT_SECS: u64 = 60;
const TX_DBM: i8 = -2;
const SCAN_SECS: u64 = 5;
const READS: usize = 3;
const NOTIFICATIONS: usize = 2;
/// Address of trouble's `ble_bas_peripheral` example (FF:E4:05:1A:8F:FF, LSB first).
const TARGET: [u8; 6] = [0xff, 0x8f, 0x1a, 0x05, 0xe4, 0xff];

bind_interrupts!(struct Irqs {
    EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
    DMA2_CHANNEL1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_CHANNEL2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
});

/// Counts advertising reports, and the reports from the target.
#[derive(Default)]
struct Reports {
    all: Cell<u32>,
    target: Cell<u32>,
}

impl EventHandler for Reports {
    fn on_adv_reports(&self, mut it: LeAdvReportsIter<'_>) {
        while let Some(Ok(r)) = it.next() {
            self.all.set(self.all.get() + 1);
            if r.addr.raw() == TARGET {
                if self.target.get() == 0 {
                    info!("[scan] target seen, rssi {}", r.rssi);
                }
                self.target.set(self.target.get() + 1);
            }
        }
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());
    let mut cfg = spi::Config::default();
    cfg.frequency = Hertz(1_000_000);
    let bus = Spi::new(p.SPI3, p.PC10, p.PC12, p.PC11, p.DMA2_CH2, p.DMA2_CH1, Irqs, cfg);
    let cs = Output::new(p.PD13, Level::High, Speed::VeryHigh);
    let rst = Output::new(p.PA8, Level::Low, Speed::Low);
    let irq = ExtiInput::new(p.PE6, p.EXTI6, Pull::Down, Irqs);
    let controller: ExternalController<_, 10> = ExternalController::new(BlueNrg::new(bus, cs, irq, rst, Delay));

    // Static random address from the STM32 unique ID (see peripheral.rs).
    let uid = embassy_stm32::uid::uid();
    let mut addr = [uid[0], uid[1], uid[2], uid[4], uid[5], uid[6]];
    addr[5] |= 0xC0;
    let address = Address::random(addr);
    info!("address {}", address);

    let mut resources: HostResources<DefaultPacketPool, 1, 3> = HostResources::new();
    let t0 = Instant::now();
    let stack = trouble_host::new(controller, &mut resources).set_random_address(address).build();
    // With `security`, `new()` makes the first P-256 key pair in software, so this is its time.
    info!("[host] new+build took {} ms (security: {})", t0.elapsed().as_millis(), cfg!(feature = "security"));
    let mut runner = stack.runner();
    let mut central = stack.central();
    let reports = Reports::default();

    let ble = async {
        if let Err(e) = runner.run_with_handler(&reports).await {
            defmt::panic!("runner: {}", defmt::Debug2Format(&e));
        }
    };
    let app = async {
        if let Err(e) = stack.command(SetTxPowerLevel::from_dbm(TX_DBM)).await {
            defmt::panic!("tx power: {}", defmt::Debug2Format(&e));
        }
        info!("tx power {} dBm set", TX_DBM);
        // 1. Scan.
        {
            let mut scanner = Scanner::new(&mut central);
            let config = ScanConfig { active: true, ..Default::default() };
            let _session = match scanner.scan(&config).await {
                Ok(s) => s,
                Err(e) => defmt::panic!("scan: {}", defmt::Debug2Format(&e)),
            };
            Timer::after_secs(SCAN_SECS).await;
        }
        // Dropping the session only cancels it; the runner sends LeSetScanEnable(false) later.
        // The BlueNRG-MS rejects LeCreateConn while scanning (Command Disallowed).
        // shortcut: fixed wait, replace if trouble gets an awaitable scan stop.
        Timer::after_millis(200).await;
        info!("[scan] {} reports, {} from target", reports.all.get(), reports.target.get());
        if reports.target.get() == 0 {
            return false;
        }

        // 2. Connect.
        let target = Address::random(TARGET);
        let config = ConnectConfig {
            connect_params: Default::default(),
            scan_config: ScanConfig { filter_accept_list: &[target], ..Default::default() },
        };
        let conn = match central.connect(&config).await {
            Ok(c) => c,
            Err(e) => defmt::panic!("connect: {}", defmt::Debug2Format(&e)),
        };
        info!("[central] connected");

        // Pair (LESC Just Works); the peer's level characteristic needs an encrypted link.
        #[cfg(feature = "security")]
        {
            let t = Instant::now();
            if let Err(e) = conn.request_security() {
                defmt::panic!("request_security: {}", defmt::Debug2Format(&e));
            }
            loop {
                match conn.next().await {
                    ConnectionEvent::PairingComplete { security_level, .. } => {
                        info!("[sec] pairing complete: {} in {} ms", security_level, t.elapsed().as_millis());
                        if security_level < SecurityLevel::Encrypted {
                            return false;
                        }
                        break;
                    }
                    ConnectionEvent::PairingFailed(e) => {
                        error!("[sec] pairing failed: {}", defmt::Debug2Format(&e));
                        return false;
                    }
                    ConnectionEvent::Disconnected { reason } => {
                        error!("[sec] disconnected during pairing: {}", defmt::Debug2Format(&reason));
                        return false;
                    }
                    _ => {}
                }
            }
        }
        let client = match GattClient::<_, DefaultPacketPool, 10>::new(&stack, &conn).await {
            Ok(c) => c,
            Err(e) => defmt::panic!("gatt client: {}", defmt::Debug2Format(&e)),
        };

        // 3. Read and subscribe.
        let gatt = async {
            let services = client.services_by_uuid(&Uuid::new_short(0x180f)).await.ok()?;
            let service = services.first()?.clone();
            let c: Characteristic<u8> = client.characteristic_by_uuid(&service, &Uuid::new_short(0x2a19)).await.ok()?;
            for _ in 0..READS {
                let mut data = [0u8; 1];
                client.read_characteristic(&c, &mut data).await.ok()?;
                info!("[central] read level {}", data[0]);
                Timer::after_millis(500).await;
            }
            let mut listener = client.subscribe(&c, false).await.ok()?;
            for _ in 0..NOTIFICATIONS {
                let n = listener.next().await;
                info!("[central] notified level {}", n.as_ref()[0]);
            }
            Some(())
        };
        let ok = match select(client.task(), gatt).await {
            Either::First(r) => {
                error!("[central] gatt task ended: {}", defmt::Debug2Format(&r));
                false
            }
            Either::Second(r) => r.is_some(),
        };

        // 4. Disconnect.
        conn.disconnect();
        Timer::after_millis(500).await;
        info!("[central] disconnected");
        ok
    };

    let pass = match select(select(ble, app), Timer::after(Duration::from_secs(TIMEOUT_SECS))).await {
        Either::First(Either::Second(ok)) => ok,
        Either::First(Either::First(())) => false,
        Either::Second(()) => {
            error!("timeout after {} s", TIMEOUT_SECS);
            false
        }
    };
    if pass {
        info!("central test PASS");
        cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);
    } else {
        error!("central test FAIL");
        cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_FAILURE);
    }
    loop {
        cortex_m::asm::wfi();
    }
}
