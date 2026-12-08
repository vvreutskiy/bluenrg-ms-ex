//! Pairing check as peripheral: Battery Service with an encrypted level, at the fixed address that
//! trouble `ble_bas_central_sec` connects to. Exit 0 = paired (LESC Just Works) and the peer read
//! and subscribed the level; 1 = fail or timeout.
//! Build with `BOND=1` for the bonding check: bondable, at the `ble_bas_central_bonding` address;
//! passes when the second connection is encrypted with the stored bond and no new pairing.
#![no_std]
#![no_main]

use bluenrg_ms_ex::BlueNrg;
use bt_hci::controller::ExternalController;
use defmt::{error, info, warn};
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

const BOND: bool = option_env!("BOND").is_some();
/// The test firmware exits after this time, so `probe-rs run` stops by itself.
const RUN_SECS: u64 = if BOND { 120 } else { 60 };
const NAME: &str = "bluenrg-ms";
/// Fixed addresses (LSB first) of trouble `ble_bas_central_bonding` and `ble_bas_central_sec`.
const ADDR: [u8; 6] = if BOND { [0xff, 0x8f, 0x08, 0x05, 0xe4, 0xff] } else { [0xff, 0x8f, 0x1a, 0x05, 0xe4, 0xff] };

bind_interrupts!(struct Irqs {
    EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
    DMA2_CHANNEL1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_CHANNEL2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
});

#[gatt_server]
struct Server {
    battery_service: BatteryService,
}

#[gatt_service(uuid = service::BATTERY)]
struct BatteryService {
    #[characteristic(uuid = characteristic::BATTERY_LEVEL, read, notify, value = 10, permissions(encrypted))]
    level: u8,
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

    let address = Address::random(ADDR);
    info!("address {}, bond mode: {}", address, BOND);

    let mut resources: HostResources<DefaultPacketPool, 1, 2> = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources).set_random_address(address).build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();
    let server = Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: NAME,
        appearance: &appearance::power_device::GENERIC_POWER_DEVICE,
    }))
    .unwrap();

    let ble = async {
        if let Err(e) = runner.run().await {
            error!("runner: {}", defmt::Debug2Format(&e));
        }
    };
    // The stack stays up between the connections, so the RAM bond of the first one is used by the second.
    let app = async {
        if !session(&mut peripheral, &server, true).await {
            return false;
        }
        if !BOND {
            return true;
        }
        info!("[bond] first connection done");
        session(&mut peripheral, &server, false).await
    };
    let pass = match select(select(ble, app), Timer::after(Duration::from_secs(RUN_SECS))).await {
        Either::First(Either::Second(ok)) => ok,
        Either::First(Either::First(())) => false,
        Either::Second(()) => {
            error!("timeout after {} s", RUN_SECS);
            false
        }
    };
    if pass {
        info!("peripheral_sec test PASS");
        cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);
    } else {
        error!("peripheral_sec test FAIL");
        cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_FAILURE);
    }
    loop {
        cortex_m::asm::wfi();
    }
}

/// One connection: advertise, accept, check, disconnect. `first` is false for the bond reconnect.
async fn session<'v, C: Controller>(
    peripheral: &mut Peripheral<'v, C, DefaultPacketPool>,
    server: &Server<'v>,
    first: bool,
) -> bool {
    let Ok(conn) = advertise(peripheral, server).await else {
        error!("advertise failed");
        return false;
    };
    // No await between accept and `set_bondable`: the peer's Pairing Request must not be handled first.
    // It is per connection, so every connection sets it.
    if BOND && conn.raw().set_bondable(true).is_err() {
        error!("set_bondable failed");
        return false;
    }
    let ok = gatt_events(server, &conn, first).await;
    conn.raw().disconnect();
    Timer::after_millis(500).await;
    ok
}

async fn advertise<'v, 's, C: Controller>(
    peripheral: &mut Peripheral<'v, C, DefaultPacketPool>,
    server: &'s Server<'v>,
) -> Result<GattConnection<'v, 's, DefaultPacketPool>, BleHostError<C::Error>> {
    let mut adv = [0; 31];
    let len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::IncompleteServiceUuids16(&[[0x0f, 0x18]]),
            AdStructure::CompleteLocalName(NAME.as_bytes()),
        ],
        &mut adv[..],
    )?;
    let advertiser = peripheral
        .advertise(
            &Default::default(),
            Advertisement::ConnectableScannableUndirected { adv_data: &adv[..len], scan_data: &[] },
        )
        .await?;
    info!("[adv] advertising as {}", NAME);
    let conn = advertiser.accept().await?.with_attribute_server(server)?;
    info!("[adv] connected");
    Ok(conn)
}

/// True when the link is encrypted and the peer read and subscribed the level. A read and a CCCD
/// write only reach us as events when the encrypted permission passed. No notify task: on a bonded
/// reconnect the stored CCCD would make trouble send a Security Request before the link is encrypted.
async fn gatt_events<P: PacketPool>(server: &Server<'_>, conn: &GattConnection<'_, '_, P>, first: bool) -> bool {
    let level = server.battery_service.level;
    let t0 = Instant::now();
    let (mut paired, mut read, mut subscribed) = (false, false, false);
    loop {
        match conn.next().await {
            GattConnectionEvent::PairingComplete { security_level, bond } => {
                info!("[sec] pairing complete: {}, bonded {}, {} ms", security_level, bond.as_ref().is_some_and(|b| b.is_bonded), t0.elapsed().as_millis());
                // The bond reconnect must not pair again. The first connection of a bond run must make a bond.
                if (BOND && !first) || security_level < SecurityLevel::Encrypted || (BOND && !bond.is_some_and(|b| b.is_bonded)) {
                    return false;
                }
                paired = true;
            }
            GattConnectionEvent::Encrypted { security_level, bond } => {
                info!("[sec] encrypted: {}, bond {}", security_level, bond.is_some());
                if BOND && !first {
                    if bond.is_none() || security_level < SecurityLevel::Encrypted {
                        return false;
                    }
                    paired = true;
                }
            }
            GattConnectionEvent::PairingFailed(e) => {
                error!("[sec] pairing failed: {}", defmt::Debug2Format(&e));
                return false;
            }
            GattConnectionEvent::BondLost => {
                error!("[sec] bond lost");
                return false;
            }
            GattConnectionEvent::Disconnected { reason } => {
                error!("[gatt] disconnected: {}", reason);
                return false;
            }
            GattConnectionEvent::Gatt { event } => {
                match &event {
                    GattEvent::Read(e) if e.handle() == level.handle => {
                        info!("[gatt] read level");
                        read = true;
                    }
                    GattEvent::Write(e) if Some(e.handle()) == level.cccd_handle => {
                        info!("[gatt] subscribed level");
                        subscribed = true;
                    }
                    GattEvent::NotAllowed(_) => info!("[gatt] not allowed (link not encrypted)"),
                    _ => {}
                }
                match event.accept() {
                    Ok(reply) => reply.send().await,
                    Err(e) => warn!("[gatt] reply error: {}", defmt::Debug2Format(&e)),
                }
            }
            _ => {}
        }
        if paired && read && subscribed {
            return true;
        }
    }
}
