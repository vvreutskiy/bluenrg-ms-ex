//! Peripheral check: trouble peripheral with a Battery Service. Advertises as "bluenrg-ms",
//! notifies the battery level every 2 s while connected, and exits after `RUN_SECS`.
#![no_std]
#![no_main]

use bluenrg_ms_ex::BlueNrg;
use bluenrg_ms_ex::aci::SetTxPowerLevel;
use bt_hci::controller::ExternalController;
use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_futures::select::select;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, dma, interrupt, peripherals};
use embassy_time::{Delay, Timer};
use trouble_host::prelude::*;
use {defmt_rtt as _, panic_probe as _};

/// The test firmware exits after this time, so `probe-rs run` stops by itself.
const RUN_SECS: u64 = 60;
const NAME: &str = "bluenrg-ms";
/// TX power in dBm, fixed at build time. Default -2, the level ST Cube uses. PowerShell:
/// `$env:TX_DBM="8"; cargo run --release --bin peripheral`, then `Remove-Item Env:TX_DBM`.
const TX_DBM: i8 = match option_env!("TX_DBM") {
    Some(s) => match i8::from_str_radix(s, 10) {
        Ok(v) => v,
        Err(_) => panic!("TX_DBM must be an i8"),
    },
    None => -2,
};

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
    #[characteristic(uuid = characteristic::BATTERY_LEVEL, read, notify, value = 10)]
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

    // The chip has no public address (ReadBdAddr = FF:FF:FF:FF:FF:FF). Make a static random
    // address from the STM32 unique ID; the 2 top bits of a static address must be 1.
    let uid = embassy_stm32::uid::uid();
    let mut addr = [uid[0], uid[1], uid[2], uid[4], uid[5], uid[6]];
    addr[5] |= 0xC0;
    let address = Address::random(addr);
    info!("address {}", address);

    let mut resources: HostResources<DefaultPacketPool, 1, 2> = HostResources::new();
    let stack = trouble_host::new(controller, &mut resources).set_random_address(address).build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();
    let server = Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: NAME,
        appearance: &appearance::power_device::GENERIC_POWER_DEVICE,
    }))
    .unwrap();

    let app = async {
        if let Err(e) = stack.command(SetTxPowerLevel::from_dbm(TX_DBM)).await {
            defmt::panic!("tx power: {}", defmt::Debug2Format(&e));
        }
        info!("tx power {} dBm set", TX_DBM);
        loop {
            let conn = match advertise(&mut peripheral, &server).await {
                Ok(c) => c,
                Err(e) => defmt::panic!("advertise: {}", defmt::Debug2Format(&e)),
            };
            select(gatt_events(&conn), notify(&server, &conn)).await;
        }
    };
    let ble = async {
        if let Err(e) = runner.run().await {
            defmt::panic!("runner: {}", defmt::Debug2Format(&e));
        }
    };
    // `ble` and `app` never return, so only the timer ends this.
    select(join(ble, app), Timer::after_secs(RUN_SECS)).await;
    info!("peripheral test done after {} s", RUN_SECS);
    cortex_m_semihosting::debug::exit(cortex_m_semihosting::debug::EXIT_SUCCESS);
    loop {
        cortex_m::asm::wfi();
    }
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

async fn gatt_events<P: PacketPool>(conn: &GattConnection<'_, '_, P>) {
    loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { reason } => {
                info!("[gatt] disconnected: {}", reason);
                return;
            }
            GattConnectionEvent::Gatt { event } => {
                if let GattEvent::Read(e) = &event {
                    info!("[gatt] read handle {}", e.handle());
                }
                match event.accept() {
                    Ok(reply) => reply.send().await,
                    Err(e) => warn!("[gatt] reply error: {}", defmt::Debug2Format(&e)),
                }
            }
            _ => {}
        }
    }
}

async fn notify<P: PacketPool>(server: &Server<'_>, conn: &GattConnection<'_, '_, P>) {
    let level = server.battery_service.level;
    let mut tick: u8 = 0;
    loop {
        tick = tick.wrapping_add(1) % 101;
        if level.notify(conn, &tick, true).await.is_err() {
            info!("[notify] stopped");
            return;
        }
        info!("[notify] level {}", tick);
        Timer::after_secs(2).await;
    }
}
