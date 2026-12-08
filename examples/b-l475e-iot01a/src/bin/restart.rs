//! Run-time restart check (PLAN "Later 2"). Two rounds, each with a fresh trouble stack.
//! Round 0 advertises as "bluenrg-ms", then pulses RESET behind the driver's back: `run()` must
//! end with `Controller(Restarted(1))`. Round 1 rebuilds the stack and advertises as "bluenrg-r1"
//! for 25 s: this proves HCI Reset brought LL-only back. Check it with
//! `uv run --no-project tools/peer/peer.py scan --name bluenrg-r1 --timeout 40`.
//! Exit code 0 = pass, 1 = fail or timeout.
#![no_std]
#![no_main]

use bluenrg_ms::BlueNrg;
use bt_hci::controller::ExternalController;
use defmt::{error, info};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Peripherals, bind_interrupts, dma, interrupt, peripherals};
use embassy_time::{Delay, Duration, Timer, with_timeout};
use trouble_host::prelude::*;
use {defmt_rtt as _, panic_probe as _};

const NAMES: [&str; 2] = ["bluenrg-ms", "bluenrg-r1"];
/// How long each round advertises.
const ADV_SECS: [u64; 2] = [5, 25];

bind_interrupts!(struct Irqs {
    EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
    DMA2_CHANNEL1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_CHANNEL2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut p = embassy_stm32::init(Default::default());
    let mut resources: HostResources<DefaultPacketPool, 1, 2> = HostResources::new();
    let pass = run_round(&mut p, &mut resources, 0).await && run_round(&mut p, &mut resources, 1).await;
    info!("restart test {}", if pass { "passed" } else { "FAILED" });
    let code = if pass { cortex_m_semihosting::debug::EXIT_SUCCESS } else { cortex_m_semihosting::debug::EXIT_FAILURE };
    cortex_m_semihosting::debug::exit(code);
    loop {
        cortex_m::asm::wfi();
    }
}

/// One round with a fresh driver and trouble stack. Returns true if the round behaved as expected.
async fn run_round(p: &mut Peripherals, resources: &mut HostResources<DefaultPacketPool, 1, 2>, round: usize) -> bool {
    let mut cfg = spi::Config::default();
    cfg.frequency = Hertz(1_000_000);
    let bus = Spi::new(p.SPI3.reborrow(), p.PC10.reborrow(), p.PC12.reborrow(), p.PC11.reborrow(), p.DMA2_CH2.reborrow(), p.DMA2_CH1.reborrow(), Irqs, cfg);
    let cs = Output::new(p.PD13.reborrow(), Level::High, Speed::VeryHigh);
    let rst = Output::new(p.PA8.reborrow(), Level::Low, Speed::Low);
    let irq = ExtiInput::new(p.PE6.reborrow(), p.EXTI6.reborrow(), Pull::Down, Irqs);
    let controller: ExternalController<_, 10> = ExternalController::new(BlueNrg::new(bus, cs, irq, rst, Delay));

    let uid = embassy_stm32::uid::uid();
    let mut addr = [uid[0], uid[1], uid[2], uid[4], uid[5], uid[6]];
    addr[5] |= 0xC0;
    let address = Address::random(addr);
    info!("[round {}] address {}", round, address);

    let stack = trouble_host::new(controller, resources).set_random_address(address).build();
    let mut runner = stack.runner();
    let mut peripheral = stack.peripheral();
    let pulsed = core::cell::Cell::new(false);
    let app = async {
        let mut adv = [0; 31];
        let Ok(len) = AdStructure::encode_slice(
            &[
                AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
                AdStructure::CompleteLocalName(NAMES[round].as_bytes()),
            ],
            &mut adv[..],
        ) else {
            error!("[round {}] adv data does not fit", round);
            return false;
        };
        // Keep the advertiser alive; nobody connects.
        let Ok(_adv) = peripheral
            .advertise(
                &Default::default(),
                Advertisement::ConnectableScannableUndirected { adv_data: &adv[..len], scan_data: &[] },
            )
            .await
        else {
            error!("[round {}] advertise failed", round);
            return false;
        };
        info!("[round {}] advertising as {}", round, NAMES[round]);
        Timer::after_secs(ADV_SECS[round]).await;
        if round == 0 {
            if !pulse_reset().await {
                error!("[round 0] IRQ not idle, no RESET pulsed");
                return false;
            }
            pulsed.set(true);
            info!("[round 0] RESET pulsed");
            Timer::after_secs(2).await; // run() must fail before this ends
        }
        true
    };
    // A timeout covers an async hang in run() or in the app.
    match with_timeout(Duration::from_secs(ADV_SECS[round] + 10), select(runner.run(), app)).await {
        Ok(Either::First(Err(BleHostError::Controller(bluenrg_ms::Error::Restarted(r))))) if round == 0 && r == 1 && pulsed.get() => {
            info!("[round 0] runner ended with Restarted({})", r);
            true
        }
        Ok(Either::Second(true)) if round == 1 => true,
        Ok(Either::First(Err(BleHostError::Controller(e)))) => {
            error!("[round {}] unexpected driver error {}", round, e);
            false
        }
        Ok(Either::First(_)) => {
            error!("[round {}] runner ended with another result", round);
            false
        }
        Ok(Either::Second(_)) => {
            error!("[round {}] app ended before the expected runner error", round);
            false
        }
        Err(_) => {
            error!("[round {}] timeout", round);
            false
        }
    }
}

/// Restarts the chip behind the driver's back, like a watchdog or a glitch would.
/// Returns false if IRQ never went low.
async fn pulse_reset() -> bool {
    use embassy_stm32::pac::gpio::vals::Idr;
    use embassy_stm32::pac::{GPIOA, GPIOE};
    // IRQ (PE6) high at reset starts the updater (reason 4): wait until the chip is idle.
    for _ in 0..1000 {
        if GPIOE.idr().read().idr(6) == Idr::LOW {
            GPIOA.bsrr().write(|w| w.set_br(8, true));
            Timer::after_millis(5).await;
            GPIOA.bsrr().write(|w| w.set_bs(8, true));
            return true;
        }
        Timer::after_micros(100).await;
    }
    false
}
