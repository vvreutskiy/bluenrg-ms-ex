//! HCI check: run trouble's init commands through `ExternalController` and log each result.
#![no_std]
#![no_main]

use bluenrg_ms_ex::BlueNrg;
use bt_hci::cmd::controller_baseband::{HostBufferSize, Reset, SetEventMask, SetEventMaskPage2};
use bt_hci::cmd::info::{ReadBdAddr, ReadLocalVersionInformation};
use bt_hci::cmd::le::{LeReadBufferSize, LeReadFilterAcceptListSize, LeSetEventMask};
use bt_hci::controller::{Controller, ControllerCmdSync, ExternalController};
use bt_hci::param::{EventMask, EventMaskPage2, LeEventMask};
use defmt::{error, info, warn};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, dma, interrupt, peripherals};
use embassy_time::{Delay, Duration, with_timeout};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
    DMA2_CHANNEL1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_CHANNEL2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
});

/// Runs one command, logs the result and returns `true` on success.
macro_rules! run {
    ($ctrl:expr, $name:literal, $cmd:expr) => {{
        match ControllerCmdSync::exec($ctrl, &$cmd).await {
            Ok(v) => {
                info!("{}: ok {}", $name, v);
                true
            }
            Err(e) => {
                warn!("{}: {}", $name, e);
                false
            }
        }
    }};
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
    let ctrl: ExternalController<_, 10> = ExternalController::new(BlueNrg::new(bus, cs, irq, rst, Delay));

    // Command replies only arrive while someone polls `read()` (trouble's RxRunner does this).
    let rx_loop = async {
        loop {
            let mut buf = [0u8; 259];
            match ctrl.read(&mut buf).await {
                Ok(pkt) => info!("rx: {}", pkt),
                Err(e) => {
                    error!("rx error: {}", e);
                    return;
                }
            }
        }
    };

    let cmds = async {
        let c = &ctrl;
        // The same commands and masks as trouble-host 0.8 `ControlRunner::run`.
        let mut ok = run!(c, "Reset", Reset::new());
        ok &= run!(c, "ReadLocalVersionInformation", ReadLocalVersionInformation::new());
        ok &= run!(
            c,
            "SetEventMask",
            SetEventMask::new(
                EventMask::new()
                    .enable_le_meta(true)
                    .enable_conn_request(true)
                    .enable_conn_complete(true)
                    .enable_hardware_error(true)
                    .enable_disconnection_complete(true)
                    .enable_encryption_change_v1(true)
                    .enable_encryption_key_refresh_complete(true),
            )
        );
        // trouble accepts only UNKNOWN_CMD here.
        run!(c, "SetEventMaskPage2", SetEventMaskPage2::new(EventMaskPage2::new().enable_encryption_change_v2(true)));
        ok &= run!(
            c,
            "LeSetEventMask",
            LeSetEventMask::new(
                LeEventMask::new()
                    .enable_le_conn_complete(true)
                    .enable_le_enhanced_conn_complete_v1(true)
                    .enable_le_conn_update_complete(true)
                    .enable_le_adv_set_terminated(true)
                    .enable_le_adv_report(true)
                    .enable_le_scan_timeout(true)
                    .enable_le_ext_adv_report(true)
                    .enable_le_long_term_key_request(true)
                    .enable_le_phy_update_complete(true)
                    .enable_le_data_length_change(true),
            )
        );
        ok &= run!(c, "LeReadFilterAcceptListSize", LeReadFilterAcceptListSize::new());
        ok &= run!(c, "LeReadBufferSize", LeReadBufferSize::new());
        // trouble ignores any error here.
        run!(c, "HostBufferSize", HostBufferSize::new(251, 0, 4, 0));
        ok &= run!(c, "ReadBdAddr", ReadBdAddr::new());
        // A second Reset must work too: trouble restarts call it again.
        ok &= run!(c, "Reset (again)", Reset::new());
        ok
    };

    let ok = match with_timeout(Duration::from_secs(5), select(cmds, rx_loop)).await {
        Ok(Either::First(ok)) => ok,
        Ok(Either::Second(())) => false,
        Err(_) => {
            error!("timeout: a command got no reply within 5 s");
            false
        }
    };
    info!("hci test done, ok = {}", ok);
    use cortex_m_semihosting::debug::{EXIT_FAILURE, EXIT_SUCCESS, exit};
    exit(if ok { EXIT_SUCCESS } else { EXIT_FAILURE });
    loop {
        cortex_m::asm::wfi();
    }
}
