//! ACI check: run the vendor commands (firmware build, config data, standby and wake) through `ExternalController`.
#![no_std]
#![no_main]

use bluenrg_ms_ex::BlueNrg;
use bluenrg_ms_ex::aci::{DeviceStandby, GetFwBuildNumber, ReadConfigData};
use bt_hci::cmd::controller_baseband::Reset;
use bt_hci::cmd::le::{LeSetRandomAddr, LeSetScanEnable, LeSetScanParams};
use bt_hci::cmd;
use bt_hci::controller::{Controller, ControllerCmdSync, ExternalController};
use bt_hci::param::{AddrKind, BdAddr, LeScanKind, ScanningFilterPolicy};
use defmt::{debug, error, info, warn};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, dma, interrupt, peripherals};
use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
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
                Ok(pkt) => debug!("rx: {}", pkt),
                Err(e) => {
                    error!("rx error: {}", e);
                    return;
                }
            }
        }
    };

    let cmds = async {
        let c = &ctrl;
        // No Reset after the first one. The scan must still start after the standby cycles.
        let mut ok = run!(c, "Reset", Reset::new());
        match ControllerCmdSync::exec(c, &GetFwBuildNumber::new()).await {
            Ok(0x0FA6) => info!("GetFwBuildNumber: ok 0x{:04x}", 0x0FA6u16),
            Ok(v) => {
                warn!("GetFwBuildNumber: 0x{:04x}, expected 0x0FA6", v);
                ok = false;
            }
            Err(e) => {
                warn!("GetFwBuildNumber: {}", e);
                ok = false;
            }
        }
        match ControllerCmdSync::exec(c, &ReadConfigData::ROLE).await {
            Ok([2]) => info!("ReadConfigData::ROLE: ok 2"),
            Ok(v) => {
                warn!("ReadConfigData::ROLE: {}, expected [2]", v);
                ok = false;
            }
            Err(e) => {
                warn!("ReadConfigData::ROLE: {}", e);
                ok = false;
            }
        }
        match ControllerCmdSync::exec(c, &ReadConfigData::PUBLIC_ADDRESS).await {
            Ok(v) if v == [0xFF; 6] => info!("ReadConfigData::PUBLIC_ADDRESS: ok FF x6"),
            Ok(v) => {
                warn!("ReadConfigData::PUBLIC_ADDRESS: {}, expected FF x6", v);
                ok = false;
            }
            Err(e) => {
                warn!("ReadConfigData::PUBLIC_ADDRESS: {}", e);
                ok = false;
            }
        }
        // C5:05:04:03:02:01, LSB first. The scan must still start after the standby cycles.
        ok &= run!(c, "LeSetRandomAddr", LeSetRandomAddr::new(BdAddr::new([0x01, 0x02, 0x03, 0x04, 0x05, 0xC5])));
        for i in 0..3u8 {
            ok &= run!(c, "DeviceStandby", DeviceStandby::new());
            Timer::after_secs(2).await;
            let t = Instant::now();
            match with_timeout(Duration::from_secs(1), ControllerCmdSync::exec(c, &GetFwBuildNumber::new())).await {
                Ok(Ok(0x0FA6)) if t.elapsed().as_millis() < 100 => info!("wake {}: ok 0x0FA6 in {} ms", i, t.elapsed().as_millis()),
                Ok(Ok(0x0FA6)) => {
                    warn!("wake {}: ok 0x0FA6 but slow, {} ms", i, t.elapsed().as_millis());
                    ok = false;
                }
                Ok(Ok(v)) => {
                    warn!("wake {}: 0x{:04x}, expected 0x0FA6", i, v);
                    ok = false;
                }
                Ok(Err(e)) => {
                    warn!("wake {}: {}", i, e);
                    ok = false;
                }
                Err(_) => {
                    warn!("wake {}: no reply within 1 s", i);
                    ok = false;
                }
            }
        }
        // Standby during a scan: status 0x0C. The scan must still start after the standby cycles.
        ok &= run!(
            c,
            "LeSetScanParams",
            LeSetScanParams::new(LeScanKind::Passive, core::time::Duration::from_millis(100).into(), core::time::Duration::from_millis(50).into(), AddrKind::RANDOM, ScanningFilterPolicy::BasicUnfiltered)
        );
        ok &= run!(c, "LeSetScanEnable(true)", LeSetScanEnable::new(true, false));
        match ControllerCmdSync::exec(c, &DeviceStandby::new()).await {
            Err(cmd::Error::Hci(e)) if e == bt_hci::param::Error::CMD_DISALLOWED => {
                info!("DeviceStandby during scan: CMD_DISALLOWED, as expected")
            }
            other => {
                warn!("DeviceStandby during scan: expected CMD_DISALLOWED, got {}", other);
                ok = false;
            }
        }
        ok &= run!(c, "LeSetScanEnable(false)", LeSetScanEnable::new(false, false));
        ok
    };

    let ok = match with_timeout(Duration::from_secs(20), select(cmds, rx_loop)).await {
        Ok(Either::First(ok)) => ok,
        Ok(Either::Second(())) => false,
        Err(_) => {
            error!("timeout: the run took more than 20 s");
            false
        }
    };
    info!("aci test done, ok = {}", ok);
    use cortex_m_semihosting::debug::{EXIT_FAILURE, EXIT_SUCCESS, exit};
    exit(if ok { EXIT_SUCCESS } else { EXIT_FAILURE });
    loop {
        cortex_m::asm::wfi();
    }
}
