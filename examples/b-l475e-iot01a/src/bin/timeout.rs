//! Reset timeout check. Round 1 holds RESET low behind the driver, so the chip never boots:
//! the reader must end with `Error::Timeout` about 1 s after HCI Reset. Round 2 releases RESET
//! and sends HCI Reset again on the same driver: it must succeed.
//! Exit code 0 = pass, 1 = fail or hang.
#![no_std]
#![no_main]

use core::cell::Cell;
use core::convert::Infallible;

use bluenrg_ms_ex::{BlueNrg, Error};
use bt_hci::cmd::controller_baseband::Reset;
use bt_hci::cmd::info::ReadLocalVersionInformation;
use bt_hci::controller::{Controller, ControllerCmdSync, ExternalController};
use defmt::{error, info};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, dma, interrupt, peripherals};
use embassy_time::{Delay, Duration, Instant, with_timeout};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    EXTI9_5 => exti::InterruptHandler<interrupt::typelevel::EXTI9_5>;
    DMA2_CHANNEL1 => dma::InterruptHandler<peripherals::DMA2_CH1>;
    DMA2_CHANNEL2 => dma::InterruptHandler<peripherals::DMA2_CH2>;
});

/// RESET pin that ignores `set_high` while `hold` is set, so the chip stays in reset.
struct HoldRst<'a> {
    pin: Output<'a>,
    hold: &'a Cell<bool>,
}

impl embedded_hal::digital::ErrorType for HoldRst<'_> {
    type Error = Infallible;
}

impl embedded_hal::digital::OutputPin for HoldRst<'_> {
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.pin.set_low();
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Infallible> {
        if !self.hold.get() {
            self.pin.set_high();
        }
        Ok(())
    }
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());
    let mut cfg = spi::Config::default();
    cfg.frequency = Hertz(1_000_000);
    let bus = Spi::new(p.SPI3, p.PC10, p.PC12, p.PC11, p.DMA2_CH2, p.DMA2_CH1, Irqs, cfg);
    let cs = Output::new(p.PD13, Level::High, Speed::VeryHigh);
    let hold = Cell::new(true);
    let rst = HoldRst { pin: Output::new(p.PA8, Level::Low, Speed::Low), hold: &hold };
    let irq = ExtiInput::new(p.PE6, p.EXTI6, Pull::Down, Irqs);
    let ctrl: ExternalController<_, 10> = ExternalController::new(BlueNrg::new(bus, cs, irq, rst, Delay));

    // Polled first, as in trouble: the reader already waits when HCI Reset is written.
    let rx_error = async {
        loop {
            let mut buf = [0u8; 259];
            if let Err(e) = ctrl.read(&mut buf).await {
                return e;
            }
        }
    };

    let test = async {
        let t0 = Instant::now();
        let r1 = select(rx_error, ControllerCmdSync::<Reset>::exec(&ctrl, &Reset::new())).await;
        let ms1 = t0.elapsed().as_millis();
        let ok1 = match r1 {
            Either::First(e) => {
                info!("round 1: {} after {} ms", e, ms1);
                e == Error::Timeout && (1005..=1500).contains(&ms1)
            }
            Either::Second(r) => {
                error!("round 1: Reset ended first: ok = {}", r.is_ok());
                false
            }
        };

        hold.set(false);
        let rx_error = async {
            loop {
                let mut buf = [0u8; 259];
                if let Err(e) = ctrl.read(&mut buf).await {
                    return e;
                }
            }
        };
        let t1 = Instant::now();
        let r2 = select(rx_error, async {
            ControllerCmdSync::<Reset>::exec(&ctrl, &Reset::new()).await?;
            ControllerCmdSync::<ReadLocalVersionInformation>::exec(&ctrl, &ReadLocalVersionInformation::new()).await
        })
        .await;
        let ms2 = t1.elapsed().as_millis();
        let ok2 = match r2 {
            Either::Second(Ok(ver)) => {
                info!("round 2: Reset ok, version {} after {} ms", ver, ms2);
                ms2 <= 100
            }
            Either::Second(Err(e)) => {
                error!("round 2: command failed: {}", e);
                false
            }
            Either::First(e) => {
                error!("round 2: rx error {}", e);
                false
            }
        };
        ok1 && ok2
    };

    let ok = match with_timeout(Duration::from_secs(10), test).await {
        Ok(ok) => ok,
        Err(_) => {
            error!("timeout: the test did not finish within 10 s");
            false
        }
    };
    if ok {
        info!("timeout test passed");
    } else {
        error!("timeout test FAILED");
    }
    use cortex_m_semihosting::debug::{EXIT_FAILURE, EXIT_SUCCESS, exit};
    exit(if ok { EXIT_SUCCESS } else { EXIT_FAILURE });
    loop {
        cortex_m::asm::wfi();
    }
}
