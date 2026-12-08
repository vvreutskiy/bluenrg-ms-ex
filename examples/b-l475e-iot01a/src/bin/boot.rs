//! Boot check: reset the BlueNRG-MS 3 times and log the first frame after each reset.
//! Expect `04 FF 03 01 00 01` (EVT_BLUE_INITIALIZED, reason 1 = normal start).
#![no_std]
#![no_main]

use bluenrg_ms_ex::spi::Link;
use defmt::{error, info};
use embassy_executor::Spawner;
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

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());

    let mut cfg = spi::Config::default();
    cfg.frequency = Hertz(1_000_000); // bring-up speed; the chip allows 8 MHz
    // SPI3: SCK PC10, MOSI PC12, MISO PC11. DMA2 CH2 = SPI3_TX, CH1 = SPI3_RX (RM0351 table 45).
    let bus = Spi::new(p.SPI3, p.PC10, p.PC12, p.PC11, p.DMA2_CH2, p.DMA2_CH1, Irqs, cfg);
    let cs = Output::new(p.PD13, Level::High, Speed::VeryHigh);
    let rst = Output::new(p.PA8, Level::Low, Speed::Low);
    // Pull-down: IRQ high at reset starts the updater.
    let irq = ExtiInput::new(p.PE6, p.EXTI6, Pull::Down, Irqs);
    let mut irq = irq;
    let mut link = Link::new(bus, cs, rst, Delay);

    let mut buf = [0u8; 64];
    let mut ok = true;
    for run in 0..3 {
        link.hard_reset().await.unwrap();
        match with_timeout(Duration::from_secs(1), bluenrg_ms_ex::spi::wait_irq(&mut irq)).await {
            Err(_) => {
                error!("run {}: no IRQ within 1 s after reset", run);
                ok = false;
                continue;
            }
            Ok(r) => r.unwrap(),
        }
        let n = link.read(&mut irq, &mut buf).await.unwrap();
        info!("run {}: frame {=[u8]:02x}", run, &buf[..n]);
        if buf[..n] == [0x04, 0xFF, 0x03, 0x01, 0x00, 0x01] {
            info!("run {}: EVT_BLUE_INITIALIZED, normal start", run);
        } else {
            error!("run {}: unexpected frame", run);
            ok = false;
        }
    }
    info!("boot test done, ok = {}", ok);
    // Semihosting exit: `probe-rs run` returns 0 on pass, 1 on fail, and stops by itself.
    use cortex_m_semihosting::debug::{EXIT_FAILURE, EXIT_SUCCESS, exit};
    exit(if ok { EXIT_SUCCESS } else { EXIT_FAILURE });
    loop {
        cortex_m::asm::wfi();
    }
}
