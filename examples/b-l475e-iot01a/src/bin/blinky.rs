#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());
    // LED2 (green) on the B-L475E-IOT01A.
    let mut led = Output::new(p.PB14, Level::Low, Speed::Low);
    let mut n: u32 = 0;
    loop {
        led.toggle();
        info!("blink {}", n);
        n = n.wrapping_add(1);
        Timer::after_millis(1000).await;
    }
}
