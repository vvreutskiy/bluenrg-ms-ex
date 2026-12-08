//! BlueNRG-MS SPI framing (UM1865 section 4, ST Cube `hw_spi.c`).
//!
//! Every transaction is one CS-low window. The host clocks a 5-byte header
//! `[op, 0, 0, 0, 0]`; the chip answers `[0x02, room_lo, room_hi, count_lo, count_hi]`.
//! Sizes are only valid when byte 0 is `0x02`.

use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::digital::Wait;
use embedded_hal_async::spi::SpiBus;

use crate::Error;

const OP_WRITE: u8 = 0x0A;
const OP_READ: u8 = 0x0B;
const READY: u8 = 0x02;
/// Wait between header attempts. Covers the CS min high time (625 ns).
const RETRY_US: u32 = 50;
/// A write gives up after this much time spent in retries.
const WRITE_TIMEOUT_US: u32 = 100_000;
/// Read header attempts while IRQ is high (Zephyr `IRQ_HIGH_MAX_READ`).
const READ_ATTEMPTS: u32 = 15;
/// Guard after a read frame: IRQ can stay high for a short time (Cube `SPI_END_RECEIVE_FIX_TIMEOUT`).
const READ_GUARD_US: u32 = 100;
/// RESET low time. Cube uses about 1.5 ms, STM32duino 5 ms.
const RESET_MS: u32 = 5;

/// Raises CS when dropped, so a cancelled future never leaves CS low.
struct CsGuard<'a, CS: OutputPin>(&'a mut CS);

impl<CS: OutputPin> Drop for CsGuard<'_, CS> {
    fn drop(&mut self) {
        let _ = self.0.set_high();
    }
}

/// SPI link to the chip: bus, chip select, RESET and a delay source.
///
/// The link owns CS, because the data phase depends on the header reply
/// inside the same CS window. So it takes a `SpiBus`, not a `SpiDevice`.
/// The IRQ pin is not part of the link: only the reader owns it, so a reader
/// that waits for IRQ never blocks a writer.
pub struct Link<SPI, CS, RST, D> {
    spi: SPI,
    cs: CS,
    rst: RST,
    delay: D,
}

impl<SPI, CS, RST, D> Link<SPI, CS, RST, D>
where
    SPI: SpiBus,
    CS: OutputPin,
    RST: OutputPin,
    D: DelayNs,
{
    /// Creates the link. Drive CS high before you call this.
    pub fn new(spi: SPI, cs: CS, rst: RST, delay: D) -> Self {
        Self { spi, cs, rst, delay }
    }

    /// Pulses RESET. The chip sends `EVT_BLUE_INITIALIZED` when it is up.
    /// IRQ must be low here, or the chip starts its updater.
    pub async fn hard_reset(&mut self) -> Result<(), Error> {
        self.cs.set_high().map_err(|_| Error::Pin)?;
        self.rst.set_low().map_err(|_| Error::Pin)?;
        self.delay.delay_ms(RESET_MS).await;
        self.rst.set_high().map_err(|_| Error::Pin)?;
        Ok(())
    }

    /// Sleeps with the link's delay. The transport uses it for its bounded waits.
    pub(crate) async fn sleep_us(&mut self, us: u32) {
        self.delay.delay_us(us).await;
    }

    /// Writes one complete HCI packet (type byte first).
    ///
    /// Splits the packet into frames of at most the room the chip announces.
    pub async fn write(&mut self, packet: &[u8]) -> Result<(), Error> {
        let mut sent = 0;
        let mut waited_us = 0;
        while sent < packet.len() {
            self.cs.set_low().map_err(|_| Error::Pin)?;
            let cs = CsGuard(&mut self.cs);
            let hdr = header(&mut self.spi, OP_WRITE).await?;
            let room = u16::from_le_bytes([hdr[1], hdr[2]]) as usize;
            let ready = hdr[0] == READY && room > 0;
            if ready {
                let n = room.min(packet.len() - sent);
                self.spi.write(&packet[sent..sent + n]).await.map_err(|_| Error::Spi)?;
                sent += n;
            }
            self.spi.flush().await.map_err(|_| Error::Spi)?;
            drop(cs);
            if ready {
                self.delay.delay_us(1).await;
            } else {
                if waited_us >= WRITE_TIMEOUT_US {
                    return Err(Error::Timeout);
                }
                self.delay.delay_us(RETRY_US).await;
                waited_us += RETRY_US;
            }
        }
        Ok(())
    }

    /// Reads one frame into `buf` and returns the byte count.
    ///
    /// Returns 0 if IRQ is low or the chip announces no data after
    /// `READ_ATTEMPTS` headers. A frame can hold part of a packet or several
    /// packets; the caller reassembles them. `buf` must not be empty.
    pub async fn read<IRQ: InputPin>(&mut self, irq: &mut IRQ, buf: &mut [u8]) -> Result<usize, Error> {
        for _ in 0..READ_ATTEMPTS {
            // Never hold CS low while IRQ is low: the chip uses this to enter sleep.
            if !irq.is_high().map_err(|_| Error::Pin)? {
                return Ok(0);
            }
            self.cs.set_low().map_err(|_| Error::Pin)?;
            let cs = CsGuard(&mut self.cs);
            let hdr = header(&mut self.spi, OP_READ).await?;
            let count = u16::from_le_bytes([hdr[3], hdr[4]]) as usize;
            if hdr[0] == READY && count > 0 {
                let n = count.min(buf.len());
                buf[..n].fill(0xFF);
                self.spi.transfer_in_place(&mut buf[..n]).await.map_err(|_| Error::Spi)?;
                self.spi.flush().await.map_err(|_| Error::Spi)?;
                drop(cs);
                self.delay.delay_us(READ_GUARD_US).await;
                return Ok(n);
            }
            self.spi.flush().await.map_err(|_| Error::Spi)?;
            drop(cs);
            self.delay.delay_us(RETRY_US).await;
        }
        Ok(0)
    }
}

/// Waits until the chip has data. Level-based, so a missed edge does no harm.
pub async fn wait_irq<IRQ: InputPin + Wait>(irq: &mut IRQ) -> Result<(), Error> {
    if irq.is_high().map_err(|_| Error::Pin)? {
        return Ok(());
    }
    irq.wait_for_high().await.map_err(|_| Error::Pin)
}

/// Exchanges the 5-byte header. Uses a fresh buffer for each attempt.
async fn header<SPI: SpiBus>(spi: &mut SPI, op: u8) -> Result<[u8; 5], Error> {
    let mut hdr = [op, 0, 0, 0, 0];
    spi.transfer_in_place(&mut hdr).await.map_err(|_| Error::Spi)?;
    Ok(hdr)
}
