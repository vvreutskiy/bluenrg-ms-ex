//! `bt_hci::transport::Transport` on top of the SPI [`Link`].

use core::cell::Cell;

use bt_hci::transport::{PacketKind, PacketToController, PacketToHost, Transport, WithIndicator};
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::digital::Wait;
use embedded_hal_async::spi::SpiBus;

use crate::Error;
use crate::spi::{Link, wait_irq};

/// Largest HCI packet with type byte: an event is 1 + 2 + 255, ACL is bounded the same way by bt-hci.
const MAX_PACKET: usize = 259;
/// RX holds one full packet plus the start of the next one.
const RX_BUF: usize = 2 * MAX_PACKET;

/// Time the intercepted Reset may take after the RESET pulse: boot event plus LL-only reply.
/// Measured about 10 ms at 4 MHz SYSCLK and 1 MHz SPI; 1 s leaves a wide margin.
const RESET_TIMEOUT_US: u32 = 1_000_000;
/// Poll step while the reset sequence waits for IRQ.
const POLL_US: u32 = 1_000;

const OPCODE_RESET: u16 = 0x0C03;
/// `ACI_HAL_WRITE_CONFIG_DATA` (OGF 0x3F, OCF 0x000C).
const OPCODE_WRITE_CONFIG: u16 = 0xFC0C;
/// Write config offset 0x2C (link-layer-only) = 1. UM1865 table 285.
/// Valid only as the first command after a reset.
const LL_ONLY: [u8; 7] = [0x01, 0x0C, 0xFC, 0x03, 0x2C, 0x01, 0x01];
/// Command Complete for HCI Reset, status success. Sent to the host after the LL-only setup.
const RESET_COMPLETE: [u8; 7] = [0x04, 0x0E, 0x04, 0x01, 0x03, 0x0C, 0x00];
/// LE commands (OGF 0x08, OCF) that the chip answers with Command Status UNKNOWN_CMD and that
/// trouble `security` stops on: Set RPA Timeout, Set Address Resolution Enable, Clear Resolving List.
/// Not in UM1865 table 2: the chip has no controller privacy.
const FAKE_OK_OCF: [u8; 3] = [0x2E, 0x2D, 0x29];

/// The chip's UNKNOWN_CMD Command Status for an opcode in `FAKE_OK_OCF`.
fn fake_ok(p: &[u8]) -> bool {
    matches!(p, [0x04, 0x0F, 0x04, 0x01, 0x01, ocf, 0x20] if FAKE_OK_OCF.contains(ocf))
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    /// Start state: no HCI Reset written yet. A boot event here is the chip's power-on one.
    Idle,
    Ready,
    /// RESET was pulsed. The reader drops old data and waits for the boot event.
    ResetPending,
    WaitBoot,
    /// LL-only was sent. The reader waits for its Command Complete.
    WaitLlOnly,
}

impl State {
    /// HCI Reset was written and its reply is not out yet.
    fn resetting(self) -> bool {
        matches!(self, State::ResetPending | State::WaitBoot | State::WaitLlOnly)
    }
}

/// Counters for odd chip behaviour.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Stats {
    /// Bytes dropped because they did not start a valid packet.
    pub dropped: u32,
    /// Packets dropped during the reset sequence, including stale packets from before the reset,
    /// a boot event that arrived before the first reset, and one that came after a Reset that
    /// timed out.
    pub reset_dropped: u32,
    /// Boot events the driver did not ask for. Each one ended `read()` with [`Error::Restarted`].
    pub unexpected_boots: u32,
}

struct Reader<IRQ> {
    irq: IRQ,
    buf: [u8; RX_BUF],
    len: usize,
}

/// BlueNRG-MS HCI transport.
///
/// HCI Reset (`0x0C03`) never goes to the chip. The driver pulses RESET, waits
/// for the boot event, enables link-layer-only mode and then answers the host
/// with a Command Complete for Reset. So every host start gives a clean chip.
///
/// A chip restart that the host did not ask for ends `read()` with [`Error::Restarted`];
/// send HCI Reset again to recover. Before the first HCI Reset, boot events are dropped
/// (counted in `reset_dropped`) and no restart is reported.
///
/// The chip does not know LeSetResolvablePrivateAddrTimeout (`0x202E`), LeSetAddrResolutionEnable
/// (`0x202D`) and LeClearResolvingList (`0x2029`). It answers with Command Status UNKNOWN_CMD.
/// trouble `security` stops on that, so the driver replies with Command Complete success.
/// The chip has no resolving list; trouble resolves addresses in the host.
///
/// If the chip sends no boot event or no LL-only reply about 1 s after the RESET pulse (up to about 3 s if IRQ is stuck high), `read()`
/// returns [`Error::Timeout`] and the driver goes back to its start state. Send HCI Reset again
/// to retry. The wait is not bounded if the chip keeps sending data that is not the boot event.
///
/// Call [`Transport::read`] from one task only (bt-hci `ExternalController` does this).
// shortcut: NoopRawMutex = one executor only; make the mutex generic for multi-core users.
pub struct BlueNrg<SPI, CS, IRQ, RST, D> {
    link: Mutex<NoopRawMutex, Link<SPI, CS, RST, D>>,
    reader: Mutex<NoopRawMutex, Reader<IRQ>>,
    state: Cell<State>,
    stats: Cell<Stats>,
    /// Time spent polling in the current reset sequence.
    waited_us: Cell<u32>,
    /// Wakes a reader that waits for IRQ when HCI Reset is written.
    reset_written: Signal<NoopRawMutex, ()>,
}

impl<SPI, CS, IRQ, RST, D> BlueNrg<SPI, CS, IRQ, RST, D>
where
    SPI: SpiBus,
    CS: OutputPin,
    IRQ: InputPin + Wait,
    RST: OutputPin,
    D: DelayNs,
{
    /// Creates the transport. Drive CS high and IRQ as input with pull-down before.
    /// The chip is reset when the host sends HCI Reset.
    pub fn new(spi: SPI, cs: CS, irq: IRQ, rst: RST, delay: D) -> Self {
        Self {
            link: Mutex::new(Link::new(spi, cs, rst, delay)),
            reader: Mutex::new(Reader { irq, buf: [0; RX_BUF], len: 0 }),
            state: Cell::new(State::Idle),
            stats: Cell::new(Stats::default()),
            waited_us: Cell::new(0),
            reset_written: Signal::new(),
        }
    }

    /// Returns the counters.
    pub fn stats(&self) -> Stats {
        self.stats.get()
    }

    fn count(&self, f: impl FnOnce(&mut Stats)) {
        let mut s = self.stats.get();
        f(&mut s);
        self.stats.set(s);
    }

    /// Takes the next complete packet from the RX buffer and handles the reset states.
    /// Returns the packet length if it must go to the host.
    fn next_packet(&self, r: &mut Reader<IRQ>) -> Result<Option<usize>, Error> {
        loop {
            let Some(n) = self.frame_len(r) else { return Ok(None) };
            let p = &r.buf[..n];
            let deliver = match (self.state.get(), boot_reason(p)) {
                (State::Ready | State::WaitLlOnly, Some(reason)) => {
                    // The chip restarted by itself: LL-only and all controller state are gone.
                    self.count(|s| s.unexpected_boots += 1);
                    r.len = 0;
                    self.state.set(State::Ready);
                    return Err(Error::Restarted(reason));
                }
                (State::Idle | State::Ready, None) if fake_ok(p) => {
                    // trouble-host 0.8 `security` aborts on this error. The chip has no controller
                    // privacy, so the command has nothing to act on: Command Complete success instead.
                    // Same length, so no buffer shift.
                    let ocf = p[5];
                    r.buf[..7].copy_from_slice(&[0x04, 0x0E, 0x04, 0x01, ocf, 0x20, 0x00]);
                    true
                }
                (State::Idle | State::Ready, None) => true,
                (State::WaitBoot, Some(reason)) => {
                    if reason != 0x01 {
                        r.len = 0;
                        self.state.set(State::Ready);
                        return Err(Error::Boot(reason));
                    }
                    self.state.set(State::WaitLlOnly);
                    false
                }
                (State::WaitLlOnly, None) if is_complete(p, OPCODE_WRITE_CONFIG) => {
                    let status = p[6];
                    self.state.set(State::Ready);
                    if status != 0 {
                        r.len = 0;
                        return Err(Error::LlOnly(status));
                    }
                    // Replace the LL-only reply with the Reset reply the host waits for.
                    r.buf[..RESET_COMPLETE.len()].copy_from_slice(&RESET_COMPLETE);
                    r.buf.copy_within(n..r.len, RESET_COMPLETE.len());
                    r.len = r.len - n + RESET_COMPLETE.len();
                    return Ok(Some(RESET_COMPLETE.len()));
                }
                // ResetPending holds only data from before the reset. Idle drops the power-on boot event.
                _ => {
                    self.count(|s| s.reset_dropped += 1);
                    false
                }
            };
            if deliver {
                return Ok(Some(n));
            }
            self.consume(r, n);
        }
    }

    /// Returns the length of the complete packet at the start of the buffer.
    /// Drops data that does not start a valid packet.
    fn frame_len(&self, r: &mut Reader<IRQ>) -> Option<usize> {
        let b = &r.buf[..r.len];
        let need = match b.first()? {
            0x04 if b.len() >= 3 => 3 + b[2] as usize,
            0x02 if b.len() >= 5 => 5 + u16::from_le_bytes([b[3], b[4]]) as usize,
            0x04 | 0x02 => return None,
            _ => MAX_PACKET + 1,
        };
        if need > MAX_PACKET {
            // shortcut: drops the whole buffer; resync on the next IRQ frame is good enough for SPI.
            self.count(|s| s.dropped += r.len as u32);
            r.len = 0;
            return None;
        }
        (b.len() >= need).then_some(need)
    }

    fn consume(&self, r: &mut Reader<IRQ>, n: usize) {
        r.buf.copy_within(n..r.len, 0);
        r.len -= n;
    }

    /// One poll step of the reset sequence. Takes the link for the sleep; a writer that waits for it
    /// gets in only when the sequence ends, so no command can get in front of LL-only.
    async fn idle(&self) -> Result<(), Error> {
        self.link.lock().await.sleep_us(POLL_US).await;
        let w = self.waited_us.get() + POLL_US;
        self.waited_us.set(w);
        if w >= RESET_TIMEOUT_US {
            // Back to the start state: the next read() waits for IRQ or for a new HCI Reset.
            self.state.set(State::Idle);
            return Err(Error::Timeout);
        }
        Ok(())
    }

    /// Reads one SPI frame into the RX buffer. Sends LL-only when the boot event arrived.
    /// During the reset sequence the wait is bounded and ends with `Error::Timeout`.
    async fn fill(&self, r: &mut Reader<IRQ>) -> Result<(), Error> {
        if self.state.get().resetting() {
            // A chip that never boots or never answers LL-only must not hang read().
            while !r.irq.is_high().map_err(|_| Error::Pin)? {
                self.idle().await?;
            }
        } else {
            match select(wait_irq(&mut r.irq), self.reset_written.wait()).await {
                Either::First(res) => res?,
                // HCI Reset was written while we waited: go round again, now with the bounded wait.
                Either::Second(()) => return Ok(()),
            }
        }
        let mut link = self.link.lock().await;
        if self.state.get() == State::ResetPending {
            // Data from before the reset is stale.
            r.len = 0;
            self.state.set(State::WaitBoot);
        }
        let len = r.len;
        let got = link.read(&mut r.irq, &mut r.buf[len..]).await?;
        r.len += got;
        if self.state.get() == State::WaitBoot {
            // Drop packets in front of the boot event, or LL-only is never sent.
            while let Some(n) = self.frame_len(r) {
                match boot_reason(&r.buf[..n]) {
                    Some(0x01) => {
                        // Must be the first command after reset, so send it with the bus still locked.
                        link.write(&LL_ONLY).await?;
                        break;
                    }
                    // Another reason: next_packet reports Error::Boot.
                    Some(_) => break,
                    None => {
                        self.count(|s| s.reset_dropped += 1);
                        self.consume(r, n);
                    }
                }
            }
        }
        drop(link);
        if got == 0 && self.state.get().resetting() {
            // IRQ high but no data (stuck line): count it, or this loop never ends.
            self.idle().await?;
        }
        Ok(())
    }
}

/// Reason of an `EVT_BLUE_INITIALIZED` packet (`04 FF 03 01 00 <reason>`).
fn boot_reason(p: &[u8]) -> Option<u8> {
    (p.len() == 6 && p[..5] == [0x04, 0xFF, 0x03, 0x01, 0x00]).then(|| p[5])
}

fn is_complete(p: &[u8], opcode: u16) -> bool {
    p.len() >= 7 && p[0] == 0x04 && p[1] == 0x0E && u16::from_le_bytes([p[4], p[5]]) == opcode
}

impl<SPI, CS, IRQ, RST, D> embedded_io::ErrorType for BlueNrg<SPI, CS, IRQ, RST, D> {
    type Error = Error;
}

impl<SPI, CS, IRQ, RST, D> Transport for BlueNrg<SPI, CS, IRQ, RST, D>
where
    SPI: SpiBus,
    CS: OutputPin,
    IRQ: InputPin + Wait,
    RST: OutputPin,
    D: DelayNs,
{
    async fn read<'a, P: PacketToHost<'a>>(&self, rx: &'a mut [u8]) -> Result<P, Error> {
        let mut r = self.reader.lock().await;
        loop {
            if let Some(n) = self.next_packet(&mut r)? {
                let mut bytes = &r.buf[..n];
                let kind = PacketKind::read(&mut bytes)?;
                let packet = P::read_hci(kind, &mut bytes, rx);
                self.consume(&mut r, n);
                return Ok(packet?);
            }
            if let Err(e) = self.fill(&mut r).await {
                // An error ends the reset sequence: back to the start state, with no stale bytes.
                if self.state.get().resetting() || e == Error::Timeout {
                    r.len = 0;
                    self.state.set(State::Idle);
                }
                return Err(e);
            }
        }
    }

    async fn write<P: PacketToController>(&self, tx: &P) -> Result<(), Error> {
        let mut buf = [0u8; MAX_PACKET];
        let mut out = &mut buf[..];
        WithIndicator::new(tx).write_hci(&mut out).map_err(|_| Error::TooLarge)?;
        let n = MAX_PACKET - out.len();
        let mut link = self.link.lock().await;
        if buf[0] == PacketKind::Cmd as u8 && u16::from_le_bytes([buf[1], buf[2]]) == OPCODE_RESET {
            link.hard_reset().await?;
            self.waited_us.set(0);
            self.state.set(State::ResetPending);
            self.reset_written.signal(());
            return Ok(());
        }
        link.write(&buf[..n]).await
    }
}
