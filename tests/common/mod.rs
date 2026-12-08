//! Scripted BlueNRG-MS chip for host tests. One `Rc<RefCell<Chip>>` is shared
//! by the bus, the pins and the delay. Time is virtual.
#![allow(dead_code)]

use core::convert::Infallible;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

use bluenrg_ms_ex::BlueNrg;
use bluenrg_ms_ex::spi::Link;

#[derive(Default)]
pub struct Chip {
    /// Not-ready headers to answer before the chip is ready.
    pub not_ready: u32,
    /// Write room announced in ready headers.
    pub room: u16,
    /// Bytes the chip has for the host. IRQ is high while this is not empty.
    pub rx: VecDeque<u8>,
    /// Max read count announced per header (0 = no limit).
    pub read_chunk: usize,
    /// MOSI bytes of each CS window.
    pub spans: Vec<Vec<u8>>,
    /// MISO bytes of each CS window.
    pub miso: Vec<Vec<u8>>,
    pub cs_low: bool,
    pub rst_low: bool,
    pub resets: u32,
    pub now_ns: u64,
    /// Bytes the chip queues when RESET goes high (for example the boot event).
    pub on_reset: Vec<u8>,
    /// `(command, reply)`: when the host has written exactly `command`, queue `reply`.
    pub responses: Vec<(Vec<u8>, Vec<u8>)>,
    /// Packet bytes written since the last matched command.
    pub written: Vec<u8>,
    // State of the current CS window.
    pub reply: [u8; 5],
    pub announced: usize,
    /// Pending polls of `wait_for_high`; a test that waits for data that never comes panics.
    pub idle_polls: u32,
}

impl Chip {
    fn byte(&mut self, mosi: u8) -> u8 {
        assert!(self.cs_low, "SPI transfer with CS high");
        let span = self.spans.last_mut().unwrap();
        let i = span.len();
        span.push(mosi);
        let out = if i == 0 {
            self.reply = if self.not_ready > 0 {
                self.not_ready -= 1;
                [0x00; 5]
            } else {
                let mut n = self.rx.len();
                if self.read_chunk > 0 {
                    n = n.min(self.read_chunk);
                }
                self.announced = n;
                let [r0, r1] = self.room.to_le_bytes();
                let [c0, c1] = (n as u16).to_le_bytes();
                [0x02, r0, r1, c0, c1]
            };
            self.reply[0]
        } else if i < 5 {
            self.reply[i]
        } else if span[0] == 0x0B && self.reply[0] == 0x02 {
            assert!(i - 5 < self.announced, "host read past the announced count");
            self.rx.pop_front().unwrap()
        } else {
            0x00
        };
        self.miso.last_mut().unwrap().push(out);
        out
    }
}

pub type Shared = Rc<RefCell<Chip>>;

pub struct Bus(pub Shared);
pub struct Cs(pub Shared);
pub struct Irq(pub Shared);
pub struct Rst(pub Shared);
pub struct Delay(pub Shared);

impl embedded_hal::spi::ErrorType for Bus {
    type Error = Infallible;
}
impl embedded_hal_async::spi::SpiBus for Bus {
    async fn read(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        let mut c = self.0.borrow_mut();
        words.iter_mut().for_each(|w| *w = c.byte(0x00));
        Ok(())
    }
    async fn write(&mut self, words: &[u8]) -> Result<(), Infallible> {
        let mut c = self.0.borrow_mut();
        words.iter().for_each(|w| {
            c.byte(*w);
        });
        Ok(())
    }
    async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Infallible> {
        let mut c = self.0.borrow_mut();
        for i in 0..read.len().max(write.len()) {
            let b = c.byte(*write.get(i).unwrap_or(&0x00));
            if let Some(r) = read.get_mut(i) {
                *r = b;
            }
        }
        Ok(())
    }
    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Infallible> {
        let mut c = self.0.borrow_mut();
        words.iter_mut().for_each(|w| *w = c.byte(*w));
        Ok(())
    }
    async fn flush(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

impl embedded_hal::digital::ErrorType for Cs {
    type Error = Infallible;
}
impl embedded_hal::digital::OutputPin for Cs {
    fn set_low(&mut self) -> Result<(), Infallible> {
        let mut c = self.0.borrow_mut();
        assert!(!c.cs_low, "CS already low");
        c.cs_low = true;
        c.spans.push(Vec::new());
        c.miso.push(Vec::new());
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Infallible> {
        let mut c = self.0.borrow_mut();
        if !c.cs_low {
            return Ok(());
        }
        c.cs_low = false;
        let span = c.spans.last().unwrap().clone();
        let ready = c.miso.last().unwrap().first() == Some(&0x02);
        if span.len() > 5 && span[0] == 0x0A && ready {
            c.written.extend_from_slice(&span[5..]);
            let written = c.written.clone();
            if let Some(i) = c.responses.iter().position(|(cmd, _)| *cmd == written) {
                let (_, reply) = c.responses.remove(i);
                c.rx.extend(reply);
                c.written.clear();
            }
        }
        Ok(())
    }
}

impl embedded_hal::digital::ErrorType for Rst {
    type Error = Infallible;
}
impl embedded_hal::digital::OutputPin for Rst {
    fn set_low(&mut self) -> Result<(), Infallible> {
        self.0.borrow_mut().rst_low = true;
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Infallible> {
        let mut c = self.0.borrow_mut();
        if c.rst_low {
            c.resets += 1;
            c.rx.clear();
            c.written.clear();
            let boot = c.on_reset.clone();
            c.rx.extend(boot);
        }
        c.rst_low = false;
        Ok(())
    }
}

impl embedded_hal::digital::ErrorType for Irq {
    type Error = Infallible;
}
impl embedded_hal::digital::InputPin for Irq {
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(!self.0.borrow().rx.is_empty())
    }
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(self.0.borrow().rx.is_empty())
    }
}
impl embedded_hal_async::digital::Wait for Irq {
    async fn wait_for_high(&mut self) -> Result<(), Infallible> {
        // No waker: embassy_futures::block_on polls in a loop, so other joined futures progress.
        core::future::poll_fn(|_| {
            let mut c = self.0.borrow_mut();
            if c.rx.is_empty() {
                c.idle_polls += 1;
                assert!(c.idle_polls < 1000, "read() waits with no data");
                core::task::Poll::Pending
            } else {
                core::task::Poll::Ready(Ok(()))
            }
        })
        .await
    }
    async fn wait_for_low(&mut self) -> Result<(), Infallible> {
        unimplemented!()
    }
    async fn wait_for_rising_edge(&mut self) -> Result<(), Infallible> {
        unimplemented!()
    }
    async fn wait_for_falling_edge(&mut self) -> Result<(), Infallible> {
        unimplemented!()
    }
    async fn wait_for_any_edge(&mut self) -> Result<(), Infallible> {
        unimplemented!()
    }
}

impl embedded_hal_async::delay::DelayNs for Delay {
    async fn delay_ns(&mut self, ns: u32) {
        let mut c = self.0.borrow_mut();
        c.now_ns += ns as u64;
        assert!(c.now_ns < 10_000_000_000, "virtual time ran past 10 s: a wait never ends");
    }
}

pub type TestLink = Link<Bus, Cs, Rst, Delay>;

pub fn link(chip: Chip) -> (TestLink, Irq, Shared) {
    let s = Rc::new(RefCell::new(chip));
    let l = Link::new(Bus(s.clone()), Cs(s.clone()), Rst(s.clone()), Delay(s.clone()));
    (l, Irq(s.clone()), s)
}

pub type TestNrg = BlueNrg<Bus, Cs, Irq, Rst, Delay>;

pub fn nrg(chip: Chip) -> (TestNrg, Shared) {
    let s = Rc::new(RefCell::new(chip));
    let t = BlueNrg::new(Bus(s.clone()), Cs(s.clone()), Irq(s.clone()), Rst(s.clone()), Delay(s.clone()));
    (t, s)
}

pub const BOOT_EVENT: [u8; 6] = [0x04, 0xFF, 0x03, 0x01, 0x00, 0x01];
/// `EVT_BLUE_INITIALIZED` with the given reason.
pub fn boot_event(reason: u8) -> [u8; 6] {
    [0x04, 0xFF, 0x03, 0x01, 0x00, reason]
}

/// Packet bytes the host wrote, all write frames joined (header removed).
pub fn wire(c: &Chip) -> Vec<u8> {
    c.spans.iter().filter(|s| s[0] == 0x0A).flat_map(|s| s[5..].to_vec()).collect()
}

pub const LL_ONLY: [u8; 7] = [0x01, 0x0C, 0xFC, 0x03, 0x2C, 0x01, 0x01];
pub const LL_ONLY_OK: [u8; 7] = [0x04, 0x0E, 0x04, 0x01, 0x0C, 0xFC, 0x00];

/// A chip that boots normally and accepts LL-only.
pub fn booting_chip() -> Chip {
    Chip {
        room: 127,
        on_reset: BOOT_EVENT.to_vec(),
        responses: vec![(LL_ONLY.to_vec(), LL_ONLY_OK.to_vec())],
        ..Default::default()
    }
}
