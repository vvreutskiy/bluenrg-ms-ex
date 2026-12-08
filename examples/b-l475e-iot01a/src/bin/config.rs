//! Config-data diagnostic: reads the static random address (0x80) after pin
//! resets and tests whether writing mode 0x2D lets LeCreateConn work while scanning.
//! Sends raw commands, so a reply of any length is logged and never panics. Never sends
//! ACI_GATT_INIT or ACI_GAP_INIT (they write ER/IR to chip flash).
//! E4 logs the raw LeRand (x2) and 0x202E replies. E5 logs the replies to the resolving-list
//! commands, as the driver hands them to the host. Exit 0 = every step got a reply.
#![no_std]
#![no_main]

use bluenrg_ms_ex::BlueNrg;
use bt_hci::ControllerToHostPacket;
use bt_hci::transport::{PacketKind, PacketToController, Transport};
use defmt::{Debug2Format, error, info};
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

const RESET: &[u8] = &[0x01, 0x03, 0x0C, 0x00];
const READ_00: &[u8] = &[0x01, 0x0D, 0xFC, 0x01, 0x00];
const READ_80: &[u8] = &[0x01, 0x0D, 0xFC, 0x01, 0x80];
const READ_2D: &[u8] = &[0x01, 0x0D, 0xFC, 0x01, 0x2D];
const WRITE_2D_4: &[u8] = &[0x01, 0x0C, 0xFC, 0x03, 0x2D, 0x01, 0x04];
const SET_RAND: &[u8] = &[0x01, 0x05, 0x20, 0x06, 0x01, 0x02, 0x03, 0x04, 0x05, 0xC5];
const SCAN_PARAMS: &[u8] = &[0x01, 0x0B, 0x20, 0x07, 0x01, 0x10, 0x00, 0x10, 0x00, 0x01, 0x00];
const SCAN_ON: &[u8] = &[0x01, 0x0C, 0x20, 0x02, 0x01, 0x00];
const SCAN_OFF: &[u8] = &[0x01, 0x0C, 0x20, 0x02, 0x00, 0x00];
/// Peer C6:05:04:03:02:01 (random) does not exist, so the attempt never completes.
const CREATE_CONN: &[u8] = &[
    0x01, 0x0D, 0x20, 0x19, 0x10, 0x00, 0x10, 0x00, 0x00, 0x01, 0x01, 0x02, 0x03, 0x04, 0x05, 0xC6, 0x01, 0x18, 0x00, 0x28, 0x00, 0x00,
    0x00, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x00,
];
const CREATE_CANCEL: &[u8] = &[0x01, 0x0E, 0x20, 0x00];
/// trouble `security` init commands: LE Rand, LE Set RPA Timeout 900 s (0x0384).
const LE_RAND: &[u8] = &[0x01, 0x18, 0x20, 0x00];
const RPA_TIMEOUT: &[u8] = &[0x01, 0x2E, 0x20, 0x02, 0x84, 0x03];
/// Resolving-list commands trouble `security` sends for a bond with an IRK. Peer = random FF:E4:05:28:8F:FF.
const ADDR_RES_OFF: &[u8] = &[0x01, 0x2D, 0x20, 0x01, 0x00];
const ADDR_RES_ON: &[u8] = &[0x01, 0x2D, 0x20, 0x01, 0x01];
const CLEAR_RL: &[u8] = &[0x01, 0x29, 0x20, 0x00];
/// Peer IRK 16 x 0x11, local IRK 16 x 0x00.
const ADD_RL: &[u8] = &[
    0x01, 0x27, 0x20, 0x27, 0x01, 0xFF, 0x8F, 0x28, 0x05, 0xE4, 0xFF, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
    0x11, 0x11, 0x11, 0x11, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
const REMOVE_RL: &[u8] = &[0x01, 0x28, 0x20, 0x07, 0x01, 0xFF, 0x8F, 0x28, 0x05, 0xE4, 0xFF];
const PRIVACY_MODE: &[u8] = &[0x01, 0x4E, 0x20, 0x08, 0x01, 0xFF, 0x8F, 0x28, 0x05, 0xE4, 0xFF, 0x01];

/// A command with its `01` type byte; the driver adds the type byte again via `WithIndicator`.
struct Raw<'a>(&'a [u8]);

impl PacketToController for Raw<'_> {
    const KIND: PacketKind = PacketKind::Cmd;
    fn size(&self) -> usize {
        self.0.len() - 1
    }
    fn write_hci<W: embedded_io::Write>(&self, mut w: W) -> Result<(), W::Error> {
        w.write_all(&self.0[1..])
    }
    async fn write_hci_async<W: embedded_io_async::Write>(&self, mut w: W) -> Result<(), W::Error> {
        w.write_all(&self.0[1..]).await
    }
}

/// The reply event as raw bytes `04 <code> <len> <data>`, cut at 48 bytes.
struct Reply {
    b: [u8; 48],
    n: usize,
}

impl Reply {
    fn bytes(&self) -> &[u8] {
        &self.b[..self.n]
    }
    /// Status byte of Command Complete (`04 0E len ncmd op op status`) or Status (`04 0F 04 status ncmd op op`).
    fn status(&self) -> u8 {
        let (i, b) = (if self.b[1] == 0x0F { 3 } else { 6 }, self.bytes());
        b.get(i).copied().unwrap_or(0xFF)
    }
}

/// Writes `c`, returns the reply for its opcode. Any failure is logged, clears `ok`, returns `None`.
async fn cmd<T: Transport>(t: &T, ok: &mut bool, name: &str, c: &[u8], secs: u64) -> Option<Reply> {
    let op = [c[1], c[2]];
    let r = with_timeout(Duration::from_secs(secs), async {
        if let Err(e) = t.write(&Raw(c)).await {
            error!("{=str} write error: {}", name, Debug2Format(&e));
            return None;
        }
        loop {
            let mut buf = [0u8; 259];
            let p: ControllerToHostPacket = match t.read(&mut buf).await {
                Ok(p) => p,
                Err(e) => {
                    error!("{=str} read error: {}", name, Debug2Format(&e));
                    return None;
                }
            };
            let ControllerToHostPacket::Event(e) = p else { continue };
            let (code, d) = (e.kind.0, e.data);
            info!("{=str} rx {=u8:02x} {=[u8]:02x}", name, code, d);
            let mine = (code == 0x0E && d.len() >= 3 && d[1..3] == op) || (code == 0x0F && d.len() >= 4 && d[2..4] == op);
            if mine {
                let mut b = [0u8; 48];
                let n = (3 + d.len()).min(48);
                b[..3].copy_from_slice(&[0x04, code, d.len() as u8]);
                b[3..n].copy_from_slice(&d[..n - 3]);
                return Some(Reply { b, n });
            }
        }
    })
    .await;
    let r = r.unwrap_or_else(|_| {
        error!("{=str} timeout after {=u64} s", name, secs);
        None
    });
    if r.is_none() {
        *ok = false;
    }
    r
}

/// HCI Reset: the driver pulses the RESET pin, so the chip state is wiped.
/// Returns false (logged, `ok` cleared) if it failed: the caller skips its case then.
async fn reset<T: Transport>(t: &T, ok: &mut bool, case: &str) -> bool {
    let r = cmd(t, ok, "RESET", RESET, 3).await.is_some();
    if !r {
        error!("{=str} skipped: reset failed", case);
    }
    r
}

/// Status byte, or 0xFF if there was no reply (already logged).
async fn status<T: Transport>(t: &T, ok: &mut bool, name: &str, c: &[u8]) -> u8 {
    cmd(t, ok, name, c, 1).await.map_or(0xFF, |r| r.status())
}

/// Scans, tries LeCreateConn while scanning, then cancels and stops scanning.
/// `write` is the 0x2D write status of this case (`None` = no write).
async fn scan_conn<T: Transport>(t: &T, ok: &mut bool, label: &str, write: Option<u8>) {
    status(t, ok, "SCAN_PARAMS", SCAN_PARAMS).await;
    let sc = status(t, ok, "SCAN_ON", SCAN_ON).await;
    let s = status(t, ok, "CREATE_CONN", CREATE_CONN).await;
    match write {
        Some(w) => info!("E3 {=str} write={=u8:02x} scan={=u8:02x} create_conn={=u8:02x}", label, w, sc, s),
        None => info!("E3 {=str} write=- scan={=u8:02x} create_conn={=u8:02x}", label, sc, s),
    }
    if label == "default" && s == 0 {
        info!("E3 default 00: Command Disallowed not reproduced");
    }
    status(t, ok, "CREATE_CANCEL", CREATE_CANCEL).await;
    status(t, ok, "SCAN_OFF", SCAN_OFF).await;
}

/// Mode value of a successful 0x2D read (`04 0E 05 01 0D FC 00 <mode>`).
fn mode(r: &Option<Reply>) -> Option<u8> {
    r.as_ref().filter(|r| r.n == 8 && r.status() == 0).map(|r| r.b[7])
}

async fn run<T: Transport>(t: &T, ok: &mut bool) {
    // E3 first: it changes and restores the chip, E1 only reads.
    let mut default = None;
    if reset(t, ok, "E3 default_mode").await {
        let r = cmd(t, ok, "READ_2D", READ_2D, 1).await;
        default = mode(&r);
        info!("E3 default_mode {=[u8]:02x}", r.as_ref().map_or(&[][..], |r| r.bytes()));
    }

    if reset(t, ok, "E3 default").await {
        status(t, ok, "SET_RAND", SET_RAND).await;
        scan_conn(t, ok, "default", None).await;
    }

    if default.is_some() {
        if reset(t, ok, "E3 late").await {
            status(t, ok, "SET_RAND", SET_RAND).await;
            let w = status(t, ok, "WRITE_2D_4", WRITE_2D_4).await;
            scan_conn(t, ok, "late", Some(w)).await;
        }

        if reset(t, ok, "E3 early").await {
            let w = status(t, ok, "WRITE_2D_4", WRITE_2D_4).await;
            status(t, ok, "SET_RAND", SET_RAND).await;
            scan_conn(t, ok, "early", Some(w)).await;
        }
    } else {
        error!("E3 skipped: default mode unreadable");
        *ok = false;
    }

    // Does the last mode-4 write survive a pin reset? The reader compares with `default`.
    if reset(t, ok, "E3 after_reset").await {
        let r = cmd(t, ok, "READ_2D", READ_2D, 1).await;
        info!("E3 after_reset mode={} default={}", mode(&r), default);
    }

    // Leave the chip as found.
    if reset(t, ok, "E3 restore").await
        && let Some(m) = default
    {
        let w = status(t, ok, "RESTORE_2D", &[0x01, 0x0C, 0xFC, 0x03, 0x2D, 0x01, m]).await;
        info!("E3 restore mode={=u8:02x} write={=u8:02x}", m, w);
    }
    if reset(t, ok, "E3 final").await {
        let r = cmd(t, ok, "READ_2D", READ_2D, 1).await;
        info!("E3 final mode={} default={}", mode(&r), default);
    }

    for i in 1..=5u8 {
        if reset(t, ok, "E1").await
            && let Some(r) = cmd(t, ok, "READ_80", READ_80, 1).await
        {
            info!("E1 {=u8} {=[u8]:02x}", i, r.bytes());
        }
    }
    if reset(t, ok, "E1 pub").await
        && let Some(r) = cmd(t, ok, "READ_00", READ_00, 1).await
    {
        info!("E1 pub {=[u8]:02x}", r.bytes());
    }

    // E4: raw replies to trouble's `security` init commands. LeRand runs
    // twice so the reader can check the two values differ.
    if reset(t, ok, "E4").await {
        cmd(t, ok, "LE_RAND", LE_RAND, 1).await;
        cmd(t, ok, "LE_RAND", LE_RAND, 1).await;
        cmd(t, ok, "RPA_TIMEOUT", RPA_TIMEOUT, 1).await;
    }

    // E5: replies to the resolving-list commands.
    if reset(t, ok, "E5").await {
        for (name, c) in [
            ("ADDR_RES_OFF", ADDR_RES_OFF),
            ("CLEAR_RL", CLEAR_RL),
            ("ADD_RL", ADD_RL),
            ("REMOVE_RL", REMOVE_RL),
            ("PRIVACY_MODE", PRIVACY_MODE),
            ("ADDR_RES_ON", ADDR_RES_ON),
        ] {
            if let Some(r) = cmd(t, ok, name, c, 1).await {
                info!("E5 {=str} {=[u8]:02x}", name, r.bytes());
            }
        }
    }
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
    let nrg = BlueNrg::new(bus, cs, irq, rst, Delay);

    let mut ok = true;
    if with_timeout(Duration::from_secs(70), run(&nrg, &mut ok)).await.is_err() {
        error!("config run timeout");
        ok = false;
    }
    info!("config test done, ok = {}", ok);
    use cortex_m_semihosting::debug::{EXIT_FAILURE, EXIT_SUCCESS, exit};
    exit(if ok { EXIT_SUCCESS } else { EXIT_FAILURE });
    loop {
        cortex_m::asm::wfi();
    }
}
