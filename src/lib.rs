//! Async `bt-hci` transport for the ST BlueNRG-MS (SPBTLE-RF) over SPI.
//!
//! Wrap [`BlueNrg`] in `bt_hci::controller::ExternalController` and give it to a
//! host such as `trouble-host`. The driver runs the chip in link-layer-only mode,
//! so the chip is a standard HCI controller.
//! Vendor commands (TX power, firmware build number, config data, standby) are in [`aci`].
#![no_std]

use core::convert::Infallible;

use bt_hci::ReadHciError;

pub mod aci;
pub mod spi;
mod transport;

pub use transport::{BlueNrg, Stats};

/// Driver error. HAL error detail is dropped.
// shortcut: no HAL error payload, add generic variants if a user needs them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The SPI bus returned an error.
    Spi,
    /// A GPIO pin returned an error.
    Pin,
    /// The chip did not answer in time: a write found it not ready for 100 ms, or after HCI Reset no
    /// boot event or LL-only reply came within about 1 s, up to about 3 s if IRQ is stuck high (chip dead, no power, or RESET/IRQ not
    /// wired). Send HCI Reset again to retry; with trouble, rebuild the stack as for [`Error::Restarted`].
    Timeout,
    /// The chip booted with a reason other than normal start (UM1865 `EVT_BLUE_INITIALIZED`).
    Boot(u8),
    /// The chip rejected link-layer-only mode; the value is the status.
    LlOnly(u8),
    /// The chip restarted on its own: `EVT_BLUE_INITIALIZED` outside a host Reset. The value is
    /// the reason (UM1865 table 310; 1 = normal start, also a pin reset). All controller state
    /// is lost and LL-only mode is off. Send HCI Reset again: rebuild the host stack or reset the
    /// MCU. With split runners, stop all three. An app that rebuilds on every restart needs a
    /// budget (for example 3 per hour), or a brownout loops forever.
    Restarted(u8),
    /// A packet did not fit the caller's buffer or could not be parsed.
    Packet,
    /// The packet to write is larger than 259 bytes.
    TooLarge,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self, f)
    }
}

impl core::error::Error for Error {}

impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

impl From<ReadHciError<Infallible>> for Error {
    fn from(_: ReadHciError<Infallible>) -> Self {
        Error::Packet
    }
}
