//! BlueNRG-MS vendor (ACI) commands. Run them like any bt-hci command:
//! `stack.command(cmd).await` (trouble) or `cmd.exec(&controller).await`.
//! `ReadConfigData` reads only the offsets it has constants for.

use bt_hci::cmd;
use bt_hci::cmd::{Cmd, Opcode, OpcodeGroup, SyncCmd};
use bt_hci::{FromHciBytesError, WriteHci};
use bt_hci_transport::{PacketKind, PacketToController};

cmd! {
    /// `ACI_HAL_SET_TX_POWER_LEVEL` (UM1865 4.8.3), opcode 0xFC0F. Takes effect at once.
    ///
    /// Use [`SetTxPowerLevel::from_dbm`]. `new` sends the raw pair unchecked; the chip
    /// answers status 0x12 if `en_high_power > 1` or `pa_level > 7`.
    /// The level is not stored: every HCI Reset (the driver's hard reset) sets 8 dBm again.
    SetTxPowerLevel(VENDOR_SPECIFIC, 0x000F) {
        SetTxPowerLevelParams {
            en_high_power: u8,
            pa_level: u8,
        }
        Return = ();
    }
}

cmd! {
    /// `ACI_HAL_GET_FW_BUILD_NUMBER` (UM1865 4.8.9), opcode 0xFC00. Returns the firmware build number.
    /// FW 7.3.1 on the B-L475E-IOT01A returns 0x0FA6.
    GetFwBuildNumber(VENDOR_SPECIFIC, 0x0000) {
        Params = ();
        Return = u16;
    }
}

cmd! {
    /// `ACI_HAL_DEVICE_STANDBY` (UM1865 4.8.4), opcode 0xFC13. Puts the chip in standby
    /// (about 1.5 uA, UM1865, not measured).
    ///
    /// The chip answers status 0x0C (`CMD_DISALLOWED`) while Bluetooth activity is ongoing (UM1865).
    /// The probe saw this status during a scan. The next command on SPI wakes the chip. No wake step is necessary.
    /// Standby is not a reset. The chip sends no boot event.
    DeviceStandby(VENDOR_SPECIFIC, 0x0013) {
        Params = ();
        Return = ();
    }
}

/// `ACI_HAL_READ_CONFIG_DATA` (UM1865 4.8.2), opcode 0xFC0D. Reads `N` bytes at one config offset.
///
/// Use the constants. Each one sets the offset and its length `N`. The lengths are verified on FW 7.3.1.
/// bt-hci panics in the reader task if a reply is longer than the return type, so only the constants set the offset.
/// In LL-only mode the chip has no public address: [`Self::PUBLIC_ADDRESS`] reads FF x6.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ReadConfigData<const N: usize>(u8);

impl ReadConfigData<6> {
    /// Offset 0x00: public address, LSB first (same order as `BdAddr`).
    pub const PUBLIC_ADDRESS: Self = Self(0x00);
}

impl ReadConfigData<1> {
    /// Offset 0x2D: role (mode 1..4, UM1865 table 285). The chip reads 2 after reset.
    pub const ROLE: Self = Self(0x2D);
}

impl<const N: usize> Cmd for ReadConfigData<N> {
    const OPCODE: Opcode = Opcode::new(OpcodeGroup::VENDOR_SPECIFIC, 0x000D);
    type Params = u8;

    fn params(&self) -> &u8 {
        &self.0
    }
}

impl<const N: usize> WriteHci for ReadConfigData<N> {
    fn size(&self) -> usize {
        4
    }

    fn write_hci<W: embedded_io::Write>(&self, mut w: W) -> Result<(), W::Error> {
        w.write_all(&self.header())?;
        w.write_all(&[self.0])
    }

    async fn write_hci_async<W: embedded_io_async::Write>(&self, mut w: W) -> Result<(), W::Error> {
        w.write_all(&self.header()).await?;
        w.write_all(&[self.0]).await
    }
}

impl<const N: usize> PacketToController for ReadConfigData<N> {
    const KIND: PacketKind = PacketKind::Cmd;

    fn size(&self) -> usize {
        WriteHci::size(self)
    }

    fn write_hci<W: embedded_io::Write>(&self, w: W) -> Result<(), W::Error> {
        WriteHci::write_hci(self, w)
    }

    async fn write_hci_async<W: embedded_io_async::Write>(&self, w: W) -> Result<(), W::Error> {
        WriteHci::write_hci_async(self, w).await
    }
}

impl<const N: usize> SyncCmd for ReadConfigData<N> {
    type Return = [u8; N];
    type Handle = ();
    type ReturnBuf = [u8; N];

    fn param_handle(&self) {}

    fn return_handle(_: &[u8]) -> Result<(), FromHciBytesError> {
        Ok(())
    }
}

/// UM1865 table 292 as (dBm, en_high_power, pa_level), ascending. Equal dBm: `en_high_power = 0`.
const LEVELS: [(i8, u8, u8); 11] = [
    (-18, 0, 0),
    (-15, 0, 1),
    (-12, 1, 1),
    (-11, 0, 2),
    (-8, 0, 3),
    (-5, 0, 4),
    (-2, 0, 5),
    (1, 1, 5),
    (2, 0, 6),
    (5, 0, 7),
    (8, 1, 7),
];

impl SetTxPowerLevel {
    /// The highest level not above `dbm`, clamped to -18..=8 dBm. Values are approx. (UM1865).
    pub const fn from_dbm(dbm: i8) -> Self {
        let mut i = LEVELS.len() - 1;
        while i > 0 && LEVELS[i].0 > dbm {
            i -= 1;
        }
        let (_, en_high_power, pa_level) = LEVELS[i];
        Self(SetTxPowerLevelParams { en_high_power, pa_level })
    }
}
