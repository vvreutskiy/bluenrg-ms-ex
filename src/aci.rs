//! BlueNRG-MS vendor (ACI) commands. Run them like any bt-hci command:
//! `stack.command(cmd).await` (trouble) or `cmd.exec(&controller).await`.

use bt_hci::cmd;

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
