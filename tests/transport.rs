mod common;

use bluenrg_ms_ex::{Error, Stats};
use bluenrg_ms_ex::aci::{DeviceStandby, GetFwBuildNumber, ReadConfigData, SetTxPowerLevel};
use bt_hci::cmd::controller_baseband::Reset;
use bt_hci::cmd::{self, Cmd, SyncCmd};
use bt_hci::cmd::le::{LeClearResolvingList, LeReadBufferSize, LeSetResolvablePrivateAddrTimeout};
use bt_hci::param::{self, Duration};
use bt_hci::controller::{ControllerCmdSync, ExternalController};
use bt_hci::transport::Transport;
use bt_hci::{FixedSizeValue, WriteHci};
use bt_hci::{ControllerToHostPacket, controller::Controller};
use common::*;
use embassy_futures::{block_on, select::select};

const RESET: [u8; 4] = [0x01, 0x03, 0x0C, 0x00];
const RESET_COMPLETE: [u8; 7] = [0x04, 0x0E, 0x04, 0x01, 0x03, 0x0C, 0x00];
/// Disconnection Complete event: a normal event that must pass through.
const DISCONNECT: [u8; 7] = [0x04, 0x05, 0x04, 0x00, 0x40, 0x00, 0x13];
/// `from_dbm(-2)`: en_high_power 0, pa_level 5; and its Command Complete (status 0).
const TX_MINUS2: [u8; 6] = [0x01, 0x0F, 0xFC, 0x02, 0x00, 0x05];
const TX_OK: [u8; 7] = [0x04, 0x0E, 0x04, 0x01, 0x0F, 0xFC, 0x00];

/// Reads one packet and returns its raw bytes (type byte first) via a re-serialisation-free path.
fn read_kind(t: &TestNrg) -> Result<(u8, Vec<u8>), Error> {
    let mut rx = [0u8; 259];
    let p: ControllerToHostPacket<'_> = block_on(t.read(&mut rx))?;
    let (kind, data) = match p {
        ControllerToHostPacket::Event(e) => (0x04, [&[e.kind.0, e.data.len() as u8][..], e.data].concat()),
        ControllerToHostPacket::Acl(a) => (0x02, a.data().to_vec()),
        _ => panic!("unexpected packet kind"),
    };
    Ok((kind, data))
}

#[test]
fn reset_is_intercepted_and_enables_ll_only() {
    let (t, c) = nrg(booting_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(c.borrow().resets, 1);

    let (kind, data) = read_kind(&t).unwrap();
    assert_eq!(kind, 0x04);
    assert_eq!(data, RESET_COMPLETE[1..]);

    let c = c.borrow();
    assert_eq!(wire(&c), LL_ONLY, "only LL-only goes to the chip, never HCI Reset");
    assert!(!c.spans.iter().any(|s| s.ends_with(&RESET)));
    assert_eq!(t.stats().unexpected_boots, 0);
}

#[test]
fn events_after_reset_pass_through() {
    let mut chip = booting_chip();
    chip.responses[0].1.extend_from_slice(&DISCONNECT);
    let (t, _c) = nrg(chip);
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);
}

#[test]
fn stale_data_before_reset_is_dropped() {
    let mut chip = booting_chip();
    chip.rx.extend([0x04, 0x05]); // half an event from before the reset
    let (t, _c) = nrg(chip);
    let mut rx = [0u8; 259];
    // The reader takes the half event and waits for more; then the host resets the chip.
    let read = async { t.read::<ControllerToHostPacket<'_>>(&mut rx).await.map(|p| matches!(p, ControllerToHostPacket::Event(e) if e.data == &RESET_COMPLETE[3..])) };
    let reset = async {
        t.write(&Reset::new()).await.unwrap();
        core::future::pending::<()>().await
    };
    match block_on(select(read, reset)) {
        embassy_futures::select::Either::First(r) => assert_eq!(r, Ok(true)),
        embassy_futures::select::Either::Second(_) => unreachable!(),
    }
}

#[test]
fn bad_boot_reason_is_an_error() {
    let mut chip = booting_chip();
    chip.on_reset = vec![0x04, 0xFF, 0x03, 0x01, 0x00, 0x05]; // watchdog
    let (t, c) = nrg(chip);
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Boot(0x05)));
    assert!(c.borrow().spans.iter().all(|s| s[0] != 0x0A), "no LL-only after a bad boot");
}

#[test]
fn ll_only_rejected_is_an_error() {
    let mut chip = booting_chip();
    chip.responses[0].1 = vec![0x04, 0x0E, 0x04, 0x01, 0x0C, 0xFC, 0x12];
    let (t, _c) = nrg(chip);
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::LlOnly(0x12)));
}

#[test]
fn garbage_is_dropped_and_next_packet_works() {
    let chip = Chip { rx: [&[0x55, 0xAA][..], &DISCONNECT].concat().into(), read_chunk: 2, ..Default::default() };
    let (t, _c) = nrg(chip);
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);
    assert_eq!(t.stats().dropped, 2);
}

#[test]
fn two_events_in_one_frame_and_one_event_in_two_frames() {
    let mut rx = DISCONNECT.to_vec();
    rx.extend_from_slice(&DISCONNECT);
    let chip = Chip { rx: rx.into(), read_chunk: 10, ..Default::default() };
    let (t, _c) = nrg(chip);
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);
}

const NO_STATS: Stats = Stats { dropped: 0, reset_dropped: 0, unexpected_boots: 0 };

#[test]
fn runtime_boot_in_ready_is_restarted_then_reset_recovers() {
    let (t, c) = nrg(booting_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);

    c.borrow_mut().rx.extend(BOOT_EVENT); // the chip restarts by itself, no RST pulse
    assert_eq!(read_kind(&t), Err(Error::Restarted(0x01)));
    assert_eq!(t.stats(), Stats { unexpected_boots: 1, ..NO_STATS });
    assert_eq!(wire(&c.borrow()), LL_ONLY);
    assert_eq!(c.borrow().resets, 1);

    c.borrow_mut().responses.push((LL_ONLY.to_vec(), LL_ONLY_OK.to_vec()));
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    let c = c.borrow();
    assert_eq!(wire(&c), [LL_ONLY, LL_ONLY].concat());
    assert_eq!(c.resets, 2);
    assert!(!c.spans.iter().any(|s| s.ends_with(&RESET)));
    assert_eq!(t.stats().unexpected_boots, 1);
}

#[test]
fn runtime_boot_any_reason_is_restarted() {
    let (t, c) = nrg(booting_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    let reasons: Vec<u8> = (0x00..=0x09).chain([0xFF]).collect();
    for r in &reasons {
        c.borrow_mut().rx.extend(boot_event(*r));
        assert_eq!(read_kind(&t), Err(Error::Restarted(*r)));
    }
    assert_eq!(t.stats(), Stats { unexpected_boots: reasons.len() as u32, ..NO_STATS });
    assert_eq!(wire(&c.borrow()), LL_ONLY, "the driver wrote nothing after the first reset");
    assert_eq!(c.borrow().resets, 1);
}

#[test]
fn boot_during_ll_only_wait_is_restarted() {
    let mut chip = booting_chip();
    chip.responses[0].1 = BOOT_EVENT.to_vec(); // the chip restarts instead of answering LL-only
    let (t, c) = nrg(chip);
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Restarted(0x01)));
    assert_eq!(t.stats(), Stats { unexpected_boots: 1, ..NO_STATS });
    assert_eq!(wire(&c.borrow()), LL_ONLY, "LL-only sent once, not repeated");
    assert_eq!(c.borrow().resets, 1);

    c.borrow_mut().rx.extend(DISCONNECT);
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);
}

#[test]
fn stale_packets_before_reset_are_dropped_without_restart_error() {
    let mut chip = booting_chip();
    chip.rx = [&DISCONNECT[..], &BOOT_EVENT].concat().into(); // one 13-byte frame
    let (t, c) = nrg(chip);
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]); // the boot event stays in the buffer
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    assert_eq!(t.stats(), Stats { reset_dropped: 1, ..NO_STATS });
    assert_eq!(wire(&c.borrow()), LL_ONLY);
}

#[test]
fn boot_event_pending_before_first_reset_does_not_fail_init() {
    let mut chip = booting_chip();
    chip.rx = BOOT_EVENT.to_vec().into(); // power-on boot event, as when RESET was released early
    let (t, _c) = nrg(chip);
    let mut rx = [0u8; 259];
    // trouble polls the reader before the Reset command, so the reader sees the event first.
    let read = async { t.read::<ControllerToHostPacket<'_>>(&mut rx).await.map(|p| matches!(p, ControllerToHostPacket::Event(e) if e.data == &RESET_COMPLETE[3..])) };
    let reset = async {
        t.write(&Reset::new()).await.unwrap();
        core::future::pending::<()>().await
    };
    match block_on(select(read, reset)) {
        embassy_futures::select::Either::First(r) => assert_eq!(r, Ok(true)),
        embassy_futures::select::Either::Second(_) => unreachable!(),
    }
    assert_eq!(t.stats(), Stats { reset_dropped: 1, ..NO_STATS });
}

#[test]
fn acl_packet_that_looks_like_boot_is_not_a_restart() {
    let acl = [0x02, 0xFF, 0x00, 0x01, 0x00, 0x07];
    let (t, c) = nrg(booting_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    c.borrow_mut().rx.extend(acl);
    assert_eq!(read_kind(&t), Ok((0x02, vec![0x07])));
    assert_eq!(t.stats().unexpected_boots, 0);
}

/// Boots the mock with an intercepted Reset, then runs `cmd` through ExternalController.
fn try_exec_after_reset<C>(chip: Chip, cmd: C) -> (Result<C::Return, cmd::Error<Error>>, Shared)
where
    C: SyncCmd,
    C::Return: FixedSizeValue,
    ExternalController<TestNrg, 10>: ControllerCmdSync<C>,
{
    let (t, c) = nrg(chip);
    let ctrl: ExternalController<_, 10> = ExternalController::new(t);
    let rx_loop = async {
        loop {
            let mut buf = [0u8; 259];
            ctrl.read(&mut buf).await.unwrap();
        }
    };
    let cmds = async {
        ControllerCmdSync::<Reset>::exec(&ctrl, &Reset::new()).await.unwrap();
        ControllerCmdSync::exec(&ctrl, &cmd).await
    };
    match block_on(select(cmds, rx_loop)) {
        embassy_futures::select::Either::First(r) => (r, c),
        embassy_futures::select::Either::Second(_) => unreachable!(),
    }
}

/// Like `try_exec_after_reset`, and the command must succeed.
fn exec_after_reset<C>(chip: Chip, cmd: C) -> (C::Return, Shared)
where
    C: SyncCmd,
    C::Return: FixedSizeValue,
    ExternalController<TestNrg, 10>: ControllerCmdSync<C>,
{
    let (r, c) = try_exec_after_reset(chip, cmd);
    (r.unwrap(), c)
}

#[test]
fn external_controller_exec_reset_and_read_buffer_size() {
    let mut chip = booting_chip();
    // LE Read Buffer Size reply: status 0, ACL length 27, 4 packets.
    chip.responses.push((vec![0x01, 0x02, 0x20, 0x00], vec![0x04, 0x0E, 0x07, 0x01, 0x02, 0x20, 0x00, 0x1B, 0x00, 0x04]));
    let (ret, _c) = exec_after_reset(chip, LeReadBufferSize::new());
    assert_eq!({ ret.le_acl_data_packet_length }, 27);
    assert_eq!({ ret.total_num_le_acl_data_packets }, 4);
}

#[test]
fn tx_power_from_dbm_picks_table_level() {
    let p = |d| {
        let c = SetTxPowerLevel::from_dbm(d);
        (c.params().en_high_power, c.params().pa_level)
    };
    assert_eq!(p(8), (1, 7));
    assert_eq!(p(127), (1, 7)); // clamp high
    assert_eq!(p(5), (0, 7));
    assert_eq!(p(4), (0, 6)); // rounds down to 2 dBm
    assert_eq!(p(0), (0, 5));
    assert_eq!(p(-2), (0, 5));
    assert_eq!(p(-12), (1, 1)); // only the high-power pair gives -12
    assert_eq!(p(-18), (0, 0));
    assert_eq!(p(-128), (0, 0)); // clamp low
    for d in i8::MIN..=i8::MAX {
        let (h, pa) = p(d);
        assert!(h <= 1 && pa <= 7, "{d} dBm gives a pair the chip rejects");
    }
}

#[test]
fn tx_power_command_bytes() {
    let mut buf = [0u8; 5];
    SetTxPowerLevel::from_dbm(8).write_hci(&mut buf[..]).unwrap();
    assert_eq!(buf, [0x0F, 0xFC, 0x02, 0x01, 0x07]);
}

#[test]
fn tx_power_exec_success_bytes_on_wire() {
    let mut chip = booting_chip();
    chip.responses.push((TX_MINUS2.to_vec(), TX_OK.to_vec()));
    let ((), c) = exec_after_reset(chip, SetTxPowerLevel::from_dbm(-2));
    let c = c.borrow();
    assert_eq!(wire(&c), [LL_ONLY.as_slice(), &TX_MINUS2].concat(), "LL-only, then TX power, no HCI Reset");
}

const FW_BUILD: [u8; 4] = [0x01, 0x00, 0xFC, 0x00];
const FW_BUILD_OK: [u8; 9] = [0x04, 0x0E, 0x06, 0x01, 0x00, 0xFC, 0x00, 0xA6, 0x0F]; // build 0x0FA6 on FW 7.3.1
const READ_ROLE: [u8; 5] = [0x01, 0x0D, 0xFC, 0x01, 0x2D];
const READ_ROLE_OK: [u8; 8] = [0x04, 0x0E, 0x05, 0x01, 0x0D, 0xFC, 0x00, 0x02];
const READ_ADDR: [u8; 5] = [0x01, 0x0D, 0xFC, 0x01, 0x00];
const READ_ADDR_OK: [u8; 13] = [0x04, 0x0E, 0x0A, 0x01, 0x0D, 0xFC, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
const STANDBY: [u8; 4] = [0x01, 0x13, 0xFC, 0x00];

#[test]
fn aci_command_bytes() {
    fn bytes<C: WriteHci>(c: C) -> Vec<u8> {
        let mut buf = vec![0u8; c.size()];
        c.write_hci(&mut buf[..]).unwrap();
        buf
    }
    assert_eq!(bytes(GetFwBuildNumber::new()), [0x00, 0xFC, 0x00]);
    assert_eq!(bytes(ReadConfigData::ROLE), [0x0D, 0xFC, 0x01, 0x2D]);
    assert_eq!(bytes(ReadConfigData::PUBLIC_ADDRESS), [0x0D, 0xFC, 0x01, 0x00]);
    assert_eq!(bytes(DeviceStandby::new()), [0x13, 0xFC, 0x00]);
}

#[test]
fn fw_build_exec() {
    let mut chip = booting_chip();
    chip.responses.push((FW_BUILD.to_vec(), FW_BUILD_OK.to_vec()));
    let (ret, c) = exec_after_reset(chip, GetFwBuildNumber::new());
    assert_eq!(ret, 0x0FA6);
    assert_eq!(wire(&c.borrow()), [LL_ONLY.as_slice(), &FW_BUILD].concat());
}

#[test]
fn read_config_role_exec() {
    let mut chip = booting_chip();
    chip.responses.push((READ_ROLE.to_vec(), READ_ROLE_OK.to_vec()));
    let (ret, c) = exec_after_reset(chip, ReadConfigData::ROLE);
    assert_eq!(ret, [0x02]);
    assert_eq!(wire(&c.borrow()), [LL_ONLY.as_slice(), &READ_ROLE].concat());
}

#[test]
fn read_config_public_address_exec() {
    let mut chip = booting_chip();
    chip.responses.push((READ_ADDR.to_vec(), READ_ADDR_OK.to_vec()));
    let (ret, _c) = exec_after_reset(chip, ReadConfigData::PUBLIC_ADDRESS);
    assert_eq!(ret, [0xFF; 6]);
}

#[test]
fn read_config_short_reply() {
    let mut chip = booting_chip();
    chip.responses.push((READ_ADDR.to_vec(), vec![0x04, 0x0E, 0x05, 0x01, 0x0D, 0xFC, 0x00, 0xFF]));
    let (r, _c) = try_exec_after_reset(chip, ReadConfigData::PUBLIC_ADDRESS);
    assert!(matches!(r, Err(cmd::Error::Hci(e)) if e == param::Error::INVALID_HCI_PARAMETERS));
}

#[test]
fn standby_exec() {
    let mut chip = booting_chip();
    chip.responses.push((STANDBY.to_vec(), vec![0x04, 0x0E, 0x04, 0x01, 0x13, 0xFC, 0x00]));
    let ((), c) = exec_after_reset(chip, DeviceStandby::new());
    assert_eq!(wire(&c.borrow()), [LL_ONLY.as_slice(), &STANDBY].concat());
}

#[test]
fn standby_disallowed() {
    let mut chip = booting_chip();
    chip.responses.push((STANDBY.to_vec(), vec![0x04, 0x0E, 0x04, 0x01, 0x13, 0xFC, 0x0C]));
    let (r, _c) = try_exec_after_reset(chip, DeviceStandby::new());
    assert!(matches!(r, Err(cmd::Error::Hci(e)) if e == param::Error::CMD_DISALLOWED));
}

/// trouble `security` init: LE Set RPA Timeout 900 s, and the chip's UNKNOWN_CMD Command Status.
const RPA_TIMEOUT_900: [u8; 6] = [0x01, 0x2E, 0x20, 0x02, 0x84, 0x03];
const RPA_TIMEOUT_UNKNOWN: [u8; 7] = [0x04, 0x0F, 0x04, 0x01, 0x01, 0x2E, 0x20];

#[test]
fn rpa_timeout_unknown_cmd_is_reported_as_success() {
    let mut chip = booting_chip();
    chip.responses.push((RPA_TIMEOUT_900.to_vec(), RPA_TIMEOUT_UNKNOWN.to_vec()));
    let ((), c) = exec_after_reset(chip, LeSetResolvablePrivateAddrTimeout::new(Duration::from_secs(900)));
    assert_eq!(wire(&c.borrow()), [LL_ONLY.as_slice(), &RPA_TIMEOUT_900].concat(), "command goes to the chip unchanged");
}

#[test]
fn clear_resolving_list_unknown_cmd_is_reported_as_success() {
    let mut chip = booting_chip();
    chip.responses.push((vec![0x01, 0x29, 0x20, 0x00], vec![0x04, 0x0F, 0x04, 0x01, 0x01, 0x29, 0x20]));
    let ((), c) = exec_after_reset(chip, LeClearResolvingList::new());
    assert_eq!(wire(&c.borrow()), [LL_ONLY.as_slice(), &[0x01, 0x29, 0x20, 0x00]].concat(), "command goes to the chip unchanged");
}

#[test]
fn fake_ok_rewrite_reads_as_command_complete() {
    for ocf in [0x2E, 0x2D, 0x29] {
        let (t, c) = nrg(booting_chip());
        block_on(t.write(&Reset::new())).unwrap();
        assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
        c.borrow_mut().rx.extend([[0x04, 0x0F, 0x04, 0x01, 0x01, ocf, 0x20].as_slice(), &DISCONNECT].concat());
        assert_eq!(read_kind(&t), Ok((0x04, vec![0x0E, 0x04, 0x01, ocf, 0x20, 0x00])));
        assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);
    }
}

#[test]
fn unknown_cmd_for_warn_only_le_opcodes_passes_through() {
    // Add/Remove resolving list and Set Privacy Mode: trouble only warns, so they stay as sent.
    for ocf in [0x27, 0x28, 0x4E] {
        let (t, c) = nrg(booting_chip());
        block_on(t.write(&Reset::new())).unwrap();
        assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
        c.borrow_mut().rx.extend([0x04, 0x0F, 0x04, 0x01, 0x01, ocf, 0x20]);
        assert_eq!(read_kind(&t), Ok((0x04, vec![0x0F, 0x04, 0x01, 0x01, ocf, 0x20])));
    }
}

#[test]
fn rpa_timeout_other_replies_pass_through() {
    // Command Status with another status, and the same opcode as Command Complete, stay as sent.
    for p in [[0x04, 0x0F, 0x04, 0x12, 0x01, 0x2E, 0x20], [0x04, 0x0E, 0x04, 0x01, 0x2E, 0x20, 0x01]] {
        let (t, c) = nrg(booting_chip());
        block_on(t.write(&Reset::new())).unwrap();
        assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
        c.borrow_mut().rx.extend(p);
        assert_eq!(read_kind(&t), Ok((0x04, p[1..].to_vec())));
    }
}

#[test]
fn unknown_cmd_for_other_opcode_passes_through() {
    // SetEventMaskPage2: trouble accepts only UNKNOWN_CMD here, so it must stay 01.
    let (t, c) = nrg(booting_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    c.borrow_mut().rx.extend([0x04, 0x0F, 0x04, 0x01, 0x01, 0x63, 0x0C]);
    assert_eq!(read_kind(&t), Ok((0x04, vec![0x0F, 0x04, 0x01, 0x01, 0x63, 0x0C])));
}

// Reset timeout. Times are virtual: 5 ms RESET pulse, then 1000 polls of 1 ms.
const TIMEOUT_NS: std::ops::RangeInclusive<u64> = 1_005_000_000..=1_005_100_000;

fn silent_chip() -> Chip {
    Chip { on_reset: vec![], ..booting_chip() }
}

/// trouble's order: the reader is already waiting when HCI Reset is written.
fn read_while_reset(t: &TestNrg) -> Result<Vec<u8>, Error> {
    let mut rx = [0u8; 259];
    let read = async {
        t.read::<ControllerToHostPacket<'_>>(&mut rx).await.map(|p| match p {
            ControllerToHostPacket::Event(e) => [&[e.kind.0, e.data.len() as u8][..], e.data].concat(),
            _ => panic!("unexpected packet kind"),
        })
    };
    let reset = async {
        t.write(&Reset::new()).await.unwrap();
        core::future::pending::<()>().await
    };
    match block_on(select(read, reset)) {
        embassy_futures::select::Either::First(r) => r,
        embassy_futures::select::Either::Second(_) => unreachable!(),
    }
}

#[test]
fn reset_times_out_when_chip_never_boots() {
    let (t, c) = nrg(silent_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Timeout));
    let c = c.borrow();
    assert!(TIMEOUT_NS.contains(&c.now_ns), "now_ns = {}", c.now_ns);
    assert!(c.spans.is_empty(), "IRQ stayed low: no SPI traffic");
    assert_eq!(c.resets, 1);
    assert!(!c.cs_low);
}

#[test]
fn reset_times_out_when_reader_was_already_waiting() {
    let (t, c) = nrg(silent_chip());
    assert_eq!(read_while_reset(&t), Err(Error::Timeout));
    let c = c.borrow();
    assert!(TIMEOUT_NS.contains(&c.now_ns), "now_ns = {}", c.now_ns);
    assert!(c.spans.is_empty());
    assert!(c.idle_polls < 10, "the reader must leave wait_for_high through the reset signal");
}

#[test]
fn reset_times_out_when_ll_only_gets_no_reply() {
    let mut chip = booting_chip();
    chip.responses.clear();
    let (t, c) = nrg(chip);
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Timeout));
    let c = c.borrow();
    assert_eq!(wire(&c), LL_ONLY, "LL-only is sent once");
    // 5 ms pulse + 100 us read guard + 1 us write gap + 1000 x 1 ms.
    assert!((1_005_000_000..=1_005_200_000).contains(&c.now_ns), "now_ns = {}", c.now_ns);
    assert_eq!(t.stats(), NO_STATS);
}

#[test]
fn stuck_high_irq_during_reset_times_out() {
    let chip = Chip { on_reset: vec![0x04], not_ready: u32::MAX, ..booting_chip() };
    let (t, c) = nrg(chip);
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Timeout));
    let c = c.borrow();
    assert!(wire(&c).is_empty());
    assert!(!c.cs_low);
    // 5 ms + 1000 x (15 header tries x 50 us + 1 ms poll).
    assert!((1_755_000_000..=1_756_000_000).contains(&c.now_ns), "now_ns = {}", c.now_ns);
}

#[test]
fn timeout_then_reset_recovers() {
    let (t, c) = nrg(silent_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Timeout));

    {
        let mut c = c.borrow_mut();
        c.on_reset = BOOT_EVENT.to_vec();
        c.responses.push((LL_ONLY.to_vec(), LL_ONLY_OK.to_vec()));
    }
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    assert_eq!(wire(&c.borrow()), LL_ONLY);
    assert_eq!(c.borrow().resets, 2);

    c.borrow_mut().rx.extend(DISCONNECT);
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);

    // The budget is full again for the next Reset.
    c.borrow_mut().on_reset = vec![];
    let t0 = c.borrow().now_ns;
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Timeout));
    let dt = c.borrow().now_ns - t0;
    assert!(TIMEOUT_NS.contains(&dt), "dt = {dt}");
}

#[test]
fn reset_after_timeout_recovers_when_reader_waits_first() {
    let (t, c) = nrg(silent_chip());
    assert_eq!(read_while_reset(&t), Err(Error::Timeout));
    c.borrow_mut().on_reset = BOOT_EVENT.to_vec();
    assert_eq!(read_while_reset(&t).unwrap(), RESET_COMPLETE[1..]);
    assert_eq!(c.borrow().resets, 2);
}

#[test]
fn packet_before_boot_event_still_sends_ll_only() {
    for read_chunk in [0, 4] {
        let mut chip = booting_chip();
        chip.on_reset = [&DISCONNECT[..], &BOOT_EVENT].concat();
        chip.read_chunk = read_chunk;
        let (t, c) = nrg(chip);
        block_on(t.write(&Reset::new())).unwrap();
        assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..], "read_chunk {read_chunk}");
        assert_eq!(wire(&c.borrow()), LL_ONLY);
        assert_eq!(t.stats(), Stats { reset_dropped: 1, ..NO_STATS });
        assert_eq!(c.borrow().resets, 1);
    }
}

#[test]
fn packet_before_bad_boot_event_is_boot_error() {
    let mut chip = booting_chip();
    chip.on_reset = [&DISCONNECT[..], &boot_event(0x05)].concat();
    let (t, c) = nrg(chip);
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t), Err(Error::Boot(0x05)));
    assert!(wire(&c.borrow()).is_empty(), "no LL-only");
    assert_eq!(t.stats().reset_dropped, 1);
}

#[test]
fn failed_ll_only_write_ends_the_sequence_and_next_reset_recovers() {
    let chip = Chip { room: 0, ..booting_chip() };
    let (t, c) = nrg(chip);
    assert_eq!(read_while_reset(&t), Err(Error::Timeout));
    assert_eq!(c.borrow().resets, 1);
    c.borrow_mut().room = 127;
    assert_eq!(read_while_reset(&t).unwrap(), RESET_COMPLETE[1..], "no stale boot event or partial frame");
    assert_eq!(c.borrow().resets, 2);
}
