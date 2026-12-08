mod common;

use bluenrg_ms_ex::{Error, Stats};
use bluenrg_ms_ex::aci::SetTxPowerLevel;
use bt_hci::cmd::controller_baseband::Reset;
use bt_hci::cmd::{Cmd, SyncCmd};
use bt_hci::cmd::le::{LeReadBufferSize, LeSetResolvablePrivateAddrTimeout};
use bt_hci::param::Duration;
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
fn exec_after_reset<C>(chip: Chip, cmd: C) -> (C::Return, Shared)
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
        ControllerCmdSync::exec(&ctrl, &cmd).await.unwrap()
    };
    match block_on(select(cmds, rx_loop)) {
        embassy_futures::select::Either::First(r) => (r, c),
        embassy_futures::select::Either::Second(_) => unreachable!(),
    }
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

/// trouble `security` init: LE Set RPA Timeout 900 s, and the chip's UNKNOWN_CMD Command Status.
const RPA_TIMEOUT_900: [u8; 6] = [0x01, 0x2E, 0x20, 0x02, 0x84, 0x03];
const RPA_TIMEOUT_UNKNOWN: [u8; 7] = [0x04, 0x0F, 0x04, 0x01, 0x01, 0x2E, 0x20];
const RPA_TIMEOUT_OK: [u8; 6] = [0x0E, 0x04, 0x01, 0x2E, 0x20, 0x00];

#[test]
fn rpa_timeout_unknown_cmd_is_reported_as_success() {
    let mut chip = booting_chip();
    chip.responses.push((RPA_TIMEOUT_900.to_vec(), RPA_TIMEOUT_UNKNOWN.to_vec()));
    let ((), c) = exec_after_reset(chip, LeSetResolvablePrivateAddrTimeout::new(Duration::from_secs(900)));
    assert_eq!(wire(&c.borrow()), [LL_ONLY.as_slice(), &RPA_TIMEOUT_900].concat(), "command goes to the chip unchanged");
}

#[test]
fn rpa_timeout_rewrite_keeps_the_following_packet() {
    let (t, c) = nrg(booting_chip());
    block_on(t.write(&Reset::new())).unwrap();
    assert_eq!(read_kind(&t).unwrap().1, RESET_COMPLETE[1..]);
    c.borrow_mut().rx.extend([RPA_TIMEOUT_UNKNOWN.as_slice(), &DISCONNECT].concat());
    assert_eq!(read_kind(&t), Ok((0x04, RPA_TIMEOUT_OK.to_vec())));
    assert_eq!(read_kind(&t).unwrap().1, DISCONNECT[1..]);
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
