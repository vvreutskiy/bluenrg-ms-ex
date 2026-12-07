mod common;

use bluenrg_ms::Error;
use bt_hci::cmd::controller_baseband::Reset;
use bt_hci::cmd::le::LeReadBufferSize;
use bt_hci::controller::{ControllerCmdSync, ExternalController};
use bt_hci::transport::Transport;
use bt_hci::{ControllerToHostPacket, controller::Controller};
use common::*;
use embassy_futures::{block_on, select::select};

const RESET: [u8; 4] = [0x01, 0x03, 0x0C, 0x00];
const RESET_COMPLETE: [u8; 7] = [0x04, 0x0E, 0x04, 0x01, 0x03, 0x0C, 0x00];
/// Disconnection Complete event: a normal event that must pass through.
const DISCONNECT: [u8; 7] = [0x04, 0x05, 0x04, 0x00, 0x40, 0x00, 0x13];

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
    let wire: Vec<u8> = c.spans.iter().filter(|s| s[0] == 0x0A).flat_map(|s| s[5..].to_vec()).collect();
    assert_eq!(wire, LL_ONLY, "only LL-only goes to the chip, never HCI Reset");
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

#[test]
fn unexpected_boot_is_counted_and_passed_up() {
    let chip = Chip { rx: BOOT_EVENT.into(), ..Default::default() };
    let (t, _c) = nrg(chip);
    assert_eq!(read_kind(&t).unwrap().1, BOOT_EVENT[1..]);
    assert_eq!(t.stats().unexpected_boots, 1);
}

#[test]
fn external_controller_exec_reset_and_read_buffer_size() {
    let mut chip = booting_chip();
    // LE Read Buffer Size reply: status 0, ACL length 27, 4 packets.
    chip.responses.push((vec![0x01, 0x02, 0x20, 0x00], vec![0x04, 0x0E, 0x07, 0x01, 0x02, 0x20, 0x00, 0x1B, 0x00, 0x04]));
    let (t, _c) = nrg(chip);
    let ctrl: ExternalController<_, 10> = ExternalController::new(t);

    let rx_loop = async {
        loop {
            let mut buf = [0u8; 259];
            ctrl.read(&mut buf).await.unwrap();
        }
    };
    let cmds = async {
        ControllerCmdSync::exec(&ctrl, &Reset::new()).await.unwrap();
        ControllerCmdSync::exec(&ctrl, &LeReadBufferSize::new()).await.unwrap()
    };
    let ret = match block_on(select(cmds, rx_loop)) {
        embassy_futures::select::Either::First(r) => r,
        embassy_futures::select::Either::Second(_) => unreachable!(),
    };
    assert_eq!({ ret.le_acl_data_packet_length }, 27);
    assert_eq!({ ret.total_num_le_acl_data_packets }, 4);
}
