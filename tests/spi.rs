mod common;

use bluenrg_ms_ex::Error;
use common::{Chip, link};
use embassy_futures::block_on;

const BOOT_EVENT: [u8; 6] = [0x04, 0xFF, 0x03, 0x01, 0x00, 0x01];
const HCI_RESET: [u8; 4] = [0x01, 0x03, 0x0C, 0x00];

fn with_header(op: u8, data: &[u8]) -> Vec<u8> {
    [&[op, 0, 0, 0, 0][..], data].concat()
}

#[test]
fn write_sends_header_then_packet() {
    let (mut l, _, c) = link(Chip { room: 127, ..Default::default() });
    block_on(l.write(&HCI_RESET)).unwrap();
    let c = c.borrow();
    assert_eq!(c.spans, vec![with_header(0x0A, &HCI_RESET)]);
    assert!(!c.cs_low);
}

#[test]
fn write_retries_after_not_ready_header() {
    let (mut l, _, c) = link(Chip { room: 127, not_ready: 1, ..Default::default() });
    block_on(l.write(&HCI_RESET)).unwrap();
    let c = c.borrow();
    assert_eq!(c.spans, vec![vec![0x0A, 0, 0, 0, 0], with_header(0x0A, &HCI_RESET)]);
}

#[test]
fn write_splits_packet_into_room_sized_frames() {
    let packet: Vec<u8> = (0..200).map(|i| i as u8).collect();
    let (mut l, _, c) = link(Chip { room: 127, ..Default::default() });
    block_on(l.write(&packet)).unwrap();
    let c = c.borrow();
    assert_eq!(c.spans, vec![with_header(0x0A, &packet[..127]), with_header(0x0A, &packet[127..])]);
}

#[test]
fn write_treats_zero_room_as_not_ready() {
    let (mut l, _, c) = link(Chip { room: 0, ..Default::default() });
    assert_eq!(block_on(l.write(&HCI_RESET)), Err(Error::Timeout));
    assert!(c.borrow().spans.iter().all(|s| s.len() == 5));
}

#[test]
fn write_times_out_after_100_ms() {
    let (mut l, _, c) = link(Chip { room: 127, not_ready: u32::MAX, ..Default::default() });
    assert_eq!(block_on(l.write(&HCI_RESET)), Err(Error::Timeout));
    let c = c.borrow();
    assert!((100_000_000..=100_100_000).contains(&c.now_ns), "now = {} ns", c.now_ns);
    assert!(!c.cs_low);
}

#[test]
fn read_returns_whole_frame_and_clocks_ff() {
    let (mut l, mut irq, c) = link(Chip { rx: BOOT_EVENT.into(), ..Default::default() });
    let mut buf = [0u8; 64];
    let n = block_on(l.read(&mut irq, &mut buf)).unwrap();
    assert_eq!(&buf[..n], &BOOT_EVENT);
    let c = c.borrow();
    assert_eq!(c.spans, vec![with_header(0x0B, &[0xFF; 6])]);
    assert!(c.rx.is_empty());
    assert!(c.now_ns >= 100_000, "read guard delay missing");
}

#[test]
fn read_follows_chip_chunks() {
    let (mut l, mut irq, _c) = link(Chip { rx: BOOT_EVENT.into(), read_chunk: 4, ..Default::default() });
    let mut buf = [0u8; 64];
    assert_eq!(block_on(l.read(&mut irq, &mut buf)).unwrap(), 4);
    assert_eq!(&buf[..4], &BOOT_EVENT[..4]);
    assert_eq!(block_on(l.read(&mut irq, &mut buf)).unwrap(), 2);
    assert_eq!(&buf[..2], &BOOT_EVENT[4..]);
}

#[test]
fn read_stops_at_buffer_size() {
    let (mut l, mut irq, c) = link(Chip { rx: BOOT_EVENT.into(), ..Default::default() });
    let mut buf = [0u8; 3];
    assert_eq!(block_on(l.read(&mut irq, &mut buf)).unwrap(), 3);
    assert_eq!(c.borrow().rx.len(), 3);
}

#[test]
fn read_with_irq_low_does_not_touch_cs() {
    let (mut l, mut irq, c) = link(Chip::default());
    let mut buf = [0u8; 8];
    assert_eq!(block_on(l.read(&mut irq, &mut buf)).unwrap(), 0);
    assert!(c.borrow().spans.is_empty());
}

#[test]
fn read_retries_not_ready_header() {
    let (mut l, mut irq, c) = link(Chip { rx: BOOT_EVENT.into(), not_ready: 2, ..Default::default() });
    let mut buf = [0u8; 64];
    assert_eq!(block_on(l.read(&mut irq, &mut buf)).unwrap(), 6);
    assert_eq!(c.borrow().spans.len(), 3);
}

#[test]
fn read_gives_up_after_15_not_ready_headers() {
    let (mut l, mut irq, c) = link(Chip { rx: BOOT_EVENT.into(), not_ready: u32::MAX, ..Default::default() });
    let mut buf = [0u8; 64];
    assert_eq!(block_on(l.read(&mut irq, &mut buf)).unwrap(), 0);
    assert_eq!(c.borrow().spans.len(), 15);
}

#[test]
fn hard_reset_pulses_reset_for_5_ms() {
    let (mut l, _, c) = link(Chip::default());
    block_on(l.hard_reset()).unwrap();
    let c = c.borrow();
    assert_eq!(c.resets, 1);
    assert_eq!(c.now_ns, 5_000_000);
}
