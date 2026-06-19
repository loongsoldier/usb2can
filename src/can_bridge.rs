//! CAN ↔ USB data bridge.
//!
//! Contains the async bridge functions that implement the main data path:
//!
//! - `can_bridge`   — Configuration phase: waits for host to set bitrate and START mode
//! - `run_bridge`   — Operational phase: bidirectional CAN↔USB forwarding with TX echo
//! - Helper functions for building/parsing gs_usb wire-format frames

use defmt::{Debug2Format, info, warn};
use embassy_futures::select::{Either, select};
use embassy_stm32::can::frame::FdFrame;
use embassy_stm32::can::{BufferedCanFd, CanConfigurator, RxFdBuf, TxFdBuf};
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::driver::{EndpointIn, EndpointOut};
use embedded_can::{ExtendedId, Frame as EmbeddedCanFrame, Id, StandardId};
use static_cell::StaticCell;

use crate::gs_usb::{
    CAN_DATA_MAX, CAN_EFF_FLAG, CAN_RTR_FLAG, CanCommand, ECHO_ID_RX, FDCAN_CLOCK_HZ,
    GS_FRAME_TS_SIZE, GS_HEADER_SIZE, SHARED, can_flag, can_mode,
};

// ---------------------------------------------------------------------------
// Wire-format helpers
// ---------------------------------------------------------------------------

/// Read a little-endian `u32` from a byte slice at `offset`.
pub fn read_u32_le(data: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        data[offset],
        data[offset + 1],
        data[offset + 2],
        data[offset + 3],
    ])
}

/// Write a little-endian `u32` into a byte slice at `offset`.
pub fn write_u32_le(data: &mut [u8], offset: usize, v: u32) {
    data[offset..offset + 4].copy_from_slice(&v.to_le_bytes());
}

/// Build a complete gs_usb wire-format frame (with hardware timestamp).
///
/// All integer parameters are native-endian; they are converted to LE
/// internally via [`write_u32_le`].
///
/// Layout (24 bytes):
/// ```text
///   0..4   echo_id      u32 LE
///   4..8   can_id       u32 LE  (includes EFF/RTR flags)
///   8      can_dlc      u8
///   9      channel      u8  (always 0)
///   10     flags        u8  (always 0)
///   11     reserved     u8  (always 0)
///   12..20 data         [u8; 8]  zero-padded
///   20..24 timestamp_us u32 LE
/// ```
pub fn build_gs_frame(
    buf: &mut [u8],
    echo_id: u32,
    can_id: u32,
    can_dlc: u8,
    data: &[u8],
    ts_us: u32,
) -> usize {
    write_u32_le(buf, 0, echo_id);
    write_u32_le(buf, 4, can_id);
    buf[8] = can_dlc;
    buf[9] = 0;
    buf[10] = 0;
    buf[11] = 0;
    let dlen = (can_dlc as usize).min(CAN_DATA_MAX);
    buf[12..12 + dlen].copy_from_slice(&data[..dlen]);
    for b in buf[12 + dlen..12 + CAN_DATA_MAX].iter_mut() {
        *b = 0;
    }
    write_u32_le(buf, 20, ts_us);
    GS_FRAME_TS_SIZE
}

/// Build an embassy-stm32 `FdFrame` from a gs_usb wire-format OUT transfer.
fn frame_from_wire(data: &[u8]) -> Option<FdFrame> {
    let can_id_raw = read_u32_le(data, 4);
    let dlc = data[8];
    let dlen = (dlc as usize).min(CAN_DATA_MAX);
    let is_ext = (can_id_raw & CAN_EFF_FLAG) != 0;
    let is_rtr = (can_id_raw & CAN_RTR_FLAG) != 0;
    let raw_id = can_id_raw & 0x1FFFFFFF;

    let payload = &data[GS_HEADER_SIZE..GS_HEADER_SIZE + dlen];

    if is_ext {
        let eid = ExtendedId::new(raw_id)?;
        if is_rtr {
            FdFrame::new_remote(eid, dlen).ok()
        } else {
            FdFrame::new_extended(raw_id, payload).ok()
        }
    } else {
        let sid = StandardId::new((raw_id & 0x7FF) as u16)?;
        if is_rtr {
            FdFrame::new_remote(sid, dlen).ok()
        } else {
            FdFrame::new_standard((raw_id & 0x7FF) as u16, payload).ok()
        }
    }
}

// ---------------------------------------------------------------------------
// Bridge phases
// ---------------------------------------------------------------------------

/// Phase 1: Wait for the host to set bit-timing and issue MODE START,
/// then transition into the operational bridge.
pub async fn can_bridge(
    can_cfg: CanConfigurator<'static>,
    mut ep_in: impl EndpointIn,
    mut ep_out: impl EndpointOut,
) {
    let mut cfg = can_cfg;
    let mut bitrate_set = false;

    loop {
        let cmd = SHARED.can_cmd_signal.wait().await;
        match cmd {
            CanCommand::SetBittiming(t) => {
                let [prop_seg, phase_seg1, phase_seg2, _sjw, brp] = t;
                let tq = 1 + prop_seg + phase_seg1 + phase_seg2;
                let br = if brp > 0 && tq > 0 {
                    FDCAN_CLOCK_HZ / (brp * tq)
                } else {
                    0
                };
                if br > 0 {
                    cfg.set_bitrate(br);
                    bitrate_set = true;
                    info!("Bitrate: {} bps", br);
                }
            }
            CanCommand::SetMode(mode, flags) => match mode {
                can_mode::START => {
                    if !bitrate_set {
                        cfg.set_bitrate(500_000);
                    }
                    let loopback = (flags & can_flag::LOOP_BACK) != 0;
                    let can = if loopback {
                        info!("CAN: internal loopback mode");
                        cfg.into_internal_loopback_mode()
                    } else {
                        info!("CAN: normal mode");
                        cfg.into_normal_mode()
                    };

                    // Allocate ring buffers and enter buffered CAN FD mode.
                    // Buffered mode uses embassy_sync Channel to decouple ISR
                    // from task, avoiding head-of-line blocking when TX mailboxes
                    // are busy (e.g. bus-off retries).
                    static TX_FD_BUF: StaticCell<TxFdBuf<16>> = StaticCell::new();
                    static RX_FD_BUF: StaticCell<RxFdBuf<32>> = StaticCell::new();
                    let tx_fd_buf = TX_FD_BUF.init(TxFdBuf::new());
                    let rx_fd_buf = RX_FD_BUF.init(RxFdBuf::new());
                    let buffered = can.buffered_fd(tx_fd_buf, rx_fd_buf);

                    // Enter operational phase
                    run_bridge(buffered, &mut ep_in, &mut ep_out).await;
                    return;
                }
                _ => {}
            },
        }
    }
}

/// Phase 2: Bidirectional CAN ↔ USB forwarding with TX echo.
async fn run_bridge(
    can: BufferedCanFd<'static, 16, 32>,
    ep_in: &mut impl EndpointIn,
    ep_out: &mut impl EndpointOut,
) {
    info!("Bridge active (buffered CAN FD)");
    let mut writer = can.writer();
    let reader = can.reader();
    drop(can); // writer & reader now hold the only references

    let mut rx_buf = [0u8; GS_FRAME_TS_SIZE];
    let mut tx_buf = [0u8; GS_FRAME_TS_SIZE];

    loop {
        if !SHARED
            .can_running
            .load(core::sync::atomic::Ordering::Acquire)
        {
            info!("CAN stopped");
            return;
        }

        match select(reader.receive(), ep_out.read(&mut rx_buf)).await {
            // ── CAN RX → USB IN ────────────────────────────────────────
            Either::First(Ok(envelope)) => {
                let (frame, ts) = envelope.parts();
                let can_id_raw = match *frame.id() {
                    Id::Standard(sid) => u32::from(sid.as_raw()),
                    Id::Extended(eid) => eid.as_raw() | CAN_EFF_FLAG,
                };
                let n = build_gs_frame(
                    &mut tx_buf,
                    ECHO_ID_RX,
                    can_id_raw,
                    frame.dlc() as u8,
                    frame.data(),
                    ts.as_micros() as u32,
                );
                let _ = ep_in.write(&tx_buf[..n]).await;
            }
            Either::First(Err(e)) => {
                warn!("CAN RX: {:?}", Debug2Format(&e));
            }

            // ── USB OUT → CAN TX ──────────────────────────────────────
            Either::Second(Ok(n)) => {
                if n < GS_HEADER_SIZE {
                    continue;
                }
                let echo_id = read_u32_le(&rx_buf, 0);
                if echo_id == ECHO_ID_RX {
                    continue;
                }
                let can_id_raw = read_u32_le(&rx_buf, 4);
                let dlc = rx_buf[8];
                let dlen = (dlc as usize).min(CAN_DATA_MAX);

                // Attempt CAN TX (best-effort; buffer backpressure if full)
                if let Some(frame) = frame_from_wire(&rx_buf[..n]) {
                    writer.write(frame).await;
                }

                // Always send echo — the gs_usb driver uses it for flow
                // control, not as a CAN TX success indicator.
                let n2 = build_gs_frame(
                    &mut tx_buf,
                    echo_id,
                    can_id_raw,
                    dlc,
                    &rx_buf[GS_HEADER_SIZE..GS_HEADER_SIZE + dlen],
                    Instant::now().as_micros() as u32,
                );
                let _ = ep_in.write(&tx_buf[..n2]).await;
            }
            Either::Second(Err(e)) => {
                warn!("USB OUT: {:?}", Debug2Format(&e));
                Timer::after(Duration::from_millis(10)).await;
            }
        }
    }
}
