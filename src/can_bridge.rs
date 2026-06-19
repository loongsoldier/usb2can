//! CAN ↔ USB data bridge.
//!
//! Contains the async bridge functions that implement the main data path:
//!
//! - `can_bridge`   — Configuration phase: waits for host to set bitrate and START mode
//! - `run_bridge`   — Operational phase: bidirectional CAN↔USB forwarding with TX echo,
//!                    CAN bus state monitoring, bus-off error reporting
//! - Helper functions for building/parsing gs_usb wire-format frames

use core::sync::atomic::Ordering;

use defmt::{Debug2Format, info, warn};
use embassy_futures::select::{Either3, select3};
use embassy_stm32::can::enums::BusErrorMode;
use embassy_stm32::can::frame::FdFrame;
use embassy_stm32::can::{
    BufferedCanFd, CanConfigurator, OperatingMode, Properties, RxFdBuf, TxFdBuf,
};
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::driver::{EndpointIn, EndpointOut};
use embedded_can::{ExtendedId, Frame as EmbeddedCanFrame, Id, StandardId};
use static_cell::StaticCell;

use crate::gs_usb::{
    CAN_DATA_MAX, CAN_EFF_FLAG, CAN_ERR_DLC, CAN_ERR_FLAG, CAN_RTR_FLAG, CanCommand, ECHO_ID_RX,
    ERR_PASSIVE_THRESHOLD, ERR_WARN_THRESHOLD, FDCAN_CLOCK_HZ, GS_FRAME_TS_SIZE, GS_HEADER_SIZE,
    SHARED, can_flag, can_mode, can_state, err_mask,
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
                // Compute bitrate from host's time-quanta parameters.
                // FDCAN bit time = (sync_seg(1) + prop_seg + phase_seg1 + phase_seg2) × brp / fclk
                // embassy-stm32's set_bitrate() auto-computes optimal
                // NominalBitTiming (87.5% sample point, SJW=1).
                let tq = 1 + prop_seg + phase_seg1 + phase_seg2;
                let fdcan_clk = FDCAN_CLOCK_HZ.load(Ordering::Acquire);
                let br = if brp > 0 && tq > 0 {
                    fdcan_clk / (brp * tq)
                } else {
                    0
                };
                if br > 0 {
                    cfg.set_bitrate(br);
                    bitrate_set = true;
                    info!(
                        "Bitrate: {} bps (prop={} seg1={} seg2={} sjw={} brp={})",
                        br, prop_seg, phase_seg1, phase_seg2, _sjw, brp
                    );
                }
            }
            CanCommand::SetMode(mode, flags) => match mode {
                can_mode::START => {
                    if !bitrate_set {
                        cfg.set_bitrate(500_000);
                    }

                    // Apply mode flags to CAN controller config.
                    // ONE_SHOT disables automatic retransmission (FDCAN CCCR.DAR).
                    if (flags & can_flag::ONE_SHOT) != 0 {
                        cfg.set_config(cfg.config().set_automatic_retransmit(false));
                    }
                    // TRIPLE_SAMPLE is a bxCAN feature; FDCAN has no equivalent —
                    // the flag is accepted but has no effect.

                    let loopback = (flags & can_flag::LOOP_BACK) != 0;
                    let listen_only = (flags & can_flag::LISTEN_ONLY) != 0;

                    let mode = if loopback {
                        info!("CAN: internal loopback mode");
                        OperatingMode::InternalLoopbackMode
                    } else if listen_only {
                        info!("CAN: bus-monitor (listen-only) mode");
                        OperatingMode::BusMonitoringMode
                    } else {
                        info!("CAN: normal mode");
                        OperatingMode::NormalOperationMode
                    };

                    let can = cfg.start(mode);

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

// ---------------------------------------------------------------------------
// CAN bus state monitoring
// ---------------------------------------------------------------------------

/// Read the current CAN error counters and bus state from the FDCAN peripheral,
/// update shared atomics, and send an error-frame to the host if the bus state
/// has changed since the last check.
///
/// Reference: candleLight_fw `can_handle_state_change()` + Linux `can.h` error masks.
async fn check_can_state(
    properties: &Properties,
    last_state: &mut u8,
    last_tec: &mut u8,
    last_rec: &mut u8,
    ep_in: &mut impl EndpointIn,
    tx_buf: &mut [u8],
) {
    let tec = properties.tx_error_count();
    let rec = properties.rx_error_count();
    let mode = properties.bus_error_mode();

    // Determine gs_can_state from error counters (per ISO 11898-1 thresholds)
    let new_state: u8 = if matches!(mode, BusErrorMode::BusOff) {
        can_state::BUS_OFF as u8
    } else if tec >= ERR_PASSIVE_THRESHOLD || rec >= ERR_PASSIVE_THRESHOLD {
        can_state::ERROR_PASSIVE as u8
    } else if tec >= ERR_WARN_THRESHOLD || rec >= ERR_WARN_THRESHOLD {
        can_state::ERROR_WARNING as u8
    } else {
        can_state::ERROR_ACTIVE as u8
    };

    // Always update shared atomics (cheap — GET_STATE can read them any time)
    SHARED.tx_error_count.store(tec, Ordering::Release);
    SHARED.rx_error_count.store(rec, Ordering::Release);
    SHARED.bus_state.store(new_state, Ordering::Release);

    // If the state hasn't changed, nothing more to do
    if new_state == *last_state && tec == *last_tec && rec == *last_rec {
        return;
    }

    let prev_state = *last_state;
    *last_state = new_state;
    *last_tec = tec;
    *last_rec = rec;

    // Build a CAN error frame for the host
    // Layout matches a regular gs_usb frame with can_id |= CAN_ERR_FLAG
    let mut can_id: u32 = CAN_ERR_FLAG;
    let mut data = [0u8; 8];

    match new_state {
        s if s == can_state::BUS_OFF as u8 => {
            can_id |= err_mask::BUSOFF;
            warn!("CAN bus-off (TEC={} REC={})", tec, rec);
        }
        s if s == can_state::ERROR_PASSIVE as u8 => {
            can_id |= err_mask::CRTL | err_mask::CNT;
            if tec >= ERR_PASSIVE_THRESHOLD {
                data[1] |= err_mask::CRTL_TX_PASSIVE;
            }
            if rec >= ERR_PASSIVE_THRESHOLD {
                data[1] |= err_mask::CRTL_RX_PASSIVE;
            }
            warn!("CAN error-passive (TEC={} REC={})", tec, rec);
        }
        s if s == can_state::ERROR_WARNING as u8 => {
            can_id |= err_mask::CRTL | err_mask::CNT;
            if tec >= ERR_WARN_THRESHOLD {
                data[1] |= err_mask::CRTL_TX_WARNING;
            }
            if rec >= ERR_WARN_THRESHOLD {
                data[1] |= err_mask::CRTL_RX_WARNING;
            }
            warn!("CAN error-warning (TEC={} REC={})", tec, rec);
        }
        _ => {
            // Recovered to error-active
            can_id |= err_mask::CRTL | err_mask::CNT | err_mask::RESTARTED;
            data[1] |= err_mask::CRTL_ACTIVE;
            info!("CAN error-active (recovered, TEC={} REC={})", tec, rec);
        }
    }

    // If recovering FROM bus-off, mark it as restarted
    if prev_state == can_state::BUS_OFF as u8 && new_state != can_state::BUS_OFF as u8 {
        can_id |= err_mask::RESTARTED;
    }

    // Error counters in data[6] and data[7]
    data[6] = tec;
    data[7] = rec;

    let n = build_gs_frame(tx_buf, ECHO_ID_RX, can_id, CAN_ERR_DLC, &data, 0);
    let _ = ep_in.write(&tx_buf[..n]).await;
}

// ---------------------------------------------------------------------------
// Bridge phases
// ---------------------------------------------------------------------------

/// Phase 2: Bidirectional CAN ↔ USB forwarding with TX echo.
///
/// Monitors CAN bus state and reports error state changes to the host
/// via error frames. Bus-off recovery is handled automatically by the
/// FDCAN hardware (embassy-stm32 enables this by default).
async fn run_bridge(
    can: BufferedCanFd<'static, 16, 32>,
    ep_in: &mut impl EndpointIn,
    ep_out: &mut impl EndpointOut,
) {
    info!("Bridge active (buffered CAN FD)");
    let properties = can.properties();
    let mut writer = can.writer();
    let reader = can.reader();
    // `can` must stay alive: properties, writer, and reader all borrow it

    let mut rx_buf = [0u8; GS_FRAME_TS_SIZE];
    let mut tx_buf = [0u8; GS_FRAME_TS_SIZE];

    // CAN bus state tracking
    let mut last_state: u8 = can_state::ERROR_ACTIVE as u8;
    let mut last_tec: u8 = 0;
    let mut last_rec: u8 = 0;
    SHARED.bus_state.store(last_state, Ordering::Release);

    loop {
        if !SHARED.can_running.load(Ordering::Acquire) {
            info!("CAN stopped");
            return;
        }

        // Three-way select: CAN RX | USB OUT | periodic state check (10ms)
        match select3(
            reader.receive(),
            ep_out.read(&mut rx_buf),
            Timer::after(Duration::from_millis(10)),
        )
        .await
        {
            // ── CAN RX → USB IN ────────────────────────────────────────
            Either3::First(Ok(envelope)) => {
                let (frame, _ts) = envelope.parts();
                let can_id_raw = match *frame.id() {
                    Id::Standard(sid) => u32::from(sid.as_raw()),
                    Id::Extended(eid) => eid.as_raw() | CAN_EFF_FLAG,
                };
                // Use Instant::now() for unified timestamps — same clock
                // source as TX echo (matching candleLight timer_get())
                let n = build_gs_frame(
                    &mut tx_buf,
                    ECHO_ID_RX,
                    can_id_raw,
                    frame.dlc() as u8,
                    frame.data(),
                    Instant::now().as_micros() as u32,
                );
                let _ = ep_in.write(&tx_buf[..n]).await;
            }
            Either3::First(Err(e)) => {
                warn!("CAN RX: {:?}", Debug2Format(&e));
            }

            // ── USB OUT → CAN TX ──────────────────────────────────────
            Either3::Second(Ok(n)) => {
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

                // Skip CAN TX while in bus-off — the FDCAN hardware will
                // reject the frame, and the host will timeout waiting for
                // the echo. Let the host discover bus-off via error frames.
                if !matches!(properties.bus_error_mode(), BusErrorMode::BusOff) {
                    if let Some(frame) = frame_from_wire(&rx_buf[..n]) {
                        writer.write(frame).await;
                    }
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
            Either3::Second(Err(e)) => {
                warn!("USB OUT: {:?}", Debug2Format(&e));
                Timer::after(Duration::from_millis(10)).await;
            }

            // ── Periodic state check (10 ms) ───────────────────────────
            Either3::Third(()) => {
                // Fall through: check CAN state below
            }
        }

        // After every iteration (data or timer), check for CAN state changes.
        // This is a fast register read — does not block.
        check_can_state(
            properties,
            &mut last_state,
            &mut last_tec,
            &mut last_rec,
            ep_in,
            &mut tx_buf,
        )
        .await;
    }
}
