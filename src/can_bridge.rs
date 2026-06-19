//! CAN ↔ USB data bridge.
//!
//! Uses an internal channel + `join` to decouple the USB IN writer from
//! the CAN RX / USB OUT data producers, so `ep_in.write()` never blocks
//! frame processing.
//!
//! - Producer side: drains CAN RX via `try_receive()`, processes USB OUT,
//!   and pushes frames into the channel.
//! - Consumer side: receives batches from the channel and writes them to
//!   `ep_in` in a dedicated concurrent future.

use core::sync::atomic::Ordering;

use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_stm32::can::enums::BusErrorMode;
use embassy_stm32::can::frame::FdFrame;
use embassy_stm32::can::{
    BufferedCanFd, BufferedFdCanReceiver, BufferedFdCanSender, CanConfigurator, OperatingMode,
    Properties, RxFdBuf, TxFdBuf,
};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::driver::{EndpointIn, EndpointOut};
use embedded_can::{ExtendedId, Frame as EmbeddedCanFrame, Id, StandardId};
use static_cell::StaticCell;

use crate::gs_usb::{
    CAN_DATA_MAX, CAN_EFF_FLAG, CAN_ERR_DLC, CAN_ERR_FLAG, CAN_RTR_FLAG, CanCommand, ECHO_ID_RX,
    ERR_PASSIVE_THRESHOLD, ERR_WARN_THRESHOLD, FDCAN_CLOCK_HZ, GS_FRAME_TS_SIZE, GS_HEADER_SIZE,
    SHARED, can_flag, can_mode, can_state, err_mask,
};

// ── USB IN batch channel ───────────────────────────────────────────────

const BATCH_CAP: usize = 512;
const QUEUE_DEPTH: usize = 8;

struct UsbInBatch {
    data: [u8; BATCH_CAP],
    len: usize,
}

impl UsbInBatch {
    const fn new() -> Self {
        Self {
            data: [0u8; BATCH_CAP],
            len: 0,
        }
    }
}

use embassy_sync::channel::Receiver as ChReceiver;
use embassy_sync::channel::Sender as ChSender;
type UsbInSender = ChSender<'static, CriticalSectionRawMutex, UsbInBatch, QUEUE_DEPTH>;
type UsbInReceiver = ChReceiver<'static, CriticalSectionRawMutex, UsbInBatch, QUEUE_DEPTH>;

// ---------------------------------------------------------------------------
// Wire-format helpers
// ---------------------------------------------------------------------------

pub fn read_u32_le(data: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        data[offset],
        data[offset + 1],
        data[offset + 2],
        data[offset + 3],
    ])
}

pub fn write_u32_le(data: &mut [u8], offset: usize, v: u32) {
    data[offset..offset + 4].copy_from_slice(&v.to_le_bytes());
}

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
// CAN bus state monitoring
// ---------------------------------------------------------------------------

fn check_can_state(
    properties: &Properties,
    last_state: &mut u8,
    last_tec: &mut u8,
    last_rec: &mut u8,
) -> Option<UsbInBatch> {
    let tec = properties.tx_error_count();
    let rec = properties.rx_error_count();
    let mode = properties.bus_error_mode();

    let new_state: u8 = if matches!(mode, BusErrorMode::BusOff) {
        can_state::BUS_OFF as u8
    } else if tec >= ERR_PASSIVE_THRESHOLD || rec >= ERR_PASSIVE_THRESHOLD {
        can_state::ERROR_PASSIVE as u8
    } else if tec >= ERR_WARN_THRESHOLD || rec >= ERR_WARN_THRESHOLD {
        can_state::ERROR_WARNING as u8
    } else {
        can_state::ERROR_ACTIVE as u8
    };

    SHARED.tx_error_count.store(tec, Ordering::Release);
    SHARED.rx_error_count.store(rec, Ordering::Release);
    SHARED.bus_state.store(new_state, Ordering::Release);

    if new_state == *last_state && tec == *last_tec && rec == *last_rec {
        return None;
    }

    let prev_state = *last_state;
    *last_state = new_state;
    *last_tec = tec;
    *last_rec = rec;

    let mut can_id: u32 = CAN_ERR_FLAG;
    let mut data = [0u8; 8];

    match new_state {
        s if s == can_state::BUS_OFF as u8 => can_id |= err_mask::BUSOFF,
        s if s == can_state::ERROR_PASSIVE as u8 => {
            can_id |= err_mask::CRTL | err_mask::CNT;
            if tec >= ERR_PASSIVE_THRESHOLD {
                data[1] |= err_mask::CRTL_TX_PASSIVE;
            }
            if rec >= ERR_PASSIVE_THRESHOLD {
                data[1] |= err_mask::CRTL_RX_PASSIVE;
            }
        }
        s if s == can_state::ERROR_WARNING as u8 => {
            can_id |= err_mask::CRTL | err_mask::CNT;
            if tec >= ERR_WARN_THRESHOLD {
                data[1] |= err_mask::CRTL_TX_WARNING;
            }
            if rec >= ERR_WARN_THRESHOLD {
                data[1] |= err_mask::CRTL_RX_WARNING;
            }
        }
        _ => {
            can_id |= err_mask::CRTL | err_mask::CNT | err_mask::RESTARTED;
            data[1] |= err_mask::CRTL_ACTIVE;
        }
    }

    if prev_state == can_state::BUS_OFF as u8 && new_state != can_state::BUS_OFF as u8 {
        can_id |= err_mask::RESTARTED;
    }

    data[6] = tec;
    data[7] = rec;

    let mut batch = UsbInBatch::new();
    batch.len = build_gs_frame(&mut batch.data, ECHO_ID_RX, can_id, CAN_ERR_DLC, &data, 0);
    Some(batch)
}

// ===========================================================================
// Operational bridge (single task, two concurrent futures via join)
// ===========================================================================

async fn run_bridge(
    can: BufferedCanFd<'static, 64, 64>,
    mut ep_in: impl EndpointIn,
    mut ep_out: impl EndpointOut,
) {
    let properties = can.properties();
    let mut writer = can.writer();
    let reader = can.reader();

    // ── Channel: producers → USB IN consumer ──
    static CHAN: StaticCell<Channel<CriticalSectionRawMutex, UsbInBatch, QUEUE_DEPTH>> =
        StaticCell::new();
    let chan = CHAN.init(Channel::new());
    let sender: UsbInSender = chan.sender();
    let receiver: UsbInReceiver = chan.receiver();

    // ── Future A: data producers (CAN RX + USB OUT + state check) ──
    let producer = async {
        run_producer(reader, &mut writer, properties, sender, &mut ep_out).await;
    };

    // ── Future B: USB IN consumer ────────────────────────────────────
    let consumer = async {
        loop {
            let batch = receiver.receive().await;
            let _ = ep_in.write(&batch.data[..batch.len]).await;
        }
    };

    join(producer, consumer).await;
}

/// Producer side: drains CAN RX, processes USB OUT, monitors bus state.
/// Runs concurrently with the USB IN consumer via `join`.
async fn run_producer(
    reader: BufferedFdCanReceiver,
    writer: &mut BufferedFdCanSender,
    properties: &Properties,
    sender: UsbInSender,
    ep_out: &mut impl EndpointOut,
) {
    let mut rx_buf = [0u8; GS_FRAME_TS_SIZE];
    let mut last_state: u8 = can_state::ERROR_ACTIVE as u8;
    let mut last_tec: u8 = 0;
    let mut last_rec: u8 = 0;

    loop {
        // ── Drain CAN RX → channel ───────────────────────────────────
        let mut batch = UsbInBatch::new();
        loop {
            if batch.len + GS_FRAME_TS_SIZE > BATCH_CAP {
                break;
            }
            match reader.try_receive() {
                Ok(Ok(envelope)) => {
                    let (frame, _ts) = envelope.parts();
                    let can_id_raw = match *frame.id() {
                        Id::Standard(sid) => u32::from(sid.as_raw()),
                        Id::Extended(eid) => eid.as_raw() | CAN_EFF_FLAG,
                    };
                    batch.len += build_gs_frame(
                        &mut batch.data[batch.len..],
                        ECHO_ID_RX,
                        can_id_raw,
                        frame.dlc() as u8,
                        frame.data(),
                        Instant::now().as_micros() as u32,
                    );
                }
                Ok(Err(_)) => continue,
                Err(_) => break,
            }
        }
        if batch.len > 0 {
            sender.send(batch).await;
        }

        // ── USB OUT or idle state check ───────────────────────────────
        match select(
            ep_out.read(&mut rx_buf),
            Timer::after(Duration::from_millis(50)),
        )
        .await
        {
            Either::First(Ok(n)) => {
                if n >= GS_HEADER_SIZE {
                    let echo_id = read_u32_le(&rx_buf, 0);
                    if echo_id != ECHO_ID_RX {
                        let can_id_raw = read_u32_le(&rx_buf, 4);
                        let dlc = rx_buf[8];
                        let dlen = (dlc as usize).min(CAN_DATA_MAX);

                        if !matches!(properties.bus_error_mode(), BusErrorMode::BusOff) {
                            if let Some(frame) = frame_from_wire(&rx_buf[..n]) {
                                writer.write(frame).await;
                            }
                        }

                        let mut echo = UsbInBatch::new();
                        echo.len = build_gs_frame(
                            &mut echo.data,
                            echo_id,
                            can_id_raw,
                            dlc,
                            &rx_buf[GS_HEADER_SIZE..GS_HEADER_SIZE + dlen],
                            Instant::now().as_micros() as u32,
                        );
                        sender.send(echo).await;
                    }
                }
            }
            Either::First(Err(_)) => {
                Timer::after(Duration::from_millis(10)).await;
            }
            Either::Second(()) => {
                if let Some(batch) =
                    check_can_state(properties, &mut last_state, &mut last_tec, &mut last_rec)
                {
                    sender.send(batch).await;
                }
            }
        }
    }
}

// ===========================================================================
// Configuration phase
// ===========================================================================

/// Phase 1: Wait for the host to set bit-timing and issue MODE START,
/// then enter the operational bridge.
pub async fn can_bridge(
    can_cfg: CanConfigurator<'static>,
    ep_in: impl EndpointIn,
    ep_out: impl EndpointOut,
) {
    let mut cfg = can_cfg;
    let mut bitrate_set = false;

    loop {
        let cmd = SHARED.can_cmd_signal.wait().await;
        match cmd {
            CanCommand::SetBittiming(t) => {
                let [prop_seg, phase_seg1, phase_seg2, _sjw, brp] = t;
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
                }
            }
            CanCommand::SetMode(mode, flags) => match mode {
                can_mode::START => {
                    if !bitrate_set {
                        cfg.set_bitrate(500_000);
                    }

                    if (flags & can_flag::ONE_SHOT) != 0 {
                        cfg.set_config(cfg.config().set_automatic_retransmit(false));
                    }

                    let loopback = (flags & can_flag::LOOP_BACK) != 0;
                    let listen_only = (flags & can_flag::LISTEN_ONLY) != 0;

                    let mode = if loopback {
                        OperatingMode::InternalLoopbackMode
                    } else if listen_only {
                        OperatingMode::BusMonitoringMode
                    } else {
                        OperatingMode::NormalOperationMode
                    };

                    let can = cfg.start(mode);

                    static TX_FD_BUF: StaticCell<TxFdBuf<64>> = StaticCell::new();
                    static RX_FD_BUF: StaticCell<RxFdBuf<64>> = StaticCell::new();
                    let tx_fd_buf = TX_FD_BUF.init(TxFdBuf::new());
                    let rx_fd_buf = RX_FD_BUF.init(RxFdBuf::new());
                    let buffered = can.buffered_fd(tx_fd_buf, rx_fd_buf);

                    run_bridge(buffered, ep_in, ep_out).await;
                    return;
                }
                _ => {}
            },
        }
    }
}
