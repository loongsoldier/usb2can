//! gs_usb (candleLight) protocol definitions and USB handler.
//!
//! This module implements the vendor-specific USB control request interface
//! expected by the Linux `gs_usb` kernel driver. It covers:
//!
//! - Protocol constants (control request codes, CAN mode/flag/state values)
//! - Packed data structures matching the gs_usb wire format
//! - Shared state and command channel between USB handler and CAN bridge
//! - The `Handler` trait implementation for embassy-usb
//! - Interrupt bindings and driver type alias

use core::mem::size_of;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use defmt::info;
use embassy_stm32::bind_interrupts;
use embassy_stm32::peripherals;
use embassy_stm32::usb::{self, Driver};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use embassy_usb::Handler;
use embassy_usb::control::{InResponse, OutResponse, Recipient, Request, RequestType};

// ---------------------------------------------------------------------------
// Control request codes
// ---------------------------------------------------------------------------

pub mod breq {
    pub const HOST_FORMAT: u8 = 0;
    pub const BITTIMING: u8 = 1;
    pub const MODE: u8 = 2;
    pub const BT_CONST: u8 = 4;
    pub const DEVICE_CONFIG: u8 = 5;
    pub const TIMESTAMP: u8 = 6;
    #[allow(dead_code)]
    pub const BT_CONST_EXT: u8 = 11;
    pub const GET_STATE: u8 = 14;
}

// ---------------------------------------------------------------------------
// CAN mode / flag / state constants
// ---------------------------------------------------------------------------

pub mod can_mode {
    pub const RESET: u32 = 0;
    pub const START: u32 = 1;
}

pub mod can_flag {
    pub const LISTEN_ONLY: u32 = 1 << 0;
    pub const LOOP_BACK: u32 = 1 << 1;
    pub const TRIPLE_SAMPLE: u32 = 1 << 2;
    pub const ONE_SHOT: u32 = 1 << 3;
    pub const HW_TIMESTAMP: u32 = 1 << 4;
}

pub mod can_state {
    pub const ERROR_ACTIVE: u32 = 0;
    pub const ERROR_WARNING: u32 = 1;
    pub const ERROR_PASSIVE: u32 = 2;
    pub const BUS_OFF: u32 = 3;
    pub const STOPPED: u32 = 4;
}

// ---------------------------------------------------------------------------
// Packed wire-format structures (all little-endian)
// ---------------------------------------------------------------------------

#[repr(C)]
pub struct GsDeviceConfig {
    pub reserved1: u8,
    pub reserved2: u8,
    pub reserved3: u8,
    pub icount: u8,
    pub sw_version: u32,
    pub hw_version: u32,
}

#[repr(C)]
pub struct GsDeviceBittiming {
    pub prop_seg: u32,
    pub phase_seg1: u32,
    pub phase_seg2: u32,
    pub sjw: u32,
    pub brp: u32,
}

#[repr(C)]
pub struct GsDeviceBtConst {
    pub feature: u32,
    pub fclk_can: u32,
    pub tseg1_min: u32,
    pub tseg1_max: u32,
    pub tseg2_min: u32,
    pub tseg2_max: u32,
    pub sjw_max: u32,
    pub brp_min: u32,
    pub brp_max: u32,
    pub brp_inc: u32,
}

#[repr(C)]
pub struct GsDeviceState {
    pub state: u32,
    pub rxerr: u32,
    pub txerr: u32,
}

// ---------------------------------------------------------------------------
// Frame-format constants
// ---------------------------------------------------------------------------

/// Magic echo_id indicating a received frame (not a TX echo)
pub const ECHO_ID_RX: u32 = 0xFFFF_FFFF;
pub const GS_HEADER_SIZE: usize = 12;
pub const CAN_DATA_MAX: usize = 8;
pub const GS_FRAME_TS_SIZE: usize = GS_HEADER_SIZE + CAN_DATA_MAX + 4;

// ---------------------------------------------------------------------------
// Device identity
// ---------------------------------------------------------------------------

// ── Runtime-initialized FDCAN clock (Hz) — set from RCC clocks in main() ──
pub static FDCAN_CLOCK_HZ: AtomicU32 = AtomicU32::new(170_000_000);
pub const FW_VERSION: u32 = 0x0001_0000;
pub const HW_VERSION: u32 = 0x0001_0000;

/// Linux can.h CAN ID flags
pub const CAN_EFF_FLAG: u32 = 0x80000000;
pub const CAN_RTR_FLAG: u32 = 0x40000000;
pub const CAN_ERR_FLAG: u32 = 0x20000000;

// ── Linux can.h error mask / status bits (used in error frame data[1]) ──
pub mod err_mask {
    /// Bus-off event
    pub const BUSOFF: u32 = 0x40;
    /// Controller problems + error counter info present
    pub const CRTL: u32 = 0x04;
    /// TX/RX error counter values in data[6..7]
    pub const CNT: u32 = 0x200;
    /// Controller restarted after bus-off
    pub const RESTARTED: u32 = 0x100;
    /// Reached warning level for TX errors
    pub const CRTL_TX_WARNING: u8 = 0x08;
    /// Reached warning level for RX errors
    pub const CRTL_RX_WARNING: u8 = 0x04;
    /// Reached error passive status TX
    pub const CRTL_TX_PASSIVE: u8 = 0x20;
    /// Reached error passive status RX
    pub const CRTL_RX_PASSIVE: u8 = 0x10;
    /// Recovered to error active state
    pub const CRTL_ACTIVE: u8 = 0x40;
}

/// CAN error frame DLC is always 8
pub const CAN_ERR_DLC: u8 = 8;

/// Error thresholds per ISO 11898-1
pub const ERR_WARN_THRESHOLD: u8 = 96;
pub const ERR_PASSIVE_THRESHOLD: u8 = 128;
#[allow(dead_code)]
pub const BUS_OFF_THRESHOLD: u8 = 255;

// ---------------------------------------------------------------------------
// Safe wire-format (de)serialization helpers
// ---------------------------------------------------------------------------

/// Read a little-endian `u32` from a byte slice at `offset`.
fn read_u32_le_at(data: &[u8], offset: usize) -> Option<u32> {
    let b = data.get(offset..offset + 4)?;
    Some(u32::from_le_bytes(b.try_into().unwrap()))
}

/// Deserialize a `GsDeviceBittiming` from a USB control OUT transfer.
fn read_bittiming(data: &[u8]) -> Option<[u32; 5]> {
    if data.len() < size_of::<GsDeviceBittiming>() {
        return None;
    }
    Some([
        read_u32_le_at(data, 0)?,
        read_u32_le_at(data, 4)?,
        read_u32_le_at(data, 8)?,
        read_u32_le_at(data, 12)?,
        read_u32_le_at(data, 16)?,
    ])
}

/// Serialize `BT_CONST_NOMINAL` fields into a response buffer.
fn write_bt_const(buf: &mut [u8]) {
    buf[0..4].copy_from_slice(&BT_CONST_NOMINAL.feature.to_le_bytes());
    buf[4..8].copy_from_slice(&FDCAN_CLOCK_HZ.load(Ordering::Acquire).to_le_bytes());
    buf[8..12].copy_from_slice(&BT_CONST_NOMINAL.tseg1_min.to_le_bytes());
    buf[12..16].copy_from_slice(&BT_CONST_NOMINAL.tseg1_max.to_le_bytes());
    buf[16..20].copy_from_slice(&BT_CONST_NOMINAL.tseg2_min.to_le_bytes());
    buf[20..24].copy_from_slice(&BT_CONST_NOMINAL.tseg2_max.to_le_bytes());
    buf[24..28].copy_from_slice(&BT_CONST_NOMINAL.sjw_max.to_le_bytes());
    buf[28..32].copy_from_slice(&BT_CONST_NOMINAL.brp_min.to_le_bytes());
    buf[32..36].copy_from_slice(&BT_CONST_NOMINAL.brp_max.to_le_bytes());
    buf[36..40].copy_from_slice(&BT_CONST_NOMINAL.brp_inc.to_le_bytes());
}

// ---------------------------------------------------------------------------
// Pre-computed bit-timing constants descriptor
// ---------------------------------------------------------------------------

pub static BT_CONST_NOMINAL: GsDeviceBtConst = GsDeviceBtConst {
    feature: can_flag::LISTEN_ONLY
        | can_flag::LOOP_BACK
        | can_flag::TRIPLE_SAMPLE
        | can_flag::ONE_SHOT
        | can_flag::HW_TIMESTAMP,
    fclk_can: 0, // filled at runtime by write_bt_const()
    tseg1_min: 1,
    tseg1_max: 256,
    tseg2_min: 1,
    tseg2_max: 128,
    sjw_max: 128,
    brp_min: 1,
    brp_max: 512,
    brp_inc: 1,
};

// ---------------------------------------------------------------------------
// Shared state: command channel between USB Handler ↔ CAN bridge
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
pub enum CanCommand {
    /// (prop_seg, phase_seg1, phase_seg2, sjw, brp)
    SetBittiming([u32; 5]),
    /// (mode, flags)
    SetMode(u32, u32),
}

pub struct Shared {
    pub can_cmd_signal: Signal<CriticalSectionRawMutex, CanCommand>,
    pub can_running: AtomicBool,
    /// FDCAN_ECR.TEC — transmit error counter
    pub tx_error_count: AtomicU8,
    /// FDCAN_ECR.REC — receive error counter
    pub rx_error_count: AtomicU8,
    /// gs_can_state: 0=ErrorActive, 1=ErrorWarning, 2=ErrorPassive, 3=BusOff, 4=Stopped
    pub bus_state: AtomicU8,
}

impl Shared {
    pub const fn new() -> Self {
        Self {
            can_cmd_signal: Signal::new(),
            can_running: AtomicBool::new(false),
            tx_error_count: AtomicU8::new(0),
            rx_error_count: AtomicU8::new(0),
            bus_state: AtomicU8::new(can_state::STOPPED as u8),
        }
    }
}

pub static SHARED: Shared = Shared::new();

// ---------------------------------------------------------------------------
// USB Handler — implements embassy_usb::Handler for gs_usb vendor requests
// ---------------------------------------------------------------------------

pub struct GsUsbHandler;

impl Handler for GsUsbHandler {
    fn control_out(&mut self, req: Request, data: &[u8]) -> Option<OutResponse> {
        if req.request_type != RequestType::Vendor || req.recipient != Recipient::Interface {
            return None;
        }
        match req.request {
            breq::HOST_FORMAT => {
                if data.len() >= 4
                    && u32::from_le_bytes([data[0], data[1], data[2], data[3]]) == 0x0000beef
                {
                    info!("HOST_FORMAT OK");
                    Some(OutResponse::Accepted)
                } else {
                    Some(OutResponse::Rejected)
                }
            }
            breq::BITTIMING => {
                let Some(t) = read_bittiming(data) else {
                    return Some(OutResponse::Rejected);
                };
                SHARED.can_cmd_signal.signal(CanCommand::SetBittiming(t));
                Some(OutResponse::Accepted)
            }
            breq::MODE => {
                if data.len() < 8 {
                    return Some(OutResponse::Rejected);
                }
                let mode = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
                let flags = u32::from_le_bytes([data[4], data[5], data[6], data[7]]);
                info!("MODE: mode={} flags=0x{:08x}", mode, flags);
                match mode {
                    can_mode::RESET => {
                        SHARED.can_running.store(false, Ordering::Release);
                        SHARED.tx_error_count.store(0, Ordering::Release);
                        SHARED.rx_error_count.store(0, Ordering::Release);
                        SHARED.bus_state.store(can_state::STOPPED as u8, Ordering::Release);
                    }
                    can_mode::START => {
                        SHARED.can_running.store(true, Ordering::Release);
                        SHARED.bus_state.store(can_state::ERROR_ACTIVE as u8, Ordering::Release);
                    }
                    _ => return Some(OutResponse::Rejected),
                }
                SHARED
                    .can_cmd_signal
                    .signal(CanCommand::SetMode(mode, flags));
                Some(OutResponse::Accepted)
            }
            _ => Some(OutResponse::Rejected),
        }
    }

    fn control_in<'a>(&'a mut self, req: Request, buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        if req.request_type != RequestType::Vendor || req.recipient != Recipient::Interface {
            return None;
        }
        match req.request {
            breq::DEVICE_CONFIG => {
                let n = size_of::<GsDeviceConfig>();
                if buf.len() < n {
                    return Some(InResponse::Rejected);
                }
                // Serialize GsDeviceConfig into buffer (safe, no pointer casts)
                buf[0] = 0; // reserved1
                buf[1] = 0; // reserved2
                buf[2] = 0; // reserved3
                buf[3] = 0; // icount (channels = icount + 1 = 1)
                buf[4..8].copy_from_slice(&FW_VERSION.to_le_bytes());
                buf[8..12].copy_from_slice(&HW_VERSION.to_le_bytes());
                Some(InResponse::Accepted(&buf[..n]))
            }
            breq::BT_CONST => {
                let n = size_of::<GsDeviceBtConst>();
                if buf.len() < n {
                    return Some(InResponse::Rejected);
                }
                write_bt_const(buf);
                Some(InResponse::Accepted(&buf[..n]))
            }
            breq::TIMESTAMP => {
                if buf.len() < 4 {
                    return Some(InResponse::Rejected);
                }
                buf[..4].copy_from_slice(&(Instant::now().as_micros() as u32).to_le_bytes());
                Some(InResponse::Accepted(&buf[..4]))
            }
            breq::GET_STATE => {
                let n = size_of::<GsDeviceState>();
                if buf.len() < n {
                    return Some(InResponse::Rejected);
                }
                let state: u32 = if SHARED.can_running.load(Ordering::Acquire) {
                    match SHARED.bus_state.load(Ordering::Acquire) {
                        0 => can_state::ERROR_ACTIVE,
                        1 => can_state::ERROR_WARNING,
                        2 => can_state::ERROR_PASSIVE,
                        3 => can_state::BUS_OFF,
                        _ => can_state::ERROR_ACTIVE,
                    }
                } else {
                    can_state::STOPPED
                };
                let rx: u32 = SHARED.rx_error_count.load(Ordering::Acquire) as u32;
                let tx: u32 = SHARED.tx_error_count.load(Ordering::Acquire) as u32;
                buf[0..4].copy_from_slice(&state.to_le_bytes());
                buf[4..8].copy_from_slice(&rx.to_le_bytes());
                buf[8..12].copy_from_slice(&tx.to_le_bytes());
                Some(InResponse::Accepted(&buf[..n]))
            }
            _ => Some(InResponse::Rejected),
        }
    }

    fn reset(&mut self) {
        SHARED.can_running.store(false, Ordering::Release);
        SHARED.tx_error_count.store(0, Ordering::Release);
        SHARED.rx_error_count.store(0, Ordering::Release);
        SHARED.bus_state.store(can_state::STOPPED as u8, Ordering::Release);
    }
}

// ---------------------------------------------------------------------------
// Interrupt bindings & driver type
// ---------------------------------------------------------------------------

bind_interrupts!(pub struct Irqs {
    USB_LP => usb::InterruptHandler<peripherals::USB>;
    FDCAN1_IT0 => embassy_stm32::can::IT0InterruptHandler<peripherals::FDCAN1>;
    FDCAN1_IT1 => embassy_stm32::can::IT1InterruptHandler<peripherals::FDCAN1>;
});

pub type UsbDriver = Driver<'static, peripherals::USB>;
