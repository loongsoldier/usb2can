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
use core::sync::atomic::{AtomicBool, Ordering};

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
    pub const STOPPED: u32 = 4;
}

// ---------------------------------------------------------------------------
// Packed wire-format structures (all little-endian)
// ---------------------------------------------------------------------------

#[repr(C, packed)]
pub struct GsDeviceConfig {
    pub reserved1: u8,
    pub reserved2: u8,
    pub reserved3: u8,
    pub icount: u8,
    pub sw_version: u32,
    pub hw_version: u32,
}

#[repr(C, packed)]
pub struct GsDeviceBittiming {
    pub prop_seg: u32,
    pub phase_seg1: u32,
    pub phase_seg2: u32,
    pub sjw: u32,
    pub brp: u32,
}

#[repr(C, packed)]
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

#[repr(C, packed)]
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

pub const FDCAN_CLOCK_HZ: u32 = 170_000_000;
pub const FW_VERSION: u32 = 0x0001_0000;
pub const HW_VERSION: u32 = 0x0001_0000;

/// Linux can.h CAN ID flags
pub const CAN_EFF_FLAG: u32 = 0x80000000;
pub const CAN_RTR_FLAG: u32 = 0x40000000;

// ---------------------------------------------------------------------------
// Pre-computed bit-timing constants descriptor
// ---------------------------------------------------------------------------

pub static BT_CONST_NOMINAL: GsDeviceBtConst = GsDeviceBtConst {
    feature: (can_flag::LISTEN_ONLY
        | can_flag::LOOP_BACK
        | can_flag::TRIPLE_SAMPLE
        | can_flag::ONE_SHOT
        | can_flag::HW_TIMESTAMP)
        .to_le(),
    fclk_can: FDCAN_CLOCK_HZ.to_le(),
    tseg1_min: 1u32.to_le(),
    tseg1_max: 256u32.to_le(),
    tseg2_min: 1u32.to_le(),
    tseg2_max: 128u32.to_le(),
    sjw_max: 128u32.to_le(),
    brp_min: 1u32.to_le(),
    brp_max: 512u32.to_le(),
    brp_inc: 1u32.to_le(),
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
}

impl Shared {
    pub const fn new() -> Self {
        Self {
            can_cmd_signal: Signal::new(),
            can_running: AtomicBool::new(false),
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
                if data.len() < size_of::<GsDeviceBittiming>() {
                    return Some(OutResponse::Rejected);
                }
                let bt = unsafe { &*(data.as_ptr() as *const GsDeviceBittiming) };
                let t = [
                    u32::from_le(bt.prop_seg),
                    u32::from_le(bt.phase_seg1),
                    u32::from_le(bt.phase_seg2),
                    u32::from_le(bt.sjw),
                    u32::from_le(bt.brp),
                ];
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
                    can_mode::RESET => SHARED.can_running.store(false, Ordering::Release),
                    can_mode::START => SHARED.can_running.store(true, Ordering::Release),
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
                let cfg = GsDeviceConfig {
                    reserved1: 0,
                    reserved2: 0,
                    reserved3: 0,
                    icount: 0,
                    sw_version: FW_VERSION.to_le(),
                    hw_version: HW_VERSION.to_le(),
                };
                let n = size_of::<GsDeviceConfig>();
                if buf.len() < n {
                    return Some(InResponse::Rejected);
                }
                let src = unsafe { core::slice::from_raw_parts(&cfg as *const _ as *const u8, n) };
                buf[..n].copy_from_slice(src);
                Some(InResponse::Accepted(&buf[..n]))
            }
            breq::BT_CONST => {
                let n = size_of::<GsDeviceBtConst>();
                if buf.len() < n {
                    return Some(InResponse::Rejected);
                }
                let src = unsafe {
                    core::slice::from_raw_parts(&BT_CONST_NOMINAL as *const _ as *const u8, n)
                };
                buf[..n].copy_from_slice(src);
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
                let s = if SHARED.can_running.load(Ordering::Acquire) {
                    can_state::ERROR_ACTIVE
                } else {
                    can_state::STOPPED
                };
                let state = GsDeviceState {
                    state: s.to_le(),
                    rxerr: 0u32.to_le(),
                    txerr: 0u32.to_le(),
                };
                let src =
                    unsafe { core::slice::from_raw_parts(&state as *const _ as *const u8, n) };
                buf[..n].copy_from_slice(src);
                Some(InResponse::Accepted(&buf[..n]))
            }
            _ => Some(InResponse::Rejected),
        }
    }

    fn reset(&mut self) {
        SHARED.can_running.store(false, Ordering::Release);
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
