#![no_std]
#![no_main]

mod can_bridge;
mod gs_usb;

use core::sync::atomic::Ordering;

use defmt::info;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::Config;
use embassy_stm32::can::CanConfigurator;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::rcc;
use embassy_stm32::uid;
use embassy_stm32::usb::Driver;
use embassy_time::{Duration, Timer};
use embassy_usb::msos::{self, windows_version};
use embassy_usb::{Builder, Config as UsbConfig};
use static_cell::StaticCell;

use crate::can_bridge::can_bridge;
use crate::gs_usb::{FDCAN_CLOCK_HZ, GsUsbHandler, Irqs, SHARED, UsbDriver};

use {defmt_rtt as _, panic_probe as _};

// ---------------------------------------------------------------------------
// LED status task
// ---------------------------------------------------------------------------

#[embassy_executor::task]
async fn led_task(mut green: Output<'static>, mut blue: Output<'static>) {
    loop {
        if SHARED.can_running.load(Ordering::Acquire) {
            green.toggle();
            blue.set_low();
            Timer::after(Duration::from_millis(500)).await;
        } else {
            green.set_low();
            blue.toggle();
            Timer::after(Duration::from_millis(200)).await;
        }
    }
}

// ---------------------------------------------------------------------------
// USB device task
// ---------------------------------------------------------------------------

async fn usb_run(mut device: embassy_usb::UsbDevice<'static, UsbDriver>) -> ! {
    device.run().await
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    info!("USB2CAN v1.0.0 (candleLight/gs_usb) UID={}", uid::uid_hex());

    // ── RCC ────────────────────────────────────────────────────────────
    let mut config = Config::default();
    // PLL: HSI16 / 4 * 85 / 2 = 170 MHz SYSCLK
    config.rcc.pll = Some(embassy_stm32::rcc::Pll {
        source: embassy_stm32::rcc::PllSource::HSI,
        prediv: embassy_stm32::rcc::PllPreDiv::DIV4,
        mul: embassy_stm32::rcc::PllMul::MUL85,
        divp: None,
        divq: None,
        divr: Some(embassy_stm32::rcc::PllRDiv::DIV2),
    });
    config.rcc.hsi48 = Some(Default::default()); // USB 48 MHz
    config.rcc.mux.fdcansel = rcc::mux::Fdcansel::PCLK1; // FDCAN ← PCLK1 = 170 MHz
    let p = embassy_stm32::init(config);

    let clocks = embassy_stm32::rcc::clocks(&p.RCC);
    let fdcan_hz: u32 = clocks
        .pclk1
        .to_hertz()
        .map_or(FDCAN_CLOCK_HZ.load(Ordering::Acquire), |h| h.0);
    FDCAN_CLOCK_HZ.store(fdcan_hz, Ordering::Release);
    info!("FDCAN clock: {} Hz", fdcan_hz);

    // ── Status LEDs ────────────────────────────────────────────────────
    let green = Output::new(p.PA0, Level::High, Speed::High);
    let blue = Output::new(p.PA15, Level::Low, Speed::High);
    spawner.spawn(led_task(green, blue).unwrap());

    // ── USB device ─────────────────────────────────────────────────────
    let driver = Driver::new(p.USB, Irqs, p.PA12, p.PA11);

    let mut usb_config = UsbConfig::new(0x1209, 0x2323);
    usb_config.manufacturer = Some("Embassy");
    usb_config.product = Some("USB2CAN");
    usb_config.serial_number = Some(uid::uid_hex());
    usb_config.max_power = 100;
    usb_config.composite_with_iads = false;
    usb_config.device_class = 0x00;
    usb_config.device_sub_class = 0x00;
    usb_config.device_protocol = 0x00;

    static CONFIG_DESC: StaticCell<[u8; 128]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 64]> = StaticCell::new();
    static MSOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();

    let mut builder = Builder::new(
        driver,
        usb_config,
        CONFIG_DESC.init([0u8; 128]),
        BOS_DESC.init([0u8; 64]),
        MSOS_DESC.init([0u8; 256]),
        CONTROL_BUF.init([0u8; 64]),
    );

    // ── MS OS 2.0 descriptor: WinUSB compatible ID for Windows driverless ──
    // Must be called before builder.function() — func borrows builder mutably.
    builder.msos_descriptor(windows_version::WIN8_1, 0x01);

    // Single vendor-specific interface with two bulk endpoints
    let mut func = builder.function(0xFF, 0x00, 0x00);
    let mut iface = func.interface();
    let mut alt = iface.alt_setting(0xFF, 0x00, 0x00, None);
    let ep_in = alt.endpoint_bulk_in(None, 64);
    let ep_out = alt.endpoint_bulk_out(None, 64);

    func.msos_feature(msos::CompatibleIdFeatureDescriptor::new("WINUSB", ""));
    func.msos_feature(msos::RegistryPropertyFeatureDescriptor::new(
        "DeviceInterfaceGUID",
        msos::PropertyData::RegMultiSz(&["{34555343-4341-4E44-A753-553035343030}"]),
    ));

    drop(func);

    static HANDLER: StaticCell<GsUsbHandler> = StaticCell::new();
    builder.handler(HANDLER.init(GsUsbHandler));

    let usb = builder.build();

    // ── FDCAN ──────────────────────────────────────────────────────────
    let mut can_cfg = CanConfigurator::new(p.FDCAN1, p.PB8, p.PB9, Irqs);
    can_cfg.set_bitrate(500_000);

    info!("Ready — waiting for USB host...");

    // Run USB stack and CAN bridge concurrently
    join(usb_run(usb), can_bridge(can_cfg, ep_in, ep_out)).await;
}
