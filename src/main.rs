#![no_std]
#![no_main]

extern crate alloc;

mod mbe_can;
mod shiftlight;
mod telemetry;

use bt_hci::controller::ExternalController;
use embassy_executor::Spawner;
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
use esp_radio::ble::controller::BleConnector;
use log::info;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_println::logger::init_logger_from_env();
    info!("shiftlogger: starting");

    // Heap required by the ESP32-S3 BLE link-layer binary blob.
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 64 * 1024);
    esp_alloc::heap_allocator!(size: 36 * 1024);

    // Start esp-rtos scheduler & Embassy time driver before initializing radio.
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    // Initialize subsystems.
    let twai = mbe_can::init(peripherals.TWAI0, peripherals.GPIO13, peripherals.GPIO14);
    let shiftlight_hw = shiftlight::ShiftlightPeripherals {
        rmt: peripherals.RMT,
        channels: (
            peripherals.RMT_CH0,
            peripherals.RMT_CH1,
            peripherals.RMT_CH2,
            peripherals.RMT_CH3,
            peripherals.RMT_CH4,
        ),
        strip_pin: peripherals.GPIO2,
    };

    // Initialize ESP32-S3 BLE controller and wrap it for TrouBLE.
    let ble_transport = BleConnector::new(peripherals.BT, Default::default())
        .expect("failed to initialize BLE connector");
    let ble_controller = ExternalController::new(ble_transport);

    // Spawn Embassy tasks.
    spawner.spawn(mbe_can::can_task(twai).expect("spawn can_task"));
    spawner.spawn(shiftlight::shiftlight_task(shiftlight_hw).expect("spawn shiftlight_task"));
    spawner.spawn(telemetry::ble_task(ble_controller).expect("spawn ble_task"));

    // All work runs in spawned tasks; park the main task indefinitely.
    core::future::pending::<()>().await;
    unreachable!()
}
