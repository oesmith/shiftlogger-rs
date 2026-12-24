use core::cell::Cell;
use core::sync::atomic::{AtomicBool, Ordering};

use bt_hci::controller::ExternalController;
use embassy_futures::join::join;
use embassy_futures::select::select;
use embassy_time::{Duration, Instant};
use esp_hal::efuse::{self, InterfaceMacAddress};
use esp_radio::ble::controller::BleConnector;
use log::{error, info, warn};
use trouble_host::prelude::*;

use crate::mbe_can::{CanData, CAN_STATE};

/// BLE advertised device name.
const DEVICE_NAME: &str = "Shiftlog";

/// Shiftlogger GATT service UUID.
const SHIFTLOGGER_SVC_UUID: u128 = 0x4155b086_4973_4e88_8364_e381ba328355;

/// 9-byte Shiftlogger CAN-Bus notification payload:
/// - `bytes[0..4]`: 32-bit little-endian milliseconds since midnight.
/// - `bytes[4..9]`: 5-byte raw MBE CAN data (`rpm_hi, rpm_lo, temp_hi, temp_lo, throttle`)
const INITIAL_SHIFTLOGGER_CHR_VAL: [u8; 9] = [0, 0, 0, 0, 0, 0, 0, 0, 0];

/// Max simultaneous BLE connections.
const CONNECTIONS_MAX: usize = 1;

/// Max L2CAP channels (ATT + signaling).
const L2CAP_CHANNELS_MAX: usize = 2;

/// Number of HCI command slots in `ExternalController`.
const HCI_SLOTS: usize = 20;

pub type BleController = ExternalController<BleConnector<'static>, HCI_SLOTS>;

/// Whether a client is currently connected and subscribed to notifications.
static CLIENT_ACTIVE: AtomicBool = AtomicBool::new(false);

/// Builds a 9-byte notification payload.
const fn encode_payload(time_offset_ms: i64, can_data: &CanData) -> [u8; 9] {
    let millis_since_midnight = time_offset_ms
        .wrapping_add(can_data.ts_ms as i64)
        .rem_euclid(86_400_000) as u32;
    let ts_bytes = millis_since_midnight.to_be_bytes();
    [
        ts_bytes[0],
        ts_bytes[1],
        ts_bytes[2],
        ts_bytes[3],
        can_data.raw_data[0],
        can_data.raw_data[1],
        can_data.raw_data[2],
        can_data.raw_data[3],
        can_data.raw_data[4],
    ]
}

/// Returns `true` when a BLE client is subscribed to telemetry notifications.
pub fn is_active() -> bool {
    CLIENT_ACTIVE.load(Ordering::Relaxed)
}

#[gatt_server]
struct Server {
    shiftlogger: ShiftloggerService,
}

#[gatt_service(uuid = "4155b086-4973-4e88-8364-e381ba328355")]
struct ShiftloggerService {
    #[characteristic(uuid = "2a4ca9c6-8d05-41e8-b241-c238ee79a2bf", read, notify, write, value = INITIAL_SHIFTLOGGER_CHR_VAL)]
    telemetry: [u8; 9],
}

#[embassy_executor::task]
pub async fn ble_task(controller: BleController) -> ! {
    // Derive a deterministic static random BLE address from the ESP32-S3 Bluetooth MAC.
    let mut mac: [u8; 6] = efuse::interface_mac_address(InterfaceMacAddress::Bluetooth)
        .as_bytes()
        .try_into()
        .expect("6-byte BLE MAC");
    mac[5] |= 0b1100_0000; // Top two bits must be 1 for a BLE static random address.
    let address = Address::random(mac);
    info!("telemetry: BLE address = {:?}", address);

    let mut resources: HostResources<
        BleController,
        DefaultPacketPool,
        CONNECTIONS_MAX,
        L2CAP_CHANNELS_MAX,
    > = HostResources::new();

    let stack = trouble_host::new(controller, &mut resources)
        .set_random_address(address)
        .build();
    let runner = stack.runner();
    let mut peripheral = stack.peripheral();

    let server = Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
        name: DEVICE_NAME,
        appearance: &appearance::TAG,
    }))
    .expect("failed to build GATT server");

    // Drive the lower-layer HCI runner concurrently with the advertising/GATT loop.
    let time_offset_ms = Cell::new(0i64);
    let _ = join(ble_runner_task(runner), async {
        loop {
            CLIENT_ACTIVE.store(false, Ordering::Relaxed);
            match advertise(&mut peripheral, &server).await {
                Ok(conn) => {
                    info!("telemetry: client connected");
                    let gatt_fut = gatt_events_task(&server, &conn, &time_offset_ms);
                    let notify_fut = notify_can_task(&server, &conn, &time_offset_ms);
                    select(gatt_fut, notify_fut).await;
                    CLIENT_ACTIVE.store(false, Ordering::Relaxed);
                    info!("telemetry: client disconnected");
                }
                Err(e) => {
                    error!("telemetry: advertising error: {:?}", e);
                }
            }
        }
    })
    .await;

    unreachable!("BLE runner exited unexpectedly")
}

async fn ble_runner_task<C: Controller, P: PacketPool>(mut runner: Runner<'_, C, P>) {
    loop {
        if let Err(e) = runner.run().await {
            error!("telemetry: BLE host runner error: {:?}", e);
        }
    }
}

/// Advertises the BLE service at ~500 ms intervals until a central connects.
async fn advertise<'a, 'b, C: Controller>(
    peripheral: &mut Peripheral<'a, C, DefaultPacketPool>,
    server: &'b Server<'_>,
) -> Result<GattConnection<'a, 'b, DefaultPacketPool>, BleHostError<C::Error>> {
    let mut adv_data = [0u8; 31];
    let adv_len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteServiceUuids128(&[SHIFTLOGGER_SVC_UUID.to_le_bytes()]),
            AdStructure::CompleteLocalName(DEVICE_NAME.as_bytes()),
        ],
        &mut adv_data,
    )?;

    let params = AdvertisementParameters {
        interval_min: Duration::from_millis(500),
        interval_max: Duration::from_millis(510),
        ..Default::default()
    };

    info!("telemetry: started advertising as {}", DEVICE_NAME);
    let advertiser = peripheral
        .advertise(
            &params,
            Advertisement::ConnectableScannableUndirected {
                adv_data: &adv_data[..adv_len],
                scan_data: &[],
            },
        )
        .await?;

    let conn = advertiser.accept().await?.with_attribute_server(server)?;
    Ok(conn)
}

/// Processes incoming GATT reads, writes (filter commands), CCCD subscriptions,
/// and disconnects.
async fn gatt_events_task<P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    time_offset_ms: &Cell<i64>,
) {
    let main_cccd_handle = server.shiftlogger.telemetry.cccd_handle;
    let main_handle = server.shiftlogger.telemetry.handle;

    loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { reason } => {
                info!("telemetry: disconnected ({:?})", reason);
                break;
            }
            GattConnectionEvent::Gatt { event } => {
                match &event {
                    GattEvent::Write(write_evt) => {
                        let handle = write_evt.handle();
                        write_evt.with_data(|_offset, data| {
                            if Some(handle) == main_cccd_handle {
                                // CCCD bit 0 = notifications enabled.
                                let subscribed = data.first().copied().unwrap_or(0) & 0x01 != 0;
                                CLIENT_ACTIVE.store(subscribed, Ordering::Relaxed);
                                info!("telemetry: notifications subscribed={}", subscribed);
                            } else if handle == main_handle {
                                if let Ok(arr) = <[u8; 8]>::try_from(data) {
                                    let millis = u64::from_le_bytes(arr);
                                    let offset = (millis as i64)
                                        .wrapping_sub(Instant::now().as_millis() as i64);
                                    time_offset_ms.set(offset);
                                    info!(
                                        "telemetry: timestamp ms={}, offset={}",
                                        millis, offset
                                    );
                                } else {
                                    warn!(
                                        "telemetry: ignoring write with unexpected len={}",
                                        data.len()
                                    );
                                }
                            }
                        });
                    }
                    GattEvent::Read(_) | GattEvent::Other(_) | GattEvent::NotAllowed(_) => {}
                }

                match event.accept() {
                    Ok(reply) => reply.send().await,
                    Err(e) => warn!("telemetry: failed to reply to GATT event: {:?}", e),
                }
            }
            _ => {}
        }
    }
}

/// Watches [`CAN_STATE`] for fresh valid ECU frames and pushes BLE
/// notifications whenever the connected client is subscribed.
async fn notify_can_task<P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    time_offset_ms: &Cell<i64>,
) {
    let mut can_rx = CAN_STATE
        .receiver()
        .expect("CAN_STATE Watch has capacity for telemetry receiver");

    loop {
        let sample = can_rx.changed().await;
        if !sample.valid {
            continue;
        }

        let payload = encode_payload(time_offset_ms.get(), &sample);

        // `store = true` updates the GATT characteristic table even if unsubscribed,
        // and transmits a notification if the client has enabled CCCD notifications.
        if let Err(e) = server
            .shiftlogger
            .telemetry
            .notify(conn, &payload, true)
            .await
        {
            warn!("telemetry: notification failed: {:?}", e);
        }
    }
}
