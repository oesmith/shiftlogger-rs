use core::sync::atomic::{AtomicBool, Ordering};

use bt_hci::controller::ExternalController;
use embassy_futures::join::join;
use embassy_futures::select::select;
use embassy_time::Duration;
use esp_hal::efuse::{self, InterfaceMacAddress};
use esp_radio::ble::controller::BleConnector;
use log::{error, info, warn};
use trouble_host::prelude::*;

use crate::mbe_can::CAN_STATE;

/// BLE advertised device name.
const DEVICE_NAME: &str = "Shiftlogger";

/// RaceChrono DIY CAN-Bus primary GATT service 16-bit UUID.
const SVC_UUID: u16 = 0x1ff8;

/// 9-byte RaceChrono CAN-Bus notification payload:
/// - `bytes[0..4]`: 32-bit little-endian synthetic Packet ID (`1` = `[1, 0, 0, 0]`)
/// - `bytes[4..9]`: 5-byte raw MBE CAN data (`rpm_hi, rpm_lo, temp_hi, temp_lo, throttle`)
const INITIAL_MAIN_CHR_VAL: [u8; 9] = [1, 0, 0, 0, 0, 0, 0, 0, 0];

/// Max simultaneous BLE connections (single RaceChrono phone/tablet).
const CONNECTIONS_MAX: usize = 1;

/// Max L2CAP channels (ATT + signaling).
const L2CAP_CHANNELS_MAX: usize = 2;

/// Number of HCI command slots in `ExternalController`.
const HCI_SLOTS: usize = 20;

pub type BleController = ExternalController<BleConnector<'static>, HCI_SLOTS>;

/// Whether a RaceChrono client is currently connected and subscribed to
/// notifications.
static CLIENT_ACTIVE: AtomicBool = AtomicBool::new(false);

/// Builds a 9-byte RaceChrono notification payload from 5 raw CAN data bytes.
const fn encode_main_payload(raw_can_data: &[u8; 5]) -> [u8; 9] {
    [
        1,
        0,
        0,
        0,
        raw_can_data[0],
        raw_can_data[1],
        raw_can_data[2],
        raw_can_data[3],
        raw_can_data[4],
    ]
}

/// Commands written by RaceChrono to the filter characteristic (`0x0002`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FilterCommand {
    /// `0x00`: Stop sending notifications for all PIDs.
    DenyAll,
    /// `0x01`: Allow all PIDs at the requested update interval (ms).
    AllowAll { interval_ms: u16 },
    /// `0x02`: Allow a specific PID at the requested update interval (ms).
    Allow { interval_ms: u16, pid: u32 },
}

/// Parses a write payload received on the RaceChrono filter characteristic.
fn parse_filter_command(data: &[u8]) -> Option<FilterCommand> {
    match *data.first()? {
        0 => Some(FilterCommand::DenyAll),
        1 => {
            if data.len() < 3 {
                return None;
            }
            let interval_ms = u16::from_be_bytes([data[1], data[2]]);
            Some(FilterCommand::AllowAll { interval_ms })
        }
        2 => {
            if data.len() < 7 {
                return None;
            }
            let interval_ms = u16::from_be_bytes([data[1], data[2]]);
            let pid = u32::from_be_bytes([data[3], data[4], data[5], data[6]]);
            Some(FilterCommand::Allow { interval_ms, pid })
        }
        _ => None,
    }
}

/// Returns `true` when a BLE client is subscribed to telemetry notifications.
pub fn is_active() -> bool {
    CLIENT_ACTIVE.load(Ordering::Relaxed)
}

#[gatt_server]
struct Server {
    racechrono: RaceChronoService,
}

#[gatt_service(uuid = "1ff8")]
struct RaceChronoService {
    /// CAN-Bus main characteristic (`0x0001`, READ | NOTIFY, 9 bytes).
    #[characteristic(uuid = "0001", read, notify, value = INITIAL_MAIN_CHR_VAL)]
    main_data: [u8; 9],

    /// CAN-Bus filter command characteristic (`0x0002`, WRITE, up to 8 bytes).
    #[characteristic(uuid = "0002", write)]
    filter: [u8; 8],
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
    let _ = join(ble_runner_task(runner), async {
        loop {
            CLIENT_ACTIVE.store(false, Ordering::Relaxed);
            match advertise(&mut peripheral, &server).await {
                Ok(conn) => {
                    info!("telemetry: client connected");
                    let gatt_fut = gatt_events_task(&server, &conn);
                    let notify_fut = notify_can_task(&server, &conn);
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

/// Advertises the RaceChrono `0x1ff8` service at ~500 ms intervals until a
/// central connects.
async fn advertise<'a, 'b, C: Controller>(
    peripheral: &mut Peripheral<'a, C, DefaultPacketPool>,
    server: &'b Server<'_>,
) -> Result<GattConnection<'a, 'b, DefaultPacketPool>, BleHostError<C::Error>> {
    let mut adv_data = [0u8; 31];
    let adv_len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteServiceUuids16(&[SVC_UUID.to_le_bytes()]),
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
) {
    let main_cccd_handle = server.racechrono.main_data.cccd_handle;
    let filter_handle = server.racechrono.filter.handle;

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
                            } else if handle == filter_handle {
                                match parse_filter_command(data) {
                                    Some(FilterCommand::DenyAll) => {
                                        info!("telemetry: DENY ALL");
                                    }
                                    Some(FilterCommand::AllowAll { interval_ms }) => {
                                        info!("telemetry: ALLOW ALL {}ms", interval_ms);
                                    }
                                    Some(FilterCommand::Allow { interval_ms, pid }) => {
                                        info!("telemetry: ALLOW {}ms pid={}", interval_ms, pid);
                                    }
                                    None => {
                                        warn!(
                                            "telemetry: ignored invalid filter payload: {:?}",
                                            data
                                        );
                                    }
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
) {
    let mut can_rx = CAN_STATE
        .receiver()
        .expect("CAN_STATE Watch has capacity for telemetry receiver");

    loop {
        let sample = can_rx.changed().await;
        if !sample.valid {
            continue;
        }

        let payload = encode_main_payload(&sample.raw_data);

        // `store = true` updates the GATT characteristic table even if unsubscribed,
        // and transmits a notification if the client has enabled CCCD notifications.
        if let Err(e) = server
            .racechrono
            .main_data
            .notify(conn, &payload, true)
            .await
        {
            warn!("telemetry: notification failed: {:?}", e);
        }
    }
}
