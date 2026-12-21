use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant, Ticker, with_timeout};
use embedded_can::{Frame as _, Id};
use esp_hal::Async;
use esp_hal::peripherals::{GPIO13, GPIO14, TWAI0};
use esp_hal::twai::filter::SingleExtendedFilter;
use esp_hal::twai::{BaudRate, EspTwaiFrame, ExtendedId, Twai, TwaiConfiguration, TwaiMode};
use log::{debug, warn};

/// Easimap CAN ID
const MBE_ID_EASIMAP: u32 = 0x0cbe_1101;

/// MBE ECU CAN ID
const MBE_ID_ECU: u32 = 0x0cbe_0111;

/// Hardware acceptance filter bit pattern for MBE_ID_ECU.
///
/// MSB (bit 28) down to LSB (bit 0).
const MBE_ECU_FILTER_BITS: &[u8; 29] = b"01100101111100000000100010001";

/// Query frame A: MBE request header.
const QUERY_MSG_A: [u8; 8] = [0x10, 0x0b, 0x01, 0x00, 0x00, 0x00, 0x00, 0xf8];

/// Query frame B: requests RPM (`0x7d, 0x7c`), coolant temp (`0x45, 0x44`),
/// and throttle site (`0x64`).
const QUERY_MSG_B: [u8; 8] = [0x21, 0x7d, 0x7c, 0x45, 0x44, 0x64, 0x00, 0x00];

/// Validity window for CAN data before the shiftlight considers it stale (ms).
const DATA_VALIDITY_INTERVAL_MS: u64 = 250;

/// Poll period: 50 ms = 20 Hz.
const POLL_INTERVAL: Duration = Duration::from_millis(50);

/// Maximum time to wait for an ECU reply before marking the sample invalid.
const RESPONSE_TIMEOUT: Duration = Duration::from_millis(45);

/// Latest decoded CAN telemetry shared with both `shiftlight_task` and
/// `telemetry_task` (2 subscribers).
pub static CAN_STATE: Watch<CriticalSectionRawMutex, CanData, 2> = Watch::new();

/// Decoded MBE ECU telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CanData {
    /// Timestamp (milliseconds since boot) when the query was sent.
    pub ts_ms: u64,
    /// Raw 5-byte payload (`buf[2..7]`).
    pub raw_data: [u8; 5],
    /// Engine speed in RPM.
    pub rpm: u16,
    /// Coolant temperature in degrees Celsius.
    pub temp_c: f32,
    /// Throttle position percentage (`0..=100`).
    pub throttle: u8,
    /// Whether a valid response was received from the ECU.
    pub valid: bool,
}

impl Default for CanData {
    fn default() -> Self {
        Self {
            ts_ms: 0,
            raw_data: [0; 5],
            rpm: 0,
            temp_c: 0.0,
            throttle: 0,
            valid: false,
        }
    }
}

impl CanData {
    /// Constructs an invalid sample representing a missed/timed-out ECU response.
    pub const fn invalid(ts_ms: u64) -> Self {
        Self {
            ts_ms,
            raw_data: [0; 5],
            rpm: 0,
            temp_c: -30.0,
            throttle: 0,
            valid: false,
        }
    }

    /// Decodes an 8-byte MBE CAN response frame into [`CanData`].
    ///
    /// Byte layout
    /// - `buf[2..=3]`: big-endian `u16` RPM
    /// - `buf[4..=5]`: big-endian `u16` coolant temp (`raw * 160.0 / 65535.0 - 30.0`)
    /// - `buf[6]`: throttle site (`round(100.0 * clamp(raw * 16.0 / 255.0, 0.0, 15.0) / 15.0)`)
    pub fn decode(buf: &[u8; 8], ts_ms: u64) -> Self {
        let rpm = u16::from_be_bytes([buf[2], buf[3]]);
        let temp_raw = u16::from_be_bytes([buf[4], buf[5]]) as f32;
        let temp_c = temp_raw * 160.0 / 65535.0 - 30.0;

        let throttle_site = (buf[6] as f32 * 16.0 / 255.0).clamp(0.0, 15.0);
        let throttle_pct = 100.0 * throttle_site / 15.0;
        // `throttle_pct` is guaranteed in [0.0, 100.0], so `+ 0.5` matches C `roundf`.
        let throttle = (throttle_pct + 0.5) as u8;

        let mut raw_data = [0u8; 5];
        raw_data.copy_from_slice(&buf[2..7]);

        Self {
            ts_ms,
            raw_data,
            rpm,
            temp_c,
            throttle,
            valid: true,
        }
    }

    /// Returns `true` if this sample is valid and younger than [`DATA_VALIDITY_INTERVAL_MS`].
    pub const fn is_fresh(&self, now_ms: u64) -> bool {
        self.valid && now_ms.saturating_sub(self.ts_ms) < DATA_VALIDITY_INTERVAL_MS
    }
}

/// Configures the ESP32-S3 TWAI peripheral for the MBE ECU at 500 kbps.
pub fn init(
    twai0: TWAI0<'static>,
    rx_pin: GPIO13<'static>,
    tx_pin: GPIO14<'static>,
) -> Twai<'static, Async> {
    let mut cfg = TwaiConfiguration::new(
        twai0,
        rx_pin,
        tx_pin,
        BaudRate::B500K,
        TwaiMode::Normal,
    )
    .into_async();

    cfg.set_filter(SingleExtendedFilter::new(MBE_ECU_FILTER_BITS, b"x"));

    cfg.start()
}

/// Continuously polls the MBE ECU at 20 Hz and publishes decoded samples to
/// [`CAN_STATE`].
#[embassy_executor::task]
pub async fn can_task(mut twai: Twai<'static, Async>) -> ! {
    let tx_id = ExtendedId::new(MBE_ID_EASIMAP).expect("valid 29-bit Easimap CAN ID");
    let frame_a = EspTwaiFrame::new(tx_id, &QUERY_MSG_A).expect("valid 8-byte CAN frame A");
    let frame_b = EspTwaiFrame::new(tx_id, &QUERY_MSG_B).expect("valid 8-byte CAN frame B");

    let sender = CAN_STATE.sender();
    let mut ticker = Ticker::every(POLL_INTERVAL);

    loop {
        ticker.next().await;

        let req_ts_ms = Instant::now().as_millis();

        if let Err(e) = twai.transmit_async(&frame_a).await {
            warn!("mbe_can: TX frame A failed: {:?}", e);
            sender.send(CanData::invalid(req_ts_ms));
            continue;
        }
        if let Err(e) = twai.transmit_async(&frame_b).await {
            warn!("mbe_can: TX frame B failed: {:?}", e);
            sender.send(CanData::invalid(req_ts_ms));
            continue;
        }

        let sample = match with_timeout(RESPONSE_TIMEOUT, recv_ecu_response(&mut twai)).await {
            Ok(Ok(buf)) => {
                let decoded = CanData::decode(&buf, req_ts_ms);
                debug!(
                    "mbe_can: rpm={} temp={:.1}C throttle={}%",
                    decoded.rpm, decoded.temp_c, decoded.throttle
                );
                decoded
            }
            Ok(Err(e)) => {
                warn!("mbe_can: RX error: {:?}", e);
                CanData::invalid(req_ts_ms)
            }
            Err(_timeout) => CanData::invalid(req_ts_ms),
        };

        sender.send(sample);
    }
}

/// Waits for the next 8-byte data frame matching [`MBE_ID_ECU`].
///
/// Even with the hardware acceptance filter configured, `SingleExtendedFilter`
/// on ESP32 TWAI can occasionally pass a matching 11-bit standard frame, so we
/// double-check the extended ID in software.
async fn recv_ecu_response(
    twai: &mut Twai<'static, Async>,
) -> Result<[u8; 8], esp_hal::twai::EspTwaiError> {
    loop {
        let frame = twai.receive_async().await?;
        let id_matches = matches!(frame.id(), Id::Extended(id) if id.as_raw() == MBE_ID_ECU);
        if id_matches
            && !frame.is_remote_frame()
            && let Ok(buf) = <[u8; 8]>::try_from(frame.data())
        {
            return Ok(buf);
        }
    }
}
