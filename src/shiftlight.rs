use embassy_time::{Duration, Instant, Ticker};
use esp_hal::gpio::Level;
use esp_hal::peripherals::{GPIO2, RMT, RMT_CH0, RMT_CH1, RMT_CH2, RMT_CH3, RMT_CH4};
use esp_hal::rmt::{PulseCode, Rmt, RmtConfig, TxConfig};
use esp_hal::time::Rate;
use log::warn;

use crate::mbe_can::CAN_STATE;
use crate::telemetry;

const LED_COUNT: usize = 8;

/// RMT tick rate (80 MHz => 12.5 ns per tick).
const RMT_TICK_HZ: u32 = 80_000_000;

/// WS2812 bit & reset pulse codes at 80 MHz:
/// - `0`: 350 ns high (28 ticks), 700 ns low (56 ticks)
/// - `1`: 800 ns high (64 ticks), 600 ns low (48 ticks)
/// - reset: 80 us low (3200 + 3200 ticks)
const WS2812_ZERO: PulseCode = PulseCode::new(Level::High, 28, Level::Low, 56);
const WS2812_ONE: PulseCode = PulseCode::new(Level::High, 64, Level::Low, 48);
const WS2812_RESET: PulseCode = PulseCode::new(Level::Low, 3200, Level::Low, 3200);

/// 24 bit-pulses per RGB LED + 1 reset pulse (`esp-hal` appends the end marker).
const PULSE_BUF_LEN: usize = LED_COUNT * 24 + 1;

/// Peripherals owned by the shiftlight task.
///
/// Chains 5 RMT channel RAM blocks (`5 × 48 = 240` slots) so the full 193-pulse
/// 8-LED WS2812 frame + end marker loads into hardware RAM in one shot with no
/// mid-frame refills.
pub struct ShiftlightPeripherals {
    pub rmt: RMT<'static>,
    pub channels: (
        RMT_CH0<'static>,
        RMT_CH1<'static>,
        RMT_CH2<'static>,
        RMT_CH3<'static>,
        RMT_CH4<'static>,
    ),
    pub strip_pin: GPIO2<'static>,
}

/// Shiftlight refresh interval (ms).
const LED_INTERVAL_MS: u64 = 25;

/// Brightness level (dependent on LED strip supply voltage: 5V = 0x44, 3.3V = 0x66).
const BRI: u8 = 0x66;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Rgb {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb {
    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }
}

const OFF: Rgb = Rgb::new(0, 0, 0);
const RED: Rgb = Rgb::new(BRI, 0, 0);
const GREEN: Rgb = Rgb::new(0, BRI, 0);
const BLUE: Rgb = Rgb::new(0, 0, BRI);
const MAGENTA: Rgb = Rgb::new(BRI, 0, BRI);
const ORANGE: Rgb = Rgb::new(BRI, BRI / 2, 0);

const STARTUP_TIME_MS: u64 = 1000;
const STARTUP_SWEEP_SPEED_MS: u64 = 100;
const WARM_TEMP_C: f32 = 75.0;
const STATUS_RPM_THRESHOLD: u16 = 1500;

/// Note: Sigma 125 has soft cut at 6800 RPM / hard cut at 6900 RPM.
/// Last entry (`thresholds[LED_COUNT]`) is the full-bar shift-flash threshold.
const RPM_THRESHOLDS_WARM: [u16; LED_COUNT + 1] = [
    4100, 4400, 4700, 5000, 5300, 5600, 5900, 6200, 6500,
];

const RPM_THRESHOLDS_COLD: [u16; LED_COUNT + 1] = [
    2600, 2900, 3200, 3500, 3800, 4100, 4400, 4700, 5000,
];

const RPM_COLOURS_WARM: [Rgb; LED_COUNT] = [
    GREEN, GREEN, GREEN, ORANGE, ORANGE, RED, RED, RED,
];

const RPM_COLOURS_COLD: [Rgb; LED_COUNT] = [BLUE; LED_COUNT];

const CAN_DATA_COLOUR: Rgb = MAGENTA;
const CLIENT_COLOUR: Rgb = BLUE;

/// System status flags shown on the LED bar when RPM is below [`STATUS_RPM_THRESHOLD`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct StatusFlags {
    pub has_can_data: bool,
    pub has_client: bool,
}

const fn slow_flash(elapsed_ms: u64) -> bool {
    ((elapsed_ms / 300) & 1) == 0
}

const fn fast_flash(elapsed_ms: u64) -> bool {
    ((elapsed_ms / 100) & 1) == 0
}

/// Computes the 8-pixel frame for the shiftlight at the given timestamp, status,
/// RPM, and coolant temperature.
fn render(elapsed_ms: u64, status: StatusFlags, rpm: u16, temp_c: f32) -> [Rgb; LED_COUNT] {
    let mut pixels = [OFF; LED_COUNT];

    let (thresholds, colours) = if temp_c >= WARM_TEMP_C {
        (&RPM_THRESHOLDS_WARM, &RPM_COLOURS_WARM)
    } else {
        (&RPM_THRESHOLDS_COLD, &RPM_COLOURS_COLD)
    };

    if elapsed_ms < STARTUP_TIME_MS {
        for (i, pixel) in pixels.iter_mut().enumerate() {
            if elapsed_ms > (i as u64) * STARTUP_SWEEP_SPEED_MS {
                *pixel = RPM_COLOURS_WARM[i];
            }
        }
    } else if rpm < STATUS_RPM_THRESHOLD {
        if status.has_can_data || slow_flash(elapsed_ms) {
            pixels[7] = CAN_DATA_COLOUR;
        }
        if status.has_client {
            pixels[6] = CLIENT_COLOUR;
        }
    } else if rpm >= thresholds[LED_COUNT] {
        // RPM above upper threshold: fast flash all LEDs in the top colour.
        if fast_flash(elapsed_ms) {
            pixels.fill(colours[LED_COUNT - 1]);
        }
    } else if rpm >= thresholds[0] {
        // RPM within shift ladder: light LEDs up to current RPM threshold.
        for (i, pixel) in pixels.iter_mut().enumerate() {
            if rpm >= thresholds[i] {
                *pixel = colours[i];
            }
        }
    }

    pixels
}

/// Encodes 8 RGB pixels into WS2812 RMT pulse codes in GRB byte order (MSB first).
fn encode_ws2812(pixels: &[Rgb; LED_COUNT], buf: &mut [PulseCode; PULSE_BUF_LEN]) {
    let mut idx = 0;
    for px in pixels {
        for byte in [px.g, px.r, px.b] {
            for bit in (0..8).rev() {
                buf[idx] = if (byte & (1 << bit)) != 0 {
                    WS2812_ONE
                } else {
                    WS2812_ZERO
                };
                idx += 1;
            }
        }
    }
    buf[idx] = WS2812_RESET;
}

/// Refreshes the 8-LED shiftlight bar at 40 Hz using the latest CAN and BLE
/// telemetry client state.
#[embassy_executor::task]
pub async fn shiftlight_task(hw: ShiftlightPeripherals) -> ! {
    let rmt = Rmt::new(hw.rmt, RmtConfig::default())
        .expect("failed to initialize RMT")
        .into_async();
    let tx_cfg = TxConfig::default()
        .with_tick_rate(Rate::from_hz(RMT_TICK_HZ))
        .with_idle_level(Level::Low);
    let mut channel = rmt
        .async_tx_channel(hw.channels, tx_cfg)
        .expect("failed to configure RMT TX channel")
        .with_pin(hw.strip_pin);

    let mut pulses = [WS2812_RESET; PULSE_BUF_LEN];
    encode_ws2812(&[OFF; LED_COUNT], &mut pulses);
    let _ = channel.transmit_async(&pulses).await;

    let mut can_rx = CAN_STATE
        .receiver()
        .expect("CAN_STATE Watch has capacity for shiftlight receiver");
    let mut ticker = Ticker::every(Duration::from_millis(LED_INTERVAL_MS));

    loop {
        ticker.next().await;

        let now_ms = Instant::now().as_millis();
        let can_data = can_rx.try_get().unwrap_or_default();

        let status = StatusFlags {
            has_can_data: can_data.is_fresh(now_ms),
            has_client: telemetry::is_active(),
        };

        let frame = render(now_ms, status, can_data.rpm, can_data.temp_c);
        encode_ws2812(&frame, &mut pulses);

        if let Err(e) = channel.transmit_async(&pulses).await {
            warn!("shiftlight: RMT write failed: {:?}", e);
        }
    }
}
