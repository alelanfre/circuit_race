//! SSD1306 128x64 status OLED on I2C0 (feature `oled`, DISPLAY.md).
//!
//! What is on screen is decided in `circuit_race_core::display` (host-tested);
//! this module only owns the I2C link. To keep the 50 ms control cycle
//! predictable it never sends the whole 1 KB frame at once:
//! - the status text is rendered into the RAM frame every
//!   [`RENDER_EVERY_CYCLES`] cycles (no I2C traffic);
//! - every cycle exactly one 128-byte page goes out, so a full screen takes
//!   [`PAGES`] cycles (400 ms) and each cycle spends ~3-4 ms on the bus
//!   (2 short command writes + 8 data writes of 17 bytes at 400 kHz).
//!
//! A missing or failing display costs nothing: if init fails the driver is
//! dropped at boot ("oled: not found"), and the first bus error at run time
//! drops it too ("oled: lost"), after which [`Oled::tick`] returns at once.

use circuit_race_core::display::{render_status, StatusView, TextFrame, PAGES};
use display_interface::DisplayError;
use display_interface_i2c::I2CInterface;
use esp_hal::i2c::master::{Config, I2c, SoftwareTimeout};
use esp_hal::peripherals::{GPIO8, GPIO9, I2C0};
use esp_hal::time::{Duration, Rate};
use esp_hal::Blocking;
use esp_println::println;
use ssd1306::command::AddrMode;
use ssd1306::mode::BasicMode;
use ssd1306::prelude::{DisplayRotation, DisplaySize128x64};
use ssd1306::{I2CDisplayInterface, Ssd1306};

use crate::pins;

/// I2C clock: 400 kHz "fast mode", the SSD1306 maximum. At this rate one
/// 128-byte page (8 writes of 1 control + 16 data bytes) takes ~3.5 ms.
const I2C_FREQUENCY_KHZ: u32 = 400;

/// Upper bound for one I2C write. A 17-byte write lasts ~0.45 ms at 400 kHz;
/// 5 ms only trips on a stuck bus (SCL held low), which the ESP32-S3 bus
/// timeout does not catch by default (esp-hal leaves it disabled), and stays
/// far below the 200 ms hardware watchdog.
const I2C_WRITE_TIMEOUT_MS: u64 = 5;

/// Re-render the status text every this many control cycles: 10 x 50 ms =
/// 500 ms, about one full refresh (8 pages, 400 ms).
pub const RENDER_EVERY_CYCLES: u32 = 10;

type Display = Ssd1306<I2CInterface<I2c<'static, Blocking>>, DisplaySize128x64, BasicMode>;

/// Status display: `None` driver when the panel is absent or failed.
pub struct Oled {
    display: Option<Display>,
    frame: TextFrame,
    next_page: usize,
}

impl Oled {
    /// Bring up I2C0 and the panel. Call once at boot, before the motor
    /// watchdog is armed (SSD1306 init is ~25 short writes). Never fails: an
    /// absent panel is reported once and the returned `Oled` does nothing.
    pub fn new(i2c0: I2C0<'static>, sda: GPIO8<'static>, scl: GPIO9<'static>) -> Self {
        let display = match init(i2c0, sda, scl) {
            Ok(d) => {
                println!(
                    "oled: SSD1306 at 0x{:02x}, I2C0 {} kHz",
                    pins::OLED_I2C_ADDR,
                    I2C_FREQUENCY_KHZ
                );
                Some(d)
            }
            Err(e) => {
                println!("oled: not found ({})", e);
                None
            }
        };
        Self {
            display,
            frame: TextFrame::new(),
            next_page: 0,
        }
    }

    /// One control cycle: re-render on every [`RENDER_EVERY_CYCLES`]-th cycle,
    /// then send one page. `view` is only called when a render is due.
    pub fn tick(&mut self, cycle: u32, view: impl FnOnce() -> StatusView) {
        let Some(display) = self.display.as_mut() else {
            return;
        };
        if cycle.is_multiple_of(RENDER_EVERY_CYCLES) {
            render_status(&mut self.frame, &view());
        }
        let page = self.next_page;
        self.next_page = (page + 1) % PAGES;
        if let Err(e) = push_page(display, &self.frame, page) {
            println!("oled: lost ({:?}), display disabled", e);
            self.display = None;
        }
    }
}

/// Why the panel could not be brought up.
enum InitError {
    /// Invalid I2C configuration (should not happen with the constants above).
    Config,
    /// The panel did not acknowledge (absent, wrong address) or the bus failed.
    Bus(DisplayError),
}

impl core::fmt::Display for InitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            InitError::Config => write!(f, "I2C config"),
            InitError::Bus(e) => write!(f, "{:?}", e),
        }
    }
}

fn init(
    i2c0: I2C0<'static>,
    sda: GPIO8<'static>,
    scl: GPIO9<'static>,
) -> Result<Display, InitError> {
    let config = Config::default()
        .with_frequency(Rate::from_khz(I2C_FREQUENCY_KHZ))
        .with_software_timeout(SoftwareTimeout::Transaction(Duration::from_millis(
            I2C_WRITE_TIMEOUT_MS,
        )));
    // Pin singletons: esp-hal enables the internal pull-ups, so with no panel
    // the lines idle high and the address byte is simply not acknowledged.
    let i2c = I2c::new(i2c0, config)
        .map_err(|_| InitError::Config)?
        .with_sda(sda)
        .with_scl(scl);
    let interface = I2CDisplayInterface::new_custom_address(i2c, pins::OLED_I2C_ADDR);
    let mut display = Ssd1306::new(interface, DisplaySize128x64, DisplayRotation::Rotate0);
    // Page addressing: each page write is positioned explicitly (push_page).
    display
        .init_with_addr_mode(AddrMode::Page)
        .map_err(InitError::Bus)?;
    // Blank the panel's GDDRAM (it powers up with random content).
    let blank = TextFrame::new();
    for page in 0..PAGES {
        push_page(&mut display, &blank, page).map_err(InitError::Bus)?;
    }
    Ok(display)
}

/// Write page `page` of `frame` to the panel: page start, column 0, 128 bytes.
fn push_page(display: &mut Display, frame: &TextFrame, page: usize) -> Result<(), DisplayError> {
    let Some(bytes) = frame.page(page) else {
        return Ok(());
    };
    // `set_row` takes a pixel row and selects the page containing it.
    // `page < PAGES` (8), so `page * 8 < 64` fits in u8.
    display.set_row((page * 8) as u8)?;
    display.set_column(0)?;
    display.draw(bytes)
}
