//! Bit-banged SWD pins for the bao1x, backed by the HAL service's IOX server.
//!
//! Every edge is an IPC round-trip to `bao1x-hal-service`, which caps SWCLK at
//! a few kHz. SWD is a static protocol, so a slow clock is correct — just not
//! fast. Raising it means bypassing the IPC (mapping the IOX registers into
//! this process) or offloading the sequence to a BIO core.

use bao1x_api::{IoGpio, IoSetup, IoxDir, IoxDriveStrength, IoxEnable, IoxFunction, IoxPort, IoxValue};
use bao1x_api::IoxHal;
use rust_dap::bitbang::BidirPin;
use rust_dap::Delay;
use std::sync::Arc;

/// One SWD signal: a GPIO switched between push-pull output and high-Z input.
pub struct IoxBidirPin {
    iox: Arc<IoxHal>,
    port: IoxPort,
    pin: u8,
    /// Mirrors the level last driven, so `set_mode_output` can restore it when
    /// the pin turns around from input back to output.
    level: bool,
}

impl IoxBidirPin {
    /// Claim `port`/`pin` as a GPIO. The pin starts as a high-impedance input
    /// so a running target isn't disturbed before the first connect.
    pub fn new(iox: Arc<IoxHal>, port: IoxPort, pin: u8) -> Self {
        iox.setup_pin(
            port,
            pin,
            Some(IoxDir::Input),
            Some(IoxFunction::Gpio),
            Some(IoxEnable::Enable), // schmitt trigger: SWDIO is read while input
            None,                    // no pullup: the target drives its own idle level
            None,
            Some(IoxDriveStrength::Drive4mA),
        );
        Self { iox, port, pin, level: true }
    }
}

impl BidirPin for IoxBidirPin {
    fn set_mode_output(&mut self, high: bool) {
        // Set the level before the direction so the pin never drives the stale
        // level for the window between the two IPC calls.
        self.level = high;
        self.iox.set_gpio_pin_value(self.port, self.pin, value_of(high));
        self.iox.set_gpio_pin_dir(self.port, self.pin, IoxDir::Output);
    }

    fn set_mode_input(&mut self) {
        self.iox.set_gpio_pin_dir(self.port, self.pin, IoxDir::Input);
    }

    fn write(&mut self, high: bool) {
        self.level = high;
        self.iox.set_gpio_pin_value(self.port, self.pin, value_of(high));
    }

    fn read(&mut self) -> bool {
        self.iox.get_gpio_pin_value(self.port, self.pin) == IoxValue::High
    }
}

fn value_of(high: bool) -> IoxValue {
    if high {
        IoxValue::High
    } else {
        IoxValue::Low
    }
}

/// Busy-wait delay for the bit-banging transport.
///
/// The IPC round-trips that drive the pins already dominate the bit period, so
/// the requested inter-edge delay is normally zero cycles and this spins only
/// when `arm-debug` asks for a genuinely long wait (e.g. the reset pulse).
pub struct SpinDelay;

impl Delay for SpinDelay {
    fn delay_cycles(&self, cycles: u32) {
        for _ in 0..cycles {
            // Not optimized away: the compiler must assume the asm has effects.
            unsafe { core::arch::asm!("nop", options(nomem, nostack)) };
        }
    }
}
