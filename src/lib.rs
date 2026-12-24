#![no_std]

//! Motor output, fixed-capacity ramp scheduling, and RTC-driven async control.
//!
//! The hardware runtime and RTC backend are available on ARM targets. The
//! scheduler itself is hardware-independent and can be tested on a host.

pub mod motor_driver;
#[cfg(target_arch = "arm")]
pub mod motor_runtime;
pub mod motor_scheduler;
#[cfg(target_arch = "arm")]
pub mod rtc_clock;
#[cfg(any(test, target_arch = "arm"))]
mod rtc_time;
pub mod runner;
