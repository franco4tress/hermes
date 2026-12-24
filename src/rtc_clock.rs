//! STM32H753 RTC wakeup-timer backend for the motor runtime.
//!
//! The HAL's high-level wakeup API uses whole seconds. This backend uses the
//! peripheral registers for subsecond wakeups and owns EXTI line 19, the RTC
//! wakeup timer, and backup register 31.

use crate::rtc_time::{OWNER_TAG, calendar_seconds, wakeup_owner_is_available, wakeup_reload};
use embedded_hal::blocking::delay::DelayMs;
use stm32h7xx_hal::{pac, rcc::backup::BackupREC};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// RTC initialization or wakeup-timer configuration failure.
pub enum Error {
    /// Existing RTC settings or wakeup ownership are incompatible.
    IncompatibleClock,
    /// The selected oscillator did not become ready.
    ClockUnavailable,
    /// The RTC did not report readiness within the bounded register poll.
    Timeout,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// Oscillator used as the RTC clock source.
pub enum Source {
    /// External 32.768 kHz crystal or configured external clock.
    Lse,
    /// Internal oscillator, represented by its nominal 32 kHz frequency.
    Lsi,
}

/// Owns the RTC and EXTI registers used by the motor scheduler.
pub struct RtcClock {
    rtc: pac::RTC,
    exti: pac::EXTI,
    source: Source,
    frequency: u32,
    _backup: BackupREC,
}

impl RtcClock {
    /// Configure an RTC clock and route wakeups to EXTI line 19.
    ///
    /// Startup tries LSE for up to two seconds when the clock is unselected,
    /// then falls back to LSI. An already-selected LSE that does not start is
    /// an error; switching an existing selection would require a backup-domain
    /// reset. Compatible existing calendar settings are retained. The delay is
    /// blocking during initialization, not while ramps are running.
    pub fn new<D: DelayMs<u32>>(
        rtc: pac::RTC,
        exti: pac::EXTI,
        backup: BackupREC,
        delay: &mut D,
    ) -> Result<Self, Error> {
        // The frozen RCC has no remaining owner that changes these clock bits.
        let rcc = unsafe { &*pac::RCC::ptr() };
        let configured = rcc.bdcr.read().rtcsel().bits();
        if configured == 3 {
            return Err(Error::IncompatibleClock);
        }

        if configured == 0 || configured == 1 {
            rcc.bdcr.modify(|_, writer| writer.lseon().on());
            for _ in 0..2000 {
                if rcc.bdcr.read().lserdy().is_ready() {
                    break;
                }
                delay.delay_ms(1);
            }
        }
        let lse_ready = rcc.bdcr.read().lserdy().is_ready();
        let source = if configured == 1 || (configured == 0 && lse_ready) {
            if !lse_ready {
                return Err(Error::ClockUnavailable);
            }
            Source::Lse
        } else {
            if configured == 0 && !lse_ready {
                rcc.bdcr.modify(|_, writer| writer.lseon().off());
            }
            rcc.csr.modify(|_, writer| writer.lsion().on());
            for _ in 0..100 {
                if rcc.csr.read().lsirdy().is_ready() {
                    break;
                }
                delay.delay_ms(1);
            }
            if !rcc.csr.read().lsirdy().is_ready() {
                return Err(Error::ClockUnavailable);
            }
            Source::Lsi
        };
        let frequency = match source {
            Source::Lse => 32_768,
            Source::Lsi => 32_000,
        };

        if configured == 0 {
            rcc.bdcr.modify(|_, writer| match source {
                Source::Lse => writer.rtcsel().lse(),
                Source::Lsi => writer.rtcsel().lsi(),
            });
        }
        rcc.bdcr.modify(|_, writer| writer.rtcen().enabled());

        // A tag distinguishes our wakeup timer after reset from another owner.
        let initialized = rtc.isr.read().inits().bit_is_set();
        let control = rtc.cr.read();
        let wakeup_enabled = control.wute().bit_is_set() || control.wutie().bit_is_set();
        if !wakeup_owner_is_available(rtc.bkpr[31].read().bkp().bits(), wakeup_enabled) {
            return Err(Error::IncompatibleClock);
        }
        if initialized {
            let prescaler = rtc.prer.read();
            if prescaler.prediv_a().bits() != 0
                || prescaler.prediv_s().bits() as u32 != frequency - 1
                || control.fmt().bit_is_set()
            {
                return Err(Error::IncompatibleClock);
            }
        }

        let mut clock = Self {
            rtc,
            exti,
            source,
            frequency,
            _backup: backup,
        };
        clock.unlock();
        clock.rtc.bkpr[31].write(|writer| writer.bkp().bits(OWNER_TAG));
        clock
            .rtc
            .cr
            .modify(|_, writer| writer.wute().clear_bit().wutie().clear_bit());
        clock.acknowledge();
        if !initialized {
            clock.rtc.isr.modify(|_, writer| writer.init().set_bit());
            if !Self::wait_for(|| clock.rtc.isr.read().initf().bit_is_set()) {
                clock.lock();
                return Err(Error::Timeout);
            }
            clock.rtc.cr.modify(|_, writer| writer.fmt().clear_bit());
            clock.rtc.prer.write(|writer| writer.prediv_a().bits(0));
            clock
                .rtc
                .prer
                .modify(|_, writer| writer.prediv_s().bits((frequency - 1) as u16));
            clock.rtc.tr.write(|writer| unsafe { writer.bits(0) });
            clock
                .rtc
                .dr
                .write(|writer| unsafe { writer.bits(0x0001_2101) });
            clock.rtc.isr.modify(|_, writer| writer.init().clear_bit());
        }
        clock.rtc.cr.modify(|_, writer| writer.bypshad().set_bit());
        clock.exti.rtsr1.modify(|_, writer| writer.tr19().enabled());
        clock
            .exti
            .cpuimr1
            .modify(|_, writer| writer.mr19().set_bit());
        clock.rtc.cr.modify(|_, writer| writer.wutie().set_bit());
        clock.lock();
        Ok(clock)
    }

    /// Return the selected RTC oscillator.
    pub fn source(&self) -> Source {
        self.source
    }

    /// Return the nominal RTC clock frequency used for tick conversion.
    pub fn frequency(&self) -> u32 {
        self.frequency
    }

    /// Read a coherent calendar time in RTC clock ticks since year 2000.
    ///
    /// This is a scheduling time base, not a synchronized wall clock. The
    /// two-digit RTC year wraps after 99, so this value is not monotonic across
    /// that rollover. LSI tick conversion uses its nominal frequency.
    pub fn now(&self) -> u64 {
        loop {
            let subsecond = self.rtc.ssr.read().ss().bits();
            let time = self.rtc.tr.read();
            let date = self.rtc.dr.read();
            if self.rtc.ssr.read().ss().bits() != subsecond {
                continue;
            }
            let year = date.yt().bits() as u32 * 10 + date.yu().bits() as u32;
            let month = u32::from(date.mt().bit()) * 10 + date.mu().bits() as u32;
            let day = date.dt().bits() as u32 * 10 + date.du().bits() as u32;
            let hour = time.ht().bits() as u32 * 10 + time.hu().bits() as u32;
            let minute = time.mnt().bits() as u32 * 10 + time.mnu().bits() as u32;
            let second = time.st().bits() as u32 * 10 + time.su().bits() as u32;
            let seconds = calendar_seconds(year, month, day, hour, minute, second);
            return seconds * self.frequency as u64
                + (self.frequency - 1 - subsecond as u32) as u64;
        }
    }

    /// Clear both the RTC wakeup flag and the EXTI pending flag.
    pub fn acknowledge(&mut self) {
        self.rtc.isr.modify(|_, writer| writer.wutf().clear_bit());
        self.exti.cpupr1.write(|writer| writer.pr19().set_bit());
    }

    /// Arm the next absolute tick deadline, or disable wakeups for `None`.
    ///
    /// The RTC/2 wakeup clock has approximately 61 us resolution with LSE.
    /// Its 16-bit counter limits a single interval to about four seconds;
    /// longer deadlines require subsequent wakeups. The bounded WUTWF poll
    /// briefly occupies the CPU while the timer is reprogrammed.
    pub fn arm(&mut self, deadline: Option<u64>) -> Result<(), Error> {
        self.unlock();
        self.rtc.cr.modify(|_, writer| writer.wute().clear_bit());
        if !Self::wait_for(|| self.rtc.isr.read().wutwf().bit_is_set()) {
            self.lock();
            return Err(Error::Timeout);
        }
        self.acknowledge();
        if let Some(deadline) = deadline {
            let ticks = deadline.saturating_sub(self.now());
            self.rtc.cr.modify(|_, writer| writer.wucksel().div2());
            self.rtc
                .wutr
                .write(|writer| writer.wut().bits(wakeup_reload(ticks)));
            self.rtc.cr.modify(|_, writer| writer.wute().set_bit());
        }
        self.lock();
        Ok(())
    }

    fn unlock(&self) {
        self.rtc.wpr.write(|writer| unsafe { writer.bits(0xCA) });
        self.rtc.wpr.write(|writer| unsafe { writer.bits(0x53) });
    }

    fn lock(&self) {
        self.rtc.wpr.write(|writer| unsafe { writer.bits(0xFF) });
    }

    fn wait_for(mut ready: impl FnMut() -> bool) -> bool {
        (0..1_000_000).any(|_| ready())
    }
}
