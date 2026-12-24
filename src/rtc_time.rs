//! Pure calculations shared by the RTC backend and host-side tests.

/// Identifies this firmware's wakeup-timer ownership in backup register 31.
pub(crate) const OWNER_TAG: u32 = 0x484d_5253;

/// Permit reuse of our timer or an unclaimed, disabled timer.
pub(crate) fn wakeup_owner_is_available(tag: u32, enabled: bool) -> bool {
    tag == OWNER_TAG || (tag == 0 && !enabled)
}

/// Convert the RTC's two-digit calendar fields to seconds from year 2000.
pub(crate) fn calendar_seconds(
    year: u32,
    month: u32,
    day: u32,
    hour: u32,
    minute: u32,
    second: u32,
) -> u64 {
    let month_days = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    let days = year * 365
        + (year + 3) / 4
        + month_days[(month.saturating_sub(1).min(11)) as usize]
        + u32::from(year % 4 == 0 && month > 2)
        + day.saturating_sub(1);
    days as u64 * 86_400 + hour as u64 * 3600 + minute as u64 * 60 + second as u64
}

/// Round a tick interval up to RTC/2 cycles and fit the wakeup counter.
pub(crate) fn wakeup_reload(ticks: u64) -> u16 {
    let cycles = (ticks.saturating_add(1) / 2).clamp(2, 65_536);
    (cycles - 1) as u16
}

#[cfg(test)]
mod tests {
    use super::{OWNER_TAG, calendar_seconds, wakeup_owner_is_available, wakeup_reload};

    #[test]
    fn wakeup_timer_can_be_reclaimed_only_when_owned_or_unused() {
        assert!(wakeup_owner_is_available(0, false));
        assert!(wakeup_owner_is_available(OWNER_TAG, true));
        assert!(!wakeup_owner_is_available(0, true));
        assert!(!wakeup_owner_is_available(123, false));
    }

    #[test]
    fn calendar_is_continuous_across_midnight_and_leap_day() {
        assert_eq!(
            calendar_seconds(4, 2, 28, 23, 59, 59) + 1,
            calendar_seconds(4, 2, 29, 0, 0, 0)
        );
        assert_eq!(
            calendar_seconds(4, 2, 29, 23, 59, 59) + 1,
            calendar_seconds(4, 3, 1, 0, 0, 0)
        );
        assert_eq!(
            calendar_seconds(1, 12, 31, 23, 59, 59) + 1,
            calendar_seconds(2, 1, 1, 0, 0, 0)
        );
    }

    #[test]
    fn wakeup_reload_respects_minimum_rounding_and_long_intervals() {
        assert_eq!(wakeup_reload(0), 1);
        assert_eq!(wakeup_reload(5), 2);
        assert_eq!(wakeup_reload(131_072), u16::MAX);
        assert_eq!(wakeup_reload(u64::MAX), u16::MAX);
    }
}
