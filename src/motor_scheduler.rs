//! Allocation-free throttle-curve generation and per-motor deadline tracking.
//!
//! This module does not access hardware or schedule interrupts. Its caller
//! supplies the clock rate and current tick, applies returned PWM updates, and
//! arranges a wakeup for the next deadline.

/// Number of motor channels supported by the scheduler.
pub const MOTOR_COUNT: usize = 4;
/// Maximum number of stored samples in each motor's ramp.
pub const MAX_SAMPLES: usize = 50;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
/// A precomputed throttle command relative to a ramp's start time.
pub struct Sample {
    /// Offset in RTC clock ticks.
    pub offset: u32,
    /// Commanded whole percentage, from 0 through 100.
    pub throttle: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// Invalid input or a conflicting ramp submission.
pub enum Error {
    /// A request, motor index, clock rate, or group selection is invalid.
    InvalidInput,
    /// A selected channel already has a ramp in progress.
    Busy,
}

#[derive(Clone, Copy)]
/// Fixed-capacity progression computed before entering the RTC interrupt.
pub struct Ramp {
    samples: [Sample; MAX_SAMPLES],
    len: usize,
}

impl Ramp {
    /// Build a quintic smoothstep progression from `initial` to `target`.
    ///
    /// `seconds` is rounded to clock ticks and `sample_count` must be between
    /// 1 and [`MAX_SAMPLES`]. Non-finite or negative inputs are rejected;
    /// targets above 100 are clamped. A duration rounding to zero produces one
    /// immediate target sample. With one sample, the target is due at the end.
    pub fn new(
        initial: u8,
        target: f32,
        seconds: f32,
        sample_count: usize,
        clock_hz: u32,
    ) -> Result<Self, Error> {
        if initial > 100
            || !target.is_finite()
            || target < 0.0
            || !seconds.is_finite()
            || seconds < 0.0
            || sample_count == 0
            || sample_count > MAX_SAMPLES
            || clock_hz == 0
            || seconds * clock_hz as f32 >= u32::MAX as f32
        {
            return Err(Error::InvalidInput);
        }

        let target = target.min(100.0);
        let duration = (seconds * clock_hz as f32 + 0.5) as u32;
        let mut ramp = Self {
            samples: [Sample::default(); MAX_SAMPLES],
            len: if duration == 0 { 1 } else { sample_count },
        };

        if ramp.len == 1 {
            ramp.samples[0] = Sample {
                offset: duration,
                throttle: target as u8,
            };
            return Ok(ramp);
        }

        for (index, sample) in ramp.samples[..ramp.len].iter_mut().enumerate() {
            let progress = index as f32 / (sample_count - 1) as f32;
            let curve =
                progress * progress * progress * (progress * (6.0 * progress - 15.0) + 10.0);
            *sample = Sample {
                offset: ((duration as u64 * index as u64) / (sample_count - 1) as u64) as u32,
                throttle: (initial as f32 + (target - initial as f32) * curve) as u8,
            };
        }
        ramp.samples[ramp.len - 1].throttle = target as u8;
        Ok(ramp)
    }
}

#[derive(Clone, Copy)]
struct Active {
    ramp: Ramp,
    start: u64,
    next: usize,
    generation: u32,
}

#[derive(Clone, Copy, Default)]
struct Channel {
    active: Option<Active>,
    generation: u32,
    throttle: u8,
}

/// Tracks active ramps, their generations, and the last commanded throttles.
pub struct Scheduler {
    channels: [Channel; MOTOR_COUNT],
}

impl Default for Scheduler {
    fn default() -> Self {
        Self::new()
    }
}

impl Scheduler {
    /// Create an idle scheduler with every tracked throttle set to zero.
    pub const fn new() -> Self {
        const CHANNEL: Channel = Channel {
            active: None,
            generation: 0,
            throttle: 0,
        };
        Self {
            channels: [CHANNEL; MOTOR_COUNT],
        }
    }

    /// Return the last tracked command for a valid motor index.
    pub fn throttle(&self, motor: usize) -> Option<u8> {
        self.channels.get(motor).map(|channel| channel.throttle)
    }

    /// Return whether a valid motor currently has an active ramp.
    pub fn is_busy(&self, motor: usize) -> bool {
        self.channels
            .get(motor)
            .is_some_and(|channel| channel.active.is_some())
    }

    /// Forget all active ramps and set the tracked throttles to zero.
    ///
    /// This does not change the hardware outputs; the caller must do that.
    pub fn abort_all(&mut self) {
        for channel in &mut self.channels {
            channel.active = None;
            channel.throttle = 0;
        }
    }

    /// Update tracked throttle for an idle motor without touching hardware.
    pub fn set_throttle(&mut self, motor: usize, throttle: u8) -> Result<(), Error> {
        let channel = self.channels.get_mut(motor).ok_or(Error::InvalidInput)?;
        if channel.active.is_some() {
            return Err(Error::Busy);
        }
        channel.throttle = throttle.min(100);
        Ok(())
    }

    /// Start all selected ramps at `now`, or leave all channels unchanged.
    ///
    /// The returned per-channel generation identifies the submitted ramp.
    pub fn start_group(
        &mut self,
        ramps: [Option<Ramp>; MOTOR_COUNT],
        now: u64,
    ) -> Result<[Option<u32>; MOTOR_COUNT], Error> {
        if ramps.iter().all(Option::is_none) {
            return Err(Error::InvalidInput);
        }
        if self
            .channels
            .iter()
            .zip(&ramps)
            .any(|(channel, ramp)| ramp.is_some() && channel.active.is_some())
        {
            return Err(Error::Busy);
        }

        let mut generations = [None; MOTOR_COUNT];
        for (index, ramp) in ramps.into_iter().enumerate() {
            if let Some(ramp) = ramp {
                let channel = &mut self.channels[index];
                channel.generation = channel.generation.wrapping_add(1);
                channel.active = Some(Active {
                    ramp,
                    start: now,
                    next: 0,
                    generation: channel.generation,
                });
                generations[index] = Some(channel.generation);
            }
        }
        Ok(generations)
    }

    /// Check whether the specified generation is still active on a channel.
    pub fn is_active(&self, motor: usize, generation: u32) -> bool {
        self.channels.get(motor).is_some_and(|channel| {
            channel
                .active
                .is_some_and(|active| active.generation == generation)
        })
    }

    /// Consume due samples and return at most one latest command per motor.
    ///
    /// Coincident or overdue samples for the same motor are coalesced. The
    /// caller is responsible for sending the returned commands to the motors.
    pub fn take_due(&mut self, now: u64) -> [Option<u8>; MOTOR_COUNT] {
        let mut updates = [None; MOTOR_COUNT];
        for (index, channel) in self.channels.iter_mut().enumerate() {
            let Some(active) = &mut channel.active else {
                continue;
            };
            while active.next < active.ramp.len
                && active
                    .start
                    .saturating_add(active.ramp.samples[active.next].offset as u64)
                    <= now
            {
                channel.throttle = active.ramp.samples[active.next].throttle;
                updates[index] = Some(channel.throttle);
                active.next += 1;
            }
            if active.next == active.ramp.len {
                channel.active = None;
            }
        }
        updates
    }

    /// Return the earliest absolute tick at which another sample is due.
    pub fn next_deadline(&self) -> Option<u64> {
        self.channels
            .iter()
            .filter_map(|channel| {
                let active = channel.active.as_ref()?;
                Some(
                    active
                        .start
                        .saturating_add(active.ramp.samples[active.next].offset as u64),
                )
            })
            .min()
    }
}

#[cfg(test)]
mod tests {
    use super::{Error, Ramp, Scheduler};

    #[test]
    fn independent_ramps_share_a_start_and_finish_on_their_own_deadlines() {
        let mut scheduler = Scheduler::new();
        let first = Ramp::new(0, 100.0, 5.0, 50, 1000).unwrap();
        let second = Ramp::new(0, 40.0, 2.0, 3, 1000).unwrap();
        let ids = scheduler
            .start_group([Some(first), Some(second), None, None], 100)
            .unwrap();
        assert_eq!(scheduler.take_due(100), [Some(0), Some(0), None, None]);
        assert_eq!(scheduler.next_deadline(), Some(202));
        assert_eq!(scheduler.take_due(2100)[1], Some(40));
        assert!(!scheduler.is_active(1, ids[1].unwrap()));
        assert!(scheduler.is_active(0, ids[0].unwrap()));
        assert_eq!(scheduler.take_due(5100)[0], Some(100));
        assert!(!scheduler.is_active(0, ids[0].unwrap()));
        assert_eq!(scheduler.next_deadline(), None);
    }

    #[test]
    fn busy_group_does_not_start_other_motors() {
        let mut scheduler = Scheduler::new();
        let ramp = Ramp::new(0, 100.0, 1.0, 2, 1000).unwrap();
        scheduler
            .start_group([Some(ramp), None, None, None], 0)
            .unwrap();
        assert_eq!(
            scheduler.start_group([Some(ramp), Some(ramp), None, None], 0),
            Err(Error::Busy)
        );
        assert_eq!(scheduler.take_due(1000), [Some(100), None, None, None]);
    }

    #[test]
    fn immediate_and_coincident_samples_apply_only_the_last_value() {
        let mut scheduler = Scheduler::new();
        let immediate = Ramp::new(0, 75.0, 0.0, 50, 1000).unwrap();
        let coincident = Ramp::new(0, 100.0, 0.001, 50, 1000).unwrap();
        scheduler
            .start_group([Some(immediate), Some(coincident), None, None], 10)
            .unwrap();
        let first = scheduler.take_due(10);
        assert_eq!(first[0], Some(75));
        assert!(first[1].unwrap() > 0);
        assert_eq!(scheduler.take_due(11)[1], Some(100));
    }

    #[test]
    fn invalid_inputs_do_not_create_a_ramp() {
        assert!(matches!(
            Ramp::new(0, f32::NAN, 1.0, 2, 1000),
            Err(Error::InvalidInput)
        ));
        assert!(matches!(
            Ramp::new(0, 1.0, -1.0, 2, 1000),
            Err(Error::InvalidInput)
        ));
        assert!(matches!(
            Ramp::new(0, 1.0, 1.0, 0, 1000),
            Err(Error::InvalidInput)
        ));
        assert!(matches!(
            Ramp::new(0, 1.0, 1.0, 51, 1000),
            Err(Error::InvalidInput)
        ));
    }

    #[test]
    fn one_sample_waits_until_its_deadline_and_clamps_the_target() {
        let mut scheduler = Scheduler::new();
        let ramp = Ramp::new(25, 150.0, 2.0, 1, 1000).unwrap();
        scheduler
            .start_group([Some(ramp), None, None, None], 500)
            .unwrap();
        assert_eq!(scheduler.take_due(2499), [None; 4]);
        assert_eq!(scheduler.take_due(2500), [Some(100), None, None, None]);
    }

    #[test]
    fn a_second_motor_can_start_while_another_ramp_is_active() {
        let mut scheduler = Scheduler::new();
        let ramp = Ramp::new(0, 100.0, 5.0, 2, 1000).unwrap();
        scheduler
            .start_group([Some(ramp), None, None, None], 0)
            .unwrap();
        scheduler
            .start_group([None, Some(ramp), None, None], 1000)
            .unwrap();
        assert_eq!(scheduler.take_due(5000), [Some(100), Some(0), None, None]);
        assert_eq!(scheduler.next_deadline(), Some(6000));
        assert_eq!(scheduler.take_due(6000), [None, Some(100), None, None]);
    }
}
