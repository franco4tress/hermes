//! Interrupt-driven motor ramps and executor-independent completion futures.
//!
//! The runtime owns the motor outputs and the RTC. Foreground operations and
//! the RTC handler share this state through Cortex-M critical sections; do not
//! access the owned outputs through another path. A ramp starts when its future
//! is first polled, and dropping that future does not cancel the motor motion.

use core::{
    cell::RefCell,
    future::Future,
    pin::Pin,
    task::{Context, Poll, Waker},
};
use cortex_m::interrupt::{self, Mutex};
use embedded_hal::{PwmPin, digital::v2::OutputPin};
use stm32h7xx_hal::pac;

use crate::{
    motor_driver::{Motor, Polarity},
    motor_scheduler::{self, MOTOR_COUNT, Ramp, Scheduler},
    rtc_clock::RtcClock,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
/// Errors reported while submitting, controlling, or waiting for motor ramps.
pub enum Error {
    /// An index, request, or group selection is invalid.
    InvalidInput,
    /// A selected motor is busy, or the runtime is already initialized.
    Busy,
    /// The runtime has not been initialized.
    NotInitialized,
    /// RTC rearming failed; the runtime aborted the ramps and requested coast.
    /// This does not detect every possible clock loss or system failure.
    ClockFailure,
}

#[derive(Clone, Copy)]
/// Parameters used to build one motor's throttle progression.
pub struct Request {
    /// Target percentage; values above 100 are clamped and fractions truncated.
    pub target: f32,
    /// Duration in seconds, quantized to RTC ticks.
    pub seconds: f32,
    /// Number of samples, from 1 through [`motor_scheduler::MAX_SAMPLES`].
    pub samples: usize,
}

/// Motor operations used by the shared runtime.
///
/// Implementations must be usable from the RTC interrupt. The provided
/// [`Motor`] implementation ignores GPIO output errors, so runtime errors do
/// not report a failed direction-pin write.
pub trait MotorOutput: Send {
    /// Apply a throttle percentage in the current mode.
    fn drive(&mut self, throttle: u8);
    /// Change direction or output mode.
    fn set_polarity(&mut self, polarity: Polarity);
    /// Request short braking.
    fn brake(&mut self);
    /// Request zero PWM duty and coast mode.
    fn coast(&mut self);
}

impl<AIN1, AIN2, PWM> MotorOutput for Motor<AIN1, AIN2, PWM>
where
    AIN1: OutputPin + Send,
    AIN2: OutputPin + Send,
    PWM: PwmPin<Duty = u16> + Send,
{
    fn drive(&mut self, throttle: u8) {
        Motor::drive(self, throttle);
    }
    fn set_polarity(&mut self, polarity: Polarity) {
        Motor::set_polarity(self, polarity);
    }
    fn brake(&mut self) {
        Motor::brake(self);
    }
    fn coast(&mut self) {
        Motor::coast(self);
    }
}

struct Waiter {
    generation: u32,
    waker: Waker,
}

struct Engine {
    motors: [&'static mut dyn MotorOutput; MOTOR_COUNT],
    clock: RtcClock,
    scheduler: Scheduler,
    reserved: [bool; MOTOR_COUNT],
    waiters: [Option<Waiter>; MOTOR_COUNT],
    failed: bool,
}

static ENGINE: Mutex<RefCell<Option<Engine>>> = Mutex::new(RefCell::new(None));

impl Engine {
    // Apply the newest due sample per motor, then rearm the earliest deadline.
    // Check the clock again after rearming in case a deadline passed meanwhile.
    fn advance(&mut self) -> [Option<Waker>; MOTOR_COUNT] {
        loop {
            let updates = self.scheduler.take_due(self.clock.now());
            for (motor, update) in self.motors.iter_mut().zip(updates) {
                if let Some(throttle) = update {
                    motor.drive(throttle);
                }
            }
            let next = self.scheduler.next_deadline();
            if self.clock.arm(next).is_err() {
                self.failed = true;
                self.scheduler.abort_all();
                for motor in &mut self.motors {
                    motor.coast();
                }
                break;
            }
            if !next.is_some_and(|deadline| deadline <= self.clock.now()) {
                break;
            }
        }
        core::array::from_fn(|index| {
            let waiter = self.waiters[index].as_ref()?;
            if self.failed || !self.scheduler.is_active(index, waiter.generation) {
                self.waiters[index].take().map(|waiter| waiter.waker)
            } else {
                None
            }
        })
    }
}

fn wake_all(wakers: [Option<Waker>; MOTOR_COUNT]) {
    for waker in wakers.into_iter().flatten() {
        waker.wake();
    }
}

/// Install the four outputs and RTC, then unmask the RTC wakeup interrupt.
///
/// Call once, before using motor handles, with motors initially at zero
/// throttle. The application must route the `RTC_WKUP` vector to
/// [`on_rtc_wakeup`]. Output and RTC ownership remain with this runtime.
pub fn initialize(
    motors: [&'static mut dyn MotorOutput; MOTOR_COUNT],
    clock: RtcClock,
) -> Result<(), Error> {
    interrupt::free(|section| {
        let mut slot = ENGINE.borrow(section).borrow_mut();
        if slot.is_some() {
            return Err(Error::Busy);
        }
        *slot = Some(Engine {
            motors,
            clock,
            scheduler: Scheduler::new(),
            reserved: [false; MOTOR_COUNT],
            waiters: [const { None }; MOTOR_COUNT],
            failed: false,
        });
        Ok(())
    })?;
    unsafe {
        pac::NVIC::unmask(pac::Interrupt::RTC_WKUP);
    }
    Ok(())
}

/// Acknowledge the RTC event, apply due samples, and wake completed waiters.
///
/// Call from the device's `RTC_WKUP` interrupt handler. Wakers are invoked
/// after leaving the critical section, but still in interrupt context.
pub fn on_rtc_wakeup() {
    let wakers = interrupt::free(|section| {
        let mut slot = ENGINE.borrow(section).borrow_mut();
        slot.as_mut().map(|engine| {
            engine.clock.acknowledge();
            engine.advance()
        })
    });
    if let Some(wakers) = wakers {
        wake_all(wakers);
    }
}

#[derive(Clone, Copy)]
/// Handle for a zero-based motor index in the order passed to [`initialize`].
pub struct MotorHandle(pub usize);

impl MotorHandle {
    /// Apply a throttle immediately unless the motor is reserved or ramping.
    pub fn drive(&self, throttle: u8) -> Result<(), Error> {
        self.with_motor(|engine, index| {
            engine
                .scheduler
                .set_throttle(index, throttle)
                .map_err(map_scheduler_error)?;
            engine.motors[index].drive(throttle);
            Ok(())
        })
    }

    /// Change mode unless the motor is reserved or ramping.
    ///
    /// PWM writes may be preloaded. Coast and allow at least one PWM period
    /// for zero duty to latch before changing direction after braking.
    pub fn set_polarity(&self, polarity: Polarity) -> Result<(), Error> {
        self.with_motor(|engine, index| {
            engine.motors[index].set_polarity(polarity);
            Ok(())
        })
    }

    /// Request braking and record zero tracked throttle.
    pub fn brake(&self) -> Result<(), Error> {
        self.with_motor(|engine, index| {
            engine
                .scheduler
                .set_throttle(index, 0)
                .map_err(map_scheduler_error)?;
            engine.motors[index].brake();
            Ok(())
        })
    }

    /// Request coast and record zero tracked throttle.
    pub fn coast(&self) -> Result<(), Error> {
        self.with_motor(|engine, index| {
            engine
                .scheduler
                .set_throttle(index, 0)
                .map_err(map_scheduler_error)?;
            engine.motors[index].coast();
            Ok(())
        })
    }

    /// Start a ramp on the first poll and wait for its last sample to be sent.
    ///
    /// Dropping the future after it starts leaves the ramp running. Completion
    /// records a PWM write, not necessarily its physical output edge.
    pub async fn smooth_drive(&self, request: Request) -> Result<(), Error> {
        if self.0 >= MOTOR_COUNT {
            return Err(Error::InvalidInput);
        }
        let mut requests = [None; MOTOR_COUNT];
        requests[self.0] = Some(request);
        smooth_drive_group(requests).await
    }

    fn with_motor(
        &self,
        operation: impl FnOnce(&mut Engine, usize) -> Result<(), Error>,
    ) -> Result<(), Error> {
        interrupt::free(|section| {
            let mut slot = ENGINE.borrow(section).borrow_mut();
            let engine = slot.as_mut().ok_or(Error::NotInitialized)?;
            if self.0 >= MOTOR_COUNT {
                return Err(Error::InvalidInput);
            }
            if engine.failed {
                return Err(Error::ClockFailure);
            }
            if engine.reserved[self.0] || engine.scheduler.is_busy(self.0) {
                return Err(Error::Busy);
            }
            operation(engine, self.0)
        })
    }
}

/// Start selected motors from one RTC epoch and await all their ramps.
///
/// `None` leaves that motor unchanged. Empty groups and invalid requests are
/// rejected, and busy motors prevent the entire group from starting. Curves
/// are prepared after reservation but outside the critical section; the first
/// due samples are applied during the initial poll. Later due samples are
/// applied by the RTC handler. A clock failure requests coast on all motors.
///
/// Dropping this future stops waiting, but does not cancel a started group.
pub async fn smooth_drive_group(requests: [Option<Request>; MOTOR_COUNT]) -> Result<(), Error> {
    let (initial, frequency) = interrupt::free(|section| {
        let mut slot = ENGINE.borrow(section).borrow_mut();
        let engine = slot.as_mut().ok_or(Error::NotInitialized)?;
        if engine.failed {
            return Err(Error::ClockFailure);
        }
        if requests.iter().all(Option::is_none) {
            return Err(Error::InvalidInput);
        }
        for (index, request) in requests.iter().enumerate() {
            if request.is_some() && (engine.reserved[index] || engine.scheduler.is_busy(index)) {
                return Err(Error::Busy);
            }
        }
        let mut initial = [0; MOTOR_COUNT];
        for (index, request) in requests.iter().enumerate() {
            if request.is_some() {
                engine.reserved[index] = true;
                initial[index] = engine.scheduler.throttle(index).unwrap();
            }
        }
        Ok((initial, engine.clock.frequency()))
    })?;

    let mut ramps = [None; MOTOR_COUNT];
    let mut preparation = Ok(());
    for (index, request) in requests.iter().enumerate() {
        if let Some(request) = request {
            match Ramp::new(
                initial[index],
                request.target,
                request.seconds,
                request.samples,
                frequency,
            ) {
                Ok(ramp) => ramps[index] = Some(ramp),
                Err(error) => {
                    preparation = Err(map_scheduler_error(error));
                    break;
                }
            }
        }
    }

    let (generations, wakers, failed) = interrupt::free(|section| {
        let mut slot = ENGINE.borrow(section).borrow_mut();
        let engine = slot.as_mut().ok_or(Error::NotInitialized)?;
        for (index, request) in requests.iter().enumerate() {
            if request.is_some() {
                engine.reserved[index] = false;
            }
        }
        preparation?;
        if engine.failed {
            return Err(Error::ClockFailure);
        }
        let generations = engine
            .scheduler
            .start_group(ramps, engine.clock.now())
            .map_err(map_scheduler_error)?;
        let wakers = engine.advance();
        Ok((generations, wakers, engine.failed))
    })?;
    wake_all(wakers);
    if failed {
        return Err(Error::ClockFailure);
    }
    Completion { generations }.await
}

fn map_scheduler_error(error: motor_scheduler::Error) -> Error {
    match error {
        motor_scheduler::Error::InvalidInput => Error::InvalidInput,
        motor_scheduler::Error::Busy => Error::Busy,
    }
}

struct Completion {
    generations: [Option<u32>; MOTOR_COUNT],
}

impl Future for Completion {
    type Output = Result<(), Error>;

    fn poll(self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<Self::Output> {
        interrupt::free(|section| {
            let mut slot = ENGINE.borrow(section).borrow_mut();
            let Some(engine) = slot.as_mut() else {
                return Poll::Ready(Err(Error::NotInitialized));
            };
            if engine.failed {
                return Poll::Ready(Err(Error::ClockFailure));
            }
            let mut active = false;
            for (index, generation) in self.generations.iter().enumerate() {
                if let Some(generation) = generation {
                    if engine.scheduler.is_active(index, *generation) {
                        active = true;
                        engine.waiters[index] = Some(Waiter {
                            generation: *generation,
                            waker: context.waker().clone(),
                        });
                    }
                }
            }
            if active {
                Poll::Pending
            } else {
                Poll::Ready(Ok(()))
            }
        })
    }
}

impl Drop for Completion {
    fn drop(&mut self) {
        // Remove only this operation's waiter; its scheduled samples remain.
        interrupt::free(|section| {
            if let Some(engine) = ENGINE.borrow(section).borrow_mut().as_mut() {
                for (index, generation) in self.generations.iter().enumerate() {
                    if engine.waiters[index]
                        .as_ref()
                        .is_some_and(|waiter| Some(waiter.generation) == *generation)
                    {
                        engine.waiters[index] = None;
                    }
                }
            }
        });
    }
}
