# Async Motor Implementation

## Purpose

The original `Motor::smooth_drive` generated a throttle progression and waited
between samples using a blocking delay. Calling it for four motors in sequence
also ran their ramps in sequence: four five-second ramps took about 20 seconds.

The current implementation prepares each progression ahead of time, schedules
RTC wakeups for the next due samples, and writes the motor commands from the
RTC wakeup handler. An async completion future lets application code wait for
the ramp while other runnable tasks execute. A group can start multiple ramps
with one RTC time origin.

The implementation has not been verified on the board. In particular, a
successful build or host test does not verify RTC register behavior, interrupt
latency, electrical outputs, or motor safety.

## Components

| File | Responsibility | Reason |
| --- | --- | --- |
| [motor_driver/mod.rs](../src/motor_driver/mod.rs) | Owns one TB6612FNG channel's direction pins and PWM. | Keeps device-specific output operations separate from scheduling. |
| [motor_scheduler.rs](../src/motor_scheduler.rs) | Builds fixed-size curves and tracks per-motor sample deadlines and generations. | Keeps scheduling independent of hardware and testable on a host. |
| [motor_runtime.rs](../src/motor_runtime.rs) | Owns the motors and scheduler, coordinates submissions and interrupts, and provides futures. | Prevents foreground code and the interrupt from independently mutating the same outputs. |
| [rtc_clock.rs](../src/rtc_clock.rs) | Configures the RTC wakeup timer and EXTI, reads time, and arms deadlines. | The HAL's high-level wakeup method accepts whole seconds, while the ramp needs subsecond wakeups. |
| [rtc_time.rs](../src/rtc_time.rs) | Contains calendar, counter-reload, and ownership calculations. | Allows these calculations to be tested without the MCU. |
| [runner.rs](../src/runner.rs) | Polls a fixed set of pinned futures and sleeps when none is ready. | The example needs an executor for `async`/`await` but was constrained to avoid Embassy and additional dependencies. |
| [main.rs](../src/main.rs) | Configures four channels, binds `RTC_WKUP`, and runs the demo. | Connects the generic scheduling pieces to this board. |

[lib.rs](../src/lib.rs) exposes the reusable modules. The workspace
[rust-analyzer settings](../.vscode/settings.json) avoid building a host-style test
harness for the bare-metal target; host tests remain available through Cargo.

## Ramp Lifecycle

![Sequence diagram showing request submission, RTC interrupt handling, motor updates, and async completion](motor-ramp-sequence.svg)

[Open the SVG](motor-ramp-sequence.svg) as a standalone document in a browser to
follow its arrow links. Many Markdown and editor image previews do not allow
links inside an embedded SVG to be clicked. Depending on the viewer, source
files may open as text or download, and line anchors may not be honored. Use
the source links below for navigation from the Markdown preview.

| Sequence step | Source |
| --- | --- |
| Submit and prepare ramps | [Demo request](../src/main.rs#L241), [reservation and preparation](../src/motor_runtime.rs#L284) |
| Select due samples | [Scheduler](../src/motor_scheduler.rs#L214) |
| Write motor duties | [Runtime update loop](../src/motor_runtime.rs#L104) |
| Handle and rearm RTC wakeups | [Interrupt handler](../src/main.rs#L184), [flag clearing](../src/rtc_clock.rs#L202), [deadline arming](../src/rtc_clock.rs#L213) |
| Wake and poll completion | [Wake waiters](../src/motor_runtime.rs#L176), [executor](../src/runner.rs#L41), [completion future](../src/motor_runtime.rs#L369) |

1. Application code creates a `Request` and polls a motor or group future. An
   async function does not submit work until it is polled.
2. The runtime checks that every selected motor is idle, reserves the selected
   channels, and snapshots their tracked throttle and RTC frequency. A conflicting
   request returns `Busy`; an invalid or empty group is rejected.
3. Outside the critical section, each request is converted into at most 50
   `(offset in RTC ticks, whole-percent throttle)` samples. The curve uses a
   quintic smoothstep from the initial command to the target.
4. The runtime commits all selected ramps with the same start tick. Any samples
   already due, normally including the initial sample at offset zero, are applied
   during this first poll. The RTC is armed for the earliest remaining deadline.
5. On `RTC_WKUP`, the handler clears the RTC and EXTI pending flags, reads the
   current time, and takes the newest due sample for each motor. It writes those
   duties consecutively, rearms the next deadline, and wakes completed futures.
6. The executor polls a woken future. It completes once every ramp in that
   request has sent its last command, or reports a runtime clock failure.

Different motors may use different targets, durations, sample counts, and start
times. Samples whose deadlines coincide, or that are overdue when the handler
runs, are coalesced to the latest due value per motor. This avoids replaying
outdated commands, but means not every generated sample is necessarily written.

The motor writes are consecutive, not simultaneous. TIM1 and TIM4 have separate
PWM counters, and PWM duty writes are preloaded. A completion therefore means the
last duty was written, not that all physical PWM edges changed at the same time.
Actual skew must be measured on the hardware.

## API And State

Use `MotorHandle(index).smooth_drive(request).await` for one motor, or
`smooth_drive_group([Some(request), ..., None]).await` for a coordinated group.
Indices follow the order used when initializing the runtime: front left, back
left, front right, and back right in the demo.

Targets above 100 percent are clamped, and PWM commands use whole percentages.
Negative or non-finite target and duration values, zero samples, more than 50
samples, and durations outside the tick representation are rejected. Durations
are rounded to RTC ticks. A duration that rounds to zero applies the target
immediately; a one-sample nonzero ramp applies it at its deadline.

The runtime stores the last commanded throttle, not measured motor speed.
`drive`, `brake`, `coast`, and mode changes through a handle return `Busy` while
that motor is reserved or running a ramp. Output-pin errors in the provided
`Motor` implementation are ignored and are not represented by runtime errors.

Dropping a completion future removes its waiter but **does not stop the ramp**.
The current runtime exposes no general cancellation or emergency-stop operation
for an active ramp. In particular, handle-level `brake` and `coast` return
`Busy` during a ramp. Provide an independent physical emergency stop and do not
rely on dropping a future to stop motion.

## Shared Ownership And Wakeups

The four differently typed motors are allocated as static singletons and passed
as `MotorOutput` trait objects to the runtime. A single shared engine holds the
outputs, clock, scheduler, reservations, and waiters. Cortex-M critical sections
protect that state against concurrent foreground and interrupt access.

Curve calculation happens outside the critical section after reservation, so
the interrupt does not calculate floating-point curves. When a deadline is
serviced, the runtime applies the due values and rearms the RTC while holding
the shared state. RTC rearming includes a bounded readiness poll, so this is not
a hard real-time latency guarantee. Waiters are woken after the critical section
is released; when servicing `RTC_WKUP`, those wake calls still occur in interrupt
context.

Each accepted ramp has a generation number. Completion futures register wakers
for their active generations, and dropping a future removes only its matching
waiters. If RTC rearming reports a failure, the runtime marks itself failed,
aborts its scheduler state, requests coast on all motors, and wakes waiters with
`ClockFailure`. This is a software response, not an independent hardware safety
mechanism; GPIO failures are not reported by the provided driver.

A stopped RTC oscillator, a system panic, or a stalled interrupt path may leave
the last PWM command active without producing `ClockFailure`. The implementation
does not provide an independent watchdog-based motor shutdown. Do not adjust the
RTC calendar or prescalers while ramps are active: deadlines use that time base.

## RTC Timing And Ownership

On an unselected RTC clock, initialization tries a 32.768 kHz LSE source for
up to two seconds, then falls back to nominal 32 kHz LSI. LSI accuracy and drift
are worse. If LSE is already selected but does not start, initialization
returns an error rather than resetting the backup domain to switch sources.
Initialization uses blocking waits; the ramp does not wait in a foreground
delay loop between samples.

The backend configures the subsecond counter and uses the RTC/2 wakeup clock.
With LSE, a wakeup-clock cycle is about 61 microseconds; the chosen minimum is
two cycles, and the 16-bit counter covers at most about four seconds per wakeup.
Longer gaps are split into intermediate wakeups. The handler rereads the RTC
when scheduling, accounting for time spent handling prior interrupts, subject
to quantization, oscillator drift, and interrupt latency.

The runtime exclusively uses the RTC wakeup timer, EXTI line 19, and RTC backup
register 31. Register 31 holds an ownership tag so this firmware can reclaim
its wakeup timer after a software reset. Incompatible clock, prescaler, or
wakeup ownership settings cause initialization to fail instead of resetting
the backup domain. The two-digit RTC calendar wraps from year 99 to 00; the
current tick conversion is not monotonic across that rollover.

## Executor And Tradeoffs

The local runner uses five fixed task slots, static readiness flags, and Cortex-M
`SEV`/`WFE`. A wake sets a flag and signals an event, including when it arrives
between the runner's ready check and sleep. The runner has no dynamic task
spawning, allocation, or general-purpose timer queue. Motor futures can also be
polled by a different executor.

This keeps the existing dependency set and uses no heap, but it adds local
executor, synchronization, and low-level RTC code to maintain. A nonblocking
state-machine API without Rust futures could remove the executor; using an
established executor is another option if the dependency constraint changes.
Neither alternative removes the need to handle this board's RTC and motor
ownership correctly. No code-size, power, or latency comparison has been made.

The demo still uses blocking SysTick delays for its non-ramp phases. Consequently,
other tasks cannot run while those phases are executing. The demo coasts and
waits 1 ms after braking before changing direction, allowing the 20 kHz PWM
preload to latch zero; applications must account for their own timer behavior.

## Verification

Host tests cover motor command tracking, independent and grouped ramps, busy
groups, sample coalescing, invalid inputs, RTC calendar/reload calculations,
wakeup ownership, and runner wakeup flags. Run them and build the firmware with:

```sh
cargo test --lib --target x86_64-unknown-linux-gnu
cargo build --release --target thumbv7em-none-eabihf
RUSTDOCFLAGS='-D warnings' cargo doc --no-deps --lib --target thumbv7em-none-eabihf
```

Hardware behavior remains unverified. With motor power disconnected first,
check clock startup and fallback, software-reset recovery, interrupt clearing,
ramp duration, other-task progress, PWM and direction transitions, and
cross-motor skew using suitable instrumentation. Confirm the wiring and an
independent physical stop before testing powered motors.