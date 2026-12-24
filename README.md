## Hermes motor controller

Firmware for an STM32H753ZI and four TB6612FNG motor channels. The firmware uses
the existing `stm32h7xx-hal` and `embedded-hal` dependencies; it does not use a
heap or an external async executor.

For the design and its tradeoffs, see [Async Motor Implementation](docs/ASYNC_MOTOR_IMPLEMENTATION.md).

## Connections

| Motor | Direction inputs | PWM | Standby |
| --- | --- | --- | --- |
| Front left | PB5, PD14 | PD15 / TIM4_CH4 | PA6 |
| Back left | PA5, PB9 | PB8 / TIM4_CH3 | PA6 |
| Front right | PE14, PE13 | PE11 / TIM1_CH2 | PG14 |
| Back right | PB6, PB7 | PE9 / TIM1_CH1 | PG14 |

Both PWM timers run at 20 kHz. Connect TB6612 logic power to 3.3 V, use an
appropriate external motor supply, and connect the motor-supply and MCU grounds.
Check the board wiring independently before applying motor power.

## Async ramps

The motor runtime owns four fixed buffers of up to 50 samples each. A request
starts when its future is first polled. Individual motors can run independent
ramps; a group starts with a common RTC time origin:

```rust
use hermes::motor_runtime::{smooth_drive_group, MotorHandle, Request};

let front_left = MotorHandle(0);
front_left.smooth_drive(Request {
	target: 75.0,
	seconds: 3.0,
	samples: 50,
}).await?;

let request = Request { target: 100.0, seconds: 5.0, samples: 50 };
smooth_drive_group([Some(request), Some(request), None, None]).await?;
```

Motor indices follow the order in the table. Throttle is clamped to 100% and
applied in whole percentages. Non-finite or negative inputs, zero samples, and
more than 50 samples are rejected. A zero-duration ramp applies its target
immediately; one sample applies the target at the end of the requested duration.
An active or reserved motor rejects conflicting commands with `Busy`, and a
group is started atomically or not at all. Dropping a future after it has started
does not cancel the ramp. If an interrupt is delayed, only the latest due sample
for each motor is applied.

The RTC prefers a 32.768 kHz LSE crystal, falling back to the less accurate
internal LSI if LSE does not start. An already configured compatible RTC keeps
its clock source. An incompatible backup-domain configuration returns an error
instead of resetting the domain. The runtime exclusively uses the RTC wakeup
timer and backup register 31 to reclaim it after a software reset. At nominal LSE
frequency, its wakeup clock has about 61 microseconds
resolution; longer intervals are split as needed. Interrupt latency, oscillator
drift, PWM preload, and independently running TIM1/TIM4 counters affect actual
output timing. Motor writes in an interrupt are consecutive, not simultaneous.

The included fixed-slot runner supports up to five pinned tasks. Other executors
can poll the motor futures. The demo's existing non-ramp SysTick delays are
blocking, so other tasks run only when the demo yields during a ramp. Before a
direction change after braking, coast and allow at least one PWM period for zero
duty to latch; the demo allows 1 ms.

## Build and verify

```sh
cargo test --lib --target x86_64-unknown-linux-gnu
cargo build --release --target thumbv7em-none-eabihf
cargo run --release
```

The configured runner requires `probe-rs` and a connected ST-LINK. Before
connecting motor power, use a logic analyzer to verify LSE/LSI startup, PWM and
direction signals, RTC interrupts, ramp duration, and cross-motor skew. Verify
braking and direction changes at the pins; PWM preload means a register write
does not immediately change the physical output. Test with motors only after
confirming the wiring, power supply, and a suitable physical emergency stop.
