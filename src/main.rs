//! NUCLEO-H753ZI — TB6612FNG DC motor driver example
//!
//! Wiring (NUCLEO-H753ZI connectors → TB6612FNG):
//!
//!  All control pins are on CN7, rows 2-4 (easy to wire):
//!
//!  MCU pin │ CN7 pin │ TB6612FNG │ Notes
//!  ────────┼─────────┼───────────┼────────────────────────────────
//!  PA6     │  pin 7  │ STBY      │ Active-high enable
//!  PD15    │  pin 4  │ PWMA      │ TIM4_CH4 (AF2), 20 kHz PWM
//!  PD14    │  pin 6  │ AIN2      │ Direction bit 2
//!  PB5     │  pin 3  │ AIN1      │ Direction bit 1
//!  GND     │  pin 8  │ GND / VM- │ Adjacent to STBY pin
//!  +12 V   │ external│ VM        │ Motor supply (up to 15 V)
//!  +3.3 V  │ board   │ VCC       │ Logic supply
//!

#![no_std]
#![no_main]

use core::{future::Future, pin::Pin};
use cortex_m_rt::entry;
use embedded_hal::blocking::delay::DelayMs;
use hermes::{
    motor_driver::{Motor, Polarity},
    motor_runtime::{self, MotorHandle, Request},
    rtc_clock::RtcClock,
    runner,
};
use panic_halt as _;
use rtt_target::{rprintln, rtt_init_print};
use stm32h7xx_hal::{gpio, pac, pac::interrupt, prelude::*, pwm};

type Output = gpio::Output<gpio::PushPull>;
type FrontLeft = Motor<
    gpio::PB5<Output>,
    gpio::PD14<Output>,
    pwm::Pwm<pac::TIM4, { pwm::C4 }, pwm::ComplementaryImpossible>,
>;
type BackLeft = Motor<
    gpio::PA5<Output>,
    gpio::PB9<Output>,
    pwm::Pwm<pac::TIM4, { pwm::C3 }, pwm::ComplementaryImpossible>,
>;
type FrontRight = Motor<
    gpio::PE14<Output>,
    gpio::PE13<Output>,
    pwm::Pwm<pac::TIM1, { pwm::C2 }, pwm::ComplementaryDisabled>,
>;
type BackRight = Motor<
    gpio::PB6<Output>,
    gpio::PB7<Output>,
    pwm::Pwm<pac::TIM1, { pwm::C1 }, pwm::ComplementaryDisabled>,
>;

// ─────────────────────────────────────────────────────────────────────────────
// Entry point
// ─────────────────────────────────────────────────────────────────────────────

#[entry]
fn main() -> ! {
    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

    // Power configuration (required before touching RCC on H7)
    let pwr = dp.PWR.constrain();
    let mut pwrcfg = pwr.freeze();
    let backup = pwrcfg.backup().unwrap();

    // System clock: 400 MHz
    let rcc = dp.RCC.constrain();
    let ccdr = rcc.sys_ck(400.MHz()).freeze(pwrcfg, &dp.SYSCFG);

    // Split GPIO bank — all left motor pins are on GPIOB / CN7
    let gpiob = dp.GPIOB.split(ccdr.peripheral.GPIOB);
    // PB13 is held by the Ethernet PHY, so we'll use PD15 instead for AIN2 — it's adjacent to PD15 (PWMA) and PA6 (STBY) on CN7
    let gpioa = dp.GPIOA.split(ccdr.peripheral.GPIOA);

    // All right motor pins are on GPIOE / CN9 and GPIOD / CN10
    let gpioe = dp.GPIOE.split(ccdr.peripheral.GPIOE);
    let gpiod = dp.GPIOD.split(ccdr.peripheral.GPIOD);
    let gpiog = dp.GPIOG.split(ccdr.peripheral.GPIOG);

    // STBY: CN7 pin 7 — active-high enable
    let mut stby_left = gpioa.pa6.into_push_pull_output();
    stby_left.set_low();

    ///////////////////////////////////////////////////////////////////////////////////////////
    //                             Front Left Motor configuration
    ///////////////////////////////////////////////////////////////////////////////////////////

    // AIN1 (CN7 pin 3) / AIN2 (CN7 pin 6) — PB13 is RMII_TXD1, driven by on-board Ethernet PHY
    let ain1_left = gpiob.pb5.into_push_pull_output();
    let ain2_left = gpiod.pd14.into_push_pull_output();

    // PWMA: PD15 (CN7 pin 4) → TIM4_CH4 (AF2), 20 kHz
    let pwma_pin_left = gpiod.pd15.into_alternate::<2>();

    ///////////////////////////////////////////////////////////////////////////////////////////
    //                             Back Left Motor configuration
    ///////////////////////////////////////////////////////////////////////////////////////////

    // BIN1 (CN7 pin 13) / BIN2 (CN7 pin 19)
    let bin1_left = gpioa.pa5.into_push_pull_output();
    let bin2_left = gpiob.pb9.into_push_pull_output();

    // PWMB: PB8 (CN7 pin 14) → TIM4_CH3 (AF2), 20 kHz
    let pwmb_pin_left = gpiob.pb8.into_alternate::<2>();

    /////////////////////////////////////////////////////////////////////////////////////////////
    //                            Front Right Motor configuration
    /////////////////////////////////////////////////////////////////////////////////////////////

    let ain1_right = gpiob.pb6.into_push_pull_output();
    let ain2_right = gpiob.pb7.into_push_pull_output();

    let pwma_pin_right = gpioe.pe9.into_alternate::<1>();

    /////////////////////////////////////////////////////////////////////////////////////////////
    //                            Back Right Motor configuration
    /////////////////////////////////////////////////////////////////////////////////////////////

    let bin1_right = gpioe.pe13.into_push_pull_output();
    let bin2_right = gpioe.pe14.into_push_pull_output();

    // PE11 is TIM1_CH2 on AF1.
    let pwmb_pin_right = gpioe.pe11.into_alternate::<1>();

    let mut stby_right = gpiog.pg14.into_push_pull_output();
    stby_right.set_low();

    ////////////////////////////////////////////////////////////////////////////////////////////
    // Build PWM channels
    ////////////////////////////////////////////////////////////////////////////////////////////

    // Configure all TIM4 channels together because TIM4 has already been moved.
    let (pwmb_left, pwma_left) = dp.TIM4.pwm(
        (pwmb_pin_left, pwma_pin_left),
        20.kHz(),
        ccdr.peripheral.TIM4,
        &ccdr.clocks,
    );

    let (pwmb_right, pwma_right) = dp.TIM1.pwm(
        (pwmb_pin_right, pwma_pin_right),
        20.kHz(),
        ccdr.peripheral.TIM1,
        &ccdr.clocks,
    );

    // The interrupt-driven runtime retains exclusive ownership of these motors.
    let front_left_motor = cortex_m::singleton!(: FrontLeft = Motor::new(ain1_left, ain2_left, pwma_left, Polarity::Forward, 0.0)).unwrap();
    let back_left_motor = cortex_m::singleton!(: BackLeft = Motor::new(bin1_left, bin2_left, pwmb_left, Polarity::Forward, 0.0)).unwrap();
    let front_right_motor = cortex_m::singleton!(: FrontRight = Motor::new(bin2_right, bin1_right, pwmb_right, Polarity::Forward, 0.0)).unwrap();
    let back_right_motor = cortex_m::singleton!(: BackRight = Motor::new(ain1_right, ain2_right, pwma_right, Polarity::Forward, 0.0)).unwrap();

    let mut delay = cp.SYST.delay(ccdr.clocks);
    let clock = RtcClock::new(dp.RTC, dp.EXTI, backup, &mut delay).unwrap();
    rtt_init_print!();
    rprintln!("RTC source: {:?}", clock.source());
    motor_runtime::initialize(
        [
            front_left_motor,
            back_left_motor,
            front_right_motor,
            back_right_motor,
        ],
        clock,
    )
    .unwrap();

    stby_left.set_high();
    stby_right.set_high();
    delay.delay_ms(1u32);

    let mut control = core::pin::pin!(demo(delay));
    let mut background = core::pin::pin!(background_work());
    let mut tasks: [Option<Pin<&mut dyn Future<Output = ()>>>; 2] =
        [Some(control.as_mut()), Some(background.as_mut())];
    runner::run(&mut tasks)
}

#[interrupt]
fn RTC_WKUP() {
    // The runtime clears RTC/EXTI flags, updates due motors, and rearms the RTC.
    motor_runtime::on_rtc_wakeup();
}

async fn background_work() {
    rprintln!("Background task ran while the ramp was pending");
}

async fn demo<D: DelayMs<u32>>(mut delay: D) {
    let motors = [
        MotorHandle(0),
        MotorHandle(1),
        MotorHandle(2),
        MotorHandle(3),
    ];
    loop {
        rprintln!("Forward 70 % for 2 s");
        for motor in &motors {
            motor.set_polarity(Polarity::Forward).unwrap();
            motor.drive(70).unwrap();
        }
        delay.delay_ms(2_000u32);

        rprintln!("Short brake for 500 ms");
        for motor in &motors {
            motor.brake().unwrap();
        }
        delay.delay_ms(500u32);

        rprintln!("Reverse 60 % for 2 s");
        for motor in &motors {
            motor.coast().unwrap();
        }
        // Allow the 20 kHz PWM preload to latch zero before reversing direction.
        delay.delay_ms(1u32);
        for motor in &motors {
            motor.set_polarity(Polarity::Reverse).unwrap();
            motor.drive(60).unwrap();
        }
        delay.delay_ms(2_000u32);

        rprintln!("Short brake for 500 ms");
        for motor in &motors {
            motor.brake().unwrap();
        }
        delay.delay_ms(500u32);

        for motor in &motors {
            motor.coast().unwrap();
        }
        delay.delay_ms(1u32);
        for motor in &motors {
            motor.set_polarity(Polarity::Forward).unwrap();
        }

        rprintln!("Slowly accelerate forward to 100 % over 5 s");
        motor_runtime::smooth_drive_group(
            [Some(Request {
                target: 100.0,
                seconds: 5.0,
                samples: 50,
            }); 4],
        )
        .await
        .unwrap();
        rprintln!("Slowly decelerate to stop over 5 s");
        motor_runtime::smooth_drive_group(
            [Some(Request {
                target: 0.0,
                seconds: 5.0,
                samples: 50,
            }); 4],
        )
        .await
        .unwrap();

        delay.delay_ms(500u32);
    }
}
