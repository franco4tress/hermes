// ─────────────────────────────────────────────────────────────────────────────
// TB6612FNG single-channel abstraction
// ─────────────────────────────────────────────────────────────────────────────

use embedded_hal::{PwmPin, digital::v2::OutputPin};

/// Direction or output mode for one TB6612FNG motor channel.
pub enum Polarity {
    /// Motor spins forward (AIN1 high, AIN2 low)
    Forward,
    /// Motor spins in reverse (AIN1 low, AIN2 high)
    Reverse,
    /// Short brake (AIN1 high, AIN2 high)
    Brake,
    /// Coast/stop (AIN1 low, AIN2 low, PWM=0)
    Coast,
}

/// Owns the direction pins and PWM output for one TB6612FNG motor channel.
///
/// STBY must be driven high externally. Forward uses AIN1 high and AIN2 low;
/// reverse uses the opposite levels; brake drives both high; coast drives both
/// low with zero requested PWM. GPIO write errors are currently ignored.
pub struct Motor<AIN1, AIN2, PWM> {
    ain1: AIN1,
    ain2: AIN2,
    pwm: PWM,
    max_duty: u16,
    polarity: Polarity,
    throttle: f32,
}

impl<AIN1, AIN2, PWM> Motor<AIN1, AIN2, PWM>
where
    AIN1: OutputPin,
    AIN2: OutputPin,
    PWM: PwmPin<Duty = u16>,
{
    /// Set PWM to zero, enable it, then apply the requested mode and throttle.
    pub fn new(ain1: AIN1, ain2: AIN2, mut pwm: PWM, polarity: Polarity, throttle: f32) -> Self {
        let max_duty = pwm.get_max_duty();
        pwm.set_duty(0);
        pwm.enable();
        let mut motor = Motor {
            ain1,
            ain2,
            pwm,
            max_duty,
            polarity: Polarity::Coast,
            throttle: 0.0,
        };
        motor.set_polarity(polarity);
        motor.drive(throttle as u8);
        motor
    }

    /// Change direction or brake/coast mode.
    ///
    /// Leaving brake or coast writes zero PWM, but a preloaded timer may not
    /// apply that write until its next update. Allow it to latch before a
    /// direction change when motion safety requires it.
    pub fn set_polarity(&mut self, polarity: Polarity) {
        if matches!(self.polarity, Polarity::Brake | Polarity::Coast)
            && matches!(polarity, Polarity::Forward | Polarity::Reverse)
        {
            self.pwm.set_duty(0);
        }
        match polarity {
            Polarity::Forward => {
                let _ = self.ain1.set_high();
                let _ = self.ain2.set_low();
            }
            Polarity::Reverse => {
                let _ = self.ain1.set_low();
                let _ = self.ain2.set_high();
            }
            Polarity::Brake => {
                let _ = self.ain1.set_high();
                let _ = self.ain2.set_high();
            }
            Polarity::Coast => {
                let _ = self.ain1.set_low();
                let _ = self.ain2.set_low();
            }
        }
        self.polarity = polarity;
    }

    /// Set commanded PWM duty (0-100%) in the current direction or mode.
    ///
    /// Values above 100 are clamped. This does not measure motor speed.
    pub fn drive(&mut self, speed_pct: impl Into<u8>) {
        let speed_pct = speed_pct.into().min(100);
        let duty = (self.max_duty as u32 * speed_pct as u32 / 100) as u16;
        self.pwm.set_duty(duty);
        self.throttle = speed_pct as f32;
    }

    /// Select short braking and record zero throttle without changing PWM duty.
    ///
    /// Actual braking depends on the driver and the current PWM signal.
    pub fn brake(&mut self) {
        self.set_polarity(Polarity::Brake);
        self.throttle = 0.0;
    }

    /// Coast: outputs both low, spins freely (PWM=0).
    #[allow(dead_code)]
    pub fn coast(&mut self) {
        self.pwm.set_duty(0);
        self.set_polarity(Polarity::Coast);
        // NOTE: because coasting allows free spinning, throttle cannot be meaningfully tracked in this mode.
        // Throttle is 0 for simplicity, but rotary encoders or other feedback would be needed to track actual speed.
        self.throttle = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::{Motor, Polarity};
    use core::convert::Infallible;
    use embedded_hal::{PwmPin, digital::v2::OutputPin};

    struct Pin;

    impl OutputPin for Pin {
        type Error = Infallible;

        fn set_low(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }

        fn set_high(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    struct Pwm(u16);

    impl PwmPin for Pwm {
        type Duty = u16;

        fn disable(&mut self) {}
        fn enable(&mut self) {}
        fn get_duty(&self) -> Self::Duty {
            self.0
        }
        fn get_max_duty(&self) -> Self::Duty {
            1000
        }
        fn set_duty(&mut self, duty: Self::Duty) {
            self.0 = duty;
        }
    }

    #[test]
    fn drive_tracks_the_clamped_throttle() {
        let mut motor = Motor::new(Pin, Pin, Pwm(0), Polarity::Forward, 0.0);
        motor.drive(150u8);
        assert_eq!(motor.pwm.0, 1000);
        assert_eq!(motor.throttle, 100.0);
    }

    #[test]
    fn leaving_brake_writes_zero_pwm_duty() {
        let mut motor = Motor::new(Pin, Pin, Pwm(500), Polarity::Forward, 0.0);
        motor.drive(70u8);
        motor.brake();
        assert_eq!(motor.pwm.0, 700);
        motor.set_polarity(Polarity::Forward);
        assert_eq!(motor.pwm.0, 0);
    }
}
