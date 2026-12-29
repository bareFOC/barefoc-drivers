//! # comms::bridge — Motor State Register Bridge
//!
//! Maps between SimpleFOC registers ([`RegisterId`], [`RegisterValue`]) and
//! [`barefoc_core::motor::base::MotorConfig`].
//!
//! References upstream [`SimpleFOCRegisters.cpp`](source/Arduino-FOC-drivers/src/comms/SimpleFOCRegisters.cpp).

use barefoc_core::common::time::Clock;
use barefoc_core::math::{self, NOT_SET};
use barefoc_core::motor::base::MotorConfig;
use barefoc_core::motor::enums::{
    FOCModulationType, MotionControlType, TorqueControlType,
};
use barefoc_core::traits::sensor::Direction;

use super::registers::{RegisterError, RegisterId, RegisterValue};

/// Read the current value of a register from [`MotorConfig`].
///
/// Returns [`RegisterError::WriteOnly`] if `id` is a write-only register,
/// or [`RegisterError::InvalidPayload`] if the requested register cannot be read
/// from motor configuration.
pub fn read_register<C: Clock>(
    config: &MotorConfig<C>,
    id: RegisterId,
) -> Result<RegisterValue, RegisterError> {
    if id.is_write_only() {
        return Err(RegisterError::WriteOnly(id));
    }

    match id {
        RegisterId::Status => Ok(RegisterValue::U8(config.motor_status as u8)),
        RegisterId::Target => Ok(RegisterValue::Float(config.target)),
        RegisterId::Enable => Ok(RegisterValue::U8(config.enabled as u8)),
        RegisterId::ControlMode => Ok(RegisterValue::U8(config.controller as u8)),
        RegisterId::TorqueMode => Ok(RegisterValue::U8(config.torque_controller as u8)),
        RegisterId::ModulationMode => Ok(RegisterValue::U8(config.foc_modulation as u8)),

        RegisterId::Angle => Ok(RegisterValue::Float(config.shaft_angle)),
        RegisterId::Position => {
            let rotations = (config.shaft_angle / math::_2PI) as i32;
            let angle = libm::fmodf(config.shaft_angle, math::_2PI);
            Ok(RegisterValue::Position { rotations, angle })
        }
        RegisterId::Velocity => Ok(RegisterValue::Float(config.shaft_velocity)),
        RegisterId::SensorAngle => Ok(RegisterValue::Float(config.shaft_angle)),
        RegisterId::SensorMechanicalAngle => Ok(RegisterValue::Float(config.shaft_angle)),
        RegisterId::SensorVelocity => Ok(RegisterValue::Float(config.shaft_velocity)),
        RegisterId::SensorTimestamp => Ok(RegisterValue::U32(0)),

        RegisterId::VoltageQ => Ok(RegisterValue::Float(config.voltage.q)),
        RegisterId::VoltageD => Ok(RegisterValue::Float(config.voltage.d)),
        RegisterId::CurrentQ => Ok(RegisterValue::Float(config.current.q)),
        RegisterId::CurrentD => Ok(RegisterValue::Float(config.current.d)),
        RegisterId::CurrentA => Ok(RegisterValue::Float(0.0)),
        RegisterId::CurrentB => Ok(RegisterValue::Float(0.0)),
        RegisterId::CurrentC => Ok(RegisterValue::Float(0.0)),
        RegisterId::CurrentABC => Ok(RegisterValue::Float3([0.0, 0.0, 0.0])),
        RegisterId::CurrentDC => Ok(RegisterValue::Float(0.0)),

        RegisterId::VelPidP => Ok(RegisterValue::Float(config.PID_velocity.p())),
        RegisterId::VelPidI => Ok(RegisterValue::Float(config.PID_velocity.i())),
        RegisterId::VelPidD => Ok(RegisterValue::Float(config.PID_velocity.d())),
        RegisterId::VelPidLim => Ok(RegisterValue::Float(config.PID_velocity.limit())),
        RegisterId::VelPidRamp => Ok(RegisterValue::Float(config.PID_velocity.output_ramp())),
        RegisterId::VelLpfT => Ok(RegisterValue::Float(config.LPF_velocity.tf())),

        RegisterId::AngPidP => Ok(RegisterValue::Float(config.P_angle.p())),
        RegisterId::AngPidI => Ok(RegisterValue::Float(config.P_angle.i())),
        RegisterId::AngPidD => Ok(RegisterValue::Float(config.P_angle.d())),
        RegisterId::AngPidLim => Ok(RegisterValue::Float(config.P_angle.limit())),
        RegisterId::AngPidRamp => Ok(RegisterValue::Float(config.P_angle.output_ramp())),
        RegisterId::AngLpfT => Ok(RegisterValue::Float(config.LPF_angle.tf())),

        RegisterId::CurQPidP => Ok(RegisterValue::Float(config.PID_current_q.p())),
        RegisterId::CurQPidI => Ok(RegisterValue::Float(config.PID_current_q.i())),
        RegisterId::CurQPidD => Ok(RegisterValue::Float(config.PID_current_q.d())),
        RegisterId::CurQPidLim => Ok(RegisterValue::Float(config.PID_current_q.limit())),
        RegisterId::CurQPidRamp => Ok(RegisterValue::Float(config.PID_current_q.output_ramp())),
        RegisterId::CurQLpfT => Ok(RegisterValue::Float(config.LPF_current_q.tf())),

        RegisterId::CurDPidP => Ok(RegisterValue::Float(config.PID_current_d.p())),
        RegisterId::CurDPidI => Ok(RegisterValue::Float(config.PID_current_d.i())),
        RegisterId::CurDPidD => Ok(RegisterValue::Float(config.PID_current_d.d())),
        RegisterId::CurDPidLim => Ok(RegisterValue::Float(config.PID_current_d.limit())),
        RegisterId::CurDPidRamp => Ok(RegisterValue::Float(config.PID_current_d.output_ramp())),
        RegisterId::CurDLpfT => Ok(RegisterValue::Float(config.LPF_current_d.tf())),

        RegisterId::VoltageLimit => Ok(RegisterValue::Float(config.voltage_limit)),
        RegisterId::CurrentLimit => Ok(RegisterValue::Float(config.current_limit)),
        RegisterId::VelocityLimit => Ok(RegisterValue::Float(config.velocity_limit)),
        RegisterId::DriverVoltageLimit => Ok(RegisterValue::Float(0.0)),
        RegisterId::PwmFrequency => Ok(RegisterValue::U32(0)),
        RegisterId::DriverVoltagePsu => Ok(RegisterValue::Float(0.0)),
        RegisterId::VoltageSensorAlign => Ok(RegisterValue::Float(config.voltage_sensor_align)),
        RegisterId::MotionDownsample => Ok(RegisterValue::U8(config.motion_downsample as u8)),

        RegisterId::ZeroElectricAngle => Ok(RegisterValue::Float(config.zero_electric_angle)),
        RegisterId::SensorDirection => Ok(RegisterValue::U8(config.sensor_direction as i8 as u8)),
        RegisterId::ZeroOffset => Ok(RegisterValue::Float(config.sensor_offset)),
        RegisterId::PolePairs => Ok(RegisterValue::U8(config.pole_pairs as u8)),
        RegisterId::PhaseResistance => Ok(RegisterValue::Float(config.phase_resistance)),
        RegisterId::KV => Ok(RegisterValue::Float(config.KV_rating)),
        RegisterId::Inductance => Ok(RegisterValue::Float(config.phase_inductance)),

        RegisterId::CurAGain
        | RegisterId::CurBGain
        | RegisterId::CurCGain
        | RegisterId::CurAOffset
        | RegisterId::CurBOffset
        | RegisterId::CurCOffset => Ok(RegisterValue::Float(0.0)),

        RegisterId::MotorSelect => Ok(RegisterValue::U8(0)),
        RegisterId::NumMotors => Ok(RegisterValue::U8(1)),
        RegisterId::SysTime => Ok(RegisterValue::U32(0)),

        _ => Err(RegisterError::InvalidPayload),
    }
}

/// Write a register value into [`MotorConfig`].
///
/// Enforces read-only validation: returns [`RegisterError::ReadOnly`] if `id` is read-only,
/// leaving `config` unmodified.
pub fn write_register<C: Clock>(
    config: &mut MotorConfig<C>,
    id: RegisterId,
    value: RegisterValue,
) -> Result<(), RegisterError> {
    if id.is_read_only() {
        return Err(RegisterError::ReadOnly(id));
    }

    match (id, value) {
        (RegisterId::EnableAll, RegisterValue::U8(val)) => {
            config.enabled = if val > 0 { 1 } else { 0 };
            Ok(())
        }
        (RegisterId::Enable, RegisterValue::U8(val)) => {
            config.enabled = if val > 0 { 1 } else { 0 };
            Ok(())
        }
        (RegisterId::ModulationMode, RegisterValue::U8(val)) => {
            config.foc_modulation =
                FOCModulationType::try_from(val).map_err(|_| RegisterError::InvalidPayload)?;
            Ok(())
        }
        (RegisterId::TorqueMode, RegisterValue::U8(val)) => {
            config.torque_controller =
                TorqueControlType::try_from(val).map_err(|_| RegisterError::InvalidPayload)?;
            Ok(())
        }
        (RegisterId::ControlMode, RegisterValue::U8(val)) => {
            config.controller =
                MotionControlType::try_from(val).map_err(|_| RegisterError::InvalidPayload)?;
            Ok(())
        }
        (RegisterId::Target, RegisterValue::Float(val)) => {
            config.target = val;
            Ok(())
        }

        (RegisterId::VelPidP, RegisterValue::Float(val)) => {
            config.PID_velocity.set_p(val);
            Ok(())
        }
        (RegisterId::VelPidI, RegisterValue::Float(val)) => {
            config.PID_velocity.set_i(val);
            Ok(())
        }
        (RegisterId::VelPidD, RegisterValue::Float(val)) => {
            config.PID_velocity.set_d(val);
            Ok(())
        }
        (RegisterId::VelPidLim, RegisterValue::Float(val)) => {
            config.PID_velocity.set_limit(val);
            Ok(())
        }
        (RegisterId::VelPidRamp, RegisterValue::Float(val)) => {
            config.PID_velocity.set_output_ramp(val);
            Ok(())
        }
        (RegisterId::VelLpfT, RegisterValue::Float(val)) => {
            config.LPF_velocity.set_tf(val);
            Ok(())
        }

        (RegisterId::AngPidP, RegisterValue::Float(val)) => {
            config.P_angle.set_p(val);
            Ok(())
        }
        (RegisterId::AngPidI, RegisterValue::Float(val)) => {
            config.P_angle.set_i(val);
            Ok(())
        }
        (RegisterId::AngPidD, RegisterValue::Float(val)) => {
            config.P_angle.set_d(val);
            Ok(())
        }
        (RegisterId::AngPidLim, RegisterValue::Float(val)) => {
            config.P_angle.set_limit(val);
            Ok(())
        }
        (RegisterId::AngPidRamp, RegisterValue::Float(val)) => {
            config.P_angle.set_output_ramp(val);
            Ok(())
        }
        (RegisterId::AngLpfT, RegisterValue::Float(val)) => {
            config.LPF_angle.set_tf(val);
            Ok(())
        }

        (RegisterId::CurQPidP, RegisterValue::Float(val)) => {
            config.PID_current_q.set_p(val);
            Ok(())
        }
        (RegisterId::CurQPidI, RegisterValue::Float(val)) => {
            config.PID_current_q.set_i(val);
            Ok(())
        }
        (RegisterId::CurQPidD, RegisterValue::Float(val)) => {
            config.PID_current_q.set_d(val);
            Ok(())
        }
        (RegisterId::CurQPidLim, RegisterValue::Float(val)) => {
            config.PID_current_q.set_limit(val);
            Ok(())
        }
        (RegisterId::CurQPidRamp, RegisterValue::Float(val)) => {
            config.PID_current_q.set_output_ramp(val);
            Ok(())
        }
        (RegisterId::CurQLpfT, RegisterValue::Float(val)) => {
            config.LPF_current_q.set_tf(val);
            Ok(())
        }

        (RegisterId::CurDPidP, RegisterValue::Float(val)) => {
            config.PID_current_d.set_p(val);
            Ok(())
        }
        (RegisterId::CurDPidI, RegisterValue::Float(val)) => {
            config.PID_current_d.set_i(val);
            Ok(())
        }
        (RegisterId::CurDPidD, RegisterValue::Float(val)) => {
            config.PID_current_d.set_d(val);
            Ok(())
        }
        (RegisterId::CurDPidLim, RegisterValue::Float(val)) => {
            config.PID_current_d.set_limit(val);
            Ok(())
        }
        (RegisterId::CurDPidRamp, RegisterValue::Float(val)) => {
            config.PID_current_d.set_output_ramp(val);
            Ok(())
        }
        (RegisterId::CurDLpfT, RegisterValue::Float(val)) => {
            config.LPF_current_d.set_tf(val);
            Ok(())
        }

        (RegisterId::VoltageLimit, RegisterValue::Float(val)) => {
            config.voltage_limit = val;
            if config.phase_resistance == NOT_SET {
                config.PID_velocity.set_limit(val);
            }
            Ok(())
        }
        (RegisterId::CurrentLimit, RegisterValue::Float(val)) => {
            config.current_limit = val;
            if config.phase_resistance != NOT_SET {
                config.PID_velocity.set_limit(val);
            }
            Ok(())
        }
        (RegisterId::VelocityLimit, RegisterValue::Float(val)) => {
            config.velocity_limit = val;
            Ok(())
        }
        (RegisterId::MotionDownsample, RegisterValue::U8(val)) => {
            config.motion_downsample = val as u32;
            Ok(())
        }
        (RegisterId::MotionDownsample, RegisterValue::U32(val)) => {
            config.motion_downsample = val;
            Ok(())
        }
        (RegisterId::VoltageSensorAlign, RegisterValue::Float(val)) => {
            config.voltage_sensor_align = val;
            Ok(())
        }
        (RegisterId::ZeroElectricAngle, RegisterValue::Float(val)) => {
            config.zero_electric_angle = val;
            Ok(())
        }
        (RegisterId::SensorDirection, RegisterValue::U8(val)) => {
            config.sensor_direction =
                Direction::try_from(val).map_err(|_| RegisterError::InvalidPayload)?;
            Ok(())
        }
        (RegisterId::ZeroOffset, RegisterValue::Float(val)) => {
            config.sensor_offset = val;
            Ok(())
        }
        (RegisterId::PolePairs, RegisterValue::U8(val)) => {
            config.pole_pairs = val as i32;
            Ok(())
        }
        (RegisterId::PolePairs, RegisterValue::U32(val)) => {
            config.pole_pairs = val as i32;
            Ok(())
        }
        (RegisterId::PolePairs, RegisterValue::I32(val)) => {
            config.pole_pairs = val;
            Ok(())
        }
        (RegisterId::PhaseResistance, RegisterValue::Float(val)) => {
            config.phase_resistance = val;
            Ok(())
        }
        (RegisterId::KV, RegisterValue::Float(val)) => {
            config.KV_rating = val;
            Ok(())
        }
        (RegisterId::Inductance, RegisterValue::Float(val)) => {
            config.phase_inductance = val;
            Ok(())
        }
        (RegisterId::MotorSelect, RegisterValue::U8(_)) => Ok(()),

        _ => Err(RegisterError::InvalidPayload),
    }
}

// ---------------------------------------------------------------------------
// Unit tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use barefoc_core::motor::base::NullClock;
    use barefoc_core::motor::enums::FOCMotorStatus;

    #[test]
    fn test_read_motor_config() {
        let clock = NullClock;
        let mut config = MotorConfig::new(&clock);
        config.voltage_limit = 12.0;
        config.target = 25.5;
        config.motor_status = FOCMotorStatus::motor_ready;
        config.shaft_angle = 1.23;

        // VoltageLimit
        assert_eq!(
            read_register(&config, RegisterId::VoltageLimit),
            Ok(RegisterValue::Float(12.0))
        );

        // Target
        assert_eq!(
            read_register(&config, RegisterId::Target),
            Ok(RegisterValue::Float(25.5))
        );

        // Status
        assert_eq!(
            read_register(&config, RegisterId::Status),
            Ok(RegisterValue::U8(FOCMotorStatus::motor_ready as u8))
        );

        // Angle
        assert_eq!(
            read_register(&config, RegisterId::Angle),
            Ok(RegisterValue::Float(1.23))
        );

        // Write-only registers reject read
        assert_eq!(
            read_register(&config, RegisterId::EnableAll),
            Err(RegisterError::WriteOnly(RegisterId::EnableAll))
        );
    }

    #[test]
    fn test_write_motor_config() {
        let clock = NullClock;
        let mut config = MotorConfig::new(&clock);

        // Target
        assert_eq!(
            write_register(&mut config, RegisterId::Target, RegisterValue::Float(20.0)),
            Ok(())
        );
        assert_eq!(config.target, 20.0);

        // VoltageLimit
        assert_eq!(
            write_register(
                &mut config,
                RegisterId::VoltageLimit,
                RegisterValue::Float(15.0)
            ),
            Ok(())
        );
        assert_eq!(config.voltage_limit, 15.0);

        // Enable
        assert_eq!(
            write_register(&mut config, RegisterId::Enable, RegisterValue::U8(1)),
            Ok(())
        );
        assert_eq!(config.enabled, 1);

        // ControlMode
        assert_eq!(
            write_register(
                &mut config,
                RegisterId::ControlMode,
                RegisterValue::U8(MotionControlType::velocity as u8)
            ),
            Ok(())
        );
        assert_eq!(config.controller, MotionControlType::velocity);

        // VelPidP
        assert_eq!(
            write_register(&mut config, RegisterId::VelPidP, RegisterValue::Float(0.5)),
            Ok(())
        );
        assert_eq!(config.PID_velocity.p(), 0.5);

        // Pole pairs
        assert_eq!(
            write_register(&mut config, RegisterId::PolePairs, RegisterValue::U8(7)),
            Ok(())
        );
        assert_eq!(config.pole_pairs, 7);
    }

    #[test]
    fn test_write_read_only_rejection() {
        let clock = NullClock;
        let mut config = MotorConfig::new(&clock);
        config.shaft_angle = 1.0;

        // Writing to read-only Angle
        assert_eq!(
            write_register(&mut config, RegisterId::Angle, RegisterValue::Float(5.0)),
            Err(RegisterError::ReadOnly(RegisterId::Angle))
        );
        // Ensure state wasn't mutated
        assert_eq!(config.shaft_angle, 1.0);

        // Writing to read-only Status
        assert_eq!(
            write_register(&mut config, RegisterId::Status, RegisterValue::U8(4)),
            Err(RegisterError::ReadOnly(RegisterId::Status))
        );

        // Writing to read-only VoltageQ
        assert_eq!(
            write_register(
                &mut config,
                RegisterId::VoltageQ,
                RegisterValue::Float(12.0)
            ),
            Err(RegisterError::ReadOnly(RegisterId::VoltageQ))
        );
    }

    #[test]
    fn test_write_invalid_payload() {
        let clock = NullClock;
        let mut config = MotorConfig::new(&clock);

        // Target expects Float, passing U8
        assert_eq!(
            write_register(&mut config, RegisterId::Target, RegisterValue::U8(5)),
            Err(RegisterError::InvalidPayload)
        );

        // ModulationMode invalid enum index (e.g. 99)
        assert_eq!(
            write_register(&mut config, RegisterId::ModulationMode, RegisterValue::U8(99)),
            Err(RegisterError::InvalidPayload)
        );
    }

    #[cfg(feature = "kinematics")]
    #[test]
    fn test_write_servo_register_enable_all() {
        let mut s = barefoc_core::kinematics::SharedServoState::new_with_defaults(
            barefoc_core::kinematics::SharedServoDefaults::default(),
        );
        assert!(!s.enabled);
        assert!(write_servo_register(&mut s, RegisterId::EnableAll, RegisterValue::U8(1)).is_ok());
        assert!(s.enabled);
        assert!(write_servo_register(&mut s, RegisterId::EnableAll, RegisterValue::U8(0)).is_ok());
        assert!(!s.enabled);
    }
}

/// Trait exposing register-level read/write for any SimpleFOC object.
pub trait RegisterBridge {
    /// Read a register value.
    fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, RegisterError>;
    /// Write a register value.
    fn write_reg(&mut self, id: RegisterId, val: RegisterValue) -> Result<(), RegisterError>;
}

impl<C: barefoc_core::common::time::Clock> RegisterBridge for MotorConfig<C> {
    fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, RegisterError> {
        read_register(self, id)
    }
    fn write_reg(&mut self, id: RegisterId, val: RegisterValue) -> Result<(), RegisterError> {
        write_register(self, id, val)
    }
}

// ---------------------------------------------------------------------------
// RegisterBridge impls for the concrete motor types (task 1.4)
// ---------------------------------------------------------------------------

use barefoc_core::motor::base::FOCMotor;
use barefoc_core::motor::bldc::BLDCMotor;
use barefoc_core::motor::stepper::StepperMotor;
use barefoc_core::motor::hybrid_stepper::HybridStepperMotor;
use barefoc_core::traits::driver::{BLDCDriver, StepperDriver};

macro_rules! motor_register_bridge {
    ($MotorType:ident, $DriverBound:ident) => {
        impl<'clk, S, D, CS, C> RegisterBridge for $MotorType<'clk, S, D, CS, C>
        where
            S: barefoc_core::traits::sensor::Sensor<C>,
            D: $DriverBound,
            CS: barefoc_core::traits::current_sense::CurrentSense,
            C: barefoc_core::common::time::Clock,
        {
            fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, RegisterError> {
                match id {
                    RegisterId::DriverVoltageLimit => Ok(RegisterValue::Float(
                        self.driver().map(|d| d.params().voltage_limit).unwrap_or(0.0),
                    )),
                    RegisterId::PwmFrequency => Ok(RegisterValue::U32(
                        self.driver().map(|d| d.params().pwm_frequency).unwrap_or(0),
                    )),
                    RegisterId::DriverVoltagePsu => Ok(RegisterValue::Float(
                        self.driver().map(|d| d.params().voltage_power_supply).unwrap_or(0.0),
                    )),
                    RegisterId::CurAGain => Ok(RegisterValue::Float(
                        self.current_sense().map(|cs| cs.base().gain_a).unwrap_or(0.0),
                    )),
                    RegisterId::CurBGain => Ok(RegisterValue::Float(
                        self.current_sense().map(|cs| cs.base().gain_b).unwrap_or(0.0),
                    )),
                    RegisterId::CurCGain => Ok(RegisterValue::Float(
                        self.current_sense().map(|cs| cs.base().gain_c).unwrap_or(0.0),
                    )),
                    RegisterId::CurAOffset => Ok(RegisterValue::Float(
                        self.current_sense().map(|cs| cs.base().offset_ia).unwrap_or(0.0),
                    )),
                    RegisterId::CurBOffset => Ok(RegisterValue::Float(
                        self.current_sense().map(|cs| cs.base().offset_ib).unwrap_or(0.0),
                    )),
                    RegisterId::CurCOffset => Ok(RegisterValue::Float(
                        self.current_sense().map(|cs| cs.base().offset_ic).unwrap_or(0.0),
                    )),
                    _ => read_register(self.cfg(), id),
                }
            }

            fn write_reg(&mut self, id: RegisterId, value: RegisterValue) -> Result<(), RegisterError> {
                match id {
                    RegisterId::DriverVoltageLimit => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(d) = self.driver_mut() {
                                d.params_mut().voltage_limit = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::PwmFrequency => {
                        if let RegisterValue::U32(v) = value {
                            if let Some(d) = self.driver_mut() {
                                d.params_mut().pwm_frequency = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::DriverVoltagePsu => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(d) = self.driver_mut() {
                                d.params_mut().voltage_power_supply = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::CurAGain => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(cs) = self.current_sense_mut() {
                                cs.base_mut().gain_a = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::CurBGain => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(cs) = self.current_sense_mut() {
                                cs.base_mut().gain_b = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::CurCGain => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(cs) = self.current_sense_mut() {
                                cs.base_mut().gain_c = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::CurAOffset => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(cs) = self.current_sense_mut() {
                                cs.base_mut().offset_ia = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::CurBOffset => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(cs) = self.current_sense_mut() {
                                cs.base_mut().offset_ib = v;
                            }
                        }
                        Ok(())
                    }
                    RegisterId::CurCOffset => {
                        if let RegisterValue::Float(v) = value {
                            if let Some(cs) = self.current_sense_mut() {
                                cs.base_mut().offset_ic = v;
                            }
                        }
                        Ok(())
                    }
                    _ => write_register(self.cfg_mut(), id, value),
                }
            }
        }
    };
}

motor_register_bridge!(BLDCMotor, BLDCDriver);
motor_register_bridge!(StepperMotor, StepperDriver);
motor_register_bridge!(HybridStepperMotor, BLDCDriver);

/// Read a per-axis [`SharedServoState`] register by [`RegisterId`].
#[cfg(feature = "kinematics")]
pub fn read_servo_register(
    s: &barefoc_core::kinematics::SharedServoState,
    id: RegisterId,
) -> Result<RegisterValue, RegisterError> {
    match id {
        RegisterId::Status => Ok(RegisterValue::U8(s.status)),
        RegisterId::Target => Ok(RegisterValue::Float(s.target)),
        RegisterId::Enable => Ok(RegisterValue::U8(if s.enabled { 1 } else { 0 })),
        RegisterId::ControlMode => Ok(RegisterValue::U8(s.controller_mode)),
        RegisterId::Angle | RegisterId::SensorAngle => Ok(RegisterValue::Float(s.current_angle)),
        RegisterId::Velocity | RegisterId::SensorVelocity => {
            Ok(RegisterValue::Float(s.current_velocity))
        }
        RegisterId::CurrentQ | RegisterId::CurrentDC | RegisterId::CurrentA => {
            Ok(RegisterValue::Float(s.current_ma))
        }
        RegisterId::AngPidP => Ok(RegisterValue::Float(s.p_angle)),
        RegisterId::VelPidP => Ok(RegisterValue::Float(s.pid_vel_p)),
        RegisterId::VelPidI => Ok(RegisterValue::Float(s.pid_vel_i)),
        RegisterId::VelPidD => Ok(RegisterValue::Float(s.pid_vel_d)),
        RegisterId::VoltageLimit => Ok(RegisterValue::Float(s.voltage_limit)),
        RegisterId::CurrentLimit => Ok(RegisterValue::Float(s.current_limit)),
        RegisterId::VelocityLimit => Ok(RegisterValue::Float(s.velocity_limit)),
        RegisterId::MinPositionLimit => Ok(RegisterValue::Float(s.min_position_limit)),
        RegisterId::MaxPositionLimit => Ok(RegisterValue::Float(s.max_position_limit)),
        RegisterId::ZeroOffset => Ok(RegisterValue::Float(s.zero_offset)),
        RegisterId::StallTimeoutMs => Ok(RegisterValue::U32(s.stall_timeout_ms)),
        RegisterId::HardwareErrorStatus => Ok(RegisterValue::U16(s.hardware_error_status)),
        RegisterId::PresentBusVoltage => Ok(RegisterValue::Float(s.bus_voltage)),
        RegisterId::PresentTemperature => Ok(RegisterValue::Float(s.temperature_c)),
        RegisterId::CalibCommand => Ok(RegisterValue::U8(s.calib_cmd)),
        RegisterId::SensorBusFreqHz => Ok(RegisterValue::U32(s.sensor_bus_freq_hz)),
        RegisterId::SensorRange => Ok(RegisterValue::U8(s.sensor_range)),
        RegisterId::SensorAveraging => Ok(RegisterValue::U8(s.sensor_averaging)),
        RegisterId::SensorCrcEnable => Ok(RegisterValue::U8(s.sensor_crc_enable)),
        RegisterId::SensorFaultStatus => Ok(RegisterValue::U8(s.sensor_fault_status)),
        RegisterId::SensorTempco => Ok(RegisterValue::U8(s.sensor_tempco)),
        RegisterId::SensorReadMode => Ok(RegisterValue::U8(s.sensor_read_mode)),
        RegisterId::SensorGainChannel => Ok(RegisterValue::U8(s.sensor_gain_channel)),
        RegisterId::SensorGain => Ok(RegisterValue::U8(s.sensor_gain)),
        RegisterId::SensorOffset1 => Ok(RegisterValue::U8(s.sensor_offset_1 as u8)),
        RegisterId::SensorOffset2 => Ok(RegisterValue::U8(s.sensor_offset_2 as u8)),
        RegisterId::SensorDirection => Ok(RegisterValue::U8(s.sensor_direction as u8)),
        _ => Err(RegisterError::InvalidPayload),
    }
}

/// Write a per-axis [`SharedServoState`] register by [`RegisterId`].
#[cfg(feature = "kinematics")]
pub fn write_servo_register(
    s: &mut barefoc_core::kinematics::SharedServoState,
    id: RegisterId,
    value: RegisterValue,
) -> Result<(), RegisterError> {
    match (id, value) {
        (RegisterId::Target, RegisterValue::Float(v)) => s.target = v,
        (RegisterId::EnableAll, RegisterValue::U8(v)) => s.enabled = v > 0,
        (RegisterId::Enable, RegisterValue::U8(v)) => s.enabled = v > 0,
        (RegisterId::ControlMode, RegisterValue::U8(v)) => s.controller_mode = v,
        (RegisterId::AngPidP, RegisterValue::Float(v)) => s.p_angle = v,
        (RegisterId::VelPidP, RegisterValue::Float(v)) => s.pid_vel_p = v,
        (RegisterId::VelPidI, RegisterValue::Float(v)) => s.pid_vel_i = v,
        (RegisterId::VelPidD, RegisterValue::Float(v)) => s.pid_vel_d = v,
        (RegisterId::VoltageLimit, RegisterValue::Float(v)) => s.voltage_limit = v,
        (RegisterId::CurrentLimit, RegisterValue::Float(v)) => s.current_limit = v,
        (RegisterId::VelocityLimit, RegisterValue::Float(v)) => s.velocity_limit = v,
        (RegisterId::MinPositionLimit, RegisterValue::Float(v)) => s.min_position_limit = v,
        (RegisterId::MaxPositionLimit, RegisterValue::Float(v)) => s.max_position_limit = v,
        (RegisterId::ZeroOffset, RegisterValue::Float(v)) => {
            if v.is_finite() {
                s.zero_offset = v;
            }
        }
        (RegisterId::StallTimeoutMs, RegisterValue::U32(v)) => s.stall_timeout_ms = v,
        (RegisterId::CalibCommand, RegisterValue::U8(v)) => s.calib_cmd = v,
        (RegisterId::SensorBusFreqHz, RegisterValue::U32(v)) => s.sensor_bus_freq_hz = v,
        (RegisterId::SensorRange, RegisterValue::U8(v)) => s.sensor_range = v,
        (RegisterId::SensorAveraging, RegisterValue::U8(v)) => s.sensor_averaging = v,
        (RegisterId::SensorCrcEnable, RegisterValue::U8(v)) => s.sensor_crc_enable = v,
        (RegisterId::SensorTempco, RegisterValue::U8(v)) => s.sensor_tempco = v,
        (RegisterId::SensorReadMode, RegisterValue::U8(v)) => s.sensor_read_mode = v,
        (RegisterId::SensorGainChannel, RegisterValue::U8(v)) => s.sensor_gain_channel = v,
        (RegisterId::SensorGain, RegisterValue::U8(v)) => s.sensor_gain = v,
        (RegisterId::SensorOffset1, RegisterValue::U8(v)) => s.sensor_offset_1 = v as i8,
        (RegisterId::SensorOffset2, RegisterValue::U8(v)) => s.sensor_offset_2 = v as i8,
        (RegisterId::SensorDirection, RegisterValue::U8(v)) => match v as i8 {
            1 => s.sensor_direction = 1,
            -1 => s.sensor_direction = -1,
            _ => return Err(RegisterError::InvalidPayload),
        },
        _ => return Err(RegisterError::InvalidPayload),
    }
    Ok(())
}

#[cfg(feature = "kinematics")]
impl RegisterBridge for barefoc_core::kinematics::SharedServoState {
    fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, RegisterError> {
        read_servo_register(self, id)
    }

    fn write_reg(&mut self, id: RegisterId, val: RegisterValue) -> Result<(), RegisterError> {
        write_servo_register(self, id, val)
    }
}

/// Read a runner-level kinematics / outer-loop / boundary / LUT / sensor-proxy / mag
/// register from [`barefoc_core::kinematics::DcRunnerState`].
#[cfg(feature = "kinematics")]
pub fn read_runner_register<const N: usize, const S: usize, const LUT: usize>(
    s: &barefoc_core::kinematics::DcRunnerState<N, S, barefoc_core::kinematics::KinematicsConfig<LUT>>,
    id: RegisterId,
) -> Result<RegisterValue, RegisterError> {
    match id {
        RegisterId::TransmissionType => Ok(RegisterValue::U8(s.kin.transmission_type)),
        RegisterId::GearRatio => Ok(RegisterValue::Float(s.kin.gear_ratio)),
        RegisterId::BacklashDelta => Ok(RegisterValue::Float(s.kin.backlash_delta)),
        RegisterId::OmegaThresh => Ok(RegisterValue::Float(s.kin.omega_thresh)),
        RegisterId::TorsionalStiffness => Ok(RegisterValue::Float(s.kin.torsional_stiffness)),
        RegisterId::JointOffsetAlpha => Ok(RegisterValue::Float(s.kin.joint_offset_alpha)),
        RegisterId::JointOffsetBeta => Ok(RegisterValue::Float(s.kin.joint_offset_beta)),
        RegisterId::JointTargetAlpha => Ok(RegisterValue::Float(
            s.joint_targets.first().copied().unwrap_or(0.0) - s.kin.joint_offset_alpha,
        )),
        RegisterId::JointTargetBeta => Ok(RegisterValue::Float(
            s.joint_targets.get(1).copied().unwrap_or(0.0) - s.kin.joint_offset_beta,
        )),
        RegisterId::JointAngleAlpha => Ok(RegisterValue::Float(
            s.joint_angles.first().copied().unwrap_or(0.0) - s.kin.joint_offset_alpha,
        )),
        RegisterId::JointAngleBeta => Ok(RegisterValue::Float(
            s.joint_angles.get(1).copied().unwrap_or(0.0) - s.kin.joint_offset_beta,
        )),
        RegisterId::JointVelocityAlpha => {
            Ok(RegisterValue::Float(s.joint_velocities.first().copied().unwrap_or(0.0)))
        }
        RegisterId::JointVelocityBeta => {
            Ok(RegisterValue::Float(s.joint_velocities.get(1).copied().unwrap_or(0.0)))
        }
        RegisterId::OuterDownsample => Ok(RegisterValue::U8(s.kin.outer_downsample)),
        RegisterId::OuterPidAlpha_P => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[0])),
        RegisterId::OuterPidAlpha_I => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[1])),
        RegisterId::OuterPidAlpha_D => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[2])),
        RegisterId::OuterPidAlpha_Lim => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[3])),
        RegisterId::OuterPidAlpha_Ramp => Ok(RegisterValue::Float(s.kin.outer_pid_alpha[4])),
        RegisterId::OuterPidBeta_P => Ok(RegisterValue::Float(s.kin.outer_pid_beta[0])),
        RegisterId::OuterPidBeta_I => Ok(RegisterValue::Float(s.kin.outer_pid_beta[1])),
        RegisterId::OuterPidBeta_D => Ok(RegisterValue::Float(s.kin.outer_pid_beta[2])),
        RegisterId::OuterPidBeta_Lim => Ok(RegisterValue::Float(s.kin.outer_pid_beta[3])),
        RegisterId::OuterPidBeta_Ramp => Ok(RegisterValue::Float(s.kin.outer_pid_beta[4])),
        RegisterId::BoundaryEnabled => {
            Ok(RegisterValue::U8(if s.kin.boundary_enabled { 1 } else { 0 }))
        }
        RegisterId::HomingMode => Ok(RegisterValue::U8(s.kin.homing_mode)),
        RegisterId::BoundaryCenterAlpha => Ok(RegisterValue::Float(s.kin.boundary_center[0])),
        RegisterId::BoundaryCenterBeta => Ok(RegisterValue::Float(s.kin.boundary_center[1])),
        RegisterId::BoundaryMargin => Ok(RegisterValue::Float(s.kin.boundary_margin)),
        RegisterId::BoundaryRayIndex => Ok(RegisterValue::U8(s.boundary_ray_index)),
        RegisterId::BoundaryRayRadius => {
            let idx = (s.boundary_ray_index as usize).min(LUT.saturating_sub(1));
            Ok(RegisterValue::Float(s.kin.boundary_r_max[idx]))
        }
        RegisterId::Calib2DRayProgress => Ok(RegisterValue::U8(s.calib_2d_progress)),
        RegisterId::AdrcAlphaOmegaC => Ok(RegisterValue::Float(s.kin.adrc_alpha[0])),
        RegisterId::AdrcAlphaOmegaO => Ok(RegisterValue::Float(s.kin.adrc_alpha[1])),
        RegisterId::AdrcAlphaB0 => Ok(RegisterValue::Float(s.kin.adrc_alpha[2])),
        RegisterId::AdrcAlphaLim => Ok(RegisterValue::Float(s.kin.adrc_alpha[3])),
        RegisterId::AdrcBetaOmegaC => Ok(RegisterValue::Float(s.kin.adrc_beta[0])),
        RegisterId::AdrcBetaOmegaO => Ok(RegisterValue::Float(s.kin.adrc_beta[1])),
        RegisterId::AdrcBetaB0 => Ok(RegisterValue::Float(s.kin.adrc_beta[2])),
        RegisterId::AdrcBetaLim => Ok(RegisterValue::Float(s.kin.adrc_beta[3])),
        RegisterId::OuterControllerAlpha => Ok(RegisterValue::U8(s.kin.outer_controller_alpha)),
        RegisterId::OuterControllerBeta => Ok(RegisterValue::U8(s.kin.outer_controller_beta)),
        RegisterId::DiffMatrix_T11 => Ok(RegisterValue::Float(s.kin.diff_matrix[0])),
        RegisterId::DiffMatrix_T12 => Ok(RegisterValue::Float(s.kin.diff_matrix[1])),
        RegisterId::DiffMatrix_T21 => Ok(RegisterValue::Float(s.kin.diff_matrix[2])),
        RegisterId::DiffMatrix_T22 => Ok(RegisterValue::Float(s.kin.diff_matrix[3])),
        RegisterId::LinkageL1 => Ok(RegisterValue::Float(s.kin.linkage_lengths[0])),
        RegisterId::LinkageL2_L4 => Ok(RegisterValue::Float3([
            s.kin.linkage_lengths[1],
            s.kin.linkage_lengths[2],
            s.kin.linkage_lengths[3],
        ])),
        RegisterId::LutMotMin => Ok(RegisterValue::Float(s.kin.lut_mot_min)),
        RegisterId::LutMotMax => Ok(RegisterValue::Float(s.kin.lut_mot_max)),
        RegisterId::LutPoints => Ok(RegisterValue::U16(s.kin.lut_points)),
        RegisterId::LutPointIndex => Ok(RegisterValue::U16(s.lut_point_index)),
        RegisterId::LutPointValue => {
            let idx = (s.lut_point_index as usize).min(LUT.saturating_sub(1));
            Ok(RegisterValue::Float(s.kin.lut_table[idx]))
        }
        RegisterId::LutStatus => Ok(RegisterValue::U8(0)),
        RegisterId::SensorProxyBus => Ok(RegisterValue::U8(s.sensor_proxy.bus)),
        RegisterId::SensorProxyTarget => Ok(RegisterValue::U8(s.sensor_proxy.target)),
        RegisterId::SensorProxyTxLen => Ok(RegisterValue::U8(s.sensor_proxy.tx_len)),
        RegisterId::SensorProxyRxLen => Ok(RegisterValue::U8(s.sensor_proxy.rx_len)),
        RegisterId::SensorProxyData => Ok(RegisterValue::Bytes16(s.sensor_proxy.data)),
        RegisterId::SensorProxyCmd => Ok(RegisterValue::U8(s.sensor_proxy.cmd)),
        RegisterId::SensorProxyStatus => Ok(RegisterValue::U8(s.sensor_proxy_status)),
        RegisterId::SensorMagX => {
            let sel = (s.selected_motor as usize).min(N.saturating_sub(1));
            Ok(RegisterValue::Float(s.motors[sel].mag_x))
        }
        RegisterId::SensorMagY => {
            let sel = (s.selected_motor as usize).min(N.saturating_sub(1));
            Ok(RegisterValue::Float(s.motors[sel].mag_y))
        }
        RegisterId::SensorMagZ => {
            let sel = (s.selected_motor as usize).min(N.saturating_sub(1));
            Ok(RegisterValue::Float(s.motors[sel].mag_z))
        }
        RegisterId::SensorMagNorm => {
            let sel = (s.selected_motor as usize).min(N.saturating_sub(1));
            Ok(RegisterValue::Float(s.motors[sel].mag_norm))
        }
        _ => Err(RegisterError::InvalidPayload),
    }
}

/// Write a runner-level kinematics / outer-loop / boundary / LUT / sensor-proxy
/// register into [`barefoc_core::kinematics::DcRunnerState`].
#[cfg(feature = "kinematics")]
pub fn write_runner_register<const N: usize, const S: usize, const LUT: usize>(
    s: &mut barefoc_core::kinematics::DcRunnerState<N, S, barefoc_core::kinematics::KinematicsConfig<LUT>>,
    id: RegisterId,
    value: RegisterValue,
) -> Result<(), RegisterError> {
    match (id, value) {
        (RegisterId::TransmissionType, RegisterValue::U8(v)) => s.kin.transmission_type = v,
        (RegisterId::GearRatio, RegisterValue::Float(v)) => s.kin.gear_ratio = v,
        (RegisterId::BacklashDelta, RegisterValue::Float(v)) => s.kin.backlash_delta = v,
        (RegisterId::OmegaThresh, RegisterValue::Float(v)) => s.kin.omega_thresh = v,
        (RegisterId::TorsionalStiffness, RegisterValue::Float(v)) => s.kin.torsional_stiffness = v,
        (RegisterId::JointOffsetAlpha, RegisterValue::Float(v)) => s.kin.joint_offset_alpha = v,
        (RegisterId::JointOffsetBeta, RegisterValue::Float(v)) => s.kin.joint_offset_beta = v,
        (RegisterId::JointTargetAlpha, RegisterValue::Float(v)) => {
            let off = s.kin.joint_offset_alpha;
            if let Some(t0) = s.joint_targets.get_mut(0) {
                *t0 = v + off;
            }
        }
        (RegisterId::JointTargetBeta, RegisterValue::Float(v)) => {
            let off = s.kin.joint_offset_beta;
            if let Some(t1) = s.joint_targets.get_mut(1) {
                *t1 = v + off;
            }
        }
        (RegisterId::OuterDownsample, RegisterValue::U8(v)) => s.kin.outer_downsample = v.max(1),
        (RegisterId::OuterPidAlpha_P, RegisterValue::Float(v)) => s.kin.outer_pid_alpha[0] = v,
        (RegisterId::OuterPidAlpha_I, RegisterValue::Float(v)) => s.kin.outer_pid_alpha[1] = v,
        (RegisterId::OuterPidAlpha_D, RegisterValue::Float(v)) => s.kin.outer_pid_alpha[2] = v,
        (RegisterId::OuterPidAlpha_Lim, RegisterValue::Float(v)) => s.kin.outer_pid_alpha[3] = v,
        (RegisterId::OuterPidAlpha_Ramp, RegisterValue::Float(v)) => s.kin.outer_pid_alpha[4] = v,
        (RegisterId::OuterPidBeta_P, RegisterValue::Float(v)) => s.kin.outer_pid_beta[0] = v,
        (RegisterId::OuterPidBeta_I, RegisterValue::Float(v)) => s.kin.outer_pid_beta[1] = v,
        (RegisterId::OuterPidBeta_D, RegisterValue::Float(v)) => s.kin.outer_pid_beta[2] = v,
        (RegisterId::OuterPidBeta_Lim, RegisterValue::Float(v)) => s.kin.outer_pid_beta[3] = v,
        (RegisterId::OuterPidBeta_Ramp, RegisterValue::Float(v)) => s.kin.outer_pid_beta[4] = v,
        (RegisterId::AdrcAlphaOmegaC, RegisterValue::Float(v)) => s.kin.adrc_alpha[0] = v,
        (RegisterId::AdrcAlphaOmegaO, RegisterValue::Float(v)) => s.kin.adrc_alpha[1] = v,
        (RegisterId::AdrcAlphaB0, RegisterValue::Float(v)) => s.kin.adrc_alpha[2] = v,
        (RegisterId::AdrcAlphaLim, RegisterValue::Float(v)) => s.kin.adrc_alpha[3] = v,
        (RegisterId::AdrcBetaOmegaC, RegisterValue::Float(v)) => s.kin.adrc_beta[0] = v,
        (RegisterId::AdrcBetaOmegaO, RegisterValue::Float(v)) => s.kin.adrc_beta[1] = v,
        (RegisterId::AdrcBetaB0, RegisterValue::Float(v)) => s.kin.adrc_beta[2] = v,
        (RegisterId::AdrcBetaLim, RegisterValue::Float(v)) => s.kin.adrc_beta[3] = v,
        (RegisterId::OuterControllerAlpha, RegisterValue::U8(v)) => {
            s.kin.outer_controller_alpha = v.min(1)
        }
        (RegisterId::OuterControllerBeta, RegisterValue::U8(v)) => {
            s.kin.outer_controller_beta = v.min(1)
        }
        (RegisterId::DiffMatrix_T11, RegisterValue::Float(v)) => s.kin.diff_matrix[0] = v,
        (RegisterId::DiffMatrix_T12, RegisterValue::Float(v)) => s.kin.diff_matrix[1] = v,
        (RegisterId::DiffMatrix_T21, RegisterValue::Float(v)) => s.kin.diff_matrix[2] = v,
        (RegisterId::DiffMatrix_T22, RegisterValue::Float(v)) => s.kin.diff_matrix[3] = v,
        (RegisterId::BoundaryEnabled, RegisterValue::U8(v)) => s.kin.boundary_enabled = v != 0,
        (RegisterId::HomingMode, RegisterValue::U8(v)) => s.kin.homing_mode = v.min(1),
        (RegisterId::BoundaryCenterAlpha, RegisterValue::Float(v)) => {
            s.kin.boundary_center[0] = v
        }
        (RegisterId::BoundaryCenterBeta, RegisterValue::Float(v)) => {
            s.kin.boundary_center[1] = v
        }
        (RegisterId::BoundaryMargin, RegisterValue::Float(v)) => s.kin.boundary_margin = v.max(0.0),
        (RegisterId::BoundaryRayIndex, RegisterValue::U8(v)) => {
            s.boundary_ray_index = v.min(LUT.saturating_sub(1) as u8)
        }
        (RegisterId::BoundaryRayRadius, RegisterValue::Float(v)) => {
            let idx = (s.boundary_ray_index as usize).min(LUT.saturating_sub(1));
            s.kin.boundary_r_max[idx] = v.max(0.0);
        }
        (RegisterId::LinkageL1, RegisterValue::Float(v)) => s.kin.linkage_lengths[0] = v,
        (RegisterId::LinkageL2_L4, RegisterValue::Float3(v)) => {
            s.kin.linkage_lengths[1] = v[0];
            s.kin.linkage_lengths[2] = v[1];
            s.kin.linkage_lengths[3] = v[2];
        }
        (RegisterId::LutMotMin, RegisterValue::Float(v)) => s.kin.lut_mot_min = v,
        (RegisterId::LutMotMax, RegisterValue::Float(v)) => s.kin.lut_mot_max = v,
        (RegisterId::LutPointIndex, RegisterValue::U16(v)) => {
            s.lut_point_index = v.min(LUT.saturating_sub(1) as u16);
        }
        (RegisterId::LutPointValue, RegisterValue::Float(v)) => {
            let idx = (s.lut_point_index as usize).min(LUT.saturating_sub(1));
            s.kin.lut_table[idx] = v;
            if (idx as u16) + 1 > s.kin.lut_points {
                s.kin.lut_points = (idx as u16) + 1;
            }
        }
        (RegisterId::SensorProxyBus, RegisterValue::U8(v)) => s.sensor_proxy.bus = v,
        (RegisterId::SensorProxyTarget, RegisterValue::U8(v)) => s.sensor_proxy.target = v,
        (RegisterId::SensorProxyTxLen, RegisterValue::U8(v)) => {
            s.sensor_proxy.tx_len = v.min(barefoc_core::SENSOR_PROXY_MAX_LEN as u8);
        }
        (RegisterId::SensorProxyRxLen, RegisterValue::U8(v)) => {
            s.sensor_proxy.rx_len = v.min(barefoc_core::SENSOR_PROXY_MAX_LEN as u8);
        }
        (RegisterId::SensorProxyData, RegisterValue::Bytes16(data)) => s.sensor_proxy.data = data,
        (RegisterId::SensorProxyCmd, RegisterValue::U8(v)) => s.sensor_proxy.cmd = v,
        _ => return Err(RegisterError::InvalidPayload),
    }
    Ok(())
}

#[cfg(all(test, feature = "kinematics"))]
mod servo_direction_tests {
    use super::*;
    use barefoc_core::kinematics::{SharedServoDefaults, SharedServoState};

    #[test]
    fn sensor_direction_rw_and_validation() {
        let mut s = SharedServoState::new_with_defaults(SharedServoDefaults::default());
        assert_eq!(
            read_servo_register(&s, RegisterId::SensorDirection).unwrap(),
            RegisterValue::U8((-1i8) as u8)
        );

        write_servo_register(&mut s, RegisterId::SensorDirection, RegisterValue::U8(1)).unwrap();
        assert_eq!(s.sensor_direction, 1);
        assert_eq!(
            read_servo_register(&s, RegisterId::SensorDirection).unwrap(),
            RegisterValue::U8(1)
        );

        write_servo_register(&mut s, RegisterId::SensorDirection, RegisterValue::U8(0xFF)).unwrap();
        assert_eq!(s.sensor_direction, -1);
        assert_eq!(
            read_servo_register(&s, RegisterId::SensorDirection).unwrap(),
            RegisterValue::U8(0xFF)
        );

        assert!(write_servo_register(&mut s, RegisterId::SensorDirection, RegisterValue::U8(0)).is_err());
        assert!(write_servo_register(&mut s, RegisterId::SensorDirection, RegisterValue::U8(2)).is_err());
        assert_eq!(s.sensor_direction, -1);

        let mut dst = SharedServoState::new_with_defaults(SharedServoDefaults::default());
        s.sensor_direction = 1;
        dst.copy_rw_from(&s);
        assert_eq!(dst.sensor_direction, 1);
    }

    #[test]
    fn zero_offset_rw_and_finite_guard() {
        let mut s = SharedServoState::new_with_defaults(SharedServoDefaults::default());
        assert_eq!(
            read_servo_register(&s, RegisterId::ZeroOffset).unwrap(),
            RegisterValue::Float(0.0)
        );
        write_servo_register(&mut s, RegisterId::ZeroOffset, RegisterValue::Float(1.25)).unwrap();
        assert_eq!(s.zero_offset, 1.25);
        assert_eq!(
            read_servo_register(&s, RegisterId::ZeroOffset).unwrap(),
            RegisterValue::Float(1.25)
        );
        write_servo_register(&mut s, RegisterId::ZeroOffset, RegisterValue::Float(f32::NAN)).unwrap();
        assert_eq!(s.zero_offset, 1.25);
    }
}
