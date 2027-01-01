use fixed::types::I16F16;
use foc_simple::foc::{CalParams, ECurrentMode, EDir, EFocMode, PwmDriver, foc_simple::FocSimple};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum Mode {
    Idle,
    Torque,
    Velocity { open_loop: bool },
    Angle,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum CurrentMode {
    None,
    BackEmfModel,
    CurrentMeasure,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum MotorCommand {
    SetEnabled(bool),
    SetMode(Mode),
    /// Convenience command: enters Torque mode (resetting virtual target) and sets normalized torque in [-1.0, 1.0].
    SetTorque(f32),
    SetTarget(f32),
    SetVelocityLimit(f32),
    SetCurrentMode(CurrentMode),
    SetBackEmfFactor(f32),
    SetOffset(f32),
    /// Starts open-loop calibration (runs asynchronously in the FOC loop).
    Calibrate,
    /// Saves the current electrical offset to flash (motor must be idle).
    SaveConfig,
    GetStatus,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum CmdError {
    InvalidValue,
    ParseError,
    NotReady,
    MotorBusy,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub enum DeviceResponse {
    Ok,
    Saved {
        offset: f32,
    },
    Status {
        vel: f32,
        pos: f32,
        rotations: i32,
        offset: f32,
        enc_errs: u32,
    },
    Err(CmdError),
}

fn to_fixed_clamped(val: f32, min: f32, max: f32) -> Result<I16F16, CmdError> {
    if !val.is_finite() {
        return Err(CmdError::InvalidValue);
    }
    Ok(I16F16::from_num(val.clamp(min, max)))
}

/// Deserialize a single JSON command line (swap this function for `postcard` + CRC later).
pub fn decode_command(line: &[u8]) -> Result<MotorCommand, CmdError> {
    serde_json_core::from_slice::<MotorCommand>(line)
        .map(|(cmd, _)| cmd)
        .map_err(|_| CmdError::ParseError)
}

/// Serialize a response as JSON followed by `\r\n` (swap this function for `postcard` + CRC later).
pub fn encode_response<'a>(resp: &DeviceResponse, buf: &'a mut [u8]) -> Option<&'a [u8]> {
    if buf.len() < 2 {
        return None;
    }
    let max_json = buf.len() - 2;
    let n = serde_json_core::to_slice(resp, &mut buf[..max_json]).ok()?;
    buf[n] = b'\r';
    buf[n + 1] = b'\n';
    Some(&buf[..n + 2])
}

pub fn apply_command<D: PwmDriver>(
    foc: &mut FocSimple<D>,
    cmd: MotorCommand,
    enc_errs: u32,
    save_offset: impl FnOnce(I16F16) -> Result<(), CmdError>,
) -> DeviceResponse {
    match cmd {
        MotorCommand::SetEnabled(enabled) => {
            foc.set_enabled(enabled);
            DeviceResponse::Ok
        }
        MotorCommand::SetMode(mode) => {
            let foc_mode = match mode {
                Mode::Idle => EFocMode::Idle,
                Mode::Torque => EFocMode::Torque,
                Mode::Velocity { open_loop } => EFocMode::Velocity(open_loop),
                Mode::Angle => EFocMode::Angle(false),
            };
            foc.set_foc_mode(foc_mode);
            DeviceResponse::Ok
        }
        MotorCommand::SetTorque(v) => match to_fixed_clamped(v, -1.0, 1.0) {
            Ok(val) => {
                foc.set_foc_mode(EFocMode::Torque);
                foc.set_target(val);
                DeviceResponse::Ok
            }
            Err(e) => DeviceResponse::Err(e),
        },
        MotorCommand::SetTarget(v) => match to_fixed_clamped(v, -1000.0, 1000.0) {
            Ok(val) => {
                foc.set_target(val);
                DeviceResponse::Ok
            }
            Err(e) => DeviceResponse::Err(e),
        },
        MotorCommand::SetVelocityLimit(v) => match to_fixed_clamped(v, 0.0, 200.0) {
            Ok(val) => {
                foc.set_velocity_limit(val);
                DeviceResponse::Ok
            }
            Err(e) => DeviceResponse::Err(e),
        },
        MotorCommand::SetCurrentMode(mode) => {
            let cur = match mode {
                CurrentMode::None => ECurrentMode::None,
                CurrentMode::BackEmfModel => ECurrentMode::BackEmfModel,
                CurrentMode::CurrentMeasure => ECurrentMode::CurrentMeasure,
            };
            foc.set_current_mode(cur);
            DeviceResponse::Ok
        }
        MotorCommand::SetBackEmfFactor(v) => match to_fixed_clamped(v, 0.0, 10.0) {
            Ok(val) => {
                foc.set_back_emf_factor(val);
                DeviceResponse::Ok
            }
            Err(e) => DeviceResponse::Err(e),
        },
        MotorCommand::SetOffset(v) => match to_fixed_clamped(v, 0.0, core::f32::consts::TAU) {
            Ok(val) => {
                foc.set_foc_mode(EFocMode::Calibration(Some(CalParams::new(EDir::Cw, val))));
                DeviceResponse::Ok
            }
            Err(e) => DeviceResponse::Err(e),
        },
        MotorCommand::Calibrate => {
            foc.set_enabled(true);
            foc.set_foc_mode(EFocMode::Calibration(None));
            foc.set_target(I16F16::from_num(1));
            DeviceResponse::Ok
        }
        MotorCommand::SaveConfig => {
            if !foc.is_idle() {
                return DeviceResponse::Err(CmdError::MotorBusy);
            }
            let offset = foc.get_electrical_offset();
            foc.set_enabled(false);
            let res = save_offset(offset);
            foc.set_enabled(true);
            match res {
                Ok(()) => DeviceResponse::Saved {
                    offset: offset.to_num(),
                },
                Err(e) => DeviceResponse::Err(e),
            }
        }
        MotorCommand::GetStatus => DeviceResponse::Status {
            vel: foc.get_velocity().to_num(),
            pos: foc.get_position_act().get_angle().to_num(),
            rotations: foc.get_position_act().get_rotations(),
            offset: foc.get_electrical_offset().to_num(),
            enc_errs,
        },
    }
}
