#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_rp::bind_interrupts;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, FLASH, USB};
use embassy_rp::usb;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Ticker, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State as CdcState};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config as UsbConfig};
use fixed::types::I16F16;
use foc_simple::foc::{
    CalParams, EDir, EFocMode, EModulation, foc_pwm::FocPwm, foc_simple::FocSimple,
};
use foc_simple::{COMMAND_QUEUE_LEN, EVENT_QUEUE_LEN, FocCommand, FocEvent, SensorAngle};
use panic_persist as _;

use crate::bldc_motor::{RpBldcMotor, wait_pwm_sync};
use crate::cal_storage::Config as StoredConfig;
use crate::encoder::SpiEncoder;
use crate::protocol::{
    CmdError, DeviceResponse, Mode, MotorCommand, apply_command, decode_command, encode_response,
};

mod bldc_motor;
mod cal_storage;
mod encoder;
mod protocol;

struct FocState {
    foc: FocSimple<RpBldcMotor>,
    encoder: SpiEncoder,
}

static FOC: Mutex<CriticalSectionRawMutex, Option<FocState>> = Mutex::new(None);
static FLASH_STORE: Mutex<
    CriticalSectionRawMutex,
    Option<Flash<'static, FLASH, Blocking, { cal_storage::FLASH_SIZE }>>,
> = Mutex::new(None);
static ENC_ERRS: AtomicU32 = AtomicU32::new(0);
static STREAM_TELEMETRY: AtomicBool = AtomicBool::new(false);
static CMD_QUEUE: Channel<CriticalSectionRawMutex, MotorCommand, 8> = Channel::new();
static RESP_QUEUE: Channel<CriticalSectionRawMutex, DeviceResponse, 8> = Channel::new();

// Loop task that periodically reads the angle and updates PWM
#[embassy_executor::task]
async fn foc_loop_task() {
    let mut div: u8 = 0;
    loop {
        wait_pwm_sync().await; // 25 kHz
        div = (div + 1) % 2; // 2:1 -> 12.5 kHz
        if div != 0 {
            continue;
        }

        let mut guard = FOC.lock().await;
        if let Some(state) = guard.as_mut() {
            match state.encoder.get_angle() {
                Ok(angle) => state.foc.update_angle_from_sensor(angle),
                Err(_) => {
                    ENC_ERRS.fetch_add(1, Ordering::Relaxed);
                }
            }
            let _ = state.foc.update_foc();
        }
    }
}

// Task that updates velocity estimation and back-EMF compensation
#[embassy_executor::task]
async fn foc_100hz_task() {
    let mut ticker = Ticker::every(Duration::from_millis(10));
    loop {
        ticker.next().await;
        let mut guard = FOC.lock().await;
        if let Some(state) = guard.as_mut() {
            state.foc.update_100hz();
        }
    }
}

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>, embassy_rp::dma::InterruptHandler<DMA_CH1>;
});

async fn write_usb_bytes<'d>(
    class: &mut CdcAcmClass<'d, usb::Driver<'d, USB>>,
    data: &[u8],
) -> Result<(), EndpointError> {
    for chunk in data.chunks(64) {
        class.write_packet(chunk).await?;
    }
    if data.len().is_multiple_of(64) {
        class.write_packet(&[]).await?;
    }
    Ok(())
}

/// Receives typed commands from any transport (USB now, RP2040 UART later),
/// executes them against `FOC` / `FLASH_STORE`, and sends the response back.
#[embassy_executor::task]
async fn command_task() -> ! {
    loop {
        let cmd = CMD_QUEUE.receive().await;

        let resp = {
            let mut guard = FOC.lock().await;
            let Some(state) = guard.as_mut() else {
                RESP_QUEUE
                    .send(DeviceResponse::Err(CmdError::NotReady))
                    .await;
                continue;
            };

            let mut flash_guard = FLASH_STORE.lock().await;
            let errs = ENC_ERRS.swap(0, Ordering::Relaxed);
            apply_command(&mut state.foc, cmd, errs, |offset| {
                let flash = flash_guard.as_mut().ok_or(CmdError::NotReady)?;
                StoredConfig {
                    electrical_offset: offset,
                }
                .save(flash);
                log::info!(
                    "Saved electrical_offset to flash: {:.4} rad",
                    offset.to_num::<f32>()
                );
                Ok(())
            })
        };

        if !matches!(resp, DeviceResponse::Err(_)) {
            match cmd {
                MotorCommand::SetTorque(_) | MotorCommand::SetTarget(_) => {
                    STREAM_TELEMETRY.store(true, Ordering::Relaxed);
                }
                MotorCommand::SetMode(Mode::Idle) | MotorCommand::SetEnabled(false) => {
                    STREAM_TELEMETRY.store(false, Ordering::Relaxed);
                }
                _ => {}
            }
        }

        RESP_QUEUE.send(resp).await;
    }
}

async fn handle_command_line(line: &[u8]) -> DeviceResponse {
    let cmd = match decode_command(line) {
        Ok(c) => c,
        Err(e) => return DeviceResponse::Err(e),
    };
    CMD_QUEUE.send(cmd).await;
    RESP_QUEUE.receive().await
}

/// Composite Dual USB CDC task:
/// - `/dev/ttyACM0`: `log::info!` / `panic_persist` logger
/// - `/dev/ttyACM1`: newline-delimited JSON command/response interface
#[embassy_executor::task]
async fn usb_task(driver: usb::Driver<'static, USB>) -> ! {
    let mut config = UsbConfig::new(0xc0de, 0xcafe);
    config.manufacturer = Some("Minisumo");
    config.product = Some("RP2350 FOC Dual CDC");
    config.max_power = 100;
    config.max_packet_size_0 = 64;
    // Required for composite USB devices (two CDC ACM ports on one cable)
    config.composite_with_iads = true;
    config.device_class = 0xEF;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x01;

    let mut config_descriptor = [0u8; 256];
    let mut bos_descriptor = [0u8; 256];
    let mut msos_descriptor = [0u8; 256];
    let mut control_buf = [0u8; 64];

    let mut log_state = CdcState::new();
    let mut cmd_state = CdcState::new();

    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut msos_descriptor,
        &mut control_buf,
    );

    let log_class = CdcAcmClass::new(&mut builder, &mut log_state, 64);
    let mut cmd_class = CdcAcmClass::new(&mut builder, &mut cmd_state, 64);

    let mut usb_dev = builder.build();
    let log_fut = embassy_usb_logger::with_class!(1024, log::LevelFilter::Info, log_class);

    let cmd_fut = async {
        let mut pkt_buf = [0u8; 64];
        let mut line_buf = [0u8; 256];
        let mut resp_buf = [0u8; 256];

        loop {
            cmd_class.wait_connection().await;
            let mut line_len = 0usize;

            loop {
                let n = match cmd_class.read_packet(&mut pkt_buf).await {
                    Ok(n) => n,
                    Err(EndpointError::Disabled) => break,
                    Err(_) => continue,
                };

                for &b in &pkt_buf[..n] {
                    if b == b'\n' || b == b'\r' {
                        if line_len > 0 {
                            let _ = write_usb_bytes(&mut cmd_class, b"\r\n").await;
                            let trimmed = line_buf[..line_len].trim_ascii();
                            line_len = 0;
                            if !trimmed.is_empty() {
                                let resp = handle_command_line(trimmed).await;
                                if let Some(out) = encode_response(&resp, &mut resp_buf)
                                    && write_usb_bytes(&mut cmd_class, out).await.is_err()
                                {
                                    break;
                                }
                            }
                        }
                    } else if b == 0x08 || b == 0x7f {
                        if line_len > 0 {
                            line_len -= 1;
                            if write_usb_bytes(&mut cmd_class, b"\x08 \x08").await.is_err() {
                                break;
                            }
                        }
                    } else if (0x20..=0x7e).contains(&b) {
                        if line_len < line_buf.len() {
                            line_buf[line_len] = b;
                            line_len += 1;
                            if write_usb_bytes(&mut cmd_class, &[b]).await.is_err() {
                                break;
                            }
                        } else {
                            // Line overflow: reset and report parse error
                            line_len = 0;
                            if let Some(out) = encode_response(
                                &DeviceResponse::Err(CmdError::ParseError),
                                &mut resp_buf,
                            ) {
                                let _ = write_usb_bytes(&mut cmd_class, out).await;
                            }
                        }
                    }
                }
            }
        }
    };

    join3(usb_dev.run(), log_fut, cmd_fut).await;
    unreachable!()
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    let p = embassy_rp::init(Default::default());

    // Take panic message from RAM before anything else
    let panic_msg = panic_persist::get_panic_message_utf8();

    // Spawn composite Dual USB CDC (ACM0 = logger, ACM1 = JSON commands)
    let driver = usb::Driver::new(p.USB, Irqs);
    spawner.spawn(usb_task(driver).expect("Failed to create USB task"));

    let mut led = Output::new(p.PIN_25, Level::Low);
    led.set_high();

    // If the previous run crashed, print the panic message in a loop
    if let Some(msg) = panic_msg {
        led.set_high();
        loop {
            log::error!("==== PREVIOUS CRASH RECOVERED ====\n{}", msg);
            Timer::after_secs(1).await;
            led.set_level(if led.is_set_high() {
                Level::Low
            } else {
                Level::High
            });
        }
    }

    let motor = RpBldcMotor::new(
        p.PIN_6,
        p.PIN_7,
        p.PIN_8,
        p.PIN_9,
        p.PWM_SLICE3,
        p.PWM_SLICE4,
    );

    let encoder = SpiEncoder::new(
        p.PIN_2, p.PIN_3, p.PIN_4, p.PIN_5, p.SPI0, p.DMA_CH0, p.DMA_CH1, Irqs,
    );

    Timer::after_secs(1).await;
    log::info!("Setup done");

    let mut flash = Flash::<_, Blocking, { cal_storage::FLASH_SIZE }>::new_blocking(p.FLASH);
    let saved_cfg = StoredConfig::load(&mut flash);

    let (_cmd_tx, cmd_rx) = rtic_sync::make_channel!(FocCommand, COMMAND_QUEUE_LEN);
    let (evt_tx, _evt_rx) = rtic_sync::make_channel!(FocEvent, EVENT_QUEUE_LEN);

    let mut foc_pwm = FocPwm::new(motor, RpBldcMotor::PWM_TOP as u16, 0.7);
    foc_pwm.set_modulation(EModulation::SpaceVector);

    let mut foc = FocSimple::new(cmd_rx, evt_tx, foc_pwm);
    foc.set_nr_poles(7);
    foc.set_inner_loop_hz(12_500);
    foc.set_velocity_limit(I16F16::from_num(25));

    if let Some(cfg) = saved_cfg {
        log::info!(
            "Loaded electrical_offset from flash: {:.4} rad",
            cfg.electrical_offset.to_num::<f32>()
        );
        foc.set_foc_mode(EFocMode::Calibration(Some(CalParams::new(
            EDir::Cw,
            cfg.electrical_offset,
        ))));
        foc.set_enabled(true);
    } else {
        log::info!(
            "No saved config in flash. Send \"Calibrate\" then \"SaveConfig\" on /dev/ttyACM1."
        );
    }

    *FOC.lock().await = Some(FocState { foc, encoder });
    *FLASH_STORE.lock().await = Some(flash);

    spawner.spawn(foc_loop_task().unwrap());
    spawner.spawn(foc_100hz_task().unwrap());
    spawner.spawn(command_task().unwrap());

    log::info!("Ready for JSON commands on /dev/ttyACM1");

    loop {
        Timer::after_millis(500).await;
        if !STREAM_TELEMETRY.load(Ordering::Relaxed) {
            continue;
        }
        let (vel, pos, errs) = {
            let guard = FOC.lock().await;
            match guard.as_ref() {
                Some(state) => (
                    state.foc.get_velocity().to_num::<f32>(),
                    state.foc.get_position_act().get_angle().to_num::<f32>(),
                    ENC_ERRS.swap(0, Ordering::Relaxed),
                ),
                None => continue,
            }
        };
        log::info!(
            "Vel: {:6.2} rev/s | Pos: {:5.2} rad | EncErrs: {}",
            vel,
            pos,
            errs
        );
    }
}
