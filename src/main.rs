#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::flash::{Blocking, Flash};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, USB};
use embassy_rp::usb;
use embassy_time::{Duration, Ticker, Timer};
// use panic_probe as _;
use panic_persist as _;

use defmt_rtt as _;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use fixed::types::I16F16;
use foc_simple::foc::{
    ECurrentMode, EFocMode, EModulation, foc_pwm::FocPwm, foc_simple::FocSimple,
};
use foc_simple::{COMMAND_QUEUE_LEN, EVENT_QUEUE_LEN, FocCommand, FocEvent, SensorAngle};

use crate::bldc_motor::{RpBldcMotor, wait_pwm_sync};
use crate::cal_storage::Config;
use crate::encoder::SpiEncoder;
use core::sync::atomic::{AtomicU32, Ordering};

mod bldc_motor;
mod cal_storage;
mod encoder;

// foc_simple tasks, put here instead of our macro

struct FocState {
    foc: FocSimple<RpBldcMotor>,
    encoder: SpiEncoder,
}

static FOC: Mutex<CriticalSectionRawMutex, Option<FocState>> = Mutex::new(None);

// Loop task that periodically reads the angles, writes PWM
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

// Task that updates the velocity estimations and back EMF compensation
#[embassy_executor::task]
async fn foc_100hz_task() {
    let mut ticker = Ticker::every(Duration::from_millis(10));
    loop {
        ticker.next().await;
        let mut guard = FOC.lock().await;
        if let Some(state) = guard.as_mut() {
            state.foc.update_100hz();
            state.foc.handle_command_queue();
        }
    }
}

static ENC_ERRS: AtomicU32 = AtomicU32::new(0);

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>, embassy_rp::dma::InterruptHandler<DMA_CH1>;
});

#[embassy_executor::task]
async fn logger_task(driver: usb::Driver<'static, USB>) {
    embassy_usb_logger::run!(1024, log::LevelFilter::Info, driver);
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    // Ensure PLL is enabled and configured for 150 MHz
    // let config = config::Config::new(ClockConfig::crystal(100_000_000));
    // let p = embassy_rp::init(config);
    let p = embassy_rp::init(Default::default());

    // Take panic message from RAM before anything else
    let panic_msg = panic_persist::get_panic_message_utf8();

    // Spawn USB logger
    let driver = usb::Driver::new(p.USB, Irqs);
    spawner.spawn(logger_task(driver).expect("Failed to create logger task"));

    let mut led = Output::new(p.PIN_25, Level::Low);
    led.set_high();

    // If the previus run crashed, print the panic message in loop
    if let Some(msg) = panic_msg {
        led.set_high();

        loop {
            log::error!("==== PREVIOUS CRASH RECOVERED ====\n{}", msg);

            // Wait 1 second and print again.
            // Whenever you open your terminal, you will see it.
            embassy_time::Timer::after_secs(1).await;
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

    // Create foc_simple channels

    let mut flash = Flash::<_, Blocking, { cal_storage::FLASH_SIZE }>::new_blocking(p.FLASH);

    let (mut cmd_tx, cmd_rx) = rtic_sync::make_channel!(FocCommand, COMMAND_QUEUE_LEN);
    let (evt_tx, mut evt_rx) = rtic_sync::make_channel!(FocEvent, EVENT_QUEUE_LEN);

    let mut foc_pwm = FocPwm::new(motor, RpBldcMotor::PWM_TOP as u16, 0.7);
    foc_pwm.set_modulation(EModulation::SpaceVector);

    let mut foc = FocSimple::new(cmd_rx, evt_tx, foc_pwm);
    foc.set_nr_poles(7);
    foc.set_inner_loop_hz(12_500);
    foc.set_enabled(true);
    foc.set_foc_mode(EFocMode::Calibration(None));
    foc.set_target(I16F16::from_num(1));

    *FOC.lock().await = Some(FocState { foc, encoder });
    spawner.spawn(foc_loop_task().unwrap());
    spawner.spawn(foc_100hz_task().unwrap());

    // Waiting calibration finish
    loop {
        Timer::after_millis(20).await;
        let guard = FOC.lock().await;
        if guard.as_ref().is_some_and(|s| s.foc.is_idle()) {
            break;
        }
    }
    log::info!("Calibration complete");

    // Read calibrated electrical_offset from register 0x4C via CDNET and save to flash
    let read_offset = FocCommand::new(&[0x00, 0x20, 6, 0x40, 5, 0, 0x4C, 1, 4]);
    if cmd_tx.try_send(read_offset).is_ok()
        && let Ok(evt) = evt_rx.recv().await
    {
        let offset_rad = f32::from_le_bytes([evt[6], evt[7], evt[8], evt[9]]);
        log::info!("Calibrated electrical_offset: {:.4} rad", offset_rad);

        let mut guard = FOC.lock().await;
        if let Some(state) = guard.as_mut() {
            state.foc.set_enabled(false);
            Config {
                electrical_offset: I16F16::from_num(offset_rad),
            }
            .save(&mut flash);
            state.foc.set_enabled(true);
        }
        log::info!("Saved electrical_offset to flash");
    }

    let mut target = 0.5_f32;
    // VELOCITY MODE
    // let mut target = 5.0_f32;
    {
        let mut guard = FOC.lock().await;
        if let Some(state) = guard.as_mut() {
            state.foc.set_current_mode(ECurrentMode::BackEmfModel);
            state.foc.set_back_emf_factor(I16F16::from_num(3));
            state.foc.set_velocity_limit(I16F16::from_num(25)); // 1500 RPM set as max velocity
            state.foc.set_foc_mode(EFocMode::Torque);
            // state.foc.set_foc_mode(EFocMode::Velocity(true));
            state.foc.set_target(I16F16::from_num(target));
        }
    }

    log::info!("Everything run");

    loop {
        for _ in 0..4 {
            {
                let guard = FOC.lock().await;
                if let Some(state) = guard.as_ref() {
                    let vel: f32 = state.foc.get_velocity().to_num();
                    let pos: f32 = state.foc.get_position_act().get_angle().to_num();
                    let errs = ENC_ERRS.swap(0, Ordering::Relaxed);
                    log::info!(
                        "Target: {:+.1} | Vel: {:.2} rev/s | Pos: {:.2} rad | EncErrs: {}",
                        target,
                        vel,
                        pos,
                        errs
                    );
                }
            }
            Timer::after_secs(1).await;
        }

        // Pause 0.5 s at zero torque before reversing direction
        {
            let mut guard = FOC.lock().await;
            if let Some(state) = guard.as_mut() {
                state.foc.set_foc_mode(EFocMode::Idle);
            }
        }
        Timer::after_millis(500).await;

        target = -target;
        {
            let mut guard = FOC.lock().await;
            if let Some(state) = guard.as_mut() {
                state.foc.set_foc_mode(EFocMode::Torque);
                // state.foc.set_foc_mode(EFocMode::Velocity(true));
                state.foc.set_target(I16F16::from_num(target));
            }
        }
    }
}
