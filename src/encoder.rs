use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, PIN_2, PIN_3, PIN_4, PIN_5, SPI0};
use embassy_rp::{Peri, dma, interrupt};

use embassy_rp::spi::{Async, Config, Spi};
use embassy_time::Instant;
use fixed::types::I16F16;
use foc_simple::{EFocSimpleError, Result, SensorAngle};

/// AS5048A Spi Magnetic encoder
pub struct SpiEncoder {
    cs: Output<'static>,
    spi: Spi<'static, SPI0, Async>,
}

impl SpiEncoder {
    pub fn new(
        pin_2: Peri<'static, PIN_2>,
        pin_3: Peri<'static, PIN_3>,
        pin_4: Peri<'static, PIN_4>,
        pin_5: Peri<'static, PIN_5>,
        spi_0: Peri<'static, SPI0>,
        dma_ch0: Peri<'static, DMA_CH0>,
        dma_ch1: Peri<'static, DMA_CH1>,
        irq: impl interrupt::typelevel::Binding<
            interrupt::typelevel::DMA_IRQ_0,
            dma::InterruptHandler<DMA_CH0>,
        > + interrupt::typelevel::Binding<
            interrupt::typelevel::DMA_IRQ_0,
            dma::InterruptHandler<DMA_CH1>,
        > + 'static,
    ) -> Self {
        let clk = pin_2;
        let mosi = pin_3;
        let miso = pin_4;
        let cs = Output::new(pin_5, Level::High);

        let mut spi_config = Config::default();
        spi_config.frequency = 10_000_000; // max 10 MHz (10_000_000)
        spi_config.phase = embassy_rp::spi::Phase::CaptureOnSecondTransition;

        let spi = Spi::new(spi_0, clk, mosi, miso, dma_ch0, dma_ch1, irq, spi_config);

        Self { cs, spi }
    }
}

// foc_simple rewrite specific
impl SensorAngle for SpiEncoder {
    fn get_angle(&mut self) -> Result<I16F16> {
        let buf_tx = [0xffu8; 2];
        let mut buf_rx = [0xffu8; 2];
        // electrical_angle += angle_step;
        self.cs.set_low();
        let res = self.spi.blocking_transfer(&mut buf_rx, &buf_tx);
        self.cs.set_high();

        res.map_err(|_| EFocSimpleError::AngleSensorError)?;

        let raw_word = u16::from_be_bytes(buf_rx);
        if raw_word.count_ones() % 2 != 0 {
            return Err(EFocSimpleError::DataError);
        }

        let error = (buf_rx[0] & 0x40) != 0;
        if error {
            return Err(EFocSimpleError::AngleSensorError);
        }

        // Read 14 most significant bits, invert the angle and turn into [0, ... 1] turns, shifting to avoid overflows
        let angle_raw = raw_word & 0x3FFF;
        let inv_raw = (16384 - angle_raw as i32) & 0x3FFF;
        let turns = I16F16::from_bits(inv_raw << 2);

        // Radians conversion
        Ok(turns * I16F16::TAU)
    }
}
