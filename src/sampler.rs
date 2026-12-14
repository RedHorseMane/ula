use crate::*;

/// Type alias for the ingest tuple containing the state machine and transmitter.
type Ingest = (
    StateMachine<(pac::PIO0, SM0), Running>,
    Tx<(pac::PIO0, hal::pio::SM0)>,
);

/// Tracks the progress of a USB sample transmission.
struct Transmission {
    remaining_chunks: usize,
    byte_offset: usize,
    ch_groups: [bool; 2],
}

/// Enumeration representing the current state of the sink.
enum Sink {
    /// Data transfer is in progress with a single buffer.
    InProgress(
        single_buffer::Transfer<
            Channel<CH11>,
            Rx<(pac::PIO0, SM0)>,
            &'static mut [u32; SAMPLE_MEMORY / 4],
        >,
    ),
    /// Sink is in standby mode, ready to accept new transfers.
    StandBy(
        (
            Channel<CH11>,
            Rx<(pac::PIO0, SM0)>,
            &'static mut [u32; SAMPLE_MEMORY / 4],
        ),
    ),
    /// Captured samples are being transmitted over USB.
    Transmitting(
        (
            Channel<CH11>,
            Rx<(pac::PIO0, SM0)>,
            &'static mut [u32; SAMPLE_MEMORY / 4],
        ),
        Transmission,
    ),
}

/// Struct representing the Sampler responsible for data acquisition.
pub struct Sampler {
    /// PIO instance used for programmable I/O.
    pio: PIO<pac::PIO0>,
    /// Current sink state.
    sink: Option<Sink>,
    /// Ingest tuple containing the state machine and transmitter.
    ingest: Option<Ingest>,
    /// Divisor used for sampling rate control.
    divisor: u16,
    /// Number of samples to read.
    samples: usize,
    /// Grouping flags for channels.
    ch_groups: [bool; 2],
}

impl Sampler {
    /// Creates a new instance of the Sampler.
    ///
    /// # Arguments
    ///
    /// * `pio` - PIO instance for programmable I/O.
    /// * `sm` - Uninitialized state machine for PIO.
    /// * `dma` - DMA channels for data transfer.
    ///
    /// # Returns
    ///
    /// A new `Sampler` instance.
    pub fn new(
        pio: PIO<pac::PIO0>,
        sm: UninitStateMachine<(pac::PIO0, SM0)>,
        dma: dma::Channels,
    ) -> Self {
        let mut dma_ch = dma.ch11;
        dma_ch.enable_irq0();

        let mut pio = pio;
        let mut asm = TriggerAssembler::new();
        asm.push(true, true);
        let program = pio.install(&asm.assemble_program()).unwrap();
        let (sm, rx, tx) = PIOBuilder::from_installed_program(program)
            .out_shift_direction(ShiftDirection::Left)
            .build(sm);
        let sm = sm.start();

        // Allocate memory for sample storage using a singleton.
        let samples = singleton!(: [u32; SAMPLE_MEMORY / 4] = [0x00; SAMPLE_MEMORY / 4]).unwrap();
        let sink = Sink::StandBy((dma_ch, rx, samples));

        Self {
            pio,
            divisor: 0,
            samples: 0,
            ch_groups: [false; 2],
            ingest: Some((sm, tx)),
            sink: Some(sink),
        }
    }

    /// Sets the configuration flags for channel groups.
    ///
    /// # Arguments
    ///
    /// * `flags` - Bitmask representing the configuration flags.
    pub fn set_flags(&mut self, flags: u8) {
        self.ch_groups[0] = flags >> 2 & 1 == 0;
        self.ch_groups[1] = flags >> 3 & 1 == 0;
    }

    /// Sets the sampling divisor to control the sampling rate.
    ///
    /// # Arguments
    ///
    /// * `divisor` - The divisor value to set.
    pub fn set_divisor(&mut self, divisor: u16) {
        self.divisor = divisor;
    }

    /// Sets the number of samples to store in memory.
    ///
    /// # Arguments
    ///
    /// * `samples` - The number of samples to read.
    pub fn set_sample_memory(&mut self, samples: usize) {
        self.samples = samples;
    }

    /// Starts the data acquisition process with the specified trigger configuration.
    ///
    /// # Arguments
    ///
    /// * `trigger` - The trigger configuration to use.
    pub fn start(&mut self, trigger: Trigger) {
        if self.is_transmitting() {
            defmt::warn!("ARM rejected: transmission in progress");
            return;
        }
        // Retrieve the current DMA channel and PIO resources.
        let (ch, rx, sample_mem) = match self.sink.take() {
            Some(Sink::StandBy(dma)) => dma,
            Some(Sink::InProgress(tx)) => tx.abort(),
            _ => unreachable!(),
        };

        // Initialize the state machine and install the new PIO program based on the trigger.
        match self.ingest.take() {
            Some((sm, tx)) => {
                let (sm, old) = sm.uninit(rx, tx);
                self.pio.uninstall(old);
                let program = trigger.compile();
                let program = self.pio.install(&program).unwrap();
                let (mut sm, rx, tx) = PIOBuilder::from_installed_program(program)
                    .out_shift_direction(ShiftDirection::Left)
                    .in_shift_direction(ShiftDirection::Left)
                    .clock_divisor_fixed_point(self.divisor + 1, 0)
                    .autopush(true)
                    .in_pin_base(PIN_BASE as _)
                    .build(sm);

                sm.clear_fifos();

                let mut transfer = single_buffer::Config::new(ch, rx, sample_mem);
                transfer.pace(Pace::PreferSource);
                let transfer = transfer.start();
                self.sink = Some(Sink::InProgress(transfer));
                self.ingest = Some((sm.start(), tx));
            }
            _ => unreachable!(),
        }
    }

    /// Encodes four captured samples for the selected channel groups.
    /// Returns the encoded bytes and the number of valid bytes.
    fn encode_chunk(chunk: &[u32], ch_groups: [bool; 2]) -> ([u8; 8], usize) {
        let s02 = chunk[1].to_le_bytes();
        let s13 = chunk[0].to_le_bytes();

        match ch_groups {
            [true, false] => ([s02[0], s02[2], s13[0], s13[2], 0, 0, 0, 0], 4),
            [false, true] => ([s02[1], s02[3], s13[1], s13[3], 0, 0, 0, 0], 4),
            [true, true] => (
                [
                    s02[0], s02[1], s02[2], s02[3], s13[0], s13[1], s13[2], s13[3],
                ],
                8,
            ),
            _ => ([0; 8], 0),
        }
    }

    /// Returns true while captured samples are awaiting USB transmission.
    pub fn is_transmitting(&self) -> bool {
        matches!(&self.sink, Some(Sink::Transmitting(_, _)))
    }
    /// Prepares a completed acquisition for USB transmission.
    pub fn acquisition_complete(&mut self) {
        if let Some(sink) = self.sink.take() {
            match sink {
                Sink::StandBy((mut ch, rx, sample_mem)) => {
                    ch.check_irq0();
                    self.sink = Some(Sink::StandBy((ch, rx, sample_mem)));
                }

                Sink::InProgress(mut tx) => {
                    tx.check_irq0();
                    let (ch, rx, sample_mem) = tx.abort();

                    let transmission = Transmission {
                        remaining_chunks: (self.samples + 1).min(sample_mem.len() / 2),
                        byte_offset: 0,
                        ch_groups: self.ch_groups,
                    };

                    self.sink = Some(Sink::Transmitting((ch, rx, sample_mem), transmission));
                }

                Sink::Transmitting((mut ch, rx, sample_mem), transmission) => {
                    ch.check_irq0();
                    self.sink = Some(Sink::Transmitting((ch, rx, sample_mem), transmission));
                }
            }
        }
    }
    /// Sends captured samples until transmission completes
    /// or the USB serial buffer cannot accept more data.
    pub fn resume_transmission(&mut self, serial: &mut SerialPort<'_, UsbBus>) {
        let Some(sink) = self.sink.take() else {
            return;
        };

        match sink {
            Sink::Transmitting(resources, mut transmission) => {
                let (_, _, sample_mem) = &resources;

                while transmission.remaining_chunks > 0 {
                    let index = (transmission.remaining_chunks - 1) * 2;

                    let (bytes, len) =
                        Self::encode_chunk(&sample_mem[index..index + 2], transmission.ch_groups);

                    if len == 0 {
                        transmission.remaining_chunks = 0;
                        break;
                    }

                    match serial.write(&bytes[transmission.byte_offset..len]) {
                        Ok(0) => break,

                        Ok(n) => {
                            transmission.byte_offset += n;

                            if transmission.byte_offset == len {
                                transmission.remaining_chunks -= 1;
                                transmission.byte_offset = 0;
                            }
                        }

                        Err(usb_device::UsbError::WouldBlock) => break,

                        Err(err) => {
                            defmt::error!("USB write failed: {:?}", defmt::Debug2Format(&err));
                            self.sink = Some(Sink::StandBy(resources));
                            return;
                        }
                    }
                }

                if transmission.remaining_chunks == 0 {
                    self.sink = Some(Sink::StandBy(resources));
                } else {
                    self.sink = Some(Sink::Transmitting(resources, transmission));
                }
            }

            other => {
                self.sink = Some(other);
            }
        }
    }
}
