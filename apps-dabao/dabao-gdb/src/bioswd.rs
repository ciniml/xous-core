//! SWD transport offloaded to a BIO (programmable I/O) core.
//!
//! Bit-banging SWD from the CPU — whether over HAL-service IPC or via directly
//! mapped IOX registers — spends the whole transfer toggling pins one edge at a
//! time. Instead, a small program runs on a BIO core and executes an entire SWD
//! transfer (or bit sequence) autonomously, clocked by the BIO hardware divider.
//! The CPU just pushes a command word (and write data) into the core's FIFO and
//! reads the ACK + read data back — one FIFO round trip per transfer, and the
//! pin timing is exact hardware clocking rather than a nop-loop.
//!
//! Pin mapping: on dabao, BIO bit N drives PB pin N. This is what the
//! board's own `dabao_selftest` relies on (`DABAO_PINMASK` includes bits 1 and
//! 2 for the PB1/PB2 header pins) via `set_ports_from_bio_bitmask`, which is the
//! path `setup_io_config` uses. So SWCLK=PB1 is BIO bit 1 and SWDIO=PB2 is BIO
//! bit 2.
//!
//! Do NOT use `IoxHal::set_bio_bit_from_port_and_pin` here: it programs
//! `15 - pin`, which for PB1/PB2 lands on PIOSEL bits 14/13 = PB14/PB13, the
//! console UART. Stealing those from the HAL service hangs it (its log output
//! blocks), which is exactly what we observed. nRESET (PB3) is not driven by the BIO core; it's a plain GPIO
//! toggled through the HAL service, which is fine since it moves rarely.
//!
//! The bit-level SWD algorithm mirrors rust-dap's `SwdBits` (bitbang.rs) so the
//! protocol behavior matches the other rust-dap probes.

use bao1x_api::bio::*;
use bao1x_api::bio_code;
use bao1x_api::bio_resources::*;
use bao1x_api::{IoGpio, IoSetup, IoxDir, IoxDriveStrength, IoxEnable, IoxFunction, IoxHal, IoxPort, IoxValue};
use bao1x_hal::bio::{Bio, CoreCsr};
use rust_dap::{
    ActivePort, ConnectPort, DapCapabilities, DapConfig, DapError, DapTransport, Delay, SwdRequest,
    SwjPins, DAP_TRANSFER_MISMATCH,
};
use std::sync::Arc;
use utralib::utra::bio_bdma;

/// BIO bit for SWCLK (PB1 → BIO bit 1).
const SWCLK_BIT: u8 = 1;
/// BIO bit for SWDIO (PB2 → BIO bit 2).
const SWDIO_BIT: u8 = 2;
const SWCLK_MASK: u32 = 1 << SWCLK_BIT;
const SWDIO_MASK: u32 = 1 << SWDIO_BIT;

/// Result code the kernel returns for a read-parity mismatch (distinct from the
/// 3-bit SWD ack values 1/2/4/7).
const RESULT_PARITY_ERR: u32 = 0x10;

const CLAIMER: &str = "dabao-gdb-swd";

mod heapless_vec {
    pub type V = std::vec::Vec<u32>;
}

// Diagnostics readable over RSP via `monitor diag` (see DapTransport::diag_report).
// Atomics so the hot path stays cheap and nothing needs &mut.
mod diag {
    use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
    pub static TRANSFERS: AtomicU32 = AtomicU32::new(0);
    pub static OK: AtomicU32 = AtomicU32::new(0);
    pub static TIMEOUTS: AtomicU32 = AtomicU32::new(0);
    pub static LAST_CODE: AtomicU32 = AtomicU32::new(0xffff_ffff);
    pub static LAST_RDATA: AtomicU32 = AtomicU32::new(0);
    pub static LAST_REQ: AtomicU32 = AtomicU32::new(0);
    pub static LAST_LVL0: AtomicU32 = AtomicU32::new(0);
    pub static LAST_LVL1: AtomicU32 = AtomicU32::new(0);
    pub static SEQ_WRITES: AtomicU32 = AtomicU32::new(0);
    pub static CONNECTS: AtomicU32 = AtomicU32::new(0);
    pub static LAST_OK_REQ: AtomicU32 = AtomicU32::new(0xffff_ffff);
    pub static LAST_BAD_REQ: AtomicU32 = AtomicU32::new(0xffff_ffff);
    pub static READS: AtomicU32 = AtomicU32::new(0);
    pub static READS_OK: AtomicU32 = AtomicU32::new(0);
    pub static WRITES: AtomicU32 = AtomicU32::new(0);
    pub static WRITES_OK: AtomicU32 = AtomicU32::new(0);
    // result-code histogram: index = code (0..7), 8 = parity error, 9 = other
    pub static CODES: [AtomicU32; 10] = [
        AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0),
        AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0),
    ];
    pub fn inc(a: &AtomicU32) { a.fetch_add(1, Relaxed); }
    pub fn set(a: &AtomicU32, v: u32) { a.store(v, Relaxed); }
    pub fn get(a: &AtomicU32) -> u32 { a.load(Relaxed) }
}

// SWD engine for one BIO core.
//
// FIFO0 (host → core), command words:
//   transfer  : word0 = request byte (bits 0..7), opcode 0 (bits 8..9);
//               word1 = write data (ignored by the core on reads, but always sent)
//   seq_write : word0 = opcode 1 (bits 8..9), bit count (bits 16..31);
//               followed by ceil(count/32) data words, LSB first
//
// FIFO1 (core → host):
//   transfer  : word0 = result code (1=OK ack, 2/4/7=ack, 0x10=parity error);
//               word1 = read data (garbage on writes/errors, host ignores)
//   seq_write : word0 = completion token (0)
#[rustfmt::skip]
bio_code!(swd_kernel, SWD_KERNEL_START, SWD_KERNEL_END,
    // The BIO executes 32-bit RV32 instructions; the host toolchain targets
    // riscv32imac so the assembler would otherwise emit 16-bit compressed
    // (RVC) forms for mv/li/addi/j. Force full-width encodings.
    ".option norvc",
    // ---- init: SWCLK/SWDIO outputs, SWCLK low, SWDIO high (idle) ----
    "li x4, 0x4",        // x4 = SWDIO mask (BIO bit 2 = PB2)
    "li x5, 0x2",        // x5 = SWCLK mask (BIO bit 1 = PB1)
    "li x8, 0xfffffffb", // x8 = ~SWDIO mask (clear-on-0 helper)
    "li x9, 0xfffffffd", // x9 = ~SWCLK mask
    "or x7, x4, x5",     // x7 = SWCLK | SWDIO
    "mv x26, x7",        // GPIO action mask (set via mv, like every proven kernel)
    "mv x24, x26",       // both pins outputs
    "mv x23, x9",        // SWCLK low
    "mv x22, x4",        // SWDIO high (idle)
  "10:", // ---- fetch command ----
    "or x7, x4, x5",
    "mv x26, x7",        // re-assert action mask (SWCLK|SWDIO) every command
    "mv x24, x26",       // re-assert both as outputs (SWDIO dir is managed per-phase below)
    "mv x1, x16",        // cmd word (halts until host pushes)
    "srli x10, x1, 8",
    "andi x10, x10, 3",  // opcode
    "li x7, 1",
    "beq x10, x7, 60f",  // opcode 1 → seq_write
    // ---- transfer (opcode 0) ----
    "mv x2, x16",        // write data (always sent)
    "andi x3, x1, 0xff", // request byte
    "mv x24, x4",        // SWDIO output
    "li x6, 8",          // 8 request bits, LSB first
  "20:",
    "andi x7, x3, 1",
    "srli x3, x3, 1",
    "beq x7, x0, 21f",
    "mv x22, x4",        // drive SWDIO high
    "j 22f",
  "21:",
    "mv x23, x8",        // drive SWDIO low
  "22:",
    "mv x23, x9",        // SWCLK low
    "mv x20, x0",        // quantum
    "mv x22, x5",        // SWCLK high
    "mv x20, x0",
    "addi x6, x6, -1",
    "bne x6, x0, 20b",
    // turnaround: SWDIO input, one clock
    "mv x25, x4",        // SWDIO input
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    // ACK: 3 bits, LSB first
    "li x6, 3",
    "mv x11, x0",        // ack accumulator
    "li x14, 0",         // bit position
  "23:",
    "mv x23, x9",        // SWCLK low  (target drives SWDIO after falling edge)
    "mv x20, x0",
    "mv x20, x0",        // extra quantum: absorb BIO input-synchronizer latency
    "mv x13, x21",       // sample pins (end of low phase)
    "and x13, x13, x4",  // mask SWDIO
    "mv x22, x5",        // SWCLK high
    "mv x20, x0",
    "beq x13, x0, 24f",
    "li x15, 1",
    "sll x15, x15, x14",
    "or x11, x11, x15",
  "24:",
    "addi x14, x14, 1",
    "addi x6, x6, -1",
    "bne x6, x0, 23b",
    // ACK == OK(1)?
    "li x7, 1",
    "bne x11, x7, 41f",  // not OK → error path
    "andi x7, x1, 4",    // RnW (header bit 2: Start=bit0, APnDP=bit1, RnW=bit2)
    "beq x7, x0, 71f",   // RnW=0 → write path
    // ---- read path: 32 data bits + parity (SWDIO input) ----
    "li x6, 32",
    "mv x2, x0",         // rdata accumulator
    "li x14, 0",
    "mv x12, x0",        // parity
  "25:",
    "mv x23, x9",
    "mv x20, x0",
    "mv x20, x0",        // settle (input sync)
    "mv x13, x21",
    "and x13, x13, x4",
    "mv x22, x5",
    "mv x20, x0",
    "beq x13, x0, 26f",
    "li x15, 1",
    "sll x15, x15, x14",
    "or x2, x2, x15",
    "xori x12, x12, 1",
  "26:",
    "addi x14, x14, 1",
    "addi x6, x6, -1",
    "bne x6, x0, 25b",
    // read the parity bit
    "mv x23, x9",
    "mv x20, x0",
    "mv x20, x0",        // settle (input sync)
    "mv x13, x21",
    "and x13, x13, x4",
    "mv x22, x5",
    "mv x20, x0",
    "beq x13, x0, 72f",
    "li x13, 1",         // normalize sampled parity to 0/1
  "72:",
    "andi x12, x12, 1",
    // turnaround back to output
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "mv x24, x4",        // SWDIO output
    "mv x22, x4",        // idle high
    "bne x12, x13, 50f", // parity mismatch
    "j 40f",
  "50:",
    "li x11, 0x10",      // parity-error result code
    "j 40f",
    // ---- write path: turnaround, then 32 data + parity (SWDIO output) ----
  "71:",
    "mv x23, x9",        // turnaround clock (SWDIO still input)
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "mv x24, x4",        // SWDIO output
    "li x6, 32",
    "mv x12, x0",        // parity
  "27:",
    "andi x7, x2, 1",
    "srli x2, x2, 1",
    "beq x7, x0, 28f",
    "mv x22, x4",        // drive high
    "xori x12, x12, 1",
    "j 29f",
  "28:",
    "mv x23, x8",        // drive low
  "29:",
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "addi x6, x6, -1",
    "bne x6, x0, 27b",
    // parity bit
    "andi x7, x12, 1",
    "beq x7, x0, 30f",
    "mv x22, x4",
    "j 31f",
  "30:",
    "mv x23, x8",
  "31:",
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "mv x22, x4",        // idle high
    "j 40f",
    // ---- error path (ACK != OK): turnaround back to output ----
  "41:",
    // ACK != OK. Mirror rust-dap's bitbang with always_generate_data_phase=false:
    //   WAIT(2)/FAULT(4): no data phase — turnaround straight back to output.
    //   protocol error (e.g. 7 = no response): turnaround + 33 clocks, then output.
    // Generating a data phase on WAIT/FAULT desynchronizes the target (it does
    // not expect one), which is what broke every transfer after the first error.
    "li x7, 2",
    "beq x11, x7, 49f",  // WAIT
    "li x7, 4",
    "beq x11, x7, 49f",  // FAULT
    // protocol error: turnaround then 33 clocks (SWDIO input)
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "li x6, 33",
  "48:",
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "addi x6, x6, -1",
    "bne x6, x0, 48b",
    "mv x24, x4",        // SWDIO output
    "mv x22, x4",        // idle high
    "mv x2, x0",
    "j 40f",
  "49:",
    // WAIT / FAULT: turnaround only
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "mv x24, x4",        // SWDIO output
    "mv x22, x4",        // idle high
    "mv x2, x0",
    // ---- push results ----
  "40:",
    "mv x17, x11",       // result code → FIFO1
    "mv x17, x2",        // read data → FIFO1
    // Idle cycles: the DP/AP only advance on SWCLK edges, so stopping the clock
    // right after the parity bit leaves the AP transaction unfinished until the
    // next header is clocked in and the DP answers WAIT (measured: ~75% of AP
    // reads retried at 8 MHz). Clock 8 idle bits (SWDIO low) after pushing the
    // results, so the host pops them while the clocks run.
    "mv x23, x8",        // SWDIO low
    "li x6, 8",
  "42:",
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "addi x6, x6, -1",
    "bne x6, x0, 42b",
    "mv x22, x4",        // SWDIO idle high again
    "j 10b",
    // ---- seq_write (opcode 1): clock out `count` bits from following words ----
  "60:",
    "srli x6, x1, 16",   // bit count
    "mv x24, x4",        // SWDIO output
  "61:",
    "beq x6, x0, 66f",   // all bits done: do NOT pull another word. A count
                         // that is an exact multiple of 32 must not fetch a
                         // nonexistent trailing word, or the core halts on the
                         // empty FIFO and eats the next command as data.
    "mv x2, x16",        // next data word (halts)
    "li x15, 32",        // bits available in this word
  "62:",
    "beq x6, x0, 66f",   // all bits done
    "andi x7, x2, 1",
    "srli x2, x2, 1",
    "beq x7, x0, 63f",
    "mv x22, x4",        // drive high
    "j 64f",
  "63:",
    "mv x23, x8",        // drive low
  "64:",
    "mv x23, x9",
    "mv x20, x0",
    "mv x22, x5",
    "mv x20, x0",
    "addi x6, x6, -1",
    "addi x15, x15, -1",
    "bne x15, x0, 62b",  // more bits in this word
    "j 61b",             // fetch next word
  "66:",
    "mv x22, x4",        // idle high
    "mv x17, x0",        // completion token → FIFO1
    "j 10b"
);

/// nRESET pin, driven through the HAL service's IOX server (rare toggles).
struct ResetPin {
    iox: Arc<IoxHal>,
    port: IoxPort,
    pin: u8,
    is_output: bool,
}

impl ResetPin {
    fn new(iox: Arc<IoxHal>, port: IoxPort, pin: u8) -> Self {
        iox.setup_pin(
            port,
            pin,
            Some(IoxDir::Input),
            Some(IoxFunction::Gpio),
            Some(IoxEnable::Enable),
            None,
            None,
            Some(IoxDriveStrength::Drive4mA),
        );
        Self { iox, port, pin, is_output: false }
    }
    fn to_output(&mut self, high: bool) {
        self.write(high);
        self.iox.set_gpio_pin_dir(self.port, self.pin, IoxDir::Output);
        self.is_output = true;
    }
    fn to_input(&mut self) {
        self.iox.set_gpio_pin_dir(self.port, self.pin, IoxDir::Input);
        self.is_output = false;
    }
    fn write(&mut self, high: bool) {
        self.iox
            .set_gpio_pin_value(self.port, self.pin, if high { IoxValue::High } else { IoxValue::Low });
    }
    fn read(&mut self) -> bool {
        self.iox.get_gpio_pin_value(self.port, self.pin) == IoxValue::High
    }
}

pub struct BioSwd {
    _bio_ss: Bio,
    // handles must outlive their CoreCsr views
    _tx_handle: CoreHandle,
    _rx_handle: CoreHandle,
    tx: CoreCsr,
    rx: CoreCsr,
    reset: ResetPin,
    grant: ResourceGrant,
    tt: ticktimer::Ticktimer,
}

impl BioSwd {
    /// `nreset` is the (port, pin) of the nRESET line. SWCLK/SWDIO are fixed to
    /// the dabao header pins (PB1/PB2) by the kernel's hardcoded BIO bits.
    pub fn new(nreset: (IoxPort, u8), swd_freq_hz: u32) -> Result<Self, BioError> {
        log::info!("bioswd: connecting to BIO server");
        let mut bio_ss = Bio::new();
        let spec = ResourceSpec {
            claimer: CLAIMER.to_string(),
            cores: vec![CoreRequirement::Any],
            fifos: vec![Fifo::Fifo0, Fifo::Fifo1],
            static_pins: vec![],
            dynamic_pin_count: 2,
        };
        log::info!("bioswd: claiming resources");
        let grant = bio_ss.claim_resources(&spec).map_err(|_| BioError::ResourceInUse)?;
        // Each SWD bit costs two quanta (clock low half, clock high half), so
        // the quantum rate is twice the SWD bit rate.
        let config = CoreConfig { clock_mode: ClockMode::TargetFreqInt(swd_freq_hz.saturating_mul(2)) };
        log::info!("bioswd: init_core {:?}", grant.cores);
        let freq = bio_ss.init_core(grant.cores[0], swd_kernel(), config)?;
        log::info!("bioswd: init_core ok, actual quantum freq = {:?} Hz, code len = {}", freq, swd_kernel().0.len());

        // One IOX service connection for everything below (pad setup, BIO mux,
        // nRESET). Opening several connections to the HAL service from one
        // process is unnecessary and is a difference from the known-good
        // IPC transport, which shares a single IoxHal.
        let iox = Arc::new(IoxHal::new());
        // Electrical setup of the SWD pads, like the other BIO drivers do before
        // handing the pins to the BIO mux: schmitt input (SWDIO is sampled while an
        // input), no pullup (the target drives the idle level), 4 mA drive like the
        // IPC/GPIO transport used. Without this the pads sit at reset defaults.
        {
            for (port, pin) in [(IoxPort::PB, 1u8), (IoxPort::PB, 2u8)] {
                // function AND direction left untouched (None): the BIO mux sets
                // AF1 below, and the IOX GPIO OE register must not be forced to
                // "input" here — if IOX OE gates the pad even in BIO mode, a forced
                // input would silently block the BIO's output. (The working BIO
                // output users, ws2812 and dabao_selftest, never touch direction.)
                iox.setup_pin(
                    port,
                    pin,
                    None,
                    None,
                    Some(IoxEnable::Enable),   // schmitt trigger
                    Some(IoxEnable::Disable),  // no pullup
                    None,
                    Some(IoxDriveStrength::Drive4mA),
                );
            }
        }
        // Route PB1/PB2 to the BIO: AF1 + PIOSEL bit, programmed through the IOX
        // service exactly like av_trng does. This returns the BIO bit the mux
        // wired (15 - pin), which must match the kernel's hardcoded masks.
        log::info!("bioswd: claim pins");
        bio_ss.claim_dynamic_pin(SWCLK_BIT, CLAIMER).map_err(|_| BioError::ResourceInUse)?;
        bio_ss.claim_dynamic_pin(SWDIO_BIT, CLAIMER).map_err(|_| BioError::ResourceInUse)?;
        log::info!("bioswd: map pins to BIO (bit=pin, SetOnly)");
        let mut io_config = IoConfig::default();
        io_config.mapped = SWCLK_MASK | SWDIO_MASK;
        // Overwrite, like every working BIO user (dabao_selftest, ws2812, captouch):
        // it walks all 32 bits and *clears* SFR_IO_OE_INV / O_INV / I_INV and
        // SYNC_BYPASS for them. SetOnly ORs into those registers, so any stale
        // inversion left by an earlier run (or the old 15-pin experiments) would
        // silently invert/disable our outputs. Our two bits are the only ones
        // mapped; the console UART (PB13/14) is AF1 UART, not PIOSEL, so
        // Overwrite clearing other PIOSEL bits is harmless here.
        io_config.mode = IoConfigMode::Overwrite;
        io_config.oe_inv = 0;
        io_config.o_inv = 0;
        io_config.i_inv = 0;
        io_config.sync_bypass = 0;
        io_config.snap_inputs = None;
        io_config.snap_outputs = None;
        bio_ss.setup_io_config(io_config).map_err(|_| BioError::InternalError)?;
        // Start the core only now, after the pads are routed to the BIO — the same
        // order as ws2812/av_trng/captouch. Starting it earlier meant the kernel
        // programmed x24/x26 while PIOSEL still pointed the pads at the GPIO block.
        log::info!("bioswd: set_core_run_state (after io_config)");
        bio_ss.set_core_run_state(&grant, true);
        for &core in grant.cores.iter() {
            bio_ss.debug(core);
        }

        log::info!("bioswd: get_core_handle");
        let tx_handle = unsafe { bio_ss.get_core_handle(Fifo::Fifo0) }?.ok_or(BioError::ResourceInUse)?;
        let rx_handle = unsafe { bio_ss.get_core_handle(Fifo::Fifo1) }?.ok_or(BioError::ResourceInUse)?;
        log::info!("bioswd: engine ready");
        let tx = CoreCsr::from_handle(&tx_handle);
        let rx = CoreCsr::from_handle(&rx_handle);

        Ok(Self {
            _bio_ss: bio_ss,
            _tx_handle: tx_handle,
            _rx_handle: rx_handle,
            tx,
            rx,
            reset: ResetPin::new(iox.clone(), nreset.0, nreset.1),
            grant,
            tt: ticktimer::Ticktimer::new().unwrap(),
        })
    }

}

/// FIFO-level polls before `wait_results` falls back to the timed loop.
const SPIN_POLLS: u32 = 4000;

impl BioSwd {
    fn push_cmd(&mut self, word: u32) {
        self.tx.csr.wo(bio_bdma::SFR_TXF0, word);
    }

    /// Wait until at least `n` result words are in FIFO1. Bounded: a kernel
    /// that never answers must not wedge the whole probe, and on timeout we
    /// dump the BIO state so the failure is diagnosable over the RSP log.
    fn wait_results(&self, n: u32) -> bool {
        // A single SWD transfer at 1 MHz is <100 us; a working kernel fills the
        // FIFO well within a handful of yields. Keep this short so a broken
        // kernel fails fast instead of stalling connect retries for minutes.
        // Wall-clock bounded: yield_slice() returns almost immediately when no
        // other process is runnable, so counting yields is not a time budget.
        // Fast path: spin on the FIFO level without touching the ticktimer.
        // One transfer is ~25-50 us of wire time, and `elapsed_ms()` is an IPC
        // round trip that alone costs a comparable amount; consulting it per
        // transfer made the host-side overhead (~70 us/word) dominate the
        // SWD clock. A few thousand CSR reads cover several transfers' worth
        // of wire time before we fall back to the timed, yielding loop.
        for _ in 0..SPIN_POLLS {
            if self.rx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL1) >= n {
                return true;
            }
        }
        let t0 = self.tt.elapsed_ms();
        loop {
            if self.rx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL1) >= n {
                return true;
            }
            if self.tt.elapsed_ms() - t0 > 50 {
                break;
            }
            xous::yield_slice();
        }
        // Report only the first few timeouts: this sits on the SWD hot path and
        // the BIO debug readback is a blocking IPC to the BIO server.
        use core::sync::atomic::{AtomicU32, Ordering};
        static REPORTED: AtomicU32 = AtomicU32::new(0);
        if REPORTED.fetch_add(1, Ordering::Relaxed) < 3 {
            let lvl0 = self.tx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL0);
            let lvl1 = self.rx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL1);
            diag::set(&diag::LAST_LVL0, lvl0);
            diag::set(&diag::LAST_LVL1, lvl1);
            log::warn!(
                "bioswd: wait_results timeout (want {}): fifo0(tx) level={} fifo1(rx) level={}",
                n, lvl0, lvl1
            );
            for &core in self.grant.cores.iter() {
                self._bio_ss.debug(core);
            }
        }
        diag::inc(&diag::TIMEOUTS);
        false
    }

    fn pop_result(&self) -> u32 {
        self.rx.csr.r(bio_bdma::SFR_RXF1)
    }

    /// Clock out `count` bits (LSB first from `data`) via the seq_write opcode.
    fn seq_write(&mut self, count: usize, data: &[u8]) -> Result<(), DapError> {
        if count > data.len() * 8 {
            return Err(DapError::InvalidCommand);
        }
        diag::inc(&diag::SEQ_WRITES);
        let cmd = (1u32 << 8) | ((count as u32) << 16);
        self.push_cmd(cmd);
        let words = (count + 31) / 32;
        for w in 0..words {
            let mut word = 0u32;
            for b in 0..32 {
                let bit_idx = w * 32 + b;
                if bit_idx < count && (data[bit_idx / 8] & (1 << (bit_idx % 8))) != 0 {
                    word |= 1 << b;
                }
            }
            self.push_cmd(word);
        }
        if !self.wait_results(1) {
            return Err(DapError::InvalidCommand);
        }
        let _ = self.pop_result();
        Ok(())
    }
}

impl DapTransport for BioSwd {
    fn capabilities(&self) -> DapCapabilities {
        DapCapabilities::SWD
    }

    fn connect(&mut self, port: ConnectPort, _config: &DapConfig) -> Result<ActivePort, DapError> {
        match port {
            ConnectPort::Default | ConnectPort::Swd => {
                diag::inc(&diag::CONNECTS);
                self.reset.to_output(true);
                Ok(ActivePort::Swd)
            }
            ConnectPort::Jtag => Err(DapError::NotSupported),
        }
    }

    fn disconnect(&mut self, _config: &DapConfig) -> Result<(), DapError> {
        self.reset.to_input();
        Ok(())
    }

    fn swj_sequence(&mut self, _config: &DapConfig, count: usize, data: &[u8]) -> Result<(), DapError> {
        self.seq_write(count, data)
    }

    fn swj_pins(
        &mut self,
        config: &DapConfig,
        output: SwjPins,
        select: SwjPins,
        wait_us: u32,
    ) -> Result<SwjPins, DapError> {
        // Only nRESET is CPU-controllable; SWCLK/SWDIO belong to the BIO core.
        if select.contains(SwjPins::N_RESET) {
            if self.reset.is_output {
                self.reset.write(output.contains(SwjPins::N_RESET));
            } else {
                self.reset.to_output(output.contains(SwjPins::N_RESET));
            }
        }
        let wait_us = wait_us.min(3_000_000);
        let cycles = (config.core_clock_hz as u64 * wait_us as u64 / 1_000_000) as u32;
        SpinDelay.delay_cycles(cycles);

        let mut input = SwjPins::empty();
        if self.reset.read() {
            input |= SwjPins::N_RESET;
        }
        Ok(input)
    }

    fn swj_clock(&mut self, _config: &mut DapConfig, frequency_hz: u32) -> Result<(), DapError> {
        if frequency_hz == 0 {
            return Err(DapError::InvalidCommand);
        }
        self._bio_ss.update_bio_freq(frequency_hz.saturating_mul(2));
        Ok(())
    }

    fn swd_transfer(
        &mut self,
        _config: &DapConfig,
        request: SwdRequest,
        data: u32,
    ) -> Result<u32, DapError> {
        diag::inc(&diag::TRANSFERS);
        // Full SWD request header, LSB first on the wire:
        //   Start(1) APnDP RnW A2 A3 Parity Stop(0) Park(1)
        // The kernel shifts out exactly the 8 low bits of the command word, so
        // the header must be assembled here (same as rust-dap's PIO transport;
        // the bit-bang transport builds it bit by bit instead).
        let req4 = (request.bits() & 0x0f) as u32;
        let parity = req4.count_ones() & 1;
        let header = ((req4 | (parity << 4)) << 1) | 0x81;
        diag::set(&diag::LAST_REQ, header);
        self.push_cmd(header); // opcode 0 in bits 8..9 = 0
        self.push_cmd(data);
        if !self.wait_results(2) {
            // drain whatever partial result may be there so the stream realigns
            while self.rx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL1) > 0 {
                let _ = self.pop_result();
            }
            return Err(DapError::SwdError(7));
        }
        let code = self.pop_result();
        let rdata = self.pop_result();
        diag::set(&diag::LAST_CODE, code);
        diag::set(&diag::LAST_RDATA, rdata);
        diag::inc(&diag::CODES[match code { 0..=7 => code as usize, 0x10 => 8, _ => 9 }]);
        let is_read = request.contains(SwdRequest::RnW);
        diag::inc(if is_read { &diag::READS } else { &diag::WRITES });
        if code == 1 {
            diag::inc(if is_read { &diag::READS_OK } else { &diag::WRITES_OK });
            diag::set(&diag::LAST_OK_REQ, header);
        } else {
            diag::set(&diag::LAST_BAD_REQ, header);
        }
        match code {
            1 => { diag::inc(&diag::OK); Ok(rdata) }
            RESULT_PARITY_ERR => Err(DapError::SwdError(DAP_TRANSFER_MISMATCH)),
            ack => Err(DapError::SwdError(ack as u8)),
        }
    }

    fn swd_write_bits(&mut self, _config: &DapConfig, count: usize, data: &[u8]) -> Result<(), DapError> {
        self.seq_write(count, data)
    }

    /// Take/release the SWDIO output driver. `write_targetsel` calls this with
    /// `true` before streaming the ACK-less TARGETSEL transfer via
    /// `swd_write_bits`; the default trait impl returns NotSupported, which
    /// silently aborted multidrop selection. A zero-length seq_write makes the
    /// kernel set SWDIO to output (its first action) without clocking anything.
    fn swd_output_enable(&mut self, enable: bool) -> Result<(), DapError> {
        if enable {
            self.seq_write(0, &[])
        } else {
            // Releasing to input is only meaningful mid-transfer, which the
            // kernel manages itself; nothing to do here.
            Ok(())
        }
    }

    fn diag_report(&self, out: &mut dyn core::fmt::Write) {
        let lvl0 = self.tx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL0);
        let lvl1 = self.rx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL1);
        let _ = writeln!(
            out,
            "bioswd: connects={} seq_writes={} transfers={} ok={} timeouts={}",
            diag::get(&diag::CONNECTS), diag::get(&diag::SEQ_WRITES),
            diag::get(&diag::TRANSFERS), diag::get(&diag::OK), diag::get(&diag::TIMEOUTS)
        );
        let _ = writeln!(
            out,
            "bioswd: ack histogram [0..7,par,other]={:?} reads={}/{} writes={}/{}",
            diag::CODES.iter().map(diag::get).collect::<Vec<u32>>(),
            diag::get(&diag::READS_OK), diag::get(&diag::READS),
            diag::get(&diag::WRITES_OK), diag::get(&diag::WRITES)
        );
        let _ = writeln!(
            out,
            "bioswd: last req=0x{:02x} code=0x{:x} rdata=0x{:08x}; fifo0(tx)={} fifo1(rx)={} (at last timeout: {}/{})",
            diag::get(&diag::LAST_REQ), diag::get(&diag::LAST_CODE), diag::get(&diag::LAST_RDATA),
            lvl0, lvl1, diag::get(&diag::LAST_LVL0), diag::get(&diag::LAST_LVL1)
        );
        let _ = writeln!(out, "bioswd: core={:?} swclk=BIO{} swdio=BIO{}", self.grant.cores, SWCLK_BIT, SWDIO_BIT);
        let _ = writeln!(
            out,
            "rsp-rx: dropped_total={} high_water={} (queue limit {})",
            crate::conn::RX_DROPPED_TOTAL.load(core::sync::atomic::Ordering::Relaxed),
            crate::conn::RX_HIGH_WATER.load(core::sync::atomic::Ordering::Relaxed),
            16384
        );
    }
}

impl BioSwd {
    /// Log the SWD engine diagnostics (also available over RSP via `monitor diag`).
    pub fn log_diag(&self, tag: &str) {
        let lvl0 = self.tx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL0);
        let lvl1 = self.rx.csr.rf(bio_bdma::SFR_FLEVEL_PCLK_REGFIFO_LEVEL1);
        log::info!(
            "bioswd[{}]: ack histogram [0..7,par,other]={:?}",
            tag,
            diag::CODES.iter().map(|a| a.load(core::sync::atomic::Ordering::Relaxed)).collect::<heapless_vec::V>()
        );
        log::info!(
            "bioswd[{}]: reads={} reads_ok={} writes={} writes_ok={} last_ok_hdr={:#04x} last_bad_hdr={:#04x}",
            tag,
            diag::get(&diag::READS), diag::get(&diag::READS_OK), diag::get(&diag::WRITES), diag::get(&diag::WRITES_OK),
            diag::get(&diag::LAST_OK_REQ), diag::get(&diag::LAST_BAD_REQ)
        );
        log::info!(
            "bioswd[{}]: connects={} seq_writes={} transfers={} ok={} timeouts={} last_req={:#04x} last_code={:#x} last_rdata={:#010x} fifo0={} fifo1={}",
            tag,
            diag::get(&diag::CONNECTS), diag::get(&diag::SEQ_WRITES), diag::get(&diag::TRANSFERS),
            diag::get(&diag::OK), diag::get(&diag::TIMEOUTS), diag::get(&diag::LAST_REQ),
            diag::get(&diag::LAST_CODE), diag::get(&diag::LAST_RDATA), lvl0, lvl1
        );
    }
}

impl Drop for BioSwd {
    fn drop(&mut self) {
        for &core in self.grant.cores.iter() {
            let _ = self._bio_ss.de_init_core(core);
        }
        let _ = self._bio_ss.release_dynamic_pin(SWCLK_BIT, CLAIMER);
        let _ = self._bio_ss.release_dynamic_pin(SWDIO_BIT, CLAIMER);
        let _ = self._bio_ss.release_resources(self.grant.grant_id);
    }
}

/// Busy-wait delay for reset settling and `swj_pins` waits.
pub struct SpinDelay;

impl Delay for SpinDelay {
    fn delay_cycles(&self, cycles: u32) {
        for _ in 0..cycles {
            unsafe { core::arch::asm!("nop", options(nomem, nostack)) };
        }
    }
}
