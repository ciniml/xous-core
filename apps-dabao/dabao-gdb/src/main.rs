//! A standalone GDB server for the dabao board.
//!
//! The board becomes an SWD debug probe: GDB attaches to the USB CDC-ACM port
//! that `usb-bao1x` enumerates and speaks the Remote Serial Protocol directly,
//! with no OpenOCD or probe-rs in between.
//!
//!   gdb-multiarch -ex 'target remote /dev/ttyACMx' \
//!                 -ex 'set architecture armv4t' -ex 'info registers'
//!
//! The protocol side (register/memory access, breakpoints, flashing, RTT) is
//! `gdb-server-core` from the rust-dap tree; this crate supplies the SWD pins,
//! the USB serial channel, and the session loop.
//!
//! Wiring: PB1 = SWCLK, PB2 = SWDIO, PB3 = nRESET, plus a ground connection to
//! the target. Since the Xous console shares the USB serial port with the RSP
//! channel, keep the log console on the physical UART (PB13/PB14) while this
//! app runs.

mod bioswd;
mod conn;

use arm_debug::ArmDebug;
use bao1x_api::IoxPort;
use gdb_server_core::{core_tid, GdbTarget};
use gdbstub::common::Signal;
use gdbstub::stub::state_machine::GdbStubStateMachine;
use gdbstub::stub::{GdbStubBuilder, MultiThreadStopReason};
use rust_dap::{DapConfig, DapIdentity};

use bioswd::{BioSwd, SpinDelay};
use conn::{ConnRef, SerialConn};

/// SWD pins. All three are broken out on the dabao header and unused by the
/// bootloader (which reserves PB13/PB14 for the console and PC13 for SE0).
const SWCLK: (IoxPort, u8) = (IoxPort::PB, 1);
const SWDIO: (IoxPort, u8) = (IoxPort::PB, 2);
const NRESET: (IoxPort, u8) = (IoxPort::PB, 3);

/// Cycles to spin after SYSRESETREQ before reconnecting to the target, sized
/// for a target bootrom to come up (~16 ms of `nop`s at the bao1x fclk).
const RESET_SETTLE_CYCLES: u32 = 100_000;

/// How long the session loop parks when neither GDB nor the target has
/// anything to say. Only reached while the target is halted, so it costs
/// nothing but a little attach latency.
const IDLE_POLL_MS: u64 = 20;

type Swd = BioSwd;
type ProbeTarget = GdbTarget<Swd, SpinDelay>;

/// Poll RTT on every Nth Running-loop iteration (each iteration already does a
/// DHCSR read), so bridging doesn't double the SWD traffic while running.
const RTT_RUNNING_DECIMATION: u32 = 4;

/// Initial SWD bit rate for the BIO engine (Hz).
const SWD_FREQ_HZ: u32 = 8_000_000;

fn main() {
    log_server::init_wait().unwrap();
    log::set_max_level(log::LevelFilter::Info);
    log::info!("dabao-gdb: my PID is {}", xous::process::id());

    let tt = ticktimer::Ticktimer::new().unwrap();
    let hal = bao1x_hal_service::Hal::new();
    // The session loop spends long stretches bit-banging SWD; let other
    // processes (USB, log) run while it does.
    hal.set_preemption(true);

    // Wait for the rest of the system — notably the USB stack — to come up
    // before claiming the serial port.
    tt.sleep_ms(500).ok();

    // SWCLK/SWDIO are fixed to PB1/PB2 inside the BIO kernel; only nRESET is
    // passed as a CPU-driven GPIO. SWCLK/SWDIO consts below document the wiring.
    let _ = (SWCLK, SWDIO);
    let swd = BioSwd::new(NRESET, SWD_FREQ_HZ).expect("couldn't bring up BIO SWD engine");
    let config = DapConfig::new(
        DapIdentity {
            serial_number: "dabao-gdb",
            product: "dabao GDB server",
            ..DapIdentity::default()
        },
        bao1x_hal::board::DEFAULT_FCLK_FREQUENCY,
    );
    let mut target = ProbeTarget::new(ArmDebug::new(swd, config), SpinDelay, RESET_SETTLE_CYCLES, 0, 0);

    let mut conn = SerialConn::new();
    log::info!("dabao-gdb: SWCLK={:?}{} SWDIO={:?}{} nRESET={:?}{}", SWCLK.0, SWCLK.1, SWDIO.0, SWDIO.1, NRESET.0, NRESET.1);

    // Connect and halt before the first session so GDB attaches to a stopped
    // target, then drop anything a fast-attaching GDB piled up meanwhile.
    target.connect_and_halt();
    conn.purge();
    target.transport_mut().log_diag("after connect_and_halt");
    {
        let d = target.diag();
        log::info!(
            "dabao-gdb: connect: attempts={} ok_attempt={:#x} detect={:#x} halt={:#x} dhcsr={:#x} dpidr={:#010x}",
            d[0], d[1], d[2], d[3], d[4], d[6]
        );
    }
    log::info!("dabao-gdb: ready for GDB on the USB serial port");

    // One iteration per GDB session. The state machine carries per-session
    // protocol state (notably no-ack mode), so it must be rebuilt after every
    // disconnect: the next GDB starts in ack mode and its leading '+' would
    // error a stub still in no-ack mode.
    let mut packet_buffer = [0u8; 4096];
    let mut rtt_tick: u32 = 0;
    loop {
        let gdb = match GdbStubBuilder::new(ConnRef(&mut conn)).with_packet_buffer(&mut packet_buffer).build() {
            Ok(g) => g,
            Err(e) => {
                log::error!("couldn't build gdb stub: {:?}", e);
                return;
            }
        };
        let mut sm = match gdb.run_state_machine(&mut target) {
            Ok(sm) => sm,
            Err(e) => {
                log::error!("couldn't start gdb session: {:?}", e);
                return;
            }
        };

        // Drive this session until GDB disconnects. A gdbstub error (e.g. a
        // new GDB attaching while the previous session is still Running) ends
        // the session the same way; the outer loop then rebuilds the stub.
        loop {
            let next = match sm {
                GdbStubStateMachine::Idle(mut inner) => match inner.borrow_conn().read_byte() {
                    Some(b) => inner
                        .incoming_data(&mut target, b)
                        .inspect_err(|e| log::warn!("dabao-gdb: session error (idle): {:?}", e))
                        .ok(),
                    None => {
                        inner.borrow_conn().wait_readable(IDLE_POLL_MS);
                        Some(GdbStubStateMachine::Idle(inner))
                    }
                },
                GdbStubStateMachine::Running(mut inner) => {
                    if let Some(b) = inner.borrow_conn().read_byte() {
                        if b == b'$' {
                            // A command packet while the target runs: an all-stop
                            // GDB only sends Ctrl-C (0x03) or acks here, so this is
                            // a *new* GDB whose previous session went away without
                            // detaching (host closed the port while running).
                            // Feeding it to this stub would answer its qSupported
                            // in the old session's no-ack mode — no '+' — which GDB
                            // ignores and retransmits until it finally NACKs,
                            // ~80 s later. End the session instead: the loop below
                            // halts + reconnects and purges, and GDB's retransmit
                            // (after remotetimeout) meets a fresh stub.
                            log::info!("dabao-gdb: command packet while running; new GDB, ending stale session");
                            None
                        } else {
                            // Typically a Ctrl-C (0x03) to interrupt the target.
                            inner
                                .incoming_data(&mut target, b)
                                .inspect_err(|e| log::warn!("dabao-gdb: session error (running): {:?}", e))
                                .ok()
                        }
                    } else if let Some(reason) = target.poll_stopped() {
                        // A core stopped on its own (breakpoint / watchpoint /
                        // step done); the others were halted with it.
                        inner
                            .report_stop(&mut target, reason)
                            .inspect_err(|e| log::warn!("dabao-gdb: session error (stop report): {:?}", e))
                            .ok()
                    } else {
                        // Bridge the target's RTT up channel (after `monitor rtt
                        // attach`) into GDB's console as `O` packets. The USB
                        // stack has no spare endpoint for a second CDC port, so
                        // the RSP channel carries it; decimated because every
                        // iteration already costs a DHCSR read over SWD.
                        rtt_tick = rtt_tick.wrapping_add(1);
                        if rtt_tick % RTT_RUNNING_DECIMATION == 0 {
                            target.rtt_emit_console(inner.borrow_conn());
                        }
                        Some(GdbStubStateMachine::Running(inner))
                    }
                }
                GdbStubStateMachine::CtrlCInterrupt(inner) => {
                    target.halt_running(None);
                    inner
                        .interrupt_handled(
                            &mut target,
                            Some(MultiThreadStopReason::SignalWithThread {
                                tid: core_tid(0),
                                signal: Signal::SIGINT,
                            }),
                        )
                        .ok()
                }
                GdbStubStateMachine::Disconnected(_) => None,
            };
            match next {
                Some(s) => sm = s,
                None => break,
            }
        }

        target.note_session_end();
        log::info!("dabao-gdb: session ended; reconnecting to target");
        // Drop the ended session's stale RX, re-establish the link (which may
        // pulse nRESET to recover a wedged target), then purge again: a GDB
        // that attached during the slow reconnect will have retransmitted its
        // opening qSupported, and processing the stale copies desyncs framing.
        conn.purge();
        target.connect_and_halt();
        conn.purge();
    }
}
