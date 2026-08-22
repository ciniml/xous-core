//! The GDB Remote Serial Protocol channel, carried on the USB CDC-ACM port
//! that `usb-bao1x` enumerates.
//!
//! `serial_wait_binary()` blocks until the host sends something, but the
//! gdbstub state machine needs a non-blocking read so it can poll the target
//! while GDB is quiet. A reader thread therefore owns the blocking call and
//! parks received bytes in a queue that the session loop drains.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex};

use gdbstub::conn::Connection;
use usb_bao1x::UsbHid;

/// Bytes received from the host but not yet consumed by the stub. Bounded so a
/// host that floods the port while the stub is busy in a long SWD operation
/// can't grow it without limit; the RSP recovers dropped bytes by retransmit.
/// A burst of GDB `X` (binary write) packets can arrive faster than the stub
/// consumes them: a 4 KiB `restore` is ~9 packets of ~520 B back to back. The
/// queue must hold the whole burst or the tail packet is dropped and GDB times
/// out waiting for its OK.
const RX_QUEUE_LIMIT: usize = 16384;

/// Total RX bytes dropped because the queue was full (readable via `monitor diag`).
pub static RX_DROPPED_TOTAL: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// High-water mark of the RX queue (readable via `monitor diag`).
pub static RX_HIGH_WATER: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[derive(Default)]
struct RxQueue {
    bytes: VecDeque<u8>,
    dropped: usize,
}

pub struct SerialConn {
    usb: UsbHid,
    rx: Arc<(Mutex<RxQueue>, Condvar)>,
    /// Coalesces the stub's per-byte writes into one IPC per flush.
    tx: Vec<u8>,
}

impl SerialConn {
    /// Hook the CDC port and spawn the reader thread.
    ///
    /// Note this claims the USB serial listener exclusively: the console
    /// injection used by `dabao-console` cannot be active at the same time, so
    /// the Xous log console stays on the physical UART (PB13/PB14).
    pub fn new() -> Self {
        let rx: Arc<(Mutex<RxQueue>, Condvar)> = Arc::new((Mutex::new(RxQueue::default()), Condvar::new()));
        std::thread::spawn({
            let rx = rx.clone();
            move || {
                // A second connection to the USB server: this thread blocks in
                // serial_wait_binary() for as long as the host is quiet, which
                // must not stall the session loop's writes.
                let usb = UsbHid::new();
                loop {
                    let data = usb.serial_wait_binary();
                    if data.is_empty() {
                        continue;
                    }
                    let (lock, cv) = &*rx;
                    let mut q = lock.lock().unwrap();
                    for b in data {
                        if q.bytes.len() >= RX_QUEUE_LIMIT {
                            q.dropped += 1;
                            RX_DROPPED_TOTAL.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                        } else {
                            q.bytes.push_back(b);
                        }
                    }
                    let hw = q.bytes.len() as u32;
                    RX_HIGH_WATER.fetch_max(hw, core::sync::atomic::Ordering::Relaxed);
                    cv.notify_all();
                }
            }
        });
        Self { usb: UsbHid::new(), rx, tx: Vec::new() }
    }

    /// Take one received byte, if any is waiting.
    pub fn read_byte(&mut self) -> Option<u8> {
        let (lock, _) = &*self.rx;
        lock.lock().unwrap().bytes.pop_front()
    }

    /// Block until at least one byte is available, or `timeout_ms` elapses.
    /// Lets the session loop idle without spinning when GDB is quiet and the
    /// target isn't running.
    pub fn wait_readable(&mut self, timeout_ms: u64) {
        let (lock, cv) = &*self.rx;
        let q = lock.lock().unwrap();
        if !q.bytes.is_empty() {
            return;
        }
        let _ = cv.wait_timeout(q, std::time::Duration::from_millis(timeout_ms));
    }

    /// Discard buffered input and push out pending output, so the next GDB
    /// session starts on a clean channel. Stale bytes from an ended session
    /// desync the next session's RSP framing.
    pub fn purge(&mut self) {
        let _ = Connection::flush(self);
        let (lock, _) = &*self.rx;
        let mut q = lock.lock().unwrap();
        q.bytes.clear();
        if q.dropped != 0 {
            log::warn!("dropped {} RX bytes since last purge", q.dropped);
            q.dropped = 0;
        }
    }
}

/// Borrow of the connection for one GDB session. The state machine takes its
/// connection by value, so handing it a reborrow lets the session loop rebuild
/// the stub per session while keeping ownership of the channel here.
pub struct ConnRef<'a>(pub &'a mut SerialConn);

impl ConnRef<'_> {
    pub fn read_byte(&mut self) -> Option<u8> { self.0.read_byte() }

    pub fn wait_readable(&mut self, timeout_ms: u64) { self.0.wait_readable(timeout_ms) }
}

impl Connection for ConnRef<'_> {
    type Error = xous::Error;

    fn write(&mut self, byte: u8) -> Result<(), Self::Error> { Connection::write(self.0, byte) }

    fn write_all(&mut self, buf: &[u8]) -> Result<(), Self::Error> { Connection::write_all(self.0, buf) }

    fn flush(&mut self) -> Result<(), Self::Error> { Connection::flush(self.0) }
}

impl Connection for SerialConn {
    type Error = xous::Error;

    fn write(&mut self, byte: u8) -> Result<(), Self::Error> {
        self.tx.push(byte);
        Ok(())
    }

    fn write_all(&mut self, buf: &[u8]) -> Result<(), Self::Error> {
        self.tx.extend_from_slice(buf);
        Ok(())
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        if !self.tx.is_empty() {
            // Hand the USB service at most one HS packet (512 B) per IPC and
            // flush after each, so the service's 1 KiB tx buffer never holds
            // more than one in-flight packet. Large 'm' responses (memory
            // dumps) were arriving corrupted past ~512 B when pushed in 3840 B
            // chunks; keeping the tx buffer shallow avoids the main-loop /
            // IRQ-poll contention on the usbd-serial buffer.
            for chunk in self.tx.chunks(512) {
                self.usb.serial_send(chunk)?;
                self.usb.serial_flush()?;
            }
            self.tx.clear();
        }
        self.usb.serial_flush()
    }
}
