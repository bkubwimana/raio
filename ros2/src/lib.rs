//! ROS 2 topics as inputs of raio nodes (prototype, specs/004 P0).
//!
//! A [`RosInput`] subscribes to a topic on a thread of its own and sends each message to a raio
//! [`Action`](raio::app::Action) as a physical event, with its serialized bytes. The thread runs
//! no Python and the message never leaves the node's process. Any installed message type works:
//! the type support is loaded by name, and the bytes are the ROS wire format (CDR).
//!
//! A message is taken into one of a few buffers that ROS reuses, and the node borrows that
//! buffer until it drops the message, so the bytes are never copied. If the node holds every
//! buffer, the next message is copied instead.

use std::ffi::{CString, c_char, c_int, c_void};
use std::ops::Deref;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;
use std::time::Duration;

use raio::app::ActionHandle;

unsafe extern "C" {
    fn raio_ros_open(
        node: *const c_char,
        topic: *const c_char,
        message_type: *const c_char,
        depth: usize,
        reliable: c_int,
        error: *mut c_char,
        size: usize,
    ) -> *mut c_void;
    fn raio_ros_take(
        subscription: *mut c_void,
        timeout_ns: i64,
        slot: *mut c_int,
        data: *mut *const u8,
        length: *mut usize,
        error: *mut c_char,
        size: usize,
    ) -> c_int;
    fn raio_ros_release(subscription: *mut c_void, slot: c_int);
    fn raio_ros_close(subscription: *mut c_void);
}

/// A message as ROS delivered it.
pub struct RosMessage {
    bytes: Bytes,
    /// When the subscription took the message, in `CLOCK_MONOTONIC` nanoseconds.
    pub taken_ns: i64,
    /// When the input sent it to the node, after copying it if it was copied.
    pub sent_ns: i64,
}

impl RosMessage {
    /// The serialized message (CDR), as on the wire.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// True if the message borrows a ROS buffer, false if it was copied.
    pub fn is_loaned(&self) -> bool {
        matches!(self.bytes, Bytes::Loaned(_))
    }
}

enum Bytes {
    Loaned(Loan),
    Copied(Vec<u8>),
}

impl Deref for Bytes {
    type Target = [u8];

    fn deref(&self) -> &[u8] {
        match self {
            Bytes::Loaned(loan) => loan,
            Bytes::Copied(bytes) => bytes,
        }
    }
}

/// A message buffer that the subscription lent; dropping it gives the buffer back.
pub struct Loan {
    subscription: Arc<Handle>,
    slot: c_int,
    data: *const u8,
    length: usize,
}

// SAFETY: The buffer is not written while it is on loan, and its release is atomic.
unsafe impl Send for Loan {}

impl Deref for Loan {
    type Target = [u8];

    fn deref(&self) -> &[u8] {
        // SAFETY: The buffer holds `length` bytes and stays unchanged until the loan is dropped;
        // `subscription` keeps it allocated.
        unsafe { std::slice::from_raw_parts(self.data, self.length) }
    }
}

impl Drop for Loan {
    fn drop(&mut self) {
        // SAFETY: The slot was lent by this subscription and is released once.
        unsafe { raio_ros_release(self.subscription.0, self.slot) }
    }
}

/// What a take returns: a loaned buffer, or a scratch buffer that the next take overwrites.
pub enum Taken<'a> {
    Loaned(Loan),
    Scratch(&'a [u8]),
}

/// The quality of service of a subscription.
#[derive(Clone, Copy, Debug)]
pub struct Qos {
    pub depth: usize,
    pub reliable: bool,
}

impl Default for Qos {
    /// Reliable, keeping the last 10 messages: the rclpy default for `create_subscription(.., 10)`.
    fn default() -> Self {
        Self {
            depth: 10,
            reliable: true,
        }
    }
}

/// An open subscription, closed once the subscription and every loan are gone.
struct Handle(*mut c_void);

// SAFETY: Only the `Subscription` takes; loans only release, which the shim makes atomic.
unsafe impl Send for Handle {}
unsafe impl Sync for Handle {}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: The handle came from raio_ros_open, and nothing uses it any more.
        unsafe { raio_ros_close(self.0) }
    }
}

/// A subscription that takes serialized messages.
pub struct Subscription(Arc<Handle>);

const ERROR_SIZE: usize = 512;

fn error_text(buffer: &[c_char]) -> String {
    // SAFETY: The shim writes a NUL-terminated string into the buffer.
    unsafe { std::ffi::CStr::from_ptr(buffer.as_ptr()) }
        .to_string_lossy()
        .into_owned()
}

impl Subscription {
    /// Subscribe to a topic of a type such as `sensor_msgs/msg/Image`.
    pub fn open(node: &str, topic: &str, message_type: &str, qos: Qos) -> Result<Self, String> {
        let text = |s: &str| CString::new(s).map_err(|e| e.to_string());
        let (node, topic, message_type) = (text(node)?, text(topic)?, text(message_type)?);
        let mut error = [0 as c_char; ERROR_SIZE];
        // SAFETY: The strings outlive the call; the error buffer has the size passed.
        let handle = unsafe {
            let (n, t, m) = (node.as_ptr(), topic.as_ptr(), message_type.as_ptr());
            raio_ros_open(
                n,
                t,
                m,
                qos.depth,
                qos.reliable as c_int,
                error.as_mut_ptr(),
                ERROR_SIZE,
            )
        };
        if handle.is_null() {
            return Err(error_text(&error));
        }
        Ok(Self(Arc::new(Handle(handle))))
    }

    /// Take the next message, waiting up to `timeout`.
    pub fn take(&mut self, timeout: Duration) -> Result<Option<Taken<'_>>, String> {
        let (mut slot, mut data, mut length) = (0, std::ptr::null(), 0);
        let mut error = [0 as c_char; ERROR_SIZE];
        let timeout = i64::try_from(timeout.as_nanos()).unwrap_or(i64::MAX);
        // SAFETY: The subscription is open; the out-pointers and error buffer are valid.
        let taken = unsafe {
            raio_ros_take(
                self.0.0,
                timeout,
                &mut slot,
                &mut data,
                &mut length,
                error.as_mut_ptr(),
                ERROR_SIZE,
            )
        };
        match (taken, slot) {
            (1, -1) => {
                // SAFETY: The scratch buffer holds `length` bytes until the next take, which
                // `&mut self` prevents while the slice lives.
                Ok(Some(Taken::Scratch(unsafe {
                    std::slice::from_raw_parts(data, length)
                })))
            }
            (1, slot) => Ok(Some(Taken::Loaned(Loan {
                subscription: self.0.clone(),
                slot,
                data,
                length,
            }))),
            (0, _) => Ok(None),
            _ => Err(error_text(&error)),
        }
    }
}

/// `CLOCK_MONOTONIC`, the clock of Python's `time.perf_counter_ns` on Linux.
pub fn monotonic_ns() -> i64 {
    let mut now = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: clock_gettime writes the timespec it is given.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now) };
    now.tv_sec * 1_000_000_000 + now.tv_nsec
}

/// How an input hands messages to its node.
#[derive(Clone, Copy, Debug)]
pub struct Options {
    pub qos: Qos,
    /// Lend ROS buffers to the node; false copies every message, as P0 did.
    pub loan: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            qos: Qos::default(),
            loan: true,
        }
    }
}

/// A topic that feeds an action of a node until the input is dropped.
pub struct RosInput {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<Result<(), String>>>,
}

impl RosInput {
    /// Subscribe on a thread of its own and send every message to `action`.
    ///
    /// The subscription is opened before this returns, so an error surfaces here.
    pub fn start(
        topic: &str,
        message_type: &str,
        options: Options,
        action: ActionHandle<RosMessage>,
    ) -> Result<Self, String> {
        let node = format!("raio_{}", std::process::id());
        let mut subscription = Subscription::open(&node, topic, message_type, options.qos)?;
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let thread = std::thread::spawn(move || {
            while !stopped.load(Ordering::Relaxed) {
                let Some(taken) = subscription.take(Duration::from_millis(100))? else {
                    continue;
                };
                let taken_ns = monotonic_ns();
                let bytes = match taken {
                    Taken::Loaned(loan) if options.loan => Bytes::Loaned(loan),
                    Taken::Loaned(loan) => Bytes::Copied(loan.to_vec()),
                    Taken::Scratch(bytes) => Bytes::Copied(bytes.to_vec()),
                };
                let sent_ns = monotonic_ns();
                action.send(RosMessage {
                    bytes,
                    taken_ns,
                    sent_ns,
                });
            }
            Ok(())
        });
        Ok(Self {
            stop,
            thread: Some(thread),
        })
    }

    /// Stop taking messages and return the thread's error, if any.
    pub fn stop(mut self) -> Result<(), String> {
        self.finish()
    }

    fn finish(&mut self) -> Result<(), String> {
        self.stop.store(true, Ordering::Relaxed);
        match self.thread.take() {
            Some(thread) => thread
                .join()
                .map_err(|_| "the ROS thread panicked".to_string())?,
            None => Ok(()),
        }
    }
}

impl Drop for RosInput {
    fn drop(&mut self) {
        let _ = self.finish();
    }
}
