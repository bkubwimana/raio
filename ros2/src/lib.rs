//! ROS 2 topics as inputs of raio nodes (prototype, specs/004 P0).
//!
//! A [`RosInput`] subscribes to a topic on a thread of its own and sends each message to a raio
//! [`Action`](raio::app::Action) as a physical event, with its serialized bytes. The thread runs
//! no Python and the message never leaves the node's process. Any installed message type works:
//! the type support is loaded by name, and the bytes are the ROS wire format (CDR).

use std::ffi::{CString, c_char, c_int, c_void};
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
        data: *mut *const u8,
        length: *mut usize,
        error: *mut c_char,
        size: usize,
    ) -> c_int;
    fn raio_ros_close(subscription: *mut c_void);
}

/// A message as ROS delivered it.
#[derive(Clone, Debug)]
pub struct RosMessage {
    /// The serialized message (CDR), as on the wire.
    pub bytes: Vec<u8>,
    /// When the subscription took the message, in `CLOCK_MONOTONIC` nanoseconds.
    pub taken_ns: i64,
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
        Self { depth: 10, reliable: true }
    }
}

/// A subscription that takes serialized messages.
pub struct Subscription(*mut c_void);

// SAFETY: The subscription is used by one thread at a time; rcl allows moving it between threads.
unsafe impl Send for Subscription {}

const ERROR_SIZE: usize = 512;

fn error_text(buffer: &[c_char]) -> String {
    // SAFETY: The shim writes a NUL-terminated string into the buffer.
    unsafe { std::ffi::CStr::from_ptr(buffer.as_ptr()) }.to_string_lossy().into_owned()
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
            raio_ros_open(n, t, m, qos.depth, qos.reliable as c_int, error.as_mut_ptr(), ERROR_SIZE)
        };
        if handle.is_null() {
            return Err(error_text(&error));
        }
        Ok(Self(handle))
    }

    /// Take the next message, waiting up to `timeout`; the bytes are valid until the next take.
    pub fn take(&mut self, timeout: Duration) -> Result<Option<&[u8]>, String> {
        let (mut data, mut length) = (std::ptr::null(), 0);
        let mut error = [0 as c_char; ERROR_SIZE];
        let timeout = i64::try_from(timeout.as_nanos()).unwrap_or(i64::MAX);
        // SAFETY: The subscription is open; the out-pointers and error buffer are valid.
        let taken = unsafe {
            raio_ros_take(self.0, timeout, &mut data, &mut length, error.as_mut_ptr(), ERROR_SIZE)
        };
        match taken {
            // SAFETY: The shim points at its message buffer, which holds `length` bytes until
            // the next take, and `&mut self` prevents one meanwhile.
            1 => Ok(Some(unsafe { std::slice::from_raw_parts(data, length) })),
            0 => Ok(None),
            _ => Err(error_text(&error)),
        }
    }
}

impl Drop for Subscription {
    fn drop(&mut self) {
        // SAFETY: The handle came from raio_ros_open and is closed once.
        unsafe { raio_ros_close(self.0) }
    }
}

/// `CLOCK_MONOTONIC`, the clock of Python's `time.perf_counter_ns` on Linux.
pub fn monotonic_ns() -> i64 {
    let mut now = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: clock_gettime writes the timespec it is given.
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now) };
    now.tv_sec * 1_000_000_000 + now.tv_nsec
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
        qos: Qos,
        action: ActionHandle<RosMessage>,
    ) -> Result<Self, String> {
        let node = format!("raio_{}", std::process::id());
        let mut subscription = Subscription::open(&node, topic, message_type, qos)?;
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let thread = std::thread::spawn(move || {
            while !stopped.load(Ordering::Relaxed) {
                if let Some(bytes) = subscription.take(Duration::from_millis(100))? {
                    let taken_ns = monotonic_ns();
                    action.send(RosMessage { bytes: bytes.to_vec(), taken_ns });
                }
            }
            Ok(())
        });
        Ok(Self { stop, thread: Some(thread) })
    }

    /// Stop taking messages and return the thread's error, if any.
    pub fn stop(mut self) -> Result<(), String> {
        self.finish()
    }

    fn finish(&mut self) -> Result<(), String> {
        self.stop.store(true, Ordering::Relaxed);
        match self.thread.take() {
            Some(thread) => thread.join().map_err(|_| "the ROS thread panicked".to_string())?,
            None => Ok(()),
        }
    }
}

impl Drop for RosInput {
    fn drop(&mut self) {
        let _ = self.finish();
    }
}
