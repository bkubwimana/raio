//! `raio stop`: shut a running app down as ^C would.

use std::io;
use std::time::{Duration, Instant};

use raio::introspect::Registry;

use super::running_app;
use crate::Result;

#[derive(clap::Args, Debug)]
pub(crate) struct Args {
    /// The process id of the app, as `raio ps` lists it.
    pid: u32,
    /// How long to wait for the app to end, in seconds.
    #[arg(long, default_value_t = 10.0)]
    timeout: f64,
}

pub(crate) fn run(args: Args) -> Result<()> {
    let (pid, timeout) = (args.pid, Duration::from_secs_f64(args.timeout));
    // Only a registered launcher is signaled, so a mistyped id cannot interrupt another program.
    running_app(pid)?;
    let pid_t = libc::pid_t::try_from(pid).map_err(|e| e.to_string())?;
    // SAFETY: Sending a signal has no memory-safety preconditions.
    if unsafe { libc::kill(pid_t, libc::SIGINT) } != 0 {
        return Err(format!(
            "cannot interrupt {pid}: {}",
            io::Error::last_os_error()
        ));
    }
    // The launcher leaves the registry once all of its nodes have exited.
    let deadline = Instant::now() + timeout;
    while matches!(Registry::default().find(pid), Ok(Some(_))) {
        if Instant::now() >= deadline {
            return Err(format!("app {pid} still runs after {timeout:?}"));
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    Ok(())
}
