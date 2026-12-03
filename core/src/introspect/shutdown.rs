//! A local shutdown request addressed to one launcher instance.

use std::io::{self, Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::time::Duration;

const CONFIRMED: u8 = 1;

pub(super) struct Listener {
    socket: UnixListener,
    callers: Vec<UnixStream>,
    directory: tempfile::TempDir,
}

impl Listener {
    pub(super) fn new() -> io::Result<Self> {
        let directory = super::private_temp_dir("raio-stop-")?;
        // macOS has a 104-byte sockaddr_un path, including its terminator.
        let directory = if socket_path(&directory).as_os_str().as_encoded_bytes().len() >= 104 {
            super::private_temp_dir_in("raio-stop-", Path::new("/tmp"))?
        } else {
            directory
        };
        let socket = UnixListener::bind(socket_path(&directory))?;
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            callers: Vec::new(),
            directory,
        })
    }

    pub(super) fn path(&self) -> PathBuf {
        socket_path(&self.directory)
    }

    fn accept_callers(&mut self) {
        while let Ok((caller, _)) = self.socket.accept() {
            self.callers.push(caller);
        }
    }

    pub(super) fn requested(&mut self) -> bool {
        let first = self.callers.is_empty();
        self.accept_callers();
        first && !self.callers.is_empty()
    }

    pub(super) fn confirm(&mut self) {
        self.accept_callers();
        for caller in &mut self.callers {
            let _ = caller.write_all(&[CONFIRMED]);
        }
    }
}

fn socket_path(directory: &tempfile::TempDir) -> PathBuf {
    directory.path().join("socket")
}

pub(super) fn request(path: &Path, timeout: Duration) -> io::Result<()> {
    wait_for_confirmation(UnixStream::connect(path)?, timeout)
}

fn wait_for_confirmation(mut socket: UnixStream, timeout: Duration) -> io::Result<()> {
    if timeout.is_zero() {
        socket.set_nonblocking(true)?;
    } else {
        socket.set_read_timeout(Some(timeout))?;
    }
    let mut response = [0];
    match socket.read_exact(&mut response) {
        Ok(()) if response == [CONFIRMED] => Ok(()),
        Ok(()) => Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "invalid shutdown confirmation",
        )),
        Err(error) if error.kind() == io::ErrorKind::UnexpectedEof => Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            "launcher disconnected before confirming shutdown",
        )),
        Err(error)
            if matches!(
                error.kind(),
                io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
            ) =>
        {
            Err(io::Error::new(
                io::ErrorKind::TimedOut,
                format!("shutdown unconfirmed after {timeout:?}"),
            ))
        }
        Err(error) => Err(error),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disconnect_without_confirmation_reports_failure() {
        let (launcher, client) = UnixStream::pair().unwrap();
        drop(launcher);
        let error = wait_for_confirmation(client, Duration::from_secs(5)).unwrap_err();
        assert_eq!(error.kind(), io::ErrorKind::UnexpectedEof);
    }
}
