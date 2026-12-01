//! The `raio` command: inspect and control raio apps, whether their nodes are written in Rust or
//! in Python.
//!
//! It reads only what apps publish through [`raio::introspect`]: the description that an app
//! writes when asked, and the registry of running apps. It never joins an app's connections.

use std::ffi::OsString;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use clap::{Parser, Subcommand};
use raio::diagram::{Diagram, PortKind};
use raio::introspect::{self, AppEntry, Description, Registry};

/// Inspect and control raio apps.
#[derive(Parser, Debug)]
#[command(name = "raio", version = raio::VERSION, disable_version_flag = true)]
struct Cli {
    /// Print version
    #[arg(short = 'V', short_alias = 'v', long, action = clap::ArgAction::Version)]
    version: Option<bool>,
    #[command(subcommand)]
    command: Commands,
}

#[derive(Subcommand, Debug)]
enum Commands {
    /// List the raio apps that run on this machine.
    Ps {
        /// Print the registry entries as JSON.
        #[arg(long)]
        json: bool,
    },
    /// Show the nodes, ports, tasks and connections of an app.
    Graph {
        /// The process id of a running app, a Python file, or a program; arguments for the
        /// program follow `--`.
        target: String,
        /// Arguments for the program.
        #[arg(last = true)]
        args: Vec<OsString>,
        /// Print the description as JSON.
        #[arg(long, conflicts_with = "output")]
        json: bool,
        /// Draw the diagram to this SVG file.
        #[arg(short, long)]
        output: Option<PathBuf>,
    },
    /// Shut a running app down, as ^C in its terminal would, and wait until it has ended.
    Stop {
        /// The process id of the app, as `raio ps` lists it.
        pid: u32,
        /// How long to wait for the app to end, in seconds.
        #[arg(long, default_value_t = 10.0)]
        timeout: f64,
    },
}

/// An error that ends the command with a message.
type Result<T> = std::result::Result<T, String>;

/// Run the command with these arguments, the first of which names the program; return the exit
/// status.
pub fn main(args: impl IntoIterator<Item = impl Into<OsString> + Clone>) -> i32 {
    let cli = match Cli::try_parse_from(args) {
        Ok(cli) => cli,
        Err(error) => {
            let _ = error.print();
            return error.exit_code();
        }
    };
    let outcome = match cli.command {
        Commands::Ps { json } => ps(json),
        Commands::Graph {
            target,
            args,
            json,
            output,
        } => graph(&target, &args, json, output.as_deref()),
        Commands::Stop { pid, timeout } => stop(pid, Duration::from_secs_f64(timeout)),
    };
    match outcome {
        Ok(()) => 0,
        Err(message) => {
            eprintln!("raio: {message}");
            1
        }
    }
}

fn ps(json: bool) -> Result<()> {
    let apps = Registry::default().list().map_err(|e| e.to_string())?;
    if json {
        return print_json(&apps);
    }
    let rows = apps.iter().map(|app| {
        let nodes = app.description.nodes.len().to_string();
        [
            app.pid.to_string(),
            nodes,
            uptime(app),
            app.command.join(" "),
        ]
    });
    print_table(["PID", "NODES", "UPTIME", "COMMAND"], rows)
}

fn graph(target: &str, args: &[OsString], json: bool, output: Option<&Path>) -> Result<()> {
    let description = match target.parse::<u32>() {
        Ok(pid) => running_app(pid)?.description,
        Err(_) => describe_program(target, args)?,
    };
    if let Some(path) = output {
        let written = Diagram::from(&description).write(path);
        return written.map_err(|e| format!("cannot write {}: {e}", path.display()));
    }
    if json {
        return print_json(&description);
    }
    print_description(&description)
}

fn stop(pid: u32, timeout: Duration) -> Result<()> {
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

/// The registry entry of a running app.
fn running_app(pid: u32) -> Result<AppEntry> {
    match Registry::default().find(pid) {
        Ok(Some(app)) => Ok(app),
        Ok(None) => Err(format!("no running raio app has process id {pid}")),
        Err(error) => Err(format!("cannot read the entry of app {pid}: {error}")),
    }
}

/// Run a program, or a Python file, with `RAIO_DESCRIBE` set, and read what it writes. The
/// program's own output goes to standard error, so it never mixes with the description.
fn describe_program(target: &str, args: &[OsString]) -> Result<Description> {
    // A program without a path is looked up on PATH; a file must exist.
    if (target.ends_with(".py") || target.contains('/')) && !Path::new(target).is_file() {
        return Err(format!("{target}: no such file"));
    }
    let mut command = if target.ends_with(".py") {
        let python = std::env::var_os("RAIO_PYTHON").unwrap_or_else(|| "python3".into());
        let mut command = Command::new(python);
        command.arg(target);
        command
    } else {
        Command::new(executable(target))
    };
    let file = std::env::temp_dir().join(format!("raio-describe-{}.json", std::process::id()));
    let _ = std::fs::remove_file(&file);
    let status = command
        .args(args)
        .env(introspect::DESCRIBE, &file)
        .stdin(Stdio::null())
        .stdout(io::stderr())
        .status()
        .map_err(|e| format!("cannot run {target}: {e}"))?;
    let read = std::fs::read(&file);
    let _ = std::fs::remove_file(&file);
    if !status.success() {
        let code = status
            .code()
            .map_or_else(|| status.to_string(), |c| format!("code {c}"));
        let mut message = format!("{target} failed before running an app (exit {code})");
        if target.ends_with(".py") {
            message += "; RAIO_PYTHON names the Python that has raio-py installed";
        }
        return Err(message);
    }
    let bytes = read.map_err(|_| format!("{target} ended without running an app"))?;
    let description: Description =
        serde_json::from_slice(&bytes).map_err(|e| format!("cannot read the description: {e}"))?;
    if description.schema != introspect::SCHEMA {
        let schema = description.schema;
        return Err(format!(
            "{target} wrote description schema {schema}, not {}",
            introspect::SCHEMA
        ));
    }
    Ok(description)
}

/// A program in the current directory is run by its path, as a shell would not.
fn executable(target: &str) -> PathBuf {
    let path = PathBuf::from(target);
    if path.components().count() == 1 && path.is_file() {
        return Path::new(".").join(path);
    }
    path
}

fn print_description(description: &Description) -> Result<()> {
    let mut out = String::new();
    for node in &description.nodes {
        out += &format!("{} (node {})\n", node.name, node.id);
        let ports = node.ports.iter();
        for (kind, label) in [
            (PortKind::Input, "input"),
            (PortKind::Output, "output"),
            (PortKind::Action, "action"),
        ] {
            for port in ports.clone().filter(|port| port.kind == kind) {
                out += &format!("  {label:<9}{}\n", port.name);
            }
        }
        for task in &node.tasks {
            match &task.triggers {
                None => out += &format!("  task     {}\n", task.name),
                Some(triggers) => {
                    let names = triggers.iter().map(|&i| port_name(description, node.id, i));
                    let names: Vec<_> = names.collect();
                    out += &format!("  reaction {} <- {}\n", task.name, names.join(", "));
                }
            }
        }
    }
    if !description.connections.is_empty() {
        out += "connections\n";
    }
    for connection in &description.connections {
        let end = |port: introspect::PortRef| {
            let node = &description.nodes[port.node - 1].name;
            format!("{node}.{}", port_name(description, port.node, port.port))
        };
        out += &format!("  {} -> {}", end(connection.from), end(connection.to));
        if connection.delay != raio::time::Time::ZERO {
            out += &format!(" after {}", connection.delay);
        }
        if connection.physical {
            out += " (physical)";
        }
        out += "\n";
    }
    write_stdout(&out)
}

fn port_name(description: &Description, node: usize, port: usize) -> String {
    let ports = &description.nodes[node - 1].ports;
    ports
        .get(port)
        .map_or_else(|| port.to_string(), |p| p.name.clone())
}

/// How long an app has run, in the largest units that fit, such as `3h12m` or `42s`.
fn uptime(app: &AppEntry) -> String {
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    let seconds = (now.as_millis() as u64).saturating_sub(app.started_ms) / 1000;
    match seconds {
        0..60 => format!("{seconds}s"),
        60..3600 => format!("{}m{}s", seconds / 60, seconds % 60),
        _ => format!("{}h{}m", seconds / 3600, seconds / 60 % 60),
    }
}

fn print_table<const N: usize>(
    header: [&str; N],
    rows: impl Iterator<Item = [String; N]>,
) -> Result<()> {
    let rows: Vec<[String; N]> = std::iter::once(header.map(String::from))
        .chain(rows)
        .collect();
    let mut widths = [0; N];
    for row in &rows {
        for (width, cell) in widths.iter_mut().zip(row) {
            *width = (*width).max(cell.chars().count());
        }
    }
    let mut out = String::new();
    for row in &rows {
        let cells = row
            .iter()
            .zip(widths)
            .map(|(cell, width)| format!("{cell:<width$}"));
        out += cells.collect::<Vec<_>>().join("  ").trim_end();
        out += "\n";
    }
    write_stdout(&out)
}

fn print_json(value: &impl serde::Serialize) -> Result<()> {
    let json = serde_json::to_string_pretty(value).map_err(|e| e.to_string())?;
    write_stdout(&(json + "\n"))
}

/// Write to standard output; a reader that closed the pipe early, such as `head`, is no error.
fn write_stdout(text: &str) -> Result<()> {
    match io::stdout().lock().write_all(text.as_bytes()) {
        Err(error) if error.kind() != io::ErrorKind::BrokenPipe => Err(error.to_string()),
        _ => Ok(()),
    }
}
