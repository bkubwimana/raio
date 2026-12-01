//! What an app tells tools about itself, such as the `raio` command: its description, and the
//! registry of apps that are running.
//!
//! An app writes its description and returns at once, without launching, when `RAIO_DESCRIBE`
//! names a file. While an app runs, its launcher keeps a file in the registry, which names the
//! app's processes and its coordinator and holds its description. Both are JSON with a schema
//! version, so a tool can refuse what a newer raio wrote.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use crate::coordinator::{Connection, PortId};
use crate::diagram::{Diagram, DiagramNode, DiagramTask, PortKind};
use crate::node::NodeId;
use crate::time::Time;

/// The version of the description and of registry entries; a change that drops or changes a
/// field raises it.
pub const SCHEMA: u32 = 1;
/// The variable that asks an app to write its description to the file it names, and return.
pub const DESCRIBE: &str = "RAIO_DESCRIBE";
/// The variable that sets the directory of the registry, instead of the default.
pub const RUNTIME_DIR: &str = "RAIO_RUNTIME_DIR";

/// The nodes of an app, their ports, tasks and reactions, and the connections between them.
#[derive(Serialize, Deserialize, Clone, PartialEq, Debug)]
pub struct Description {
    pub schema: u32,
    /// The nodes in the order of their ids, which count from 1.
    pub nodes: Vec<NodeDescription>,
    pub connections: Vec<ConnectionDescription>,
}

#[derive(Serialize, Deserialize, Clone, PartialEq, Debug)]
pub struct NodeDescription {
    pub id: NodeId,
    pub name: String,
    /// The ports in the order of their positions.
    pub ports: Vec<PortDescription>,
    /// The tasks and reactions in the order in which the node declares them.
    pub tasks: Vec<DiagramTask>,
}

#[derive(Serialize, Deserialize, Clone, PartialEq, Debug)]
pub struct PortDescription {
    pub name: String,
    pub kind: PortKind,
}

#[derive(Serialize, Deserialize, Clone, Copy, PartialEq, Debug)]
pub struct PortRef {
    pub node: NodeId,
    /// The port's position among the ports of its node.
    pub port: usize,
}

#[derive(Serialize, Deserialize, Clone, PartialEq, Debug)]
pub struct ConnectionDescription {
    pub from: PortRef,
    pub to: PortRef,
    pub delay: Time,
    pub physical: bool,
}

impl From<&Diagram> for Description {
    fn from(diagram: &Diagram) -> Self {
        let nodes = (1..).zip(&diagram.nodes).map(|(id, node)| NodeDescription {
            id,
            name: node.name.clone(),
            ports: (node.ports.iter())
                .map(|(name, kind)| PortDescription {
                    name: name.clone(),
                    kind: *kind,
                })
                .collect(),
            tasks: node.tasks.clone(),
        });
        let port = |port: PortId| PortRef {
            node: port.node_id,
            port: port.port_id,
        };
        let connections = diagram.connections.iter().map(|c| ConnectionDescription {
            from: port(c.from),
            to: port(c.to),
            delay: c.delay,
            physical: c.physical,
        });
        Self {
            schema: SCHEMA,
            nodes: nodes.collect(),
            connections: connections.collect(),
        }
    }
}

impl From<&Description> for Diagram {
    fn from(description: &Description) -> Self {
        let nodes = description.nodes.iter().map(|node| DiagramNode {
            name: node.name.clone(),
            ports: (node.ports.iter())
                .map(|port| (port.name.clone(), port.kind))
                .collect(),
            tasks: node.tasks.clone(),
        });
        let port = |port: PortRef| PortId {
            node_id: port.node,
            port_id: port.port,
        };
        let connections = description.connections.iter().map(|c| Connection {
            from: port(c.from),
            to: port(c.to),
            delay: c.delay,
            physical: c.physical,
        });
        Self {
            nodes: nodes.collect(),
            connections: connections.collect(),
        }
    }
}

/// The file that `RAIO_DESCRIBE` names, if a tool asked this program for its description.
pub fn describe_requested() -> Option<PathBuf> {
    std::env::var_os(DESCRIBE).map(PathBuf::from)
}

/// Write the description of an app to a file.
pub fn write_description(path: impl AsRef<Path>, diagram: &Diagram) -> io::Result<()> {
    let json = serde_json::to_vec_pretty(&Description::from(diagram))?;
    fs::write(path, json)
}

/// One running app, as its launcher registered it.
#[derive(Serialize, Deserialize, Clone, PartialEq, Debug)]
pub struct AppEntry {
    pub schema: u32,
    /// The process of the launcher, which an interrupt shuts the app down through.
    pub pid: u32,
    /// The program and its arguments, as the launcher was started.
    pub command: Vec<String>,
    pub cwd: PathBuf,
    /// When the app's nodes started, in milliseconds since the Unix epoch.
    pub started_ms: u64,
    /// Where the app's coordinator listens.
    pub coordinator: String,
    /// The process of each node.
    pub nodes: Vec<NodeProcess>,
    pub description: Description,
}

#[derive(Serialize, Deserialize, Clone, Copy, PartialEq, Debug)]
pub struct NodeProcess {
    pub id: NodeId,
    pub pid: u32,
}

impl AppEntry {
    /// The entry of this process's app, which the launcher registers once its nodes started.
    pub fn new(coordinator: &str, nodes: Vec<NodeProcess>, diagram: &Diagram) -> Self {
        let started = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default();
        Self {
            schema: SCHEMA,
            pid: std::process::id(),
            command: std::env::args().collect(),
            cwd: std::env::current_dir().unwrap_or_default(),
            started_ms: started.as_millis() as u64,
            coordinator: coordinator.to_string(),
            nodes,
            description: Description::from(diagram),
        }
    }
}

/// The directory of the registry: `RAIO_RUNTIME_DIR`, else `raio` in `XDG_RUNTIME_DIR`, else
/// `raio-<uid>` in the temporary directory.
pub fn runtime_dir() -> PathBuf {
    if let Some(dir) = std::env::var_os(RUNTIME_DIR) {
        return PathBuf::from(dir);
    }
    if let Some(dir) = std::env::var_os("XDG_RUNTIME_DIR") {
        return PathBuf::from(dir).join("raio");
    }
    // SAFETY: getuid has no preconditions and cannot fail.
    let uid = unsafe { libc::getuid() };
    std::env::temp_dir().join(format!("raio-{uid}"))
}

/// The registry of running apps: one file per launcher, named after its process id.
pub struct Registry {
    dir: PathBuf,
}

impl Default for Registry {
    fn default() -> Self {
        Self::at(runtime_dir())
    }
}

impl Registry {
    pub fn at(runtime_dir: impl Into<PathBuf>) -> Self {
        Self {
            dir: runtime_dir.into().join("apps"),
        }
    }

    fn path(&self, pid: u32) -> PathBuf {
        self.dir.join(format!("{pid}.json"))
    }

    /// Add an app; the returned registration removes it again when dropped.
    pub fn register(&self, entry: &AppEntry) -> io::Result<Registration> {
        create_private_dir(&self.dir)?;
        let path = self.path(entry.pid);
        // A reader never sees a partly written entry.
        let partial = path.with_extension("json.partial");
        fs::write(&partial, serde_json::to_vec_pretty(entry)?)?;
        fs::rename(&partial, &path)?;
        Ok(Registration { path })
    }

    /// The entry of the app whose launcher has this process id, if it still runs.
    pub fn find(&self, pid: u32) -> io::Result<Option<AppEntry>> {
        let path = self.path(pid);
        if !is_alive(pid) {
            let _ = fs::remove_file(&path);
            return Ok(None);
        }
        match fs::read(&path) {
            Ok(bytes) => read_entry(&bytes).map(Some),
            Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
            Err(error) => Err(error),
        }
    }

    /// The running apps, oldest first. An entry whose launcher has exited is removed, and one
    /// that cannot be read is skipped.
    pub fn list(&self) -> io::Result<Vec<AppEntry>> {
        let files = match fs::read_dir(&self.dir) {
            Ok(files) => files,
            Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(Vec::new()),
            Err(error) => return Err(error),
        };
        let pids = files.filter_map(|file| {
            let name = file.ok()?.file_name();
            name.to_str()?.strip_suffix(".json")?.parse::<u32>().ok()
        });
        let found = pids.filter_map(|pid| self.find(pid).ok().flatten());
        let mut apps: Vec<AppEntry> = found.collect();
        apps.sort_by_key(|app| (app.started_ms, app.pid));
        Ok(apps)
    }
}

/// Removes an app's entry from the registry when dropped.
pub struct Registration {
    path: PathBuf,
}

impl Drop for Registration {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.path);
    }
}

fn read_entry(bytes: &[u8]) -> io::Result<AppEntry> {
    #[derive(Deserialize)]
    struct Versioned {
        schema: u32,
    }
    let invalid = |error| io::Error::new(io::ErrorKind::InvalidData, error);
    let version: Versioned = serde_json::from_slice(bytes).map_err(invalid)?;
    if version.schema != SCHEMA {
        let message = format!("registry schema {} is not {SCHEMA}", version.schema);
        return Err(io::Error::new(io::ErrorKind::InvalidData, message));
    }
    serde_json::from_slice(bytes).map_err(invalid)
}

/// Create a directory, and its parents, that only this user may enter.
fn create_private_dir(dir: &Path) -> io::Result<()> {
    use std::os::unix::fs::DirBuilderExt;
    fs::DirBuilder::new()
        .recursive(true)
        .mode(0o700)
        .create(dir)
}

/// True if a process with this id exists.
pub fn is_alive(pid: u32) -> bool {
    let Ok(pid) = libc::pid_t::try_from(pid) else {
        return false;
    };
    // SAFETY: Signal 0 only checks that the process exists and may be signaled.
    let result = unsafe { libc::kill(pid, 0) };
    result == 0 || io::Error::last_os_error().raw_os_error() == Some(libc::EPERM)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::time::MS;

    fn diagram() -> Diagram {
        let node = |name: &str, kind| DiagramNode {
            name: name.to_string(),
            ports: vec![("value".to_string(), kind)],
            tasks: vec![DiagramTask {
                name: "run".to_string(),
                triggers: None,
            }],
        };
        Diagram {
            nodes: vec![
                node("Source", PortKind::Output),
                node("Sink", PortKind::Input),
            ],
            connections: vec![Connection {
                from: PortId {
                    node_id: 1,
                    port_id: 0,
                },
                to: PortId {
                    node_id: 2,
                    port_id: 0,
                },
                delay: 5 * MS,
                physical: false,
            }],
        }
    }

    #[test]
    fn a_description_survives_json_and_gives_back_its_diagram() {
        let description = Description::from(&diagram());
        let json = serde_json::to_string(&description).unwrap();
        assert!(json.contains(r#""kind":"output""#), "{json}");
        let read: Description = serde_json::from_str(&json).unwrap();
        assert_eq!(read, description);
        let redrawn = Diagram::from(&read);
        assert_eq!(redrawn.nodes[1].name, "Sink");
        assert_eq!(redrawn.connections[0].delay, 5 * MS);
    }

    /// A registry in a fresh directory of its own.
    fn registry(name: &str) -> (Registry, PathBuf) {
        let dir = std::env::temp_dir().join(format!("raio-registry-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        (Registry::at(&dir), dir)
    }

    #[test]
    fn a_registration_lists_this_app_until_it_is_dropped() {
        let (registry, dir) = registry("listed");
        let entry = AppEntry::new("127.0.0.1:1", vec![], &diagram());
        let registration = registry.register(&entry).unwrap();
        assert_eq!(registry.list().unwrap(), std::slice::from_ref(&entry));
        assert_eq!(registry.find(entry.pid).unwrap(), Some(entry));
        drop(registration);
        assert!(registry.list().unwrap().is_empty());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn an_entry_whose_launcher_has_exited_is_removed() {
        let (registry, dir) = registry("stale");
        let mut exited = std::process::Command::new("true").spawn().unwrap();
        exited.wait().unwrap();
        let mut entry = AppEntry::new("127.0.0.1:1", vec![], &diagram());
        entry.pid = exited.id();
        std::mem::forget(registry.register(&entry).unwrap());
        assert!(registry.list().unwrap().is_empty());
        assert!(
            !dir.join("apps")
                .join(format!("{}.json", entry.pid))
                .exists()
        );
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn an_entry_of_another_schema_is_refused() {
        let (registry, dir) = registry("schema");
        let mut entry = AppEntry::new("127.0.0.1:1", vec![], &diagram());
        entry.schema = SCHEMA + 1;
        let _registration = registry.register(&entry).unwrap();
        let error = registry.find(entry.pid).unwrap_err();
        assert!(error.to_string().contains("schema"), "{error}");
        fs::remove_dir_all(dir).unwrap();
    }
}
