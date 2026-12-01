---
sidebar_position: 3
---

# Command line

The `raio` command inspects and controls Raio apps, whether their nodes are written in Rust or in Python. `pip install raio-py` installs it, as does `cargo install raio-cli`. `python -m raio` runs the same command.

| Command | What it does |
| --- | --- |
| `raio graph app.py` | Print the nodes, ports, tasks, reactions and connections of an app, without launching it. |
| `raio graph app.py -o app.svg` | Draw the app's [diagram](../tutorial/diagram.md). |
| `raio graph app.py --json` | Print the app's description as JSON. |
| `raio ps` | List the apps that run on this machine: the launcher's process id, the number of nodes, the uptime and the command. |
| `raio graph <pid>` | Describe a running app. |
| `raio stop <pid>` | Shut a running app down, as ^C in its terminal would, and wait until every node has ended. |

`raio graph` takes a Python file, a program such as a Rust app's binary, or the process id of a running app. Arguments for the program follow `--`:

```bash
raio graph target/release/my_app -- --config robot.yaml
```

```text
Camera (node 1)
  output   frame
  task     capture
Detector (node 2)
  input    frame
  reaction detect <- frame
connections
  Camera.frame -> Detector.frame after 5ms
```

## How apps answer

The command reads only what apps publish; it never connects to their ports.

- **Description.** When the variable `RAIO_DESCRIBE` names a file, `App::run` in Rust and `raio.run` in Python write the app's description to it and return without launching any node. The program runs as usual up to that call.
- **Registry.** While an app runs, its launcher keeps a file named after its process id in `$XDG_RUNTIME_DIR/raio/apps`, or in `raio-<uid>/apps` in the temporary directory. It holds the command, the process id of each node, the coordinator's address and the description. The launcher removes the file once every node has ended, and `raio ps` removes the file of a launcher that was killed. `RAIO_RUNTIME_DIR` moves the registry elsewhere.

Both are JSON with a `schema` number. The command refuses files of a schema it does not know.
