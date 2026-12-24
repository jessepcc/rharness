# Security

rharness is a research tool for one trusted workstation.

- The server binds to `127.0.0.1` and has no authentication. It rejects requests from other browser origins. Do not expose the port to a network.
- Any local process can call the operator endpoints, including clearing a quarantine. Keeping that out of the agent's tools is a convention, not access control. If your agent has a shell, it can reach them too.
- Site documents, sensor labels and robot messages go to the agent as text. Only connect sources that you trust.
- `--backend module:factory` imports and runs that Python module.
- The harness is not a safety system. Real robots need their own emergency stop, speed limits and collision protection that work without it.

Report a vulnerability privately through **Security → Report a vulnerability** on the GitHub repository. Please do not open a public issue for it.
