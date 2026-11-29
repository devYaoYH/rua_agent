# Simulation helpers

The separate workspace web application has been retired. Use the operator console
on port 8788. Its thin frontend connects to the independently running control
service; robot clients, leases and orchestration workers live in that service.

```sh
.venv/bin/python -m web_controls --wrist-control hardware --host 0.0.0.0 --port 8788
```

This directory retains `plant.py` and `verify_tools.py` for simulation and the
MuJoCo pickup/drift/recovery smoke check. It does not contain a web frontend.
See [operator console](../web_controls/README.md).
