# Hardware Safety

- Keep this project separate from Nebula source and its prepared PR branches.
- Unit tests, `plan`, `doctor`, and the explicit loopback smoke test do not require
  physical hardware. Do not treat them as physical acceptance evidence.
- Do not run `run --execute` without an operator-reviewed local profile for the
  attached device. Mutations/faults additionally require explicit permission flags,
  matching serial confirmation, an isolated bench, and an independent recovery path.
- Never invent device capabilities, calibration data, credentials, or fault hooks.
- Never automatically change a host NIC, firewall, PTP daemon, sensor network
  address, or power state. Fault hooks belong to the bench operator.
- Retain settings restoration and deadline behavior when changing test operations.
  Restore failure must stop subsequent admitted tests and remain visible in reports.
- Do not commit local profiles, captures, credentials, serials, or generated artifacts.
- No pushes or scheduled armed runs without an explicit request.
