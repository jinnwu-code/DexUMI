# Tactile Sensor

This folder is for the Paxini PX-6AX GEN3 tactile sensor bring-up path.

The advisor-provided source package is currently outside the repo at:

```text
C:\Users\puyan\Downloads\paxini
```

Start with these notes:

- [docs/paxini_package_inventory.md](docs/paxini_package_inventory.md): what is in the advisor package and which files matter first
- [docs/paxini_protocol_notes.md](docs/paxini_protocol_notes.md): communication/API facts extracted from the vendor examples
- [docs/paxini_hardware_assembly_notes.md](docs/paxini_hardware_assembly_notes.md): assembly and wiring checklist before first live test
- [scripts/COMMANDS.md](scripts/COMMANDS.md): commands for inspecting ports and running vendor examples

Suggested workflow:

1. Identify which physical Paxini sensor model is on the bench.
2. Match it to the package's `.stp` model and coordinate `.xlsx`.
3. Bring it up through the vendor communication board first.
4. Log a known-good baseline before integrating it with DexUMI recordings.

Local project outputs should stay here:

```text
tactile_sensor\
  calibration\   sensor-specific calibration or mapping files
  docs\          notes and verified references
  logs\          bring-up logs and short validation captures
  scripts\       project-owned test and capture scripts
```
