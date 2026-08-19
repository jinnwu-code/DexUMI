# Jinn DexUMI Environment

## Conda Setup

Create the environment:

```powershell
conda env create -f environment.yml
```

Activate it:

```powershell
conda activate jinn-dexumi
```

Verify the serial logger:

```powershell
python joint_encoder\scripts\log_arduino_serial.py --help
```

Verify the dependency stack, including NumPy linalg and Matplotlib rendering:

```powershell
python check_dependencies.py --matplotlib-smoke
```

Verify the active scaled monitor can import its dependencies:

```powershell
python joint_encoder\scripts\live_ads1256_scaled_monitor.py --help
```

## Pip/Venv Alternative

If Conda is not available:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

## Arduino Tools

The Arduino sketches do not require Python packages. Use the Arduino IDE to open:

- `joint_encoder\arduino\one_encoder_test\one_encoder_test.ino`
- `joint_encoder\arduino\multi_encoder_csv\multi_encoder_csv.ino`
- `joint_encoder\arduino\ads1256_uno_spi_test\ads1256_uno_spi_test.ino`

Set Serial Monitor or Serial Plotter to `115200` baud.

## Optional Firmware Tools

For STM32 firmware work, install these separately:

- STM32CubeProgrammer for flashing `.hex` files with ST-Link.
- STM32CubeMX if you need to inspect or regenerate the `.ioc` project.
- GNU Arm Embedded Toolchain if you want to rebuild the firmware from the Makefile.

## Optional Camera Dependencies

The wrist-camera scripts need RealSense, OpenCV, and Open3D. These are already
included in `environment.yml` with conservative version bounds. If you used the
pip/venv path, install the pinned requirements instead of unconstrained packages:

```powershell
python -m pip install -r requirements.txt
python check_dependencies.py --include-camera --matplotlib-smoke
```

Use the command sheet in `wrist_camera\scripts\COMMANDS.md` for camera tests.

## Command Sheets

- Joint encoder commands: `joint_encoder\scripts\COMMANDS.md`
- Wrist camera commands: `wrist_camera\scripts\COMMANDS.md`
- Dataset packaging commands: `dataset_packaging\export_scripts\COMMANDS.md`
