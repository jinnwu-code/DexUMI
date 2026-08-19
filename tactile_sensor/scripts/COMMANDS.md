# Tactile Sensor Commands

Run these from the repository root unless noted.

## Environment

```powershell
conda activate jinn-dexumi
```

Check that `pyserial` is available:

```powershell
python -c "import serial; print(serial.__version__)"
```

List serial ports:

```powershell
python -m serial.tools.list_ports
```

Or use the project-owned probe:

```powershell
python tactile_sensor\scripts\paxini_serial_probe.py --list
```

## Project-Owned Preliminary Probe

After the Paxini communication board appears as a COM port, run:

```powershell
python tactile_sensor\scripts\paxini_serial_probe.py --port COM18
```

Replace `COM18` with the actual port from `--list`.

To skip calibration and repeatedly read force data:

```powershell
python tactile_sensor\scripts\paxini_serial_probe.py --port COM18 --command resultant --command distributed --repeat 20 --interval 0.05
```

Raw TX/RX frames are saved to:

```text
tactile_sensor\logs\paxini_serial_probe.jsonl
```

## Vendor Single-Sensor Serial Converter Example

Use this first if the sensor is connected through the single-channel serial converter board:

```powershell
Set-Location -LiteralPath 'C:\Users\puyan\Downloads\paxini\GEN3标准多维触觉传感器产品资料包_20251202\【05】Communication Board 通信板\【02】Serial Converter Board 单路串口转接板'
python .\Read_Single_Sensor_Usb.py
```

Expected settings from the script:

```text
baudrate: 921600
response head: AA 55
distributed force length: 231 bytes
resultant force length: 3 bytes
```

Return to the project root:

```powershell
Set-Location -LiteralPath 'C:\Users\puyan\Box\MINIMAX Lab\Undergraduate Resources\2_Student Work\0_Graduate Students\Tianqin Puyang\Jinn_DexUMI'
```

## Vendor High-Speed Communication Board Example

Use this if the sensor is connected through the high-speed integrated communication board:

```powershell
Set-Location -LiteralPath 'C:\Users\puyan\Downloads\paxini\GEN3标准多维触觉传感器产品资料包_20251202\【05】Communication Board 通信板\【03】High-Speed Communication Board 高速通信集成板'
python .\Read_Single_Sensor_Hand.py
```

This path includes auto-push support:

```text
auto-push register: 0x0017
enable value: 0x01
disable value: 0x00
auto-push frame head: AA 56
```

## Vendor PC Software

Installer location:

```text
C:\Users\puyan\Downloads\paxini\GEN3标准多维触觉传感器产品资料包_20251202\【04】Software Installation Package 上位机安装包\pxsr-gen3-win-x64-1.0.7_Release.exe
```

Use the vendor app if the Python example does not immediately work. It is the fastest way to verify whether the issue is hardware, driver, or our script.

## Project-Owned Scripts

Current project-owned probe:

- `tactile_sensor\scripts\paxini_serial_probe.py`
