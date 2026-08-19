# Paxini Package Inventory

Advisor package root:

```text
C:\Users\puyan\Downloads\paxini
```

The package appears to be the primary source for this project. Public web search did not surface a cleaner official API page for the exact `PX6AX-GEN3` / `PXSR-GEN3` files, so these local documents and examples should be treated as the current authoritative references.

## Top-Level Files

- `GEN3标准多维触觉传感器产品资料包_20251202\`
  Main product package for PX-6AX GEN3 multidimensional tactile sensors.
- `三款通信盒使用指引_V1.0.6.pdf`
  Duplicate/copy of the three communication-box usage guide.

## Manuals

Located under:

```text
GEN3标准多维触觉传感器产品资料包_20251202\【01】User Mannual 用户手册\
```

Files:

- `PaXini PX-6AX GEN 3 Multidimensional Tactile Sensor User Manual_V1.0.5.pdf`
- `帕西尼 PX-6AX GEN3 系列多维触觉传感器用户手册_V1.0.5.pdf`

Use these first for:

- sensor electrical limits
- mechanical mounting instructions
- pin definitions
- model naming
- safety and calibration procedure

## Low-Level Communication Examples

Located under:

```text
GEN3标准多维触觉传感器产品资料包_20251202\【02】Code Example 通信例程\
```

Files:

- `I2C Example.c`
- `SPI Example.c`
- `UART Example.c`

These are useful if we later bypass the vendor communication box and connect directly from an MCU.

## 3D Models

Located under:

```text
GEN3标准多维触觉传感器产品资料包_20251202\【03】3D Models 3D图纸\
```

Available models:

- Finger pad L5325: `PX6AX-GEN3-CP-L5325-Omega`, `PXSR-STDCP03A`
- Finger pad M2324: `PX6AX-GEN3-IP-M2324-Core`, `PXSR-STDIP03A`
- Finger pad M3025: `PX6AX-GEN3-CP-M3025-Core`, `PXSR-STDCP03B`
- Finger pad S1610: `PX6AX-GEN3-IP-S1610-Elite`, `PXSR-STDIP03B`
- Fingertip 13 mm Core: `PX6AX-GEN3-DP-S1813-Core`, `PXSR-STDDP03D`
- Fingertip 13 mm Elite: `PX6AX-GEN3-DP-S1813-Elite`, `PXSR-STDDP03F`
- Fingertip 15 mm Elite: `PX6AX-GEN3-DP-S2015-Elite`, `PXSR-STDDP03G`
- Fingertip 16 mm Core: `PX6AX-GEN3-DP-S2716-Core`, `PXSR-STDDP03C`
- Fingertip 26 mm Omega: `PX6AX-GEN3-DP-M2826-Omega`, `PXSR-STDDP03B`
- Fingertip 30 mm Omega: `PX6AX-GEN3-DP-L3530-Omega`, `PXSR-STDDP03A`
- Integrated fingertip and pad 13 mm Core: `PX6AX-GEN3-DP-S3013-Core`, `PXSR-STDDP03E`
- Palm M2020 Elite: `PX6AX-GEN3-MC-M2020-Elite`, `PXSR-STDMC03A`

## Vendor PC Software

Located under:

```text
GEN3标准多维触觉传感器产品资料包_20251202\【04】Software Installation Package 上位机安装包\
```

File:

- `pxsr-gen3-win-x64-1.0.7_Release.exe`

Use this to reproduce the advisor's proven-good path before writing our own scripts.

## Communication Board Material

Located under:

```text
GEN3标准多维触觉传感器产品资料包_20251202\【05】Communication Board 通信板\
```

Subfolders:

- `【01】10-Channel SPI Hub SPI十路转接盒`
  Contains `Read_Single_Sensor_Spi.py`.
- `【02】Serial Converter Board 单路串口转接板`
  Contains `Read_Single_Sensor_Usb.py`, `USB_UI.py`, and a `3D Model.stp`.
- `【03】High-Speed Communication Board 高速通信集成板`
  Contains `Read_Single_Sensor_Hand.py`, `Hand_UI.py`, `sensor_comm.log`, and a `3D Model.stp`.
- `【04】GEN3 Communication Board User Mannual 通信板使用指引`
  Contains `帕西尼 PX-6AX GEN3 三款通信盒使用指引_V1.0.6.pdf`.
- `【05】GEN3  Communication Board Protocol 通信盒通信协议`
  Contains English and Chinese protocol PDFs.

## Taxel Coordinates

Located under:

```text
GEN3标准多维触觉传感器产品资料包_20251202\【06】Coordinates of Fore Signals in Array 阵列测点坐标\
```

There is one `.xlsx` coordinate file for each `.stp` model listed above. Use the matching spreadsheet to map distributed force bytes to sensor-surface locations.

## Archive

- `Paxini_sensors.zip`
  Likely a bundled copy of package components. Keep it as a reference archive; do not unpack into the project unless we need a reproducibility snapshot.
