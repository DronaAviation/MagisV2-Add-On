# MagisV2-Add-On

This repository provides example programs for external modules (Add-Ons) compatible with the MagisV2 drone firmware.  
Add-Ons include sensor modules, motor modules, and other peripheral extensions that enhance MagisV2-powered drones.

Every add-on comes with source code for PlutoIDE, and most also come with a block program for PlutoBlocks.  
Prebuilt firmware (.hex) files for all add-ons are published on the [Releases](https://github.com/DronaAviation/MagisV2-Add-On/releases) page.

---

## Add-On Project Codes

Each add-on has a unique 8-character project code with prefix **X2_**. The same code names its firmware file.

| Add-On Name | Project Code | PlutoBlocks Program |
|-------------|--------------|---------------------|
| MiniClaw 2.0 | X2_MCLAW | Yes |
| LaserTag | X2_LASRT | Yes |
| GasSense-2 | X2_GS002 | Yes |
| GasSense-135 | X2_GS135 | Yes |
| GasSense-06 | X2_GS006 | Yes |
| FlameSense | X2_FLMSN | Yes |
| IRShield | X2_IRSHD | Yes |
| SkyBanner | X2_SKYBN | — |
| AudioSense | X2_AUDSN | Yes |
| LightSense | X2_LGTSN | Yes |
| X-Ranging | X2_XRANG | Yes |
| X-Hybrid | X2_XHYBD | — |
| X-Rover | X2_XROVR | — |
| Hovercraft | X2_HOVER | — |
| GlowLite | X2_GLITE | Yes |
| Hooter | X2_HOOTR | Yes |
| RC Connect | X2_RxPPM | Yes |
| UVSense | X2_UVSEN | Yes |

Each add-on's folder is named after the add-on, except IRShield, whose folder is `IR_sensor`.

**X-Rover** uses motor ports M1 (left wheel) and M2 (right wheel).

**Hovercraft** uses M5 and M8 (lift), M6 (left thrust) and M7 (right thrust). It has no reverse.  
Keep the arm switch off and hold the craft down: both lift fans go to full power as soon as Developer Mode turns on.

---

## Firmware Files

Firmware files on the Releases page are named `<Project Code>_<version>.hex`.  
For example, `X2_LASRT_4.0.0.hex` is the LaserTag firmware for MagisV2 v4.0.0.

Download the file for your add-on and flash it onto the drone, or build it yourself from the add-on's **PlutoIde** folder.

---

## Repository Structure

The repository is organized by individual add-ons.

Each **Add-On folder** contains two main subdirectories:

```
AddOnName/
├── PlutoBlocks/
└── PlutoIde/
```

### 1. PlutoBlocks Folder

This folder contains resources required for Blockly-based programming using PlutoBlocks.

**Files inside PlutoBlocks:**

```
PlutoBlocks/
├── addonname.plutoblocks
├── addonname.json
└── PlutoBlocksRef.png
```

| File | Description |
|------|-------------|
| addonname.plutoblocks | Ready-to-use PlutoBlocks project for the add-on; import it into PlutoBlocks to open the program |
| addonname.json | The same block program in the earlier PlutoBlocks file format |
| PlutoBlocksRef.png | Picture of the block program, for reference |

- MiniClaw 2.0, RC Connect, UVSense and X-Ranging have no .json file.
- The IRShield picture is named `PlutoBlocks.png`.
- Add-ons without a block program have only an empty `NoRef` file in this folder.

---

### 2. PlutoIde Folder

This folder contains project files for PlutoIDE based development using VS Code.

**Files inside PlutoIde:**

```
PlutoIde/
├── PlutoPilot.cpp
└── plutoide.ini
```

| File | Description |
|------|-------------|
| PlutoPilot.cpp | Main source code file implementing the add-on functionality for PlutoIDE |
| plutoide.ini | Project configuration file: project code and target firmware version |

X-Hybrid keeps these files in `PlutoIde/Advance Version/`.

---

## Usage

- Choose the add-on folder you want to work with.
- Use the **PlutoBlocks** folder if you are working with Blockly-based programming.
- Use the **PlutoIde** folder if you are developing using PlutoIDE on VS Code.
- Download the add-on's .hex file from the [Releases](https://github.com/DronaAviation/MagisV2-Add-On/releases) page to flash it without building.

---

## Compatibility

All add-ons in this repository are designed to work with:

- **MagisV2 Firmware v4.0.0**
- PlutoIDE Development Environment
- PlutoBlocks Visual Programming Interface

---

Happy Building with MagisV2 Add-Ons! 🚀
