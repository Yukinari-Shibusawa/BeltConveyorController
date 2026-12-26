# BeltConveyorController

**English** | [日本語](README.ja.md)

[![CI](https://github.com/Yukinari-Shibusawa/BeltConveyorController/actions/workflows/ci.yml/badge.svg)](https://github.com/Yukinari-Shibusawa/BeltConveyorController/actions/workflows/ci.yml) [![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE) ![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)

## Demo

[![Demo: automatic water dispenser converted from a 3D printer](https://img.youtube.com/vi/6bAElQh5MVo/hqdefault.jpg)](https://www.youtube.com/watch?v=6bAElQh5MVo)

Prototype automatic water dispenser converted from a 3D printer, built with these libraries ([watch on YouTube](https://www.youtube.com/watch?v=6bAElQh5MVo)).

## Overview

A C++17 application that registers multiple belt conveyors, then validates and runs ASM-style motion sequences.
It runs as a dry run by default. Moving real hardware requires `--live` and explicit confirmation.

## Features

- Conveyor registration through a definition file, and management from an interactive CLI
- ASM sequence files with single-axis moves, interpolated multi-axis moves, XY/XZ arcs, waits, FOR loops and IF branches
- Built on the general-purpose ASM engine [EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage) and
  the motion API [MarlinController](https://github.com/Yukinari-Shibusawa/MarlinController)

## Requirements

- CMake 3.16 or later
- A C++17 compiler
- Internet access (the first CMake configuration automatically fetches
  [MarlinController](https://github.com/Yukinari-Shibusawa/MarlinController) and
  [EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage) from GitHub)
- A USB serial connection, if you operate real Marlin hardware on Linux

## Build and test

```sh
make build
make test
```

Dependencies are fetched automatically, so you do not need to clone them first. To use local checkouts, set the CMake
variables `MARLIN_CONTROLLER_SOURCE_DIR` and `EASY_MACHINE_LANGUAGE_SOURCE_DIR` to their paths. To pin the fetched
versions, set `MARLIN_CONTROLLER_GIT_TAG` and `EASY_MACHINE_LANGUAGE_GIT_TAG` to a branch, tag or commit (the default is
`main`).

## Quick start

This example dry-runs the definitions and sequence without connecting to real hardware.

```sh
./build/belt_conveyor_controller --run examples/sequence.asm --config belts.conf
```

Before running real hardware, check the port, axes, travel range, endstops and emergency stop described in the usage
guide.

## Documentation

- [Usage guide (Japanese)](docs/USAGE.md): definition and sequence files, ASM syntax, curves, CLI, running real hardware
- [Development guide (Japanese)](docs/DEVELOPMENT.md): how the projects divide the work, build, tests, trajectory planning

## Related projects

These libraries can be used on their own or together:

| Repository | Role |
|---|---|
| [ArduinoController](https://github.com/Yukinari-Shibusawa/ArduinoController) | Arduino Uno GPIO output (digital, PWM, servo) over USB serial |
| [MarlinController](https://github.com/Yukinari-Shibusawa/MarlinController) | XYZ motion through Marlin firmware G-code |
| **BeltConveyorController** (this repo) | Belt conveyor registration and motion sequences |
| [EasyMachineLanguage](https://github.com/Yukinari-Shibusawa/EasyMachineLanguage) | Small FOR/IF control language for machine programs |
| [MachineCoordinator](https://github.com/Yukinari-Shibusawa/MachineCoordinator) | Combines the libraries above into one machine |

## License and disclaimer

Released under the [MIT License](LICENSE). You are free to copy, modify, redistribute and use it commercially.

This software is provided "AS IS", without warranty of any kind, including any warranty of operation, safety or
fitness for a particular purpose. **You use it entirely at your own risk.**
The author is not liable for any damage arising from the use of, or inability to use, this software (including
equipment damage, injury, fire, data loss and damage to third parties).

Before running real hardware such as motors or pumps, check the range of motion, wiring, power supply and emergency
stop yourself. Start with slow, small movements in an environment where no person or property can be harmed.
