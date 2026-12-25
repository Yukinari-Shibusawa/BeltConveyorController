# BeltConveyorController

**English** | [日本語](README.ja.md)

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

## License and disclaimer

Released under the [MIT License](LICENSE). You are free to copy, modify, redistribute and use it commercially.

This software is provided "AS IS", without warranty of any kind, including any warranty of operation, safety or
fitness for a particular purpose. **You use it entirely at your own risk.**
The author is not liable for any damage arising from the use of, or inability to use, this software (including
equipment damage, injury, fire, data loss and damage to third parties).

Before running real hardware such as motors or pumps, check the range of motion, wiring, power supply and emergency
stop yourself. Start with slow, small movements in an environment where no person or property can be harmed.
