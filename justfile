mcu := "STM32G431C8"
target := "thumbv7em-none-eabihf"
name := "usb2can"

# Release profile is the only build that fits in the 64 KB flash
# (size opts opt-level='z' + lto live in [profile.release]); debug=2 is
# kept there too, so defmt still works.
elf := justfile_directory() / "target" / target / "release" / name

# DFU chip family (all STM32 chips use the "stm32" cargo-dfu family)
dfu_chip := "stm32"

# List available recipes
default:
    @just --list

# Build firmware
build:
    cargo build --release

# Clean & rebuild firmware
rebuild: clean build

# Build, flash & run
run: build
    probe-rs run --chip {{ mcu }} --connect-under-reset {{ elf }}

# Build & flash via USB DFU (chip must be in DFU mode)
dfu: build
    cargo dfu --chip {{ dfu_chip }} --release

# Print binary size
size: build
    cargo size --release

# Analyze binary size by crate (requires: cargo install cargo-bloat)
bloat: build
    cargo bloat --release --crates -n 20

# Analyze binary size by symbol (requires: cargo install cargo-bloat)
bloat-symbols: build
    cargo bloat --release -n 20

# Erase flash memory
erase:
    probe-rs erase --chip {{ mcu }} --connect-under-reset

# Clean build artifacts
clean:
    cargo clean
