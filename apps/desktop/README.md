# MechaLab Desktop

This crate is the first native application shell. It currently provides:
- A dark desktop workspace using egui/eframe.
- Project name and project-file path fields.
- New, open, and save actions.
- A project/component tree.
- A placeholder viewport with a grid.
- A basic component properties panel.
- A status bar showing save state and diagnostics.

It does **not** yet render CAD geometry, import STEP files, create joints, or run physics simulations.

## Requirements

- Rust stable with the 2024 edition.
- Linux development packages for the native windowing and graphics stack.

On Debian/Ubuntu, the eframe documentation lists these base packages:

```bash
sudo apt-get update
sudo apt-get install -y \
  libxcb-render0-dev libxcb-shape0-dev libxcb-xfixes0-dev \
  libxkbcommon-dev libssl-dev pkg-config
```

Depending on the machine's graphics/windowing setup, additional Vulkan, Mesa, Wayland, or X11 development packages may be needed.

## Run

From the repository root:

```bash
cargo run -p mechalab-desktop
```

Run tests:

```bash
cargo test --workspace
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
```

## First project workflow

1. Enter a project name in the top bar.
2. Enter a destination such as `./projects/rover/project.json` in the Project file field.
3. Select **New**.
4. Select **Add component** to add a placeholder component record.
5. Select **Save**.
6. To reopen, use the same file path and select **Open**.

This first slice uses a text path instead of a native file picker to avoid adding platform-specific dialog dependencies before the project lifecycle is stable.

## Current persistence format

Version 1 is a single JSON project document. It stores project ID, name, schema version, creation time, and placeholder component records with transforms. The later asset/package format will be introduced when geometry assets are implemented.

## Linux low-end testing

Record the reference machine and performance measurements in `docs/performance/REFERENCE_MACHINE.md`. Do not claim the 4 GB target is met until it has been tested on an actual machine with that configuration.
