# MechaLab Desktop

This crate provides the first native desktop application shell.

## Current capabilities

- Dark egui/eframe desktop workspace.
- Native Open, Save, and Save As file dialogs.
- New/Open prompts that protect unsaved project changes.
- Background file-dialog and project I/O workers so the editor UI remains responsive.
- Project/component tree and basic properties inspector.
- Placeholder viewport with a grid.
- Project validation and JSON persistence through `mecha-project`.

The viewport does **not** yet render CAD geometry. STEP import, parametric modeling, joints, physics, and engineering integrations are future work.

## Ubuntu requirements

- Rust stable with the 2024 edition.
- Ubuntu desktop with a supported XDG Desktop Portal backend.
- XDG Desktop Portal and `zenity` are recommended for native file-dialog availability and fallback.
- Linux windowing/graphics development packages:

```bash
sudo apt update
sudo apt install -y \
  build-essential pkg-config libssl-dev \
  libxcb-render0-dev libxcb-shape0-dev libxcb-xfixes0-dev \
  libxkbcommon-dev
```

On a standard Ubuntu GNOME desktop, the desktop portal backend is normally supplied by the desktop environment. For a minimal window manager/session, install a supported portal backend and fallback dialog utility:

```bash
sudo apt install -y xdg-desktop-portal xdg-desktop-portal-gnome zenity
```

The RFD integration uses the XDG Desktop Portal backend by default. Its runtime dialog backend depends on the installed desktop portal. See the [RFD Linux backend documentation](https://docs.rs/rfd/latest/rfd/#linux--bsd-backends).

## Build and run

From the repository root:

```bash
cargo run -p mechalab-desktop
```

Quality checks:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo check -p mechalab-desktop
```

## First project workflow

1. Enter a name in **New project name**.
2. Select **New**.
3. Select **Add component** to add a placeholder component.
4. Select **Save** and choose a destination in the native save dialog.
5. Use **Open** to select an existing MechaLab JSON project.
6. Use **Save As** to write a copy to another location.

The app asks whether to save, discard, or cancel before replacing a project with unsaved changes. File dialogs and file reads/writes run on background workers. A selected file must use the `.json` extension; the save flow adds it when it is omitted.

## Current project format

Version 1 is a single JSON project document. It stores project ID, name, schema version, creation time, and component records with transforms. A directory-based project package and external geometry assets will be introduced when CAD geometry is implemented.
