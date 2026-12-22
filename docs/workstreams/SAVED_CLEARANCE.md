# Saved assembly clearance

Open a saved project in MechaLab (or run `mechalab --open project.json`) and select **Clearance** in the toolbar. Pick two parts or assemblies, set the required gap in millimeters, and select **Check clearance**. Save any edits first. The desktop checks the saved mesh revision in a background worker and invalidates the visible result when the selection or document changes.

Both the desktop and the CLI check each mesh occurrence in one selected group against each mesh occurrence in the other group. They do not silently pass groups containing an unmodeled leaf, or allow one parent assembly to be compared with its own child.

## Command line

Keep the project and its matching `.json.assets` folder together.

```sh
cargo run -p mecha-application --bin mechalab-clearance -- project.json 1 "Camera module" "Body shell"
```

Resolve an ambiguous name with an explicit occurrence UUID. JSON reports record the saved manifest revision, requested gap, and per-pair status. Exit 0 means the modeled minimum is established for every pair. Exit 1 means at least one pair needs review. Exit 2 means the check could not run.

- **Gap established:** the world-space boxes enclosing the saved meshes are separated by at least the requested amount.
- **Gap not established:** the boxes are separated, but their distance does not prove the requested gap.
- **Possible interference:** the boxes touch or overlap. The actual shapes may still be separate.

## Release gates still open

1. **Desktop workflow:** open an assembly on the Linux reference machine, check a clear pair and an interference warning, edit and save, then close and reopen. Rerun the check and verify no old result is presented as current.
2. **Exact fit:** for ambiguous pairs, use exact geometry and compare against known CAD measurements before using the result for fabrication. Tolerances and cable bending are not included in this tool.
3. **Reference rover:** follow the [first-release workflow](FIRST_RELEASE_ROVER.md). This check is not the electrical or dynamics validation gate, and does not prove the exported model runs in AgriRobot.
