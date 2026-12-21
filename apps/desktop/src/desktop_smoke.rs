//! Bounded, read-only native startup/render smoke for small saved fixtures.
//! This is intentionally not the editable open path: that path takes a writer
//! lock and can recover an interrupted save. The smoke never recovers, stages
//! a document transaction, writes a sidecar, or persists captured pixels.

use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsString,
    fs::{self, File},
    io::Read as _,
    path::{Path, PathBuf},
    sync::{Arc, mpsc},
    thread,
    time::{Duration, Instant},
};

use eframe::egui;
use mecha_application::DocumentSession;
use mecha_domain::ProjectDocument;
use mecha_project::{AssetObject, asset_store_path, deserialize_project, sha256_hex};

use super::{MechaLabApp, viewport};

const SOFT_DEADLINE: Duration = Duration::from_secs(10);
const HARD_DEADLINE: Duration = Duration::from_secs(15);
const MAX_MANIFEST_BYTES: u64 = 4 * 1024 * 1024;
const MAX_MESH_BYTES: u64 = 32 * 1024 * 1024;
const MAX_MESHES: usize = 64;
const MAX_COMPONENTS: usize = 512;

#[derive(Debug, Eq, PartialEq)]
pub(super) struct SmokeRequest {
    path: PathBuf,
    require_wgpu: bool,
}

const USAGE: &str = "usage: mechalab [--smoke-open PATH | --smoke-open-wgpu PATH]";

pub(super) fn parse_mode(
    mut args: impl Iterator<Item = OsString>,
) -> Result<Option<SmokeRequest>, String> {
    let Some(flag) = args.next() else {
        return Ok(None);
    };
    let require_wgpu = if flag == "--smoke-open-wgpu" {
        true
    } else if flag == "--smoke-open" {
        false
    } else {
        return Err(USAGE.into());
    };
    let Some(path) = args.next() else {
        return Err(USAGE.into());
    };
    if path.is_empty() || args.next().is_some() {
        return Err(USAGE.into());
    }
    Ok(Some(SmokeRequest {
        path: PathBuf::from(path),
        require_wgpu,
    }))
}

pub(super) fn run(request: &SmokeRequest) -> Result<String, String> {
    let (done_tx, done_rx) = mpsc::channel::<()>();
    let watchdog = thread::Builder::new()
        .name("mechalab-smoke-watchdog".into())
        .spawn(move || {
            if matches!(
                done_rx.recv_timeout(HARD_DEADLINE),
                Err(mpsc::RecvTimeoutError::Timeout)
            ) {
                eprintln!(
                    "MECHALAB_SMOKE result=error: native smoke exceeded the 15-second hard deadline"
                );
                std::process::exit(1);
            }
        })
        .map_err(|e| format!("can’t start native smoke watchdog: {e}"))?;
    let result = run_guarded(request);
    let _ = done_tx.send(());
    let _ = watchdog.join();
    result
}

fn run_guarded(request: &SmokeRequest) -> Result<String, String> {
    let deadline = Instant::now() + SOFT_DEADLINE;
    let (document, meshes) = read_fixture(&request.path)?;
    let require_wgpu = request.require_wgpu;
    let session = DocumentSession::new_clean(document).map_err(|e| e.to_string())?;
    let (outcome_tx, outcome_rx) = mpsc::sync_channel(1);
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("MechaLab read-only smoke")
            .with_inner_size([960.0, 640.0])
            .with_resizable(false),
        run_and_return: true,
        persist_window: false,
        system_font_fallback: false,
        ..Default::default()
    };

    eframe::run_native(
        "MechaLab read-only smoke",
        options,
        Box::new(move |cc| {
            let mut app = MechaLabApp::new(cc);
            if require_wgpu && app.viewport_gpu.is_none() {
                app.viewport_gpu = cc.wgpu_render_state.as_ref().and_then(
                    super::viewport_gpu::GpuViewportRenderer::new_with_software_for_smoke,
                );
                if app.viewport_gpu.is_none() {
                    return Err(
                        "WGPU mesh viewport required but no WGPU render state was available".into(),
                    );
                }
            }
            app.session = session;
            app.staged_asset_objects = meshes.into_iter().map(Arc::new).collect();
            // Never give the smoke an editable source path or draw the regular
            // application UI. Decoding reads only the verified staged bytes.
            Ok(Box::new(SmokeApp {
                app,
                deadline,
                outcome_tx: Some(outcome_tx),
                capture: None,
            }))
        }),
    )
    .map_err(|e| format!("native startup/render failed: {e}"))?;
    outcome_rx
        .try_recv()
        .map_err(|_| "native window closed before a mesh frame was captured".to_owned())?
}

struct SmokeApp {
    app: MechaLabApp,
    deadline: Instant,
    outcome_tx: Option<mpsc::SyncSender<Result<String, String>>>,
    capture: Option<Capture>,
}

struct Capture {
    renderer: &'static str,
    adapter_type: String,
    submitted_assets: usize,
    size_rx: mpsc::Receiver<Option<[usize; 2]>>,
}

impl SmokeApp {
    fn finish(&mut self, ctx: &egui::Context, result: Result<String, String>) {
        if let Some(tx) = self.outcome_tx.take() {
            let _ = tx.try_send(result);
        }
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
    }
}

impl eframe::App for SmokeApp {
    fn persist_egui_memory(&self) -> bool {
        false
    }

    fn ui(&mut self, root: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = root.ctx().clone();
        if self.outcome_tx.is_none() {
            return;
        }
        if let Some(capture) = &self.capture {
            match capture.size_rx.try_recv() {
                Ok(Some([width, height])) => {
                    self.finish(
                        &ctx,
                        Ok(format!(
                            "renderer={} adapter_type={} submitted_mesh_assets={} capture={}x{}",
                            capture.renderer,
                            capture.adapter_type,
                            capture.submitted_assets,
                            width,
                            height
                        )),
                    );
                    return;
                }
                Ok(None) | Err(mpsc::TryRecvError::Disconnected) => {
                    self.finish(
                        &ctx,
                        Err("native screenshot returned no frame pixels".into()),
                    );
                    return;
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if Instant::now() >= self.deadline {
            let detail = if self.capture.is_some() {
                "native screenshot readback did not finish".to_owned()
            } else {
                format!(
                    "no display mesh was submitted (last status: {})",
                    self.app.status
                )
            };
            self.finish(&ctx, Err(detail));
            return;
        }

        self.app.collect_task_results();
        self.app.ensure_viewport_meshes();
        let app = &mut self.app;
        let gpu = app.viewport_gpu.as_ref();
        egui::CentralPanel::default().show(root, |ui| {
            ui.disable();
            if let Some(gpu) = gpu {
                viewport::draw_gpu_with_scratch(
                    ui,
                    app.session.document(),
                    &app.viewport_mesh_cache,
                    &mut app.viewport_camera,
                    &mut app.selected_component,
                    gpu,
                    &mut app.viewport_scratch,
                );
            } else {
                viewport::draw_with_scratch(
                    ui,
                    app.session.document(),
                    &app.viewport_mesh_cache,
                    &mut app.viewport_camera,
                    &mut app.selected_component,
                    &mut app.viewport_scratch,
                );
            }
        });

        if self.capture.is_none()
            && app
                .viewport_scratch
                .smoke_submitted_scene_mesh(gpu.is_some())
        {
            let (size_tx, size_rx) = mpsc::sync_channel(1);
            let readback_ctx = ctx.clone();
            // Native eframe calls this only after reading actual frame pixels.
            // The image stays in memory and is immediately discarded.
            ctx.request_screenshot(move |image| {
                let [width, height] = image.resolution();
                let size = (width > 0
                    && height > 0
                    && width.checked_mul(height) == Some(image.pixels().len()))
                .then_some([width, height]);
                let _ = size_tx.try_send(size);
                readback_ctx.request_repaint();
            });
            self.capture = Some(Capture {
                renderer: if gpu.is_some() { "wgpu" } else { "cpu-preview" },
                adapter_type: gpu.map_or_else(
                    || "none".into(),
                    |gpu| format!("{:?}", gpu.adapter_device_type()),
                ),
                submitted_assets: app
                    .viewport_scratch
                    .visible_asset_ids()
                    .iter()
                    .copied()
                    .collect::<BTreeSet<_>>()
                    .len(),
                size_rx,
            });
        }
        ctx.request_repaint_after(Duration::from_millis(25));
    }
}

fn read_fixture(path: &Path) -> Result<(ProjectDocument, Vec<AssetObject>), String> {
    let manifest = read_regular_file(path, MAX_MANIFEST_BYTES)?;
    let contents =
        std::str::from_utf8(&manifest).map_err(|_| "fixture manifest is not UTF-8".to_owned())?;
    let document = deserialize_project(contents).map_err(|e| e.to_string())?;
    if document.components.len() > MAX_COMPONENTS {
        return Err("smoke fixture exceeds 512 components".into());
    }
    let referenced: BTreeSet<_> = document
        .components
        .iter()
        .filter_map(|component| component.geometry_asset_id)
        .collect();
    let mut digests = BTreeMap::new();
    for (id, digest, length) in document
        .geometry_assets
        .iter()
        .map(|asset| (asset.id, &asset.mesh_sha256, asset.mesh_byte_length))
        .chain(
            document
                .generated_geometry_assets
                .iter()
                .map(|asset| (asset.id, &asset.mesh_sha256, asset.mesh_byte_length)),
        )
    {
        if !referenced.contains(&id) {
            continue;
        }
        if digests
            .insert(digest.as_str(), length)
            .is_some_and(|old| old != length)
        {
            return Err("fixture uses conflicting sizes for the same mesh digest".into());
        }
    }
    if digests.is_empty() {
        return Err("fixture has no referenced display mesh".into());
    }
    if digests.len() > MAX_MESHES
        || digests.values().copied().fold(0u64, u64::saturating_add) > MAX_MESH_BYTES
    {
        return Err("smoke fixture exceeds 64 unique meshes or 32 MiB of display mesh data".into());
    }

    let store = asset_store_path(path);
    require_plain_directory(&store)?;
    let objects = store.join("sha256");
    require_plain_directory(&objects)?;
    reject_save_journal(&store)?;
    let mut meshes = Vec::with_capacity(digests.len());
    for (digest, length) in digests {
        if digest.len() != 64
            || !digest
                .bytes()
                .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
        {
            return Err("fixture includes an invalid SHA-256 mesh digest".into());
        }
        let shard = objects.join(&digest[..2]);
        require_plain_directory(&shard)?;
        let bytes = read_regular_file(&shard.join(digest), length)?;
        if bytes.len() as u64 != length || sha256_hex(&bytes) != digest {
            return Err(format!(
                "fixture mesh {digest} failed byte length or SHA-256 verification"
            ));
        }
        meshes.push(AssetObject {
            bytes,
            sha256: digest.to_owned(),
        });
    }
    // This is a bounded read-only snapshot, not a concurrent writer protocol.
    // Reject a changed manifest or save journal rather than running recovery.
    if read_regular_file(path, MAX_MANIFEST_BYTES)? != manifest {
        return Err("fixture manifest changed during smoke preflight".into());
    }
    reject_save_journal(&store)?;
    Ok((document, meshes))
}

fn read_regular_file(path: &Path, limit: u64) -> Result<Vec<u8>, String> {
    let describe = |e: std::io::Error| format!("cannot read fixture file {}: {e}", path.display());
    let metadata = fs::symlink_metadata(path).map_err(describe)?;
    if !metadata.is_file() || metadata.len() > limit {
        return Err(format!(
            "fixture path {} is not a regular file within the read limit",
            path.display()
        ));
    }
    let mut bytes = Vec::new();
    File::open(path)
        .map_err(describe)?
        .take(limit + 1)
        .read_to_end(&mut bytes)
        .map_err(describe)?;
    if bytes.len() as u64 != metadata.len() {
        return Err(format!(
            "fixture file {} changed length while being read",
            path.display()
        ));
    }
    Ok(bytes)
}

fn require_plain_directory(path: &Path) -> Result<(), String> {
    let meta = fs::symlink_metadata(path)
        .map_err(|e| format!("cannot read fixture directory {}: {e}", path.display()))?;
    if !meta.is_dir() {
        return Err(format!(
            "fixture path {} is not an ordinary directory",
            path.display()
        ));
    }
    Ok(())
}

fn reject_save_journal(store: &Path) -> Result<(), String> {
    let path = store.join("transactions");
    match fs::symlink_metadata(&path) {
        Ok(meta) if meta.is_dir() => {
            let mut entries = fs::read_dir(&path)
                .map_err(|e| format!("cannot inspect fixture save journal: {e}"))?;
            if entries.next().is_none() {
                Ok(())
            } else {
                Err("fixture has save journal entries; smoke does not perform recovery".into())
            }
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Ok(_) => Err("fixture save journal path is not an ordinary directory".into()),
        Err(e) => Err(format!("cannot inspect fixture save journal: {e}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_domain::{Component, GeometryAsset, GeometryFormat, LengthUnit, Transform, UpAxis};

    struct Fixture(PathBuf);
    impl Drop for Fixture {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn saved_fixture() -> (Fixture, PathBuf, PathBuf) {
        let directory =
            Fixture(std::env::temp_dir().join(format!("mecha-smoke-{}", uuid::Uuid::new_v4())));
        fs::create_dir(&directory.0).unwrap();
        let path = directory.0.join("fixture.json");
        let source =
            AssetObject::from_bytes(b"o inert\nv 0 0 0\nv 0.1 0 0\nv 0 0.1 0\nf 1 2 3\n".to_vec());
        let mut bytes = b"MLMESH01".to_vec();
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        bytes.extend_from_slice(&3_u64.to_le_bytes());
        for point in [[0.0_f32; 3], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]] {
            for coordinate in point {
                bytes.extend_from_slice(&coordinate.to_le_bytes());
            }
        }
        for index in [0_u32, 1, 2] {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        let mesh = AssetObject::from_bytes(bytes);
        let asset_id = uuid::Uuid::new_v4();
        let mesh_path = asset_store_path(&path)
            .join("sha256")
            .join(&mesh.sha256[..2])
            .join(&mesh.sha256);
        let mut document = ProjectDocument::new("Inert viewport fixture");
        document.components.push(Component::imported_part(
            "Triangle",
            asset_id,
            Transform::identity(),
        ));
        document.geometry_assets.push(GeometryAsset {
            id: asset_id,
            name: "Triangle".into(),
            source_file_name: "triangle.obj".into(),
            source_format: GeometryFormat::Obj,
            source_sha256: source.sha256.clone(),
            source_byte_length: source.bytes.len() as u64,
            mesh_sha256: mesh.sha256.clone(),
            mesh_byte_length: mesh.bytes.len() as u64,
            brep_sha256: None,
            brep_byte_length: None,
            brep_kernel_id: None,
            brep_format: None,
            brep_kernel_version: None,
            vertex_count: 3,
            index_count: 3,
            source_unit: LengthUnit::Meter,
            source_up_axis: UpAxis::Z,
            importer: "desktop-smoke-fixture".into(),
            importer_version: "1.0.0".into(),
            warnings: Vec::new(),
            face_appearances: Vec::new(),
            cylindrical_features: Vec::new(),
        });
        mecha_project::save_project_with_assets(&path, &document, &[source, mesh]).unwrap();
        fs::remove_file(path.with_extension("json.lock")).unwrap();
        (directory, path, mesh_path)
    }

    #[test]
    fn parses_one_local_path_and_rejects_extra_flags() {
        assert!(parse_mode(std::iter::empty()).unwrap().is_none());
        let args = |items: &[&str]| {
            items
                .iter()
                .copied()
                .map(OsString::from)
                .collect::<Vec<_>>()
        };
        assert_eq!(
            parse_mode(args(&["--smoke-open", "fixture path.json"]).into_iter()).unwrap(),
            Some(SmokeRequest {
                path: PathBuf::from("fixture path.json"),
                require_wgpu: false
            }),
        );
        assert_eq!(
            parse_mode(args(&["--smoke-open-wgpu", "fixture.json"]).into_iter()).unwrap(),
            Some(SmokeRequest {
                path: PathBuf::from("fixture.json"),
                require_wgpu: true
            }),
        );
        assert!(parse_mode(args(&["--smoke-open-wgpu"]).into_iter()).is_err());
        assert!(parse_mode(args(&["--smoke-open"]).into_iter()).is_err());
        assert!(parse_mode(args(&["--smoke-open", "fixture.json", "extra"]).into_iter()).is_err());
    }

    #[test]
    fn reads_valid_mesh_without_creating_a_lock_or_recovering_a_journal() {
        let (_directory, path, mesh_path) = saved_fixture();
        let manifest = fs::read(&path).unwrap();
        let expected_mesh = fs::read(&mesh_path).unwrap();
        assert_eq!(read_fixture(&path).unwrap().1[0].bytes, expected_mesh);
        assert!(!path.with_extension("json.lock").exists());
        assert_eq!(fs::read(&path).unwrap(), manifest);

        let journal = asset_store_path(&path)
            .join("transactions")
            .join("keep-me.json");
        fs::create_dir_all(journal.parent().unwrap()).unwrap();
        fs::write(&journal, b"unprocessed journal").unwrap();
        assert!(
            read_fixture(&path)
                .unwrap_err()
                .contains("does not perform recovery")
        );
        assert_eq!(fs::read(&journal).unwrap(), b"unprocessed journal");
        fs::remove_file(&journal).unwrap();

        let mut corrupt_mesh = expected_mesh;
        corrupt_mesh[0] ^= 1;
        fs::write(&mesh_path, &corrupt_mesh).unwrap();
        assert!(
            read_fixture(&path)
                .unwrap_err()
                .contains("SHA-256 verification")
        );
        assert!(!path.with_extension("json.lock").exists());
        assert_eq!(fs::read(&path).unwrap(), manifest);
    }

    #[test]
    fn actual_cpu_viewport_draw_submits_verified_mesh_without_a_display_server() {
        let (_directory, path, _) = saved_fixture();
        let (document, meshes) = read_fixture(&path).unwrap();
        let mut app = MechaLabApp {
            session: DocumentSession::new_clean(document).unwrap(),
            staged_asset_objects: meshes.into_iter().map(Arc::new).collect(),
            ..MechaLabApp::default()
        };
        app.ensure_viewport_meshes();
        let deadline = Instant::now() + Duration::from_secs(3);
        while app.viewport_mesh_cache.is_empty() && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(5));
            app.collect_task_results();
        }
        assert!(!app.viewport_mesh_cache.is_empty(), "{}", app.status);
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(960.0, 640.0),
                )),
                ..Default::default()
            },
            |root| {
                egui::CentralPanel::default().show(root, |ui| {
                    ui.disable();
                    viewport::draw_with_scratch(
                        ui,
                        app.session.document(),
                        &app.viewport_mesh_cache,
                        &mut app.viewport_camera,
                        &mut app.selected_component,
                        &mut app.viewport_scratch,
                    );
                });
            },
        );
        let primitives =
            ctx.tessellate(std::mem::take(&mut output.shapes), output.pixels_per_point);
        // With no native painter, intentionally discard the font atlas upload
        // instead of leaving epaint's debug drop guard with pending textures.
        output.textures_delta.clear();
        assert!(!primitives.is_empty());
        assert!(app.viewport_scratch.smoke_submitted_scene_mesh(false));
        assert!(!path.with_extension("json.lock").exists());
        assert!(!app.session.is_dirty());
    }
}
