use crate::viewport::ViewportMesh;
use eframe::egui;
use mecha_application::{
    DocumentSession,
    clearance::{BroadPhaseStatus, ClearanceTolerance},
    component_duplicate::{
        CircularAxis, CircularPattern, DuplicateDraft, GridPlane, MAX_PATTERN_COPIES,
        PatternRequest, RectangularPattern, apply_pattern, begin_duplicate, grid_copy_count,
        preview_pattern,
    },
    component_placement::PlacementPreview,
    pattern_fit::{PatternFitReview, review_pattern_fit},
};
use std::collections::{HashMap, HashSet};
use uuid::Uuid;

#[derive(Default, PartialEq, Eq)]
enum PatternMode {
    #[default]
    Linear,
    Grid,
    Circular,
}

#[derive(Default)]
pub struct DuplicateEditor {
    open: bool,
    draft: Option<DuplicateDraft>,
    name: String,
    offset_mm: [f64; 3],
    count: usize,
    mode: PatternMode,
    circular_axis: CircularAxis,
    center_offset_mm: [f64; 2],
    sweep_deg: f64,
    rotate_parts: bool,
    plane: GridPlane,
    rows: usize,
    columns: usize,
    row_pitch_mm: f64,
    column_pitch_mm: f64,
    error: Option<String>,
    preview_key: Option<(String, [u64; 8])>,
    preview_result: Option<Result<PlacementPreview, String>>,
    fit_gap_mm: f64,
    fit_result: Option<Result<PatternFitReview, String>>,
}

impl DuplicateEditor {
    pub fn open(&mut self, session: &DocumentSession, id: Uuid) {
        self.open = true;
        self.error = None;
        self.preview_key = None;
        self.preview_result = None;
        self.fit_gap_mm = 1.0;
        self.fit_result = None;
        self.offset_mm = [50.0, 0.0, 0.0];
        self.count = 1;
        self.mode = PatternMode::Linear;
        self.circular_axis = CircularAxis::Z;
        self.center_offset_mm = [-50.0, 0.0];
        self.sweep_deg = 360.0;
        self.rotate_parts = true;
        self.plane = GridPlane::XY;
        self.rows = 2;
        self.columns = 2;
        self.row_pitch_mm = 50.0;
        self.column_pitch_mm = 50.0;
        self.draft = match begin_duplicate(session, id) {
            Ok(draft) => {
                self.name = draft.suggested_name.clone();
                Some(draft)
            }
            Err(error) => {
                self.error = Some(error);
                None
            }
        };
    }

    fn request(&self) -> PatternRequest {
        match self.mode {
            PatternMode::Linear => PatternRequest::Linear {
                step_mm: self.offset_mm,
                count: self.count,
            },
            PatternMode::Grid => PatternRequest::Rectangular(RectangularPattern {
                plane: self.plane,
                rows: self.rows,
                columns: self.columns,
                column_pitch_mm: self.column_pitch_mm,
                row_pitch_mm: self.row_pitch_mm,
            }),
            PatternMode::Circular => PatternRequest::Circular(CircularPattern {
                axis: self.circular_axis,
                center_offset_mm: self.center_offset_mm,
                new_copies: self.count,
                sweep_deg: self.sweep_deg,
                rotate_parts: self.rotate_parts,
            }),
        }
    }

    fn request_key(request: PatternRequest) -> [u64; 8] {
        match request {
            PatternRequest::Linear {
                step_mm: [x, y, z],
                count,
            } => [
                0,
                count as u64,
                x.to_bits(),
                y.to_bits(),
                z.to_bits(),
                0,
                0,
                0,
            ],
            PatternRequest::Rectangular(g) => [
                1,
                g.plane as u64,
                g.rows as u64,
                g.columns as u64,
                g.column_pitch_mm.to_bits(),
                g.row_pitch_mm.to_bits(),
                0,
                0,
            ],
            PatternRequest::Circular(c) => [
                2,
                c.axis as u64,
                c.new_copies as u64,
                c.center_offset_mm[0].to_bits(),
                c.center_offset_mm[1].to_bits(),
                c.sweep_deg.to_bits(),
                c.rotate_parts as u64,
                0,
            ],
        }
    }

    fn refresh_preview(&mut self, session: &DocumentSession, locked: bool) {
        let Some(draft) = self
            .draft
            .as_ref()
            .filter(|d| self.open && !locked && d.is_current(session))
        else {
            self.preview_key = None;
            self.preview_result = None;
            self.fit_result = None;
            return;
        };
        let request = self.request();
        let bits = Self::request_key(request);
        if self
            .preview_key
            .as_ref()
            .is_some_and(|(name, key)| name == &self.name && *key == bits)
        {
            return;
        }
        self.fit_result = None;
        self.preview_result = Some(preview_pattern(session, draft, &self.name, request));
        self.preview_key = Some((self.name.clone(), bits));
        self.error = None;
    }

    pub fn viewport_preview(
        &mut self,
        session: &DocumentSession,
        locked: bool,
    ) -> Option<&PlacementPreview> {
        self.refresh_preview(session, locked);
        self.preview_result
            .as_ref()
            .and_then(|result| result.as_ref().ok())
    }

    pub fn fit_warning_ids(&self) -> HashSet<Uuid> {
        self.fit_result
            .as_ref()
            .and_then(|r| r.as_ref().ok())
            .map(|r| r.warning_ids.clone())
            .unwrap_or_default()
    }

    fn review_fit(&mut self, session: &DocumentSession, mesh_cache: &HashMap<Uuid, ViewportMesh>) {
        self.fit_result = Some((|| {
            let draft = self.draft.as_ref().ok_or("No pattern draft.")?;
            let preview = self
                .preview_result
                .as_ref()
                .and_then(|r| r.as_ref().ok())
                .ok_or("No valid pattern preview.")?;
            let tolerance =
                ClearanceTolerance::new(self.fit_gap_mm / 1000.0).map_err(|e| e.to_string())?;
            review_pattern_fit(session, draft, preview, tolerance, |id| {
                mesh_cache.get(&id).map(ViewportMesh::measurement_bounds)
            })
        })());
    }

    pub fn draw(
        &mut self,
        ctx: &egui::Context,
        session: &mut DocumentSession,
        locked: bool,
        mesh_cache: &HashMap<Uuid, ViewportMesh>,
    ) -> Option<Uuid> {
        if !self.open {
            return None;
        }
        let previous_key = self.preview_key.clone();
        let mut open = self.open;
        let mut added = None;
        egui::Window::new("Duplicate / patterns").open(&mut open).default_width(380.0).vscroll(true).show(ctx, |ui| {
            if let Some(draft) = self.draft.clone() {
                ui.strong(&draft.source_name);
                ui.label(format!("Parent: {}", draft.parent_name.as_deref().unwrap_or("Project root")));
                ui.weak("New occurrences share the original geometry, scale and appearance. Bodies, joints, frames and import mappings are not copied.");
                ui.weak("Placement follows parent axes, not global axes. Clearance is not guaranteed. Copies are independent, not a linked parametric feature.");
                let current = draft.is_current(session);
                if !current { ui.colored_label(egui::Color32::YELLOW, "Document changed. Reopen to duplicate."); }
                ui.add_enabled_ui(current && !locked, |ui| {
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.mode, PatternMode::Linear, "Linear");
                        ui.selectable_value(&mut self.mode, PatternMode::Grid, "Grid");
                        ui.selectable_value(&mut self.mode, PatternMode::Circular, "Circular");
                    });
                    if self.mode == PatternMode::Grid {
                        ui.label("Name prefix (row and column labels)");
                        ui.text_edit_singleline(&mut self.name);
                        ui.horizontal(|ui| {
                            for (plane, label) in [(GridPlane::XY, "XY"),(GridPlane::XZ, "XZ"),(GridPlane::YZ, "YZ")] {
                                ui.selectable_value(&mut self.plane, plane, label);
                            }
                        });
                        ui.weak("Rows and columns include the original at r1 c1.");
                        ui.horizontal(|ui| {
                            ui.label("Rows");
                            ui.add(egui::DragValue::new(&mut self.rows).range(2..=32));
                            ui.label("Columns");
                            ui.add(egui::DragValue::new(&mut self.columns).range(2..=32));
                        });
                        let [c,r] = self.plane.axes();
                        let axes = ["X","Y","Z"];
                        ui.horizontal(|ui| {
                            ui.label(format!("Column pitch ({})", axes[c]));
                            ui.add(egui::DragValue::new(&mut self.column_pitch_mm).speed(0.5).max_decimals(6).suffix(" mm"));
                        });
                        ui.horizontal(|ui| {
                            ui.label(format!("Row pitch ({})", axes[r]));
                            ui.add(egui::DragValue::new(&mut self.row_pitch_mm).speed(0.5).max_decimals(6).suffix(" mm"));
                        });
                        let count = grid_copy_count(self.rows,self.columns);
                        match &count {
                            Ok(n) => { ui.label(format!("{n} new occurrences; total {} including original.", n+1)); }
                            Err(error) => { ui.colored_label(egui::Color32::YELLOW,error); }
                        }
                        ui.weak("Nonuniform ancestor scaling may skew the grid in world space.");

                    } else if self.mode == PatternMode::Circular {
                        ui.label("Name prefix (numbered automatically)");
                        ui.text_edit_singleline(&mut self.name);
                        ui.horizontal(|ui| {
                            ui.label("Parent axis");
                            for (axis,label) in [(CircularAxis::X,"X"),(CircularAxis::Y,"Y"),(CircularAxis::Z,"Z")] {
                                ui.selectable_value(&mut self.circular_axis,axis,label);
                            }
                        });
                        ui.weak("Axis center offset from the original part, in the perpendicular plane.");
                        let axes=["X","Y","Z"];
                        for (i,axis) in self.circular_axis.plane_axes().into_iter().enumerate() {
                            ui.horizontal(|ui| {
                                ui.label(axes[axis]);
                                ui.add(egui::DragValue::new(&mut self.center_offset_mm[i]).speed(0.5).max_decimals(6).suffix(" mm"));
                            });
                        }
                        ui.horizontal(|ui| {
                            ui.label("New copies (excludes original)");
                            ui.add(egui::DragValue::new(&mut self.count).range(1..=MAX_PATTERN_COPIES));
                        });
                        ui.horizontal(|ui| {
                            ui.label("Signed sweep");
                            ui.add(egui::DragValue::new(&mut self.sweep_deg).range(-360.0..=360.0).speed(1.0).suffix("°"));
                        });
                        ui.checkbox(&mut self.rotate_parts, "Rotate each part with the pattern");
                        let denominator = if self.sweep_deg.abs()==360.0 {self.count+1} else {self.count};
                        ui.label(format!("Radius {:.3} mm; step {:.3}°",self.center_offset_mm[0].hypot(self.center_offset_mm[1]),self.sweep_deg/denominator as f64));
                        ui.weak("Full circle excludes the duplicate endpoint. Partial arc includes the endpoint. Nonuniform ancestor scaling can distort the world-space circle.");

                    } else {
                        ui.horizontal(|ui| {
                            ui.label("New copies (excludes original)");
                            ui.add(egui::DragValue::new(&mut self.count).range(1..=MAX_PATTERN_COPIES));
                        });
                        ui.label(if self.count == 1 { "New part name" } else { "Name prefix (numbered automatically)" });
                        ui.text_edit_singleline(&mut self.name);
                        ui.label("Step per copy");
                        for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                            ui.horizontal(|ui| {
                                ui.label(axis);
                                ui.add(egui::DragValue::new(&mut self.offset_mm[i]).speed(0.5).max_decimals(6).suffix(" mm"));
                            });
                        }
                        if self.count > 1 {
                            let last = self.offset_mm.map(|v| v * self.count as f64);
                            ui.label(format!("Last copy offset: {:.3}, {:.3}, {:.3} mm", last[0], last[1], last[2]));
                        }

                    }
                    self.refresh_preview(session,locked);
                    match &self.preview_result {
                        Some(Ok(preview)) => { ui.label(format!("Preview: {} proposed positions. Orange wireframes show available source mesh bounds, not clearance. Zoom out if copies are outside the view.", preview.total_occurrences)); }
                        Some(Err(error)) => { ui.colored_label(egui::Color32::YELLOW,error); }
                        None => {}
                    }
                    let valid=self.preview_result.as_ref().is_some_and(|p|p.is_ok());
                    ui.separator();
                    ui.label("Fit review (conservative mesh bounds)");
                    ui.horizontal(|ui| {
                        ui.label("Minimum gap");
                        if ui.add(egui::DragValue::new(&mut self.fit_gap_mm).range(0.0..=1.0e12).speed(0.1).suffix(" mm")).changed() {
                            self.fit_result=None;
                            ctx.request_repaint();
                        }
                    });
                    if ui.add_enabled(valid,egui::Button::new("Review fit")).clicked() {
                        self.review_fit(session,mesh_cache);
                        ctx.request_repaint();
                    }
                    match &self.fit_result {
                        Some(Ok(report)) => {
                            ui.label(format!("{}/{} mesh pairs checked; {} possible interference; {} margin not established.",
                                report.checked_pairs,report.expected_pairs,report.possible_interference_pairs,report.margin_not_established_pairs));
                            if report.unavailable_mesh_occurrences>0 || report.meshless_leaves>0 {
                                ui.colored_label(egui::Color32::YELLOW,format!("Incomplete review: {} unavailable mesh occurrence(s), {} meshless leaf/leaves.",report.unavailable_mesh_occurrences, report.meshless_leaves));
                            }
                            if let Some(gap)=report.closest_gap_m {ui.label(format!("Smallest reviewed box gap: {:.3} mm",gap*1000.));}
                            for finding in &report.examples {
                                let kind=if finding.status==BroadPhaseStatus::PossibleInterference {"Possible interference"} else {"Margin not established"};
                                ui.colored_label(egui::Color32::YELLOW,format!("{} / {}: {kind} ({:.3} mm)",finding.first,finding.second,finding.gap_m*1000.));
                            }
                            ui.weak("Red copies have a flagged pair. Box overlap is not proof of collision; exact geometry and hardware fit are not evaluated.");
                        }
                        Some(Err(error)) => {ui.colored_label(egui::Color32::YELLOW,error);}
                        None => {ui.weak("Fit not reviewed. Load source meshes and run review before fabrication.");}
                    }
                    let caution=self.fit_result.as_ref().map_or(true,|r|r.as_ref().map_or(true,|r| !r.warning_ids.is_empty() || r.unavailable_mesh_occurrences>0 || r.meshless_leaves>0));
                    if ui.add_enabled(valid,egui::Button::new(if caution {"Create pattern (fit not certified)"}else{"Create pattern"})).clicked() {
                        match apply_pattern(session,&draft,&self.name,self.request()) {
                            Ok(ids) => added=ids.last().copied(),
                            Err(error) => self.error=Some(error),
                        }
                    }
                });
            }
            if let Some(error) = &self.error { ui.colored_label(egui::Color32::YELLOW, error); }
        });
        self.open = open && added.is_none();
        self.refresh_preview(session, locked);
        if previous_key != self.preview_key {
            ctx.request_repaint();
        }
        added
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::component_duplicate::{
        duplicate_circular_pattern, duplicate_linear_pattern, duplicate_rectangular_pattern,
    };
    #[test]
    #[ignore = "requires saved CAD fixture"]
    fn pattern_saved_import_and_reopen_shared_asset() {
        let root = std::env::var("MECHALAB_DESKTOP_TRAINING_FIXTURE").unwrap();
        let path = std::path::Path::new(&root).join("assembly.json");
        let doc = mecha_project::load_project(&path).unwrap();
        let source = doc
            .components
            .iter()
            .find(|c| {
                c.geometry_asset_id
                    .is_some_and(|id| doc.geometry_assets.iter().any(|a| a.id == id))
            })
            .unwrap();
        let mut session = DocumentSession::new_clean(doc.clone()).unwrap();
        let mut meshes = HashMap::new();
        for asset in &doc.geometry_assets {
            let (metadata, object) =
                mecha_project::load_project_geometry_mesh(&path, asset.id).unwrap();
            meshes.insert(
                asset.id,
                ViewportMesh::decode_with_budget(&metadata, &object.bytes, 1).unwrap(),
            );
        }
        let mut editor = DuplicateEditor::default();
        editor.open(&session, source.id);
        assert!(editor.draft.is_some());
        editor.mode = PatternMode::Circular;
        editor.count = 7;
        let preview = editor.viewport_preview(&session, false).unwrap().clone();
        assert_eq!(preview.total_occurrences, 7);
        assert_eq!(editor.viewport_preview(&session, false).unwrap(), &preview);
        editor.review_fit(&session, &meshes);
        let report = editor.fit_result.as_ref().unwrap().as_ref().unwrap();
        assert_eq!(
            report.checked_pairs,
            7 * doc
                .components
                .iter()
                .filter(|c| c.geometry_asset_id.is_some())
                .count()
                + 21
        );
        assert_eq!(report.unavailable_mesh_occurrences, 0);
        editor.sweep_deg = 0.;
        assert!(editor.viewport_preview(&session, false).is_none());
        assert!(editor.fit_result.is_none());
        editor.sweep_deg = 360.;
        assert!(editor.viewport_preview(&session, true).is_none());
        assert!(editor.viewport_preview(&session, false).is_some());
        editor.rows = 3;
        editor.columns = 4;
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            assert!(
                editor
                    .draw(ui.ctx(), &mut session, false, &meshes)
                    .is_none()
            );
        });
        output.textures_delta.clear();
        assert_eq!(session.document(), &doc);
        let draft = begin_duplicate(&session, source.id).unwrap();
        let ids = duplicate_linear_pattern(
            &mut session,
            &draft,
            &draft.suggested_name,
            [50.0, -15.0, 0.0],
            6,
        )
        .unwrap();
        let draft = begin_duplicate(&session, source.id).unwrap();
        let grid_ids = duplicate_rectangular_pattern(
            &mut session,
            &draft,
            "Grid",
            RectangularPattern {
                plane: GridPlane::XZ,
                rows: 3,
                columns: 4,
                column_pitch_mm: 30.,
                row_pitch_mm: -40.,
            },
        )
        .unwrap();
        assert_eq!(grid_ids.len(), 11);
        let draft = begin_duplicate(&session, source.id).unwrap();
        let ring_ids = duplicate_circular_pattern(
            &mut session,
            &draft,
            "Ring",
            CircularPattern {
                axis: CircularAxis::Y,
                center_offset_mm: [-35., 10.],
                new_copies: 7,
                sweep_deg: 360.,
                rotate_parts: true,
            },
        )
        .unwrap();
        assert_eq!(ring_ids.len(), 7);
        assert!(editor.viewport_preview(&session, false).is_none());
        let mut expected = doc.clone();
        for new_id in ids.into_iter().chain(grid_ids).chain(ring_ids) {
            let copy = session
                .document()
                .components
                .iter()
                .find(|c| c.id == new_id)
                .unwrap();
            expected.components.push(copy.clone());
        }
        assert_eq!(session.document(), &expected);
        let dir = std::env::temp_dir().join(format!("mecha-duplicate-{}", Uuid::new_v4()));
        let target = dir.join("copy.json");
        mecha_project::save_project_with_assets_from(&target, session.document(), &[], Some(&path))
            .unwrap();
        let loaded = mecha_project::load_project(&target).unwrap();
        assert_eq!(loaded, expected);
        let (_, original) =
            mecha_project::load_project_geometry_mesh(&path, draft.asset_id).unwrap();
        let (_, saved) =
            mecha_project::load_project_geometry_mesh(&target, draft.asset_id).unwrap();
        assert_eq!(original.sha256, saved.sha256);
        assert_eq!(original.bytes, saved.bytes);
        assert_eq!(mecha_project::load_project(&path).unwrap(), doc);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
