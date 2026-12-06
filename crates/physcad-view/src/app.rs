//! Interactive eframe/egui shell: orbit with drag, zoom with scroll,
//! primitive toggles in a side panel.
//!
//! The 3D scene is drawn by projecting triangles through the *same*
//! `OrbitCamera` matrices the offscreen wgpu renderer uses, then painting
//! them as egui convex polygons (painter's algorithm; good enough for the
//! demo scene — the capture path has a real z-buffer). egui 0.37 has no
//! Mesh3D/Camera3D (grep of the vendored crate finds neither), hence this
//! explicit projection.

use egui::{Color32, Rect, Sense, Shape, Stroke};
use glam::{Mat3, Vec3};
use physcad::camera::OrbitCamera;

use crate::scene::SceneItem;

pub struct ViewerApp {
    camera: OrbitCamera,
    scene: Vec<SceneItem>,
    visible: Vec<bool>,
}

impl ViewerApp {
    pub fn new(scene: Vec<SceneItem>) -> Self {
        let visible = scene.iter().map(|i| i.name != "cylinder").collect();
        Self {
            camera: OrbitCamera {
                target: glam::Vec3::new(0.0, 1.1, 0.0),
                ..OrbitCamera::default()
            },
            scene,
            visible,
        }
    }
}

impl eframe::App for ViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        egui::Panel::left("controls").show(ui, |ui| {
            ui.heading("PhysCAD — M4 (sketch solver)");
            ui.separator();
            for (i, item) in self.scene.iter().enumerate() {
                ui.checkbox(&mut self.visible[i], item.name.as_str());
                if self.visible[i] && !item.info.is_empty() {
                    ui.label(egui::RichText::new(&item.info).weak().small());
                }
            }
            ui.separator();
            if ui.button("reset view").clicked() {
                self.camera = OrbitCamera {
                    target: glam::Vec3::new(0.0, 1.1, 0.0),
                    ..OrbitCamera::default()
                };
            }
            ui.add_space(8.0);
            ui.label("drag: orbit · scroll: zoom");
            ui.label(format!("distance {:.1}", self.camera.distance));
        });

        egui::CentralPanel::default().show(ui, |ui| {
            let rect = ui.available_rect_before_wrap();
            let resp = ui
                .interact(rect, egui::Id::unique("physcad-scene"), Sense::drag())
                .on_hover_cursor(egui::CursorIcon::Grab);
            if resp.dragged() {
                let d = resp.drag_delta();
                self.camera.orbit(d.x, d.y);
            }
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                self.camera.zoom(scroll);
            }
            paint_scene(ui, rect, &self.camera, &self.scene, &self.visible);
        });
    }
}

/// Lambert shading matching assets/shaders/mesh.wgsl so both paths agree.
fn shade(base: [f32; 3], n: Vec3) -> Color32 {
    let key = Vec3::new(0.4, 0.85, 0.35).normalize();
    let fill = Vec3::new(-0.5, 0.2, -0.6).normalize();
    let diff = n.dot(key).max(0.0) * 0.75 + n.dot(fill).max(0.0) * 0.20;
    let s = 0.30 + diff;
    let q = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    Color32::from_rgb(q(base[0] * s), q(base[1] * s), q(base[2] * s))
}

fn paint_scene(
    ui: &mut egui::Ui,
    rect: Rect,
    camera: &OrbitCamera,
    scene: &[SceneItem],
    visible: &[bool],
) {
    paint_scene_tinted(ui, rect, camera, scene, visible, &|_| None);
}

/// Same painter with a per-item color override hook (M12a: the
/// assembly window paints the picked component highlighted without
/// mutating the scene's base palette).
pub(crate) fn paint_scene_tinted(
    ui: &mut egui::Ui,
    rect: Rect,
    camera: &OrbitCamera,
    scene: &[SceneItem],
    visible: &[bool],
    tint: &dyn Fn(usize) -> Option<[f32; 3]>,
) {
    let aspect = rect.width() / rect.height().max(1.0);
    let view = camera.view();
    let vp = camera.view_projection(aspect);
    let mut tris: Vec<(f32, [egui::Pos2; 3], Color32)> = Vec::new();

    for (idx, (item, show)) in scene.iter().zip(visible.iter()).enumerate() {
        if !*show {
            continue;
        }
        let color = tint(idx).unwrap_or(item.color);
        let model = item.model_matrix();
        let mvp = vp * model;
        // Model matrices are rigid for now, so the Mat3 block maps normals.
        let normal_matrix = Mat3::from_cols(
            model.x_axis.truncate(),
            model.y_axis.truncate(),
            model.z_axis.truncate(),
        );
        for tri in item.mesh.indices.chunks(3) {
            let p = [0, 1, 2].map(|k| Vec3::from(item.mesh.positions[tri[k] as usize]));
            let n = Vec3::from(item.mesh.normals[tri[0] as usize]);

            // Backface cull in world space against the eye direction.
            let center = (p[0] + p[1] + p[2]) / 3.0;
            let world_center = model.transform_point3(center);
            let world_normal = normal_matrix.mul_vec3(n).normalize();
            if world_normal.dot(camera.eye() - world_center) <= 0.0 {
                continue;
            }

            // Project to screen; skip triangles crossing the near plane.
            let mut ok = true;
            let mut pts = [egui::Pos2::ZERO; 3];
            let mut view_z = 0.0;
            for (k, pos) in p.iter().enumerate() {
                let world = model.transform_point3(*pos);
                let clip = mvp.project_point3(*pos);
                let vpos = view.transform_point3(world);
                view_z += vpos.z;
                if vpos.z > -camera.near {
                    ok = false;
                    break;
                }
                pts[k] = egui::Pos2::new(
                    rect.left() + (clip.x * 0.5 + 0.5) * rect.width(),
                    rect.bottom() - (clip.y * 0.5 + 0.5) * rect.height(),
                );
            }
            if !ok {
                continue;
            }
            tris.push((view_z, pts, shade(color, world_normal)));
        }
    }

    // Painter's algorithm: view space looks down -Z, so most-negative
    // (farthest) first; nearer triangles paint over them.
    tris.sort_by(|a, b| a.0.total_cmp(&b.0));
    let painter = ui.painter();
    for (_, pts, color) in tris {
        painter.add(Shape::convex_polygon(pts.to_vec(), color, Stroke::NONE));
    }
}

pub fn run() -> eframe::Result {
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 720.0])
            .with_title("PhysCAD — sketch + CSG viewer (M4)"),
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    eframe::run_native(
        "physcad-view",
        opts,
        Box::new(|_cc| {
            // Solved sketch first (the M4 result), CSG part next,
            // M2 primitives behind for scale comparison.
            let mut scene = crate::scene::sketch_demo_scene().unwrap_or_default();
            scene.extend(crate::scene::csg_demo_scene().unwrap_or_default());
            scene.extend(crate::scene::sample_scene());
            Ok(Box::new(ViewerApp::new(scene)))
        }),
    )
}

// ---- M8b/M8c: timeline editor window ----------------------------------
//
// Layout mined from the target app's official tutorial frames (YouTube
// o-HwaRaLR24 / iaX9kNWFOCw, 2026-12-05): BROWSER tree docked top-right
// (checkbox + icon + name + feature type per row, count in the header),
// a horizontal timeline strip of icon chips along the bottom with
// transport glyphs (skip-to-first / previous / next / skip-to-last) and
// the current feature highlighted, the command panel (Push/Pull) docked
// right below the tree, and a status readout at the strip's right end.
// Engine guard refusals surface verbatim ("panel says why and puts it
// back"). Every action calls the same Timeline methods as `physcad edit`.

pub struct TimelineApp {
    camera: OrbitCamera,
    pub model: physcad::model::Model,
    pub source: std::path::PathBuf,
    pub scene: Vec<SceneItem>,
    visible: Vec<bool>,
    pub solid: physcad::csg::Solid,
    pub selected: Option<usize>,
    search_buf: String,
    face_buf: String,
    delta_buf: String,
    status: String,
    status_err: bool,
}

/// One-glyph icon per feature kind for the timeline chips (target app
/// uses icon chips with no text; hover reveals the name).
fn op_glyph(op: &physcad::timeline::GeoNode) -> &'static str {
    let tag = format!("{:?}", op);
    match tag.split('{').next().unwrap_or("") {
        "Box" => "\u{25a3}",       // ▣
        "Cylinder" => "\u{25ce}",  // ◎
        "Sphere" => "\u{25ef}",    // ◯
        "Torus" => "\u{25cc}",     // ◌
        "Extrude" => "\u{21c8}",   // ⇈
        "Revolve" => "\u{21bb}",   // ↻
        "Move" => "\u{2725}",      // ✥
        "Union" => "\u{222a}",     // ∪
        "Cut" => "\u{2216}",       // ∖
        "Intersect" => "\u{2229}", // ∩
        "CPlane" => "\u{25eb}",    // ◫ (M10 construction plane)
        "CAxis" => "\u{2195}",     // ↕ (M10 construction axis)
        _ => "\u{2022}",           // •
    }
}

impl TimelineApp {
    pub fn new(model: physcad::model::Model, source: std::path::PathBuf) -> Result<Self, String> {
        let (scene, solid) = crate::scene::model_scene(&model)?;
        let visible = vec![true; scene.len()];
        Ok(Self {
            camera: OrbitCamera {
                target: glam::Vec3::new(0.0, 1.0, 0.0),
                ..OrbitCamera::default()
            },
            model,
            source,
            scene,
            visible,
            solid,
            selected: None,
            search_buf: String::new(),
            face_buf: String::new(),
            delta_buf: "1.0".to_string(),
            status: "ready".to_string(),
            status_err: false,
        })
    }

    fn rebuild(&mut self) {
        match crate::scene::model_scene(&self.model) {
            Ok((scene, solid)) => {
                self.solid = solid;
                self.scene = scene;
                self.visible = vec![true; self.scene.len()];
            }
            Err(e) => self.set_status(format!("rebuild failed: {e}"), true),
        }
    }

    fn set_status(&mut self, msg: impl Into<String>, err: bool) {
        self.status = msg.into();
        self.status_err = err;
    }

    /// Transport glyphs step the current selection along the timeline
    /// (rollback semantics arrive with the engine's history marker).
    pub fn step_by(&mut self, d: isize) {
        let n = self.model.graph.features.len() as isize;
        if n == 0 {
            self.selected = None;
            return;
        }
        let cur = self.selected.map(|i| i as isize).unwrap_or(-1);
        let next = (cur + d).clamp(0, n - 1);
        self.selected = Some(next as usize);
    }

    pub fn select_edge(&mut self, first: bool) {
        let n = self.model.graph.features.len();
        self.selected = if n == 0 {
            None
        } else if first {
            Some(0)
        } else {
            Some(n - 1)
        };
    }
}

impl eframe::App for TimelineApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        // --- bottom timeline strip (icons only, transport, status end) --
        egui::Panel::bottom("timeline")
            .default_size(54.0)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(self.model.name.clone())
                            .color(egui::Color32::from_rgb(80, 160, 255)),
                    );
                    ui.separator();
                    if ui.button("\u{23ee}").clicked() {
                        self.select_edge(true);
                    }
                    if ui.button("\u{25c0}").clicked() {
                        self.step_by(-1);
                    }
                    if ui.button("\u{25b6}").clicked() {
                        self.step_by(1);
                    }
                    if ui.button("\u{23ed}").clicked() {
                        self.select_edge(false);
                    }
                    ui.separator();
                    egui::ScrollArea::horizontal()
                        .auto_shrink([false, true])
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                for (i, f) in self.model.graph.features.iter().enumerate() {
                                    let g = op_glyph(&f.op);
                                    let supp = f.suppressed;
                                    let is_sel = self.selected == Some(i);
                                    let mut txt = egui::RichText::new(g).size(18.0);
                                    if supp {
                                        txt = txt.weak().strikethrough();
                                    }
                                    let btn = ui
                                        .add(
                                            egui::Button::new(txt)
                                                .selected(is_sel)
                                                .min_size(egui::vec2(30.0, 30.0)),
                                        )
                                        .on_hover_text(format!(
                                            "{} ({})",
                                            f.name,
                                            if supp { "suppressed" } else { "live" }
                                        ));
                                    if btn.clicked() {
                                        self.selected = if is_sel { None } else { Some(i) };
                                    }
                                }
                            });
                        });
                    let rt = if self.status_err {
                        egui::RichText::new(&self.status)
                            .color(egui::Color32::from_rgb(220, 90, 90))
                    } else {
                        egui::RichText::new(&self.status).weak()
                    };
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_space(6.0);
                        ui.label(rt);
                    });
                });
            });

        // --- right dock: BROWSER tree + command panel -------------------
        egui::Panel::right("browser")
            .default_size(330.0)
            .resizable(true)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("BROWSER")
                            .strong()
                            .color(egui::Color32::from_rgb(190, 190, 200)),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            egui::RichText::new(format!(
                                "{} FEATURES",
                                self.model.graph.features.len()
                            ))
                            .weak()
                            .small(),
                        );
                    });
                });
                ui.add(
                    egui::TextEdit::singleline(&mut self.search_buf)
                        .hint_text("Search")
                        .desired_width(ui.available_width()),
                );
                ui.separator();

                let mut sel = self.selected;
                let mut toggle: Option<(physcad::timeline::FeatureId, bool, String)> = None;
                let mut mv: Option<(physcad::timeline::FeatureId, String, isize)> = None;

                let filter = self.search_buf.clone();
                egui::ScrollArea::vertical()
                    .max_height(ui.available_height() * 0.45)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        for (i, f) in self.model.graph.features.iter().enumerate() {
                            if !filter.is_empty()
                                && !f.name.to_lowercase().contains(&filter.to_lowercase())
                            {
                                continue;
                            }
                            let id = f.id;
                            let name = f.name.clone();
                            let supp = f.suppressed;
                            let op = format!("{:?}", f.op)
                                .split('{')
                                .next()
                                .unwrap_or("?")
                                .to_lowercase();
                            let is_sel = sel == Some(i);
                            ui.horizontal(|ui| {
                                if ui
                                    .selectable_label(is_sel, if is_sel { "\u{25b8}" } else { " " })
                                    .clicked()
                                {
                                    sel = Some(i);
                                }
                                let mut on = !supp;
                                let cb = ui.checkbox(&mut on, &name);
                                if supp {
                                    ui.label(
                                        egui::RichText::new("(suppressed)")
                                            .weak()
                                            .strikethrough()
                                            .small(),
                                    );
                                }
                                if cb.changed() {
                                    toggle = Some((id, on, name.clone()));
                                }
                                ui.label(egui::RichText::new(op).weak().small());
                                if is_sel {
                                    if ui.button("\u{2191}").clicked() {
                                        mv = Some((id, name.clone(), -1));
                                    }
                                    if ui.button("\u{2193}").clicked() {
                                        mv = Some((id, name.clone(), 1));
                                    }
                                }
                            });
                        }
                    });
                self.selected = sel;

                if let Some((id, on, name)) = toggle {
                    match self.model.graph.set_suppressed(id, on) {
                        Ok(()) => {
                            self.set_status(
                                format!(
                                    "{} {}",
                                    if on { "unsuppressed" } else { "suppressed" },
                                    name
                                ),
                                false,
                            );
                            self.rebuild();
                        }
                        Err(e) => self.set_status(e, true),
                    }
                }
                if let Some((id, name, d)) = mv {
                    let cur = self.model.graph.pos_of(id).unwrap_or(0) as isize;
                    match self.model.graph.move_to(id, (cur + d).max(0) as usize) {
                        Ok(newpos) => {
                            self.set_status(format!("moved {name} to #{}", newpos + 1), false);
                            self.selected = Some(newpos);
                            self.rebuild();
                        }
                        Err(e) => self.set_status(e, true),
                    }
                }

                ui.separator();
                ui.label(
                    egui::RichText::new("PUSH / PULL")
                        .strong()
                        .color(egui::Color32::from_rgb(190, 190, 200)),
                );
                let keys: Vec<String> = match self.selected {
                    Some(i) => {
                        let fid = self.model.graph.features[i].id;
                        self.solid
                            .faces
                            .iter()
                            .filter(|nf| nf.feature == fid)
                            .map(|nf| nf.key.clone())
                            .collect()
                    }
                    None => Vec::new(),
                };
                if keys.is_empty() {
                    ui.weak("pick a feature; its faces appear here");
                } else {
                    egui::ScrollArea::vertical()
                        .max_height(90.0)
                        .show(ui, |ui| {
                            for k in &keys {
                                ui.selectable_value(&mut self.face_buf, k.clone(), k);
                            }
                        });
                    ui.horizontal(|ui| {
                        ui.label("delta mm:");
                        ui.add(egui::TextEdit::singleline(&mut self.delta_buf).desired_width(70.0));
                        if ui.button("Apply").clicked() {
                            match self.delta_buf.trim().parse::<f64>() {
                                Ok(d) if !self.face_buf.is_empty() => {
                                    let key = self.face_buf.clone();
                                    match self.model.graph.push_pull(&key, d) {
                                        Ok(fid) => {
                                            self.set_status(
                                                format!(
                                                    "pulled {key} by {d:+} mm (edited F{})",
                                                    fid.0
                                                ),
                                                false,
                                            );
                                            self.rebuild();
                                        }
                                        Err(e) => self.set_status(e, true),
                                    }
                                }
                                _ => self.set_status("pick a face and enter a number", true),
                            }
                        }
                    });
                }

                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Save .pcm").clicked() {
                        match physcad::model::canonical_pcm(&self.model) {
                            Ok(text) => {
                                let out = self.source.with_extension("edited.pcm");
                                match std::fs::write(&out, text) {
                                    Ok(()) => {
                                        self.set_status(format!("saved {}", out.display()), false)
                                    }
                                    Err(e) => self.set_status(format!("write failed: {e}"), true),
                                }
                            }
                            Err(e) => self.set_status(e, true),
                        }
                    }
                    if ui.button("reset view").clicked() {
                        self.camera = OrbitCamera {
                            target: glam::Vec3::new(0.0, 1.0, 0.0),
                            ..OrbitCamera::default()
                        };
                    }
                });
                ui.label("drag: orbit \u{b7} scroll: zoom");
            });

        egui::CentralPanel::default().show(ui, |ui| {
            let rect = ui.available_rect_before_wrap();
            let resp = ui
                .interact(rect, egui::Id::unique("physcad-scene"), Sense::drag())
                .on_hover_cursor(egui::CursorIcon::Grab);
            if resp.dragged() {
                let d = resp.drag_delta();
                self.camera.orbit(d.x, d.y);
            }
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                self.camera.zoom(scroll);
            }
            paint_scene(ui, rect, &self.camera, &self.scene, &self.visible);
        });
    }
}

pub fn run_model(model: physcad::model::Model, source: std::path::PathBuf) -> eframe::Result {
    let title = format!("PhysCAD \u{2014} {} (timeline)", model.name);
    let app = match TimelineApp::new(model, source) {
        Ok(app) => app,
        Err(e) => {
            eprintln!("model failed to build: {e}");
            std::process::exit(1);
        }
    };
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 720.0])
            .with_title(title),
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    eframe::run_native("physcad-view", opts, Box::new(move |_| Ok(Box::new(app))))
}
