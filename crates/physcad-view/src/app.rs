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
    let aspect = rect.width() / rect.height().max(1.0);
    let view = camera.view();
    let vp = camera.view_projection(aspect);
    let mut tris: Vec<(f32, [egui::Pos2; 3], Color32)> = Vec::new();

    for (item, show) in scene.iter().zip(visible.iter()) {
        if !*show {
            continue;
        }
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
            tris.push((view_z, pts, shade(item.color, world_normal)));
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

// ---- M8b: timeline editor window --------------------------------------
//
// Backed directly by the M8 engine: every panel action calls the same
// Timeline methods the `physcad edit` CLI verb uses, and engine guard
// refusals are surfaced verbatim in the status line ("the panel says
// why and puts it back" behavior from the target app's release notes).

pub struct TimelineApp {
    camera: OrbitCamera,
    pub model: physcad::model::Model,
    pub source: std::path::PathBuf,
    pub scene: Vec<SceneItem>,
    visible: Vec<bool>,
    pub solid: physcad::csg::Solid,
    pub selected: Option<usize>,
    face_buf: String,
    delta_buf: String,
    status: String,
    status_err: bool,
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
}

impl eframe::App for TimelineApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        egui::Panel::left("timeline")
            .default_size(330.0)
            .resizable(true)
            .show(ui, |ui| {
                ui.heading("PhysCAD — timeline");
                ui.label(
                    egui::RichText::new(self.source.display().to_string())
                        .weak()
                        .small(),
                );
                ui.separator();
                ui.heading("Timeline");

                let mut sel = self.selected;
                let mut toggle: Option<(physcad::timeline::FeatureId, bool, String)> = None;
                let mut mv: Option<(physcad::timeline::FeatureId, String, isize)> = None;

                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for (i, f) in self.model.graph.features.iter().enumerate() {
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
                                    .selectable_label(is_sel, if is_sel { "▸" } else { " " })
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
                                    if ui.button("↑").clicked() {
                                        mv = Some((id, name.clone(), -1));
                                    }
                                    if ui.button("↓").clicked() {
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
                ui.heading("Push/Pull");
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
                    ui.weak("select a feature; its faces appear here");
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
                let rt = if self.status_err {
                    egui::RichText::new(&self.status).color(egui::Color32::from_rgb(220, 90, 90))
                } else {
                    egui::RichText::new(&self.status).weak()
                };
                ui.label(rt);
                ui.label("drag: orbit · scroll: zoom");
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
    let title = format!("PhysCAD — {} (M8b timeline)", model.name);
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
