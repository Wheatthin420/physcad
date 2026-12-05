//! M8b: the timeline editor state must build headlessly from a real
//! example model — scene triangles and face-key inventory present.

#[test]
fn timeline_app_builds_from_example_model() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/pocket-plate.pcm"
    );
    let src = std::fs::read_to_string(path).expect("example model readable");
    let model = physcad::model::parse_model(&src, "pocket-plate.pcm").expect("parses");
    let app = physcad_view::app::TimelineApp::new(model, path.into()).expect("app state builds");
    assert!(!app.scene.is_empty(), "scene items present");
    assert!(app.scene[0].mesh.indices.len() >= 12, "mesh has triangles");
    assert!(
        !app.solid.faces.is_empty(),
        "named faces inventoried for Push/Pull"
    );
}

#[test]
fn transport_steps_selection() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/pocket-plate.pcm"
    );
    let src = std::fs::read_to_string(path).expect("example model readable");
    let model = physcad::model::parse_model(&src, "pocket-plate.pcm").expect("parses");
    let n = model.graph.features.len();
    assert!(n >= 3, "example has enough features to step");
    let mut app =
        physcad_view::app::TimelineApp::new(model, path.into()).expect("app state builds");
    app.select_edge(false);
    assert_eq!(app.selected, Some(n - 1));
    app.step_by(-1);
    assert_eq!(app.selected, Some(n - 2));
    app.select_edge(true);
    assert_eq!(app.selected, Some(0));
    app.step_by(-1);
    assert_eq!(app.selected, Some(0), "clamped at first");
}
