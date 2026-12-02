//! Self-parking car / truck demo: native and web (wasm) entry points.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod render;

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_inner_size([1040.0, 720.0])
            .with_min_inner_size([640.0, 480.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Self-parking car / truck (fuzzy logic)",
        options,
        Box::new(|cc| Ok(Box::new(app::ParkingApp::new(cc)))),
    )
}

#[cfg(target_arch = "wasm32")]
fn main() {
    use eframe::wasm_bindgen::JsCast as _;

    let web_options = eframe::WebOptions::default();
    wasm_bindgen_futures::spawn_local(async {
        let document = web_sys::window()
            .expect("no window")
            .document()
            .expect("no document");
        let canvas = document
            .get_element_by_id("the_canvas_id")
            .expect("canvas 'the_canvas_id' not found")
            .dyn_into::<web_sys::HtmlCanvasElement>()
            .expect("'the_canvas_id' is not a canvas");
        let result = eframe::WebRunner::new()
            .start(
                canvas,
                web_options,
                Box::new(|cc| Ok(Box::new(app::ParkingApp::new(cc)))),
            )
            .await;

        // The "Loading..." screen from index.html: remove it once the app runs,
        // or turn it into an error message.
        let loading = document.get_element_by_id("loading");
        match result {
            Ok(()) => {
                if let Some(loading) = loading {
                    loading.remove();
                }
            }
            Err(e) => {
                if let Some(loading) = loading {
                    loading.set_class_name("failed");
                    loading.set_inner_html(
                        "<div class=\"title\">Self-parking car / truck (fuzzy logic)</div>\
                         <div class=\"spinner\"></div>\
                         <div class=\"text\">The application could not start. \
                         See the browser console for details.</div>",
                    );
                }
                panic!("failed to start eframe: {e:?}");
            }
        }
    });
}
