mod big;
mod compact;
mod recording;
mod shared;
use crate::{
    context::{Action, Context, Page, Panel},
    onroad::augmented::Road,
    params::Read,
    settings::resources::Resources,
    state::messages,
};
pub use big::Mode;
use openpilot_ui_framework::{
    callback::Callback,
    canvas::Canvas,
    draw::Draw,
    geometry::Rect,
    text_layout::float,
    widget::{Frame, NavigationRequest, RenderResult, Widget, WidgetHandle, WidgetState},
    Error,
};
use std::{
    cell::{Cell, RefCell},
    rc::Rc,
};
enum Layout {
    Big(Box<big::Big>),
    Compact(Box<compact::Compact>),
}
pub struct Main {
    state: WidgetState,
    context: Context,
    layout: Layout,
    recording: recording::Recording,
    layout_dirty: bool,
}
#[derive(serde::Serialize)]
pub struct Snapshot {
    pub mode: Option<Mode>,
    pub settings_panel: Option<String>,
    pub sidebar: bool,
    pub scroll: Option<f64>,
    pub in_plot_mode: bool,
    pub recording: bool,
}
impl Main {
    pub fn new(
        context: Context,
        canvas: &mut Canvas,
        resources: Resources,
        recording: Rc<Cell<bool>>,
        camera: &str,
    ) -> Result<Self, Error> {
        let (width, height) = canvas.renderer.dimensions();
        let rect = Rect {
            width,
            height,
            ..Default::default()
        };
        let layout = if context.big {
            Layout::Big(Box::new(big::Big::new(
                context.clone(),
                canvas,
                resources,
                recording.clone(),
                camera,
            )?))
        } else {
            Layout::Compact(Box::new(compact::Compact::new(
                context.clone(),
                canvas,
                resources,
                recording.clone(),
                camera,
                rect,
            )?))
        };
        Ok(Self {
            state: WidgetState::default(),
            recording: recording::Recording::new(context.clone(), recording),
            context,
            layout,
            layout_dirty: true,
        })
    }
    pub fn open(&mut self, page: Page, frame: &Frame<'_>) -> Result<bool, Error> {
        match (&mut self.layout, page) {
            (Layout::Big(big), Page::Home) => {
                big.mode_for_state(self.context.ui.borrow().started, frame);
                Ok(true)
            }
            (Layout::Big(big), Page::Settings(panel)) => {
                big.open_settings(panel, frame)?;
                Ok(true)
            }
            (Layout::Compact(compact), Page::Settings(_)) => {
                frame
                    .navigation
                    .push(NavigationRequest::Push(compact.settings.clone()));
                Ok(true)
            }
            (Layout::Compact(compact), Page::Home) => {
                compact.in_plot_mode = false;
                compact.scroller.scroll_to(
                    f64::from(
                        compact
                            .scroller
                            .item(1)
                            .ok_or(Error::Contract("root home missing"))?
                            .state()
                            .rect
                            .x,
                    )
                    .trunc(),
                    true,
                    false,
                    false,
                )?;
                Ok(true)
            }
            _ => Ok(false),
        }
    }
    pub fn tick(
        &mut self,
        root: &WidgetHandle,
        onboarding: &WidgetHandle,
        stack: &openpilot_ui_framework::stack::NavigationStack,
        frame: &Frame<'_>,
    ) -> Result<(), Error> {
        match &mut self.layout {
            Layout::Compact(compact) => compact.tick(&self.context, root, onboarding, stack, frame),
            Layout::Big(big) => big.process(&self.context, frame),
        }
    }
    pub fn finish_render(
        &mut self,
        diagnostics: &mut openpilot_startup_ui::diagnostics::Diagnostics,
        renderer: &mut openpilot_startup_ui::renderer::Renderer,
    ) -> Result<(), Error> {
        self.recording
            .update(&mut recording::Raylib(diagnostics, renderer))
    }
    /// The road is drawn by the onroad library; raylib only covers its place.
    pub fn use_native_road(&mut self) -> Result<(), Error> {
        self.with_road(|road| {
            road.use_native();
            Ok(())
        })
    }
    fn with_road<T>(
        &mut self,
        run: impl FnOnce(&mut Road) -> Result<T, Error>,
    ) -> Result<T, Error> {
        match &mut self.layout {
            Layout::Big(big) => run(&mut big.road),
            Layout::Compact(compact) => run(&mut *compact.road.get_mut::<Road>()?),
        }
    }
    /// The road is what the big layout shows.
    pub fn shows_road(&self) -> bool {
        matches!(&self.layout, Layout::Big(big) if big.mode == Mode::Onroad)
    }
    /// Runs in place of painting while the onroad library draws.
    pub fn update_without_render(
        &mut self,
        root: &WidgetHandle,
        onboarding: &WidgetHandle,
        stack: &openpilot_ui_framework::stack::NavigationStack,
        frame: &Frame<'_>,
        host: &mut openpilot_startup_ui::onroad::Host,
    ) -> Result<(), Error> {
        self.tick(root, onboarding, stack, frame)?;
        if let Layout::Big(big) = &mut self.layout {
            big.transition(self.context.ui.borrow().started, frame);
        }
        self.recording.rendered = true;
        self.recording.update(host)?;
        let recording = self.recording.active();
        let draw_time = host.draw_time();
        self.with_road(|road| road.native_tick(recording, draw_time))
    }
    pub fn events(
        &mut self,
        root: &WidgetHandle,
        onboarding: &WidgetHandle,
        stack: &openpilot_ui_framework::stack::NavigationStack,
        frame: &Frame<'_>,
    ) -> Result<(), Error> {
        match &mut self.layout {
            Layout::Big(big) => big.process(&self.context, frame),
            Layout::Compact(compact) => {
                compact.timeout(&self.context, root, onboarding, stack, frame)
            }
        }
    }
    pub fn snapshot(&self) -> Snapshot {
        let (mode, sidebar, scroll, in_plot_mode) = match &self.layout {
            Layout::Big(big) => (Some(big.mode), big.sidebar_visible(), None, false),
            Layout::Compact(compact) => (
                None,
                false,
                Some(compact.scroller.panel.offset()),
                compact.in_plot_mode,
            ),
        };
        let settings_panel = match &self.layout {
            Layout::Big(big) if big.mode == Mode::Settings => {
                Some(format!("{:?}", big.settings.current()))
            }
            _ => None,
        };
        Snapshot {
            mode,
            settings_panel,
            sidebar,
            scroll,
            in_plot_mode,
            recording: self.recording.active(),
        }
    }
}
impl Widget for Main {
    fn state(&self) -> &WidgetState {
        &self.state
    }
    fn state_mut(&mut self) -> &mut WidgetState {
        &mut self.state
    }
    fn layout_changed(&mut self) {
        match &mut self.layout {
            Layout::Big(big) => big.layout(self.state.rect),
            Layout::Compact(_) => self.layout_dirty = true,
        }
    }
    fn layout(&mut self, _: &Frame<'_>, _: &mut dyn Draw) -> Result<(), Error> {
        if std::mem::take(&mut self.layout_dirty) {
            match &mut self.layout {
                Layout::Big(_) => {}
                Layout::Compact(compact) => compact.layout(self.state.rect)?,
            }
        }
        Ok(())
    }
    fn show(&mut self, frame: &Frame<'_>) {
        if let Layout::Compact(compact) = &mut self.layout {
            compact.scroller.show(frame);
        }
    }
    fn hide(&mut self, frame: &Frame<'_>) {
        if let Layout::Compact(compact) = &mut self.layout {
            compact.scroller.hide(frame);
        }
    }
    fn paint(&mut self, frame: &Frame<'_>, draw: &mut dyn Draw) -> Result<RenderResult, Error> {
        let result = match &mut self.layout {
            Layout::Big(big) => big.paint(&self.context, &self.state, frame, draw)?,
            Layout::Compact(compact) => {
                let result = compact.paint(&self.context, &self.state, frame, draw)?;
                // Road paints its S3 status before its own full-width alerts.
                // Keep the existing badge when the home, graph or settings page is visible.
                // Use the scroller's live position: a fully hidden child may
                // still hold the last rect from when it was painted.
                let road_visible = compact.scroller.item(2).is_some_and(|road| {
                    (road.state().rect.x - self.state.rect.x).abs() <= self.state.rect.width * 0.5
                });
                if !road_visible {
                    crate::indicator_display::draw_b1_badge(
                        draw,
                        (self.context.now_monotonic)(),
                        self.state.rect,
                        Some(52.),
                        Some(60. + 24.),
                    )?;
                }
                result
            }
        };
        self.recording.rendered = true;
        Ok(result)
    }
}
