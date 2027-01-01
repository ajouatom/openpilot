//! Lets the onroad library draw while the road is on the screen, and gives the
//! display back to raylib for anything else (carrot-wip native_host.py `frames`).
use super::*;
use crate::{
    context::{Page, Panel},
    params::Read,
};
use openpilot_startup_ui::onroad::{Event, Host};

fn failed(error: openpilot_startup_ui::onroad::Failure) -> Error {
    Error::Io(std::io::Error::other(error.to_string()))
}

impl Runtime {
    pub(super) fn use_native_road(&mut self, mut host: Host) -> Result<(), Error> {
        host.window_opened();
        self.app.close_on_terminate()?;
        self.root.get_mut::<Main>()?.use_native_road()?;
        self.road = Some(host);
        Ok(())
    }

    fn road_wanted(&self) -> Result<bool, Error> {
        let on_top = self
            .app
            .stack
            .active()
            .is_some_and(|active| active.same(&self.root));
        Ok(on_top
            && self.context.ui.borrow().started
            && self.context.device.borrow().awake
            && self.root.get_mut::<Main>()?.shows_road())
    }

    /// Before a frame: hand the display over or take it back. While the library
    /// draws, waits for the tick and handles its touches. True after a touch.
    pub(super) fn lend_display(&mut self) -> Result<bool, Error> {
        let wanted = self.road.is_some() && self.road_wanted()?;
        let Some(road) = &mut self.road else {
            return Ok(false);
        };
        if wanted && !road.drawing() {
            let recording = self.app.diagnostics.is_recording();
            self.app.diagnostics.stop_recording()?;
            self.app.lend_input();
            road.take_display().map_err(failed)?;
            if recording {
                road.start_recording();
            }
        } else if !wanted && road.drawing() {
            let recording = road.return_display().map_err(failed)?;
            self.app.take_input()?;
            // A recording goes on in a new file when only the settings opened.
            if recording && self.context.ui.borrow().started {
                self.app
                    .diagnostics
                    .start_recording(&mut self.app.canvas.renderer)?;
            }
        }
        self.app.paced = road.drawing();
        if !road.drawing() {
            return Ok(false);
        }
        self.app.should_render = false;
        let events = road.wait().map_err(failed)?;
        for event in &events {
            match event {
                Event::Settings(toggles) => self.context.open(Page::Settings(if *toggles {
                    Panel::Toggles
                } else {
                    Panel::Device
                })),
                Event::CarrotWeb => self.context.open(Page::CarrotWeb),
                // Only keeps the screen awake: the C3 sidebar is the library's own.
                Event::Touched => {}
                Event::Experimental => self.toggle_experimental()?,
            }
        }
        Ok(!events.is_empty())
    }

    /// The same conditions as onroad/exp_button.rs.
    fn toggle_experimental(&self) -> Result<(), Error> {
        let context = &self.context;
        if context.params.boolean("ExperimentalModeConfirmed")?
            && context.ui.borrow().slow.has_longitudinal_control
        {
            let sm = context.messages.borrow();
            let experimental = messages::selfdrive_state(&sm.state)?.get_experimental_mode();
            context.params.put_bool("ExperimentalMode", !experimental)?;
        }
        Ok(())
    }
}
