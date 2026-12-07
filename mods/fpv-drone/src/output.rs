//! Putting the drone camera on screen: one script camera, set directly at each update.
//!
//! (A smoothed mode that handed the game camera blends was tried and removed: the game only runs
//! script camera blends for its own scripts, so from a mod the blend never moved.)

use noclip::{Camera, CameraView, Game, Result};

pub struct Output {
    cam: Option<Camera>,
    rendering: bool,
}

impl Output {
    pub const fn new() -> Self {
        Self { cam: None, rendering: false }
    }

    pub fn is_on(&self) -> bool {
        self.rendering
    }

    /// Creates the camera at `view` and hands it the screen.
    pub fn start(&mut self, g: &Game<'_>, view: CameraView) -> Result<()> {
        self.stop_now(g);
        let cam = g.create_camera(view.position, view.rotation, view.fov)?;
        // the drone flies close to walls: a short near clip
        let far = cam.far_clip().unwrap_or(10_000.0).max(1.0);
        let _ = cam.set_clip(0.05, far);
        self.cam = Some(cam);
        g.render_cameras(&cam, 250)?;
        self.rendering = true;
        Ok(())
    }

    /// Gives the screen back to the gameplay camera and removes the camera shortly after.
    pub fn stop(&mut self, g: &Game<'_>) {
        if self.rendering {
            let _ = g.stop_rendering_cameras(300);
        }
        self.rendering = false;
        if let Some(c) = self.cam.take() {
            g.after(450, move |_| {
                c.destroy();
                Ok(())
            });
        }
    }

    /// Removes the camera at once (hot reload, errors).
    pub fn stop_now(&mut self, g: &Game<'_>) {
        if self.rendering {
            let _ = g.stop_rendering_cameras(0);
        }
        self.rendering = false;
        if let Some(c) = self.cam.take() {
            c.destroy();
        }
    }

    /// Hands the screen to the drone camera again (the game took it back).
    pub fn retake(&mut self, g: &Game<'_>) -> Result<()> {
        if !self.rendering {
            return Ok(());
        }
        let cam = self.cam.ok_or(noclip::Error::EntityGone)?;
        if !cam.exists() {
            return Err(noclip::Error::EntityGone);
        }
        g.render_cameras(&cam, 0)
    }

    /// Shows the drone camera at `view`.
    pub fn show(&mut self, view: CameraView) -> Result<()> {
        if !self.rendering {
            return Ok(());
        }
        self.cam.ok_or(noclip::Error::EntityGone)?.set_view(view)
    }
}
