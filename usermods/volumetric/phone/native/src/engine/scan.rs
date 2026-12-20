//! A walk recorded on the phone: blobs per frame as frames arrive, then the map
//! (wled_volumetric.py: PhoneScan).

use super::blobs::{detect_blobs, Scratch, NCOL};
use super::geom::V3;
use super::json::J;
use super::solve::solve;
use super::walk::analyze;

pub const MAX_LEDS: usize = 2048;

pub struct Scan {
    pub n: usize,
    frames: Vec<(f64, Vec<f32>)>,
    width: usize,
    height: usize,
    scratch: Scratch,
    /// (time, world up in camera coordinates) from the phone's orientation sensor
    ups: Vec<(f64, V3)>,
}

/// Readings within this time of a keyframe are averaged into its up direction.
const UP_WINDOW_S: f64 = 0.15;
/// Without one that close, the nearest reading within this time is used.
const UP_NEAREST_S: f64 = 0.5;

pub struct Result_ {
    pub map_json: String,
    pub summary_json: String,
    pub vmap: Vec<u8>,
}

impl Scan {
    pub fn new(n: usize) -> Result<Scan, String> {
        if !(1..=MAX_LEDS).contains(&n) {
            return Err(format!("LED count {n} outside 1..{MAX_LEDS}"));
        }
        Ok(Scan {
            n,
            frames: Vec::new(),
            width: 0,
            height: 0,
            scratch: Scratch::default(),
            ups: Vec::new(),
        })
    }

    fn check_size(&mut self, w: usize, h: usize) -> Result<(), String> {
        if !self.frames.is_empty() && (w, h) != (self.width, self.height) {
            return Err("frame size changed during the walk".into());
        }
        self.width = w;
        self.height = h;
        Ok(())
    }

    /// Detects the blobs of one frame (green channel, w x h) and keeps them; returns their count.
    pub fn add_frame(&mut self, t: f64, green: &[u8], w: usize, h: usize) -> Result<usize, String> {
        if green.len() < w * h {
            return Err("frame buffer too small".into());
        }
        self.check_size(w, h)?;
        let b = detect_blobs(green, w, h, &mut self.scratch);
        let k = b.len() / NCOL;
        self.frames.push((t, b));
        Ok(k)
    }

    /// Keeps blobs found elsewhere (another worker): k rows of 6 floats.
    pub fn add_blobs(
        &mut self,
        t: f64,
        blobs: &[f32],
        w: usize,
        h: usize,
    ) -> Result<usize, String> {
        self.check_size(w, h)?;
        self.frames
            .push((t, blobs[..blobs.len() / NCOL * NCOL].to_vec()));
        self.scratch = Scratch::default(); // not needed in this worker
        Ok(blobs.len() / NCOL)
    }

    /// Keeps an orientation-sensor reading: world up in the camera's coordinates (x right,
    /// y down, z forward, as the frames show them), at time t on the frames' clock.
    pub fn add_up(&mut self, t: f64, up: [f64; 3]) {
        let v = V3::new(up[0], up[1], up[2]);
        let n = v.norm();
        if t.is_finite() && n.is_finite() && n > 1e-6 {
            self.ups.push((t, v / n));
        }
    }

    /// World up in the camera at time t: the mean of the readings within UP_WINDOW_S, else
    /// the nearest within UP_NEAREST_S.
    pub fn up_at(&self, t: f64) -> Option<V3> {
        let near: Vec<V3> = self
            .ups
            .iter()
            .filter(|(tu, _)| (tu - t).abs() <= UP_WINDOW_S)
            .map(|x| x.1)
            .collect();
        if !near.is_empty() {
            let s = near.iter().fold(V3::zeros(), |a, v| a + v);
            return (s.norm() > 1e-9).then(|| s / s.norm());
        }
        self.ups
            .iter()
            .filter(|(tu, _)| (tu - t).abs() <= UP_NEAREST_S)
            .min_by(|a, b| (a.0 - t).abs().total_cmp(&(b.0 - t).abs()))
            .map(|x| x.1)
    }

    pub fn frames(&self) -> usize {
        self.frames.len()
    }

    /// The map. `progress(stage, fraction, detail)`: stage "decode" or "solve".
    pub fn process(
        &mut self,
        tree_height_cm: Option<f64>,
        mut progress: impl FnMut(&str, f64, &str),
    ) -> Result<Result_, String> {
        if self.frames.len() < 30 {
            return Err(format!(
                "Only {} frames: the video is too short.",
                self.frames.len()
            ));
        }
        self.scratch = Scratch::default(); // free the frame buffers
        let mut frames = std::mem::take(&mut self.frames);
        let w = analyze(self.n, &mut frames, self.width, self.height, |f, d| {
            progress("decode", f, d)
        });
        self.frames = frames;
        progress("decode", 1.0, &format!("{} LEDs identified", w.decoded));
        let notes: Vec<String> = w
            .notes
            .iter()
            .filter(|s| !s.starts_with("Video frames were timed"))
            .cloned()
            .collect();
        if w.obs.is_empty() {
            let why = if notes.is_empty() {
                "Is the pattern visible in the video?".to_string()
            } else {
                notes.join(" ")
            };
            return Err(format!("No LEDs were identified in the walk. {why}"));
        }
        progress("solve", 0.0, "Building the 3D map");
        let ups: Vec<Option<V3>> = w.obs.iter().map(|o| self.up_at(o.t)).collect();
        let s = solve(
            self.n,
            &w.obs,
            &ups,
            tree_height_cm.filter(|&h| h > 0.0),
            |f, d| progress("solve", f, d),
        )?;
        let mut warnings = notes;
        warnings.extend(s.warnings.iter().cloned());
        // put the walk notes in front of the map's own warnings, as PhoneScan does
        let map_json = if warnings.len() != s.warnings.len() {
            let mut old = J::new();
            old.key("warnings").strs(&s.warnings);
            let mut new = J::new();
            new.key("warnings").strs(&warnings);
            s.map_json.replacen(&old.0, &new.0, 1)
        } else {
            s.map_json.clone()
        };
        let c = s.counts;
        let mut j = J::new();
        j.raw("{")
            .key("n")
            .int(self.n as i64)
            .raw(",")
            .key("counts")
            .raw(&format!(
            "{{\"measured\":{},\"single_view\":{},\"estimated\":{},\"manual\":0,\"unknown\":{}}}",
            c[0], c[1], c[2], c[3]
        ))
            .raw(",")
            .key("placed")
            .int((self.n - c[3]) as i64)
            .raw(",")
            .key("warnings")
            .strs(&warnings)
            .raw(",")
            .key("median_err_px")
            .opt(s.median_err_px)
            .raw(",")
            .key("decoded")
            .int(w.decoded as i64)
            .raw(",")
            .key("keyframes")
            .int(w.obs.len() as i64)
            .raw("}");
        progress("solve", 1.0, "Done");
        Ok(Result_ {
            map_json,
            summary_json: j.0,
            vmap: s.vmap,
        })
    }
}
