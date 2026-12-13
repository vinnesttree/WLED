//! A walk recorded on the phone: blobs per frame as frames arrive, then the map
//! (wled_volumetric.py: PhoneScan).

use super::blobs::{detect_blobs, Scratch, NCOL};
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
}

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
        let s = solve(
            self.n,
            &w.obs,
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
