//! Feedback while walking (walk/session.py: live_status and LiveCoverage): from the live
//! frames seen so far, whether the pattern is locked, how many LEDs are identified, which
//! LEDs were identified while the camera faced each 30° sector of the walk, and warnings
//! (LEDs out of frame, too few LEDs, pattern not found), plus the brightness figures the
//! page uses to settle the pattern level early in the walk.
//!
//! As in TreeLights, each update decodes only the last WINDOW_S of frames (the cost stays
//! bounded however long the walk takes) and keeps what was found before. The heading of
//! each frame comes from the phone's orientation sensor (the page passes it in, degrees);
//! TreeLights additionally calibrated the gyro against the image motion during the walk,
//! which only refines the sector boundaries, and is not done here.

use std::collections::BTreeSet;

use super::blobs::{FLUX, NCOL, SAT, X, Y};
use super::decode::{decode_tracks, identity_at};
use super::json::J;
use super::stats::{median, py_floordiv};
use super::timing::{code_table, estimate, Timing, CYCLE_T};
use super::walk::track_rows;

pub const SECTORS: usize = 12;
const MIN_SECTOR_LEDS: usize = 15;
const WINDOW_S: f64 = 30.0;
/// Frames older than this (before the newest) are dropped: they can't be in a window again.
const KEEP_S: f64 = WINDOW_S + 5.0;
const PEAK: usize = 3;

struct LiveFrame {
    t: f64,
    blobs: Vec<f32>,
    heading: Option<f64>,
}

pub struct Live {
    n: usize,
    width: usize,
    height: usize,
    frames: Vec<LiveFrame>,
    table: Vec<[u8; 16]>,
    identified: BTreeSet<usize>,
    sectors: Vec<BTreeSet<usize>>,
    locked_once: bool,
    timing: Option<Timing>,
    h0: Option<f64>,
}

fn round_to(x: f64, d: i32) -> f64 {
    let s = 10f64.powi(d);
    (x * s).round() / s
}

impl Live {
    pub fn new(n: usize, width: usize, height: usize) -> Live {
        Live {
            n,
            width,
            height,
            frames: Vec::new(),
            table: code_table(n),
            identified: BTreeSet::new(),
            sectors: vec![BTreeSet::new(); SECTORS],
            locked_once: false,
            timing: None,
            h0: None,
        }
    }

    /// The heading (degrees) the sectors count from; by default the first frame's.
    pub fn set_origin(&mut self, h0: f64) {
        if h0.is_finite() {
            self.h0 = Some(h0);
        }
    }

    /// A live frame's blobs (k*6 f32) and the camera's heading (degrees) when it was taken.
    pub fn add(&mut self, t: f64, blobs: &[f32], heading: Option<f64>) {
        let heading = heading.filter(|h| h.is_finite());
        if self.h0.is_none() {
            self.h0 = heading;
        }
        // in time order (frames normally arrive in order)
        let at = self.frames.partition_point(|f| f.t <= t);
        self.frames.insert(
            at,
            LiveFrame {
                t,
                blobs: blobs[..blobs.len() / NCOL * NCOL].to_vec(),
                heading,
            },
        );
        let newest = self.frames.last().map_or(t, |f| f.t);
        let old = self.frames.partition_point(|f| f.t < newest - KEEP_S);
        if old > 0 {
            self.frames.drain(..old);
        }
    }

    fn sector(&self, heading: f64) -> Option<usize> {
        let h0 = self.h0?;
        let rel = (heading - h0).rem_euclid(360.0); // Python's %
        Some((py_floordiv(rel, 360.0 / SECTORS as f64) as usize).min(SECTORS - 1))
    }

    /// The status as JSON (the fields of TreeLights' walk_status).
    pub fn status(&mut self, elapsed: f64) -> String {
        let mut warnings: Vec<String> = Vec::new();
        let mut j = J::new();
        j.raw("{").key("elapsed_s").num(round_to(elapsed, 1));
        let last_t = self.frames.last().map(|f| f.t);
        if let Some(lt) = last_t {
            let recent: Vec<&LiveFrame> = self.frames.iter().filter(|f| f.t > lt - 2.0).collect();
            let rows: Vec<&[f32]> = recent
                .iter()
                .flat_map(|f| f.blobs.chunks_exact(NCOL))
                .collect();
            let bpf = rows.len() as f64 / recent.len() as f64;
            j.raw(",").key("blobs_per_frame").num(round_to(bpf, 1));
            if !rows.is_empty() {
                let sat = rows.iter().filter(|b| b[SAT] > 0.0).count() as f64 / rows.len() as f64;
                let peaks: Vec<f64> = rows.iter().map(|b| b[PEAK] as f64).collect();
                let mx = 0.04 * self.width.max(self.height) as f64;
                let (w, h) = (self.width as f64, self.height as f64);
                let edge = rows
                    .iter()
                    .filter(|b| {
                        let (x, y) = (b[X] as f64, b[Y] as f64);
                        x < mx || x > w - mx || y < mx || y > h - mx
                    })
                    .count() as f64
                    / rows.len() as f64;
                j.raw(",").key("saturated_frac").num(round_to(sat, 3));
                j.raw(",")
                    .key("median_peak")
                    .num(round_to(median(&peaks), 1));
                j.raw(",").key("edge_frac").num(round_to(edge, 3));
                if edge > 0.15 {
                    warnings.push("out_of_frame".into());
                }
            }
            if bpf < 5.0 {
                warnings.push("few_leds".into());
            }
        }
        let window: Vec<&LiveFrame> = match last_t {
            Some(lt) => self.frames.iter().filter(|f| f.t > lt - WINDOW_S).collect(),
            None => Vec::new(),
        };
        if window.len() >= 40 && self.width > 0 {
            let t: Vec<f64> = window.iter().map(|f| f.t).collect();
            let flux: Vec<f64> = window
                .iter()
                .map(|f| {
                    super::stats::np_sum_f32(
                        &f.blobs[FLUX.min(f.blobs.len())..],
                        f.blobs.len() / NCOL,
                        NCOL,
                    ) as f64
                })
                .collect();
            let mut timing = estimate(&t, &flux);
            if !timing.ok {
                if let Some(h) = self.timing.filter(|h| h.ok) {
                    timing = h; // the pattern's phase doesn't drift: a timing found earlier still holds
                }
            }
            j.raw(",").key("locked").bool(timing.ok);
            j.raw(",").key("timing").nums(&[
                round_to(timing.a, 4),
                timing.b,
                round_to(timing.contrast, 3),
                timing.cycles as f64,
            ]);
            if timing.ok {
                self.timing = Some(timing);
            }
            self.locked_once |= timing.ok;
            if !timing.ok && elapsed > 3.0 * CYCLE_T {
                warnings.push("pattern_not_found".into());
            }
            let blobs: Vec<&[f32]> = window.iter().map(|f| f.blobs.as_slice()).collect();
            let (rows, _) = track_rows(&t, &blobs, |_| {});
            let ids = decode_tracks(&rows, &t, &timing, &self.table, |_| {});
            let mut now_ids = BTreeSet::new();
            for v in ids.values() {
                for i in v {
                    self.identified.insert(i.index);
                    now_ids.insert(i.index);
                }
            }
            j.raw(",").key("window").nums(&[
                window.len() as f64,
                (rows.len() / 7) as f64,
                ids.len() as f64,
                now_ids.len() as f64,
            ]);
            let secs: Vec<Option<usize>> = window
                .iter()
                .map(|f| f.heading.and_then(|h| self.sector(h)))
                .collect();
            for r in rows.chunks_exact(7) {
                let (tid, fi) = (r[0] as i64, r[1] as usize);
                let Some(s) = secs[fi] else { continue };
                if let Some(list) = ids.get(&tid) {
                    if let Some(ident) = identity_at(list, timing.pattern_time(t[fi])) {
                        self.sectors[s].insert(ident.index);
                    }
                }
            }
            if let (Some(h0), Some(h)) = (self.h0, window.last().and_then(|f| f.heading)) {
                j.raw(",")
                    .key("heading_deg")
                    .num(round_to((h - h0).rem_euclid(360.0), 1));
            }
        } else {
            j.raw(",").key("locked").bool(self.locked_once);
        }
        let counts: Vec<f64> = self.sectors.iter().map(|s| s.len() as f64).collect();
        let covered = self
            .sectors
            .iter()
            .filter(|s| s.len() >= MIN_SECTOR_LEDS)
            .count();
        j.raw(",")
            .key("identified")
            .int(self.identified.len() as i64);
        j.raw(",").key("sectors").nums(&counts);
        j.raw(",").key("covered").int(covered as i64);
        j.raw(",").key("n").int(self.n as i64);
        j.raw(",").key("warnings").strs(&warnings).raw("}");
        j.0
    }
}
