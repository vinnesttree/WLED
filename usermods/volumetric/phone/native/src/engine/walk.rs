//! From the frames' blobs to the solver's observations (walk/process.py: analyze, and
//! walk/pipeline.py: process_source, build_observations) for the phone: one recording,
//! no orientation log, so no gyro.

use std::collections::{BTreeMap, HashMap};

use super::blobs::{FLUX, NCOL};
use super::decode::{decode_tracks, identity_at, Identity};
use super::timing::{code_table, estimate, Timing};
use crate::track::{TrackInput, Tracker};
use crate::Nd;

const MAX_KEYFRAMES: f64 = 48.0;
const MIN_KEYFRAME_GAP_S: f64 = 0.8;
const MIN_IDENTIFIED: usize = 10;
const POINT_SHARP: f64 = 0.5;
/// walk/tracking.py's parameters, in TrackInput's order.
const TRACK_PARAMS: [f64; 11] = [5.0, 25.0, 70.0, 0.6, 8.0, 3.0, 0.3, 2.0, 5.0, 15.0, 0.3];

/// One candidate blob of an LED in a keyframe (the dicts of the observations).
#[derive(Clone, Debug)]
pub struct Cand {
    pub x: f64,
    pub y: f64,
    pub score: f64,
    pub snr: f64,
    pub point: bool,
    pub sigma_px: f64,
}

/// A keyframe's observations: LEDs (in the order they were found) and their candidates.
#[derive(Clone, Debug)]
pub struct SegObs {
    pub id: String,
    pub width: usize,
    pub height: usize,
    pub frame: usize,
    pub t: f64,
    pub leds: Vec<(usize, Vec<Cand>)>,
    pub index: HashMap<usize, usize>,
}

impl SegObs {
    pub fn get(&self, led: usize) -> Option<&Vec<Cand>> {
        self.index.get(&led).map(|&k| &self.leds[k].1)
    }
}

pub struct WalkOut {
    pub obs: Vec<SegObs>,
    pub timing: Timing,
    pub decoded: usize,
    pub notes: Vec<String>,
    pub window_s: f64,
    pub tracks: i64,
}

/// Python's round(x, 2) (correctly rounded, ties to even on the exact value).
pub fn round2(x: f64) -> f64 {
    format!("{x:.2}").parse().unwrap_or(x)
}

/// Python's round(x, 3).
pub fn round3(x: f64) -> f64 {
    format!("{x:.3}").parse().unwrap_or(x)
}

/// frames: (time, blobs (k*6 f32)), in any order. `progress(fraction, detail)` covers this stage.
pub fn analyze(
    n_leds: usize,
    frames: &mut Vec<(f64, Vec<f32>)>,
    width: usize,
    height: usize,
    mut progress: impl FnMut(f64, &str),
) -> WalkOut {
    // stable, as list.sort
    let order = super::stats::argsort(frames.len(), &|i, j| frames[i].0 < frames[j].0);
    let mut old: Vec<Option<(f64, Vec<f32>)>> = frames.drain(..).map(Some).collect();
    frames.extend(order.iter().map(|&i| old[i].take().unwrap()));
    let t: Vec<f64> = frames.iter().map(|f| f.0).collect();
    let flux: Vec<f64> = frames
        .iter()
        .map(|f| {
            super::stats::np_sum_f32(&f.1[FLUX.min(f.1.len())..], f.1.len() / NCOL, NCOL) as f64
        })
        .collect();
    progress(0.0, "finding the blinking pattern");
    let timing = estimate(&t, &flux);
    let mut notes = Vec::new();
    if !timing.ok {
        notes.push("video: the LED pattern wasn't found in the frames.".to_string());
    }
    // Tracking without gyro.
    let blobs: Vec<&[f32]> = frames.iter().map(|f| f.1.as_slice()).collect();
    let (rows, n_tracks) = track_rows(&t, &blobs, |f| {
        progress(0.02 + 0.16 * f, "following the LEDs")
    });
    let table = code_table(n_leds);
    let ids = decode_tracks(&rows, &t, &timing, &table, |f| {
        progress(0.2 + 0.8 * f, "reading the LEDs' codes")
    });
    let mut decoded: Vec<usize> = ids
        .values()
        .flat_map(|v| v.iter().map(|i| i.index))
        .collect();
    super::stats::sort_by(&mut decoded, &|a, b| a < b);
    decoded.dedup();
    notes.push(
        "Video frames were timed from the recording start only (no live frames to align with)."
            .into(),
    );
    let (obs, window_s) = build_observations(&rows, &t, &timing, &ids, width, height);
    WalkOut {
        obs,
        timing,
        decoded: decoded.len(),
        notes,
        window_s,
        tracks: n_tracks,
    }
}

/// walk/tracking.py: track without gyro: the tracker's rows (7 columns) and the track count.
pub fn track_rows(t: &[f64], blobs: &[&[f32]], mut progress: impl FnMut(f64)) -> (Vec<f64>, i64) {
    let nf = t.len();
    let mut allb: Vec<f64> = Vec::new();
    let mut offsets = vec![0i64; nf + 1];
    for (k, b) in blobs.iter().enumerate() {
        allb.extend(b.iter().map(|&v| v as f64));
        offsets[k + 1] = offsets[k] + (b.len() / NCOL) as i64;
    }
    let shape = [offsets[nf] as usize, NCOL];
    let h = vec![0.0; nf * 9];
    let hshape = [nf, 3, 3];
    let has_h = vec![false; nf];
    let inp = TrackInput::new(
        Nd::new(&allb, &shape),
        &offsets,
        t,
        Nd::new(&h, &hshape),
        &has_h,
        &TRACK_PARAMS,
    )
    .expect("tracker input");
    let mut tr = Tracker::new(&inp);
    let every = (nf / 100).max(1);
    while tr.frame() < nf {
        if tr.frame() % every == 0 {
            progress(tr.frame() as f64 / nf as f64);
        }
        tr.step(&inp);
    }
    let (rows, n_tracks, _shifts) = tr.finish();
    (rows, n_tracks)
}

fn build_observations(
    rows: &[f64],
    t: &[f64],
    timing: &Timing,
    ids: &BTreeMap<i64, Vec<Identity>>,
    width: usize,
    height: usize,
) -> (Vec<SegObs>, f64) {
    // frame -> [(led, x, y, flux, sharp)], frames in order of first appearance
    let mut det: Vec<(usize, Vec<(usize, f64, f64, f64, f64)>)> = Vec::new();
    let mut di: HashMap<usize, usize> = HashMap::new();
    for r in rows.chunks_exact(7) {
        let (tid, fi) = (r[0] as i64, r[1] as usize);
        let Some(list) = ids.get(&tid) else { continue };
        let Some(ident) = identity_at(list, timing.pattern_time(t[fi])) else {
            continue;
        };
        let k = *di.entry(fi).or_insert_with(|| {
            det.push((fi, Vec::new()));
            det.len() - 1
        });
        det[k].1.push((ident.index, r[2], r[3], r[4], r[5]));
    }
    // (time, score, frame)
    let mut cands: Vec<(f64, f64, usize)> = Vec::new();
    for (fi, lst) in &det {
        if lst.len() < MIN_IDENTIFIED {
            continue;
        }
        let sharp = lst.iter().map(|x| x.4).sum::<f64>() / lst.len() as f64;
        let mut leds: Vec<usize> = lst.iter().map(|x| x.0).collect();
        super::stats::sort_by(&mut leds, &|a, b| a < b);
        leds.dedup();
        let score = leds.len() as f64 * (0.5 + 0.5 * sharp) / 1.0;
        cands.push((t[*fi], score, *fi));
    }
    if cands.is_empty() {
        return (Vec::new(), 0.0);
    }
    super::stats::sort_by(&mut cands, &|a, b| {
        a.0 < b.0 || (a.0 == b.0 && (a.1 < b.1 || (a.1 == b.1 && a.2 < b.2)))
    });
    let (t0, t1) = (cands[0].0, cands[cands.len() - 1].0);
    let win = MIN_KEYFRAME_GAP_S.max((t1 - t0) / MAX_KEYFRAMES);
    let mut chosen: BTreeMap<i64, (f64, f64, usize)> = BTreeMap::new();
    for c in &cands {
        let w = super::stats::py_floordiv(c.0 - t0, win) as i64; // int((t - t0) // win)
        match chosen.get(&w) {
            Some(cur) if !(c.1 > cur.1) => {}
            _ => {
                chosen.insert(w, *c);
            }
        }
    }
    let mut sel: Vec<(f64, f64, usize)> = chosen.into_values().collect();
    super::stats::sort_by(&mut sel, &|a, b| {
        a.0 < b.0 || (a.0 == b.0 && (a.1 < b.1 || (a.1 == b.1 && a.2 < b.2)))
    });
    let mut out = Vec::new();
    for (k, &(tp, _score, fi)) in sel.iter().enumerate() {
        let lst = &det[di[&fi]].1;
        let mut per: Vec<(usize, Vec<(f64, f64, f64, f64)>)> = Vec::new();
        let mut pi: HashMap<usize, usize> = HashMap::new();
        for &(led, x, y, fl, sh) in lst {
            let q = *pi.entry(led).or_insert_with(|| {
                per.push((led, Vec::new()));
                per.len() - 1
            });
            per[q].1.push((x, y, fl, sh));
        }
        let mut leds = Vec::new();
        let mut index = HashMap::new();
        for (led, mut l) in per {
            super::stats::sort_by(&mut l, &|a, b| a.2 > b.2); // stable: equal flux keeps detection order
            let top = l[0].2.max(1e-6);
            let cl: Vec<Cand> = l
                .iter()
                .take(3)
                .map(|&(x, y, fl, sh)| {
                    let point = sh >= POINT_SHARP;
                    let sigma_px = if point {
                        round2(0.4 / sh.max(0.3))
                    } else {
                        round2(
                            (6.0 / sh.max(0.05).powi(2) / std::f64::consts::PI)
                                .sqrt()
                                .max(2.0),
                        )
                    };
                    Cand {
                        x,
                        y,
                        score: fl / top,
                        snr: 30.0,
                        point,
                        sigma_px,
                    }
                })
                .collect();
            index.insert(led, leds.len());
            leds.push((led, cl));
        }
        out.push(SegObs {
            id: format!("w{:03}", k + 1),
            width,
            height,
            frame: fi,
            t: tp,
            leds,
            index,
        });
    }
    (out, win)
}
