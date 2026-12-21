//! LED identities from tracks (walk/decode.py and the decoders of walk/pattern.py).

use std::collections::{BTreeMap, HashSet};

use super::stats::median;
use super::timing::slot_info;
use super::timing::{
    decode as code_decode, value_to_index, Timing, CYCLE_SLOTS, CYCLE_T, N_BITS, N_SYNC, T_SLOT,
};

const PHASE_LO: f64 = 0.2;
const PHASE_HI: f64 = 0.8;
const MISSING_DIM_STRENGTH: f64 = 0.4;
const TYPICAL_CONTRAST: f64 = 0.5;
const CONTRAST_FLOOR: f64 = 0.08;
const CONFLICT_STRENGTH: f64 = 0.15;
const TRIM_RUN: usize = 3;
const WHOLE_TRACK_AGREEMENT: f64 = 0.85;
const MIN_GOOD_VOTES: usize = 6;

const MIN_BITS: usize = 14;
const MIN_AGREEMENT: f64 = 0.7;
const MIN_MARGIN: f64 = 0.25;
const MIN_SOFT_CYCLES: usize = 2;

/// One vote: (bit value, strength).
type Vote = (bool, f64);
/// bit -> votes (bits in insertion order are irrelevant: decoding goes by bit index).
type Votes = [Vec<Vote>; N_BITS];
/// One cycle's votes: bit -> vote, in the order the bits were found (ascending).
type CycleVotes = Vec<(usize, Vote)>;

#[derive(Clone, Copy, Debug)]
pub struct Identity {
    pub index: usize,
    pub weakest: f64,
    pub t0: f64,
    pub t1: f64,
}

fn empty_votes() -> Votes {
    Default::default()
}

/// Hard decoding (pattern.decode_bits): (index, weakest).
fn decode_bits(votes: &Votes, n_leds: usize) -> Option<(usize, f64)> {
    const MIN_AGREE: f64 = 0.75;
    const MIN_STRENGTH: f64 = 0.2;
    let mut bits = [0u8; 16];
    let mut erased = Vec::new();
    let mut weakest = 1.0f64;
    for b in 0..N_BITS {
        let vs = &votes[b];
        if vs.is_empty() {
            erased.push(b);
            continue;
        }
        let w1: f64 = vs.iter().filter(|v| v.0).map(|v| v.1).sum();
        let w0: f64 = vs.iter().filter(|v| !v.0).map(|v| v.1).sum();
        let tot = w1 + w0;
        if tot <= 0.0 {
            erased.push(b);
            continue;
        }
        let agree = w1.max(w0) / tot;
        let strength = tot / vs.len() as f64;
        if agree < MIN_AGREE || strength < MIN_STRENGTH {
            return None;
        }
        bits[b] = u8::from(w1 > w0);
        weakest = weakest.min(strength * agree);
    }
    if erased.len() > 1 {
        return None;
    }
    let mut valid = Vec::new();
    if let Some(v) = code_decode(&bits) {
        valid.push(v);
    }
    if let Some(&e) = erased.first() {
        let mut alt = bits;
        alt[e] = 1;
        if let Some(v) = code_decode(&alt) {
            valid.push(v);
        }
    }
    if valid.len() != 1 {
        return None;
    }
    let idx = value_to_index(valid[0]) as usize;
    if idx >= n_leds {
        return None;
    }
    Some((idx, weakest))
}

/// Soft decoding (pattern.decode_soft): (index, agreement).
fn decode_soft(votes: &Votes, table: &[[u8; 16]]) -> Option<(usize, f64)> {
    let mut v = [0f64; N_BITS];
    for b in 0..N_BITS {
        v[b] = votes[b]
            .iter()
            .map(|&(val, s)| if val { s } else { -s })
            .sum();
    }
    let observed = v.iter().filter(|x| x.abs() > 0.0).count();
    let total: f64 = v.iter().map(|x| x.abs()).sum();
    if observed < MIN_BITS || total <= 0.0 {
        return None;
    }
    let (mut best, mut bi, mut second) = (f64::NEG_INFINITY, 0usize, f64::NEG_INFINITY);
    for (i, code) in table.iter().enumerate() {
        let s: f64 = (0..N_BITS)
            .map(|b| if code[b] != 0 { v[b] } else { -v[b] })
            .sum();
        if s > best {
            second = best;
            best = s;
            bi = i;
        } else if s > second {
            second = s;
        }
    }
    if table.len() < 2 {
        second = -total;
    }
    let agreement = best / total;
    let margin = (best - second) / total;
    if agreement < MIN_AGREEMENT || margin < MIN_MARGIN {
        return None;
    }
    Some((bi, agreement))
}

/// pattern.decode_votes: (index, weakest).
fn decode_votes(votes: &Votes, table: &[[u8; 16]], n_cycles: usize) -> Option<(usize, f64)> {
    let h = decode_bits(votes, table.len());
    let s = if n_cycles >= MIN_SOFT_CYCLES {
        decode_soft(votes, table)
    } else {
        None
    };
    match (h, s) {
        (Some(a), Some(b)) if a.0 != b.0 => None,
        (Some(a), _) => Some(a),
        (None, Some(b)) => Some(b),
        _ => None,
    }
}

/// Rows of one track: (frame index, flux).
fn cycle_votes(
    k: &[i64],
    ph: &[f64],
    flux: &[f64],
    sampled: &HashSet<i64>,
) -> BTreeMap<i64, CycleVotes> {
    let slots_seen: HashSet<i64> = k.iter().copied().collect();
    // (cycle, bit, complement) -> fluxes
    let mut fl: BTreeMap<(i64, usize, bool), Vec<f64>> = BTreeMap::new();
    let mut cycles: Vec<i64> = Vec::new();
    for i in 0..k.len() {
        if !(ph[i] > PHASE_LO && ph[i] < PHASE_HI) {
            continue;
        }
        let (is_bit, bit, comp) = slot_info(k[i]);
        if is_bit {
            let c = k[i].div_euclid(CYCLE_SLOTS);
            fl.entry((c, bit, comp)).or_default().push(flux[i]);
            cycles.push(c);
        }
    }
    super::stats::sort_by(&mut cycles, &|a, b| a < b);
    cycles.dedup();
    let mut out: BTreeMap<i64, CycleVotes> = BTreeMap::new();
    for &c in &cycles {
        let mut raw: Vec<(usize, f64)> = Vec::new();
        let mut cv: CycleVotes = Vec::new();
        for b in 0..N_BITS {
            let p = fl.get(&(c, b, false));
            let q = fl.get(&(c, b, true));
            let kp = c * CYCLE_SLOTS + N_SYNC as i64 + 2 * b as i64;
            let kc = kp + 1;
            match (p, q) {
                (Some(p), Some(q)) => {
                    let pm = p.iter().sum::<f64>() / p.len() as f64;
                    let qm = q.iter().sum::<f64>() / q.len() as f64;
                    if pm + qm > 0.0 {
                        let s = (pm - qm).abs() / (pm + qm);
                        cv.push((b, (pm > qm, s)));
                        raw.push((b, s));
                    }
                }
                (Some(_), None) if slots_seen.contains(&(kc + 1)) && sampled.contains(&kc) => {
                    cv.push((b, (true, MISSING_DIM_STRENGTH)));
                }
                (None, Some(_)) if slots_seen.contains(&(kp - 1)) && sampled.contains(&kp) => {
                    cv.push((b, (false, MISSING_DIM_STRENGTH)));
                }
                _ => {}
            }
        }
        if raw.len() >= 4 {
            let med = median(&raw.iter().map(|r| r.1).collect::<Vec<_>>());
            let gain = TYPICAL_CONTRAST / med.max(CONTRAST_FLOOR);
            if gain > 1.0 {
                for (b, (_, st)) in cv.iter_mut() {
                    if raw.iter().any(|r| r.0 == *b) {
                        *st = (*st * gain).min(1.0);
                    }
                }
            }
        }
        if !cv.is_empty() {
            out.insert(c, cv);
        }
    }
    out
}

fn conflicts(merged: &Votes, cyc: &CycleVotes) -> usize {
    let mut n = 0;
    for &(b, (v, s)) in cyc {
        if s < CONFLICT_STRENGTH {
            continue;
        }
        let prev: Vec<bool> = merged[b]
            .iter()
            .filter(|p| p.1 >= CONFLICT_STRENGTH)
            .map(|p| p.0)
            .collect();
        if !prev.is_empty()
            && (prev.iter().filter(|&&pv| pv != v).count() as f64) > prev.len() as f64 / 2.0
        {
            n += 1;
        }
    }
    n
}

fn vote_of(cycles: &BTreeMap<i64, CycleVotes>, c: i64, b: usize) -> Option<Vote> {
    cycles
        .get(&c)
        .and_then(|cv| cv.iter().find(|x| x.0 == b).map(|x| x.1))
}

fn consistent_runs(
    cs: &[i64],
    cycles: &BTreeMap<i64, CycleVotes>,
    code: &[u8; 16],
) -> Vec<Vec<i64>> {
    let mut runs: Vec<Vec<(i64, bool)>> = vec![Vec::new()];
    for &c in cs {
        let agrees: Vec<bool> = cycles
            .get(&c)
            .map(|cv| {
                cv.iter()
                    .filter(|x| x.1 .1 >= CONFLICT_STRENGTH)
                    .map(|x| x.1 .0 == (code[x.0] != 0))
                    .collect()
            })
            .unwrap_or_default();
        let dis = agrees.iter().filter(|&&a| !a).count();
        if dis >= 2 {
            runs.push(Vec::new());
        } else {
            runs.last_mut()
                .unwrap()
                .push((c, agrees.len() >= MIN_GOOD_VOTES));
        }
    }
    let mut out = Vec::new();
    for r in runs {
        let good: Vec<usize> = r
            .iter()
            .enumerate()
            .filter(|(_, x)| x.1)
            .map(|(k, _)| k)
            .collect();
        if let (Some(&a), Some(&b)) = (good.first(), good.last()) {
            out.push(r[a..=b].iter().map(|x| x.0).collect());
        }
    }
    out
}

fn pair_time(c: i64, b: usize) -> f64 {
    (c * CYCLE_SLOTS + N_SYNC as i64 + 2 * b as i64 + 2) as f64 * T_SLOT
}

fn trim(cs: &[i64], cycles: &BTreeMap<i64, CycleVotes>, code: &[u8; 16]) -> (f64, f64) {
    let t0 = cs[0] as f64 * CYCLE_T;
    let t1 = (cs[cs.len() - 1] + 1) as f64 * CYCLE_T;
    let mut seq: Vec<(f64, bool)> = Vec::new();
    for &c in cs {
        for b in 0..N_BITS {
            if let Some((v, s)) = vote_of(cycles, c, b) {
                if s >= CONFLICT_STRENGTH {
                    seq.push((pair_time(c, b), v == (code[b] != 0)));
                }
            }
        }
    }
    if seq.is_empty() {
        return (t0, t1);
    }
    let run = TRIM_RUN;
    let mut end = None;
    if seq.len() >= run {
        for k in (run - 1..seq.len()).rev() {
            if seq[k + 1 - run..=k].iter().all(|x| x.1) {
                end = Some(k);
                break;
            }
        }
    }
    let mut start = None;
    if seq.len() >= run {
        for k in 0..=seq.len() - run {
            if seq[k..k + run].iter().all(|x| x.1) {
                start = Some(k);
                break;
            }
        }
    }
    match (start, end) {
        (Some(s), Some(e)) if e >= s => (seq[s].0 - 2.0 * T_SLOT, seq[e].0),
        _ => (t0, t0),
    }
}

fn add_cycle(v: &mut Votes, cv: &CycleVotes) {
    for &(b, vote) in cv {
        v[b].push(vote);
    }
}

/// decode.decode_track: rows of one track as (frame time, flux).
pub fn decode_track(
    times: &[f64],
    flux: &[f64],
    timing: &Timing,
    table: &[[u8; 16]],
    sampled: &HashSet<i64>,
) -> Vec<Identity> {
    let mut k = Vec::with_capacity(times.len());
    let mut ph = Vec::with_capacity(times.len());
    for &t in times {
        let (kk, p) = timing.slot_phase(t);
        k.push(kk);
        ph.push(p);
    }
    let cycles = cycle_votes(&k, &ph, flux, sampled);
    let mut pieces: Vec<(Vec<i64>, Votes)> = Vec::new();
    for (&c, cyc) in &cycles {
        let merge = match pieces.last() {
            Some((cs, v)) => *cs.last().unwrap() == c - 1 && conflicts(v, cyc) == 0,
            None => false,
        };
        if merge {
            let last = pieces.last_mut().unwrap();
            last.0.push(c);
            add_cycle(&mut last.1, cyc);
        } else {
            let mut v = empty_votes();
            add_cycle(&mut v, cyc);
            pieces.push((vec![c], v));
        }
    }
    if pieces.len() > 1 {
        let mut whole = empty_votes();
        for cyc in cycles.values() {
            add_cycle(&mut whole, cyc);
        }
        if let Some((_, w)) = decode_votes(&whole, table, cycles.len()) {
            if w >= WHOLE_TRACK_AGREEMENT {
                pieces = vec![(cycles.keys().copied().collect(), whole)];
            }
        }
    }
    let mut out = Vec::new();
    for (cs, votes) in &pieces {
        let Some((idx, weakest)) = decode_votes(votes, table, cs.len()) else {
            continue;
        };
        for run in consistent_runs(cs, &cycles, &table[idx]) {
            let (t0, t1) = trim(&run, &cycles, &table[idx]);
            if t1 > t0 {
                out.push(Identity {
                    index: idx,
                    weakest,
                    t0,
                    t1,
                });
            }
        }
    }
    out
}

/// Slots with at least one frame in their middle.
pub fn sampled_slots(frame_t: &[f64], timing: &Timing) -> HashSet<i64> {
    frame_t
        .iter()
        .filter_map(|&t| {
            let (k, p) = timing.slot_phase(t);
            (p > PHASE_LO && p < PHASE_HI).then_some(k)
        })
        .collect()
}

pub fn identity_at(ids: &[Identity], pt: f64) -> Option<&Identity> {
    ids.iter().find(|i| i.t0 <= pt && pt < i.t1)
}

/// decode.decode_tracks: track id -> identities. `rows`: the tracker's rows (7 columns:
/// track, frame, x, y, flux, sharpness, saturated).
pub fn decode_tracks(
    rows: &[f64],
    frame_t: &[f64],
    timing: &Timing,
    table: &[[u8; 16]],
    mut progress: impl FnMut(f64),
) -> BTreeMap<i64, Vec<Identity>> {
    const MIN_ROWS: usize = 20;
    let mut out = BTreeMap::new();
    let nr = rows.len() / 7;
    if !timing.ok || nr == 0 {
        return out;
    }
    let sampled = sampled_slots(frame_t, timing);
    // by track, rows in their original order
    let mut by: BTreeMap<i64, Vec<usize>> = BTreeMap::new();
    for r in 0..nr {
        by.entry(rows[7 * r] as i64).or_default().push(r);
    }
    let nt = by.len();
    let every = (nt / 100).max(1);
    for (k, (tid, rs)) in by.iter().enumerate() {
        if k % every == 0 {
            progress(k as f64 / nt as f64);
        }
        if rs.len() < MIN_ROWS {
            continue;
        }
        let times: Vec<f64> = rs
            .iter()
            .map(|&r| frame_t[rows[7 * r + 1] as usize])
            .collect();
        let flux: Vec<f64> = rs.iter().map(|&r| rows[7 * r + 4]).collect();
        let ids = decode_track(&times, &flux, timing, table, &sampled);
        if !ids.is_empty() {
            out.insert(*tid, ids);
        }
    }
    out
}
