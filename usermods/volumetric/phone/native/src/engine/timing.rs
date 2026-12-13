//! The scan pattern (walk/pattern.py, detection/binary.py) and finding its timing in the
//! frames (walk/timing.py).

use super::stats::{median, np_sum_f64, percentile, polyfit1, searchsorted_left};

pub const T_SLOT: f64 = 0.2;
pub const N_SYNC: usize = 4;
const SYNC: [f64; 4] = [1.0, 0.0, 1.0, 0.0];
pub const N_BITS: usize = 16;
pub const CYCLE_SLOTS: i64 = (N_SYNC + 2 * N_BITS) as i64;
pub const CYCLE_T: f64 = CYCLE_SLOTS as f64 * T_SLOT;
pub const DIM: f64 = 0.25;

const WINDOW_S: f64 = 7.2;
const MAX_DRIFT: f64 = 2e-4;
const EDGE: f64 = 0.15;
const RAMP: f64 = 0.06;
const TREND_S: f64 = 1.5;

// ---- the code (detection/binary.py) ----------------------------------------------------

const DATA_BITS: u32 = 11;
const PARITY_POS: [usize; 4] = [1, 2, 4, 8];
const MULT: i64 = 1031;
const ADD: i64 = 517;

fn data_pos() -> [usize; 11] {
    let mut out = [0usize; 11];
    let mut k = 0;
    for p in 1..16 {
        if !PARITY_POS.contains(&p) {
            out[k] = p;
            k += 1;
        }
    }
    out
}

/// 11-bit value -> 16 bits (bit 0: overall parity, 1..15: Hamming positions).
pub fn encode(value: u32) -> [u8; 16] {
    let mut code = [0u8; 16];
    for (k, &pos) in data_pos().iter().enumerate() {
        code[pos] = ((value >> k) & 1) as u8;
    }
    for &p in &PARITY_POS {
        let mut x = 0u8;
        for (i, &c) in code.iter().enumerate().skip(1) {
            if i & p != 0 && i != p {
                x ^= c;
            }
        }
        code[p] = x;
    }
    code[0] = code[1..].iter().fold(0, |a, &b| a ^ b);
    code
}

/// The value of a valid codeword, None otherwise.
pub fn decode(bits: &[u8; 16]) -> Option<u32> {
    let mut syn = 0usize;
    for (i, &b) in bits.iter().enumerate().skip(1) {
        if b != 0 {
            syn ^= i;
        }
    }
    let ones: u32 = bits.iter().map(|&b| b as u32).sum();
    if syn != 0 || ones % 2 != 0 {
        return None;
    }
    Some(
        data_pos()
            .iter()
            .enumerate()
            .map(|(k, &p)| (bits[p] as u32) << k)
            .sum(),
    )
}

pub fn index_to_value(i: i64) -> u32 {
    (i * MULT + ADD).rem_euclid(1 << DATA_BITS) as u32
}

pub fn value_to_index(v: u32) -> i64 {
    // MULT^-1 mod 2048
    let mut inv = 1i64;
    for _ in 0..(1 << DATA_BITS) {
        if (inv * MULT).rem_euclid(1 << DATA_BITS) == 1 {
            break;
        }
        inv += 1;
    }
    ((v as i64 - ADD) * inv).rem_euclid(1 << DATA_BITS)
}

/// (n, 16) codewords of LEDs 0..n-1.
pub fn code_table(n: usize) -> Vec<[u8; 16]> {
    (0..n as i64).map(|i| encode(index_to_value(i))).collect()
}

// ---- slots ------------------------------------------------------------------------------

/// (is a bit slot, bit, complement) of slot k; sync slots give bit -1.
pub fn slot_info(k: i64) -> (bool, usize, bool) {
    let k = k.rem_euclid(CYCLE_SLOTS) as usize;
    if k < N_SYNC {
        return (false, 0, false);
    }
    let j = k - N_SYNC;
    (true, j / 2, j % 2 == 1)
}

/// Expected overall brightness of slot k (all bright = 1).
pub fn template(k: i64) -> f64 {
    let k = k.rem_euclid(CYCLE_SLOTS) as usize;
    if k < N_SYNC {
        SYNC[k]
    } else {
        (1.0 + DIM) / 2.0
    }
}

// ---- timing -----------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
pub struct Timing {
    pub a: f64,
    pub b: f64,
    pub contrast: f64,
    pub cycles: usize,
    pub ok: bool,
}

impl Timing {
    pub fn pattern_time(&self, t: f64) -> f64 {
        t - (self.a + self.b * t)
    }

    /// (slot, phase within the slot).
    pub fn slot_phase(&self, t: f64) -> (i64, f64) {
        let u = self.pattern_time(t) / T_SLOT;
        let k = u.floor();
        (k as i64, u - k)
    }
}

fn normalize(t: &[f64], flux: &[f64]) -> Vec<f64> {
    let n = t.len();
    let mut fl = vec![0.0; n];
    for k in 0..n {
        let lo = searchsorted_left(t, t[k] - TREND_S);
        let hi = searchsorted_left(t, t[k] + TREND_S);
        let tr = median(&flux[lo..hi]);
        fl[k] = flux[k] / tr.max(1e-9);
    }
    let mut out = vec![0.0; n];
    for k in 0..n {
        let lo = searchsorted_left(t, t[k] - WINDOW_S);
        let hi = searchsorted_left(t, t[k] + WINDOW_S);
        let w = &fl[lo..hi];
        let (a, b) = (percentile(w, 1.0), percentile(w, 99.0));
        out[k] = if b - a > 1e-6 {
            (fl[k] - a) / (b - a)
        } else {
            0.5
        };
        out[k] = out[k].clamp(-0.5, 1.5);
    }
    out
}

fn is_code(p: f64) -> bool {
    p > 0.01 && p < 0.99
}

/// Mean squared mismatch of the frames against the pattern at one offset.
fn cost(t: &[f64], r: &[f64], offset: f64) -> f64 {
    // The sums are numpy's pairwise ones, as walk/timing.py's vectorised `_cost`: the grid
    // search's minimum can be a near-tie decided in the last bits.
    let n = t.len();
    let mut ks = Vec::with_capacity(n);
    let mut wcr = Vec::with_capacity(n);
    let mut den = 0.0f64;
    for (&tt, &rr) in t.iter().zip(r) {
        let u = (tt - offset) / T_SLOT;
        let k = u.floor();
        let ph = u - k;
        let k = k as i64;
        ks.push((k, ph));
        if ph > EDGE && ph < 1.0 - EDGE && is_code(template(k)) {
            wcr.push(rr);
            den += 1.0;
        } else {
            wcr.push(0.0 * rr);
        }
    }
    let level = (np_sum_f64(&wcr) / den.max(1.0)).clamp(0.3, 0.95);
    let lv = |kk: i64| {
        let p = template(kk);
        if is_code(p) {
            level
        } else {
            p
        }
    };
    let sq: Vec<f64> = ks
        .iter()
        .zip(r)
        .map(|(&(k, ph), &rr)| {
            let wp = (0.5 - ph / (2.0 * RAMP)).clamp(0.0, 0.5);
            let wn = (0.5 - (1.0 - ph) / (2.0 * RAMP)).clamp(0.0, 0.5);
            let pred = lv(k) * (1.0 - wp - wn) + lv(k - 1) * wp + lv(k + 1) * wn;
            (rr - pred) * (rr - pred)
        })
        .collect();
    np_sum_f64(&sq) / n.max(1) as f64
}

/// The pattern's timing from the frames' total LED flux (walk/timing.py: estimate).
pub fn estimate(t: &[f64], flux: &[f64]) -> Timing {
    let n = t.len();
    if n < 20 || t[n - 1] - t[0] < CYCLE_T {
        return Timing {
            a: 0.0,
            b: 0.0,
            contrast: 1.0,
            cycles: 0,
            ok: false,
        };
    }
    let r = normalize(t, flux);
    let ng = (CYCLE_T / 0.005).ceil() as usize;
    let grid: Vec<f64> = (0..ng)
        .map(|i| i as f64 * 0.005)
        .filter(|&g| g < CYCLE_T)
        .collect();
    let costs: Vec<f64> = grid.iter().map(|&g| cost(t, &r, g)).collect();
    let mut bi = 0;
    for (i, &c) in costs.iter().enumerate() {
        if c < costs[bi] {
            bi = i;
        }
    }
    let best = grid[bi];
    let typical = median(&costs).max(1e-9);
    let contrast = costs[bi] / typical;
    let mut pts: Vec<(f64, f64)> = Vec::new();
    let c0 = ((t[0] - best) / CYCLE_T).floor() as i64;
    let c1 = ((t[n - 1] - best) / CYCLE_T).floor() as i64;
    let nl = ((0.0801 + 0.08) / 0.005f64).ceil() as usize;
    let local: Vec<f64> = (0..nl).map(|i| best + (-0.08 + i as f64 * 0.005)).collect();
    for c in c0..=c1 {
        let lo = best + c as f64 * CYCLE_T;
        let hi = best + (c + 1) as f64 * CYCLE_T;
        let (mut ts, mut rs) = (Vec::new(), Vec::new());
        for (&tt, &rr) in t.iter().zip(&r) {
            if tt >= lo && tt < hi {
                ts.push(tt);
                rs.push(rr);
            }
        }
        if (ts.len() as i64) < CYCLE_SLOTS {
            continue;
        }
        let lc: Vec<f64> = local.iter().map(|&o| cost(&ts, &rs, o)).collect();
        let mut li = 0;
        for (i, &c) in lc.iter().enumerate() {
            if c < lc[li] {
                li = i;
            }
        }
        if lc[li] < 0.5 * typical {
            pts.push((np_sum_f64(&ts) / ts.len() as f64, local[li]));
        }
    }
    let (mut a, mut b) = (best, 0.0);
    if !pts.is_empty() {
        let p0: Vec<f64> = pts.iter().map(|p| p.0).collect();
        let p1: Vec<f64> = pts.iter().map(|p| p.1).collect();
        a = median(&p1);
        if pts.len() >= 4 {
            let (bf, af) = polyfit1(&p0, &p1);
            if bf.abs() <= MAX_DRIFT {
                let keep: Vec<usize> = (0..pts.len())
                    .filter(|&i| (p1[i] - (af + bf * p0[i])).abs() < 0.03)
                    .collect();
                if keep.len() >= 4 {
                    let x: Vec<f64> = keep.iter().map(|&i| p0[i]).collect();
                    let y: Vec<f64> = keep.iter().map(|&i| p1[i]).collect();
                    let (bf, af) = polyfit1(&x, &y);
                    if bf.abs() <= MAX_DRIFT {
                        a = af;
                        b = bf;
                    }
                }
            }
        }
    }
    let ok = contrast < 0.4 && !pts.is_empty();
    Timing {
        a,
        b,
        contrast,
        cycles: pts.len(),
        ok,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_roundtrip() {
        for i in 0..2048 {
            let v = index_to_value(i);
            let c = encode(v);
            assert_eq!(decode(&c), Some(v));
            assert_eq!(value_to_index(v), i);
            let mut e = c;
            e[3] ^= 1;
            assert_eq!(decode(&e), None);
        }
    }
}
