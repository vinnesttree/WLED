//! Dynamic chain bounds and chain selection (reconstruction/chain.py).

use std::collections::{BTreeMap, BTreeSet, HashMap};

use super::geom::V3;
use super::stats::{median, percentile};

pub const MIN_TRUSTED_LINKS: usize = 30;
const FALLBACK_FRACTION: f64 = 0.12;
const MARGIN: f64 = 0.10;
const LONG_FACTOR: f64 = 3.0;
const GAP_WINDOW: usize = 20;

pub fn slack(base: f64, s1: f64, s2: f64) -> f64 {
    (2.0 * (s1 * s1 + s2 * s2).sqrt()).min(0.5 * base)
}

#[derive(Clone, Debug)]
pub struct Bounds {
    pub base: f64,
    pub base_raw: f64,
    pub bound: Vec<f64>,
    pub kind: Vec<&'static str>,
    pub trusted_links: usize,
    pub fallback: bool,
    pub period: Option<usize>,
    pub notes: Vec<String>,
}

/// chain.learn_bounds for the phone: no output, controller or user breaks.
pub fn learn_bounds(
    n: usize,
    pos: &BTreeMap<usize, V3>,
    sigma: &HashMap<usize, f64>,
    trusted: &BTreeSet<usize>,
    height: f64,
) -> Bounds {
    let nl = n.saturating_sub(1);
    // trusted links, in increasing order (dict insertion order in Python)
    let d_tr: Vec<(usize, f64)> = (0..nl)
        .filter(|&i| trusted.contains(&i) && trusted.contains(&(i + 1)))
        .map(|i| (i, (pos[&(i + 1)] - pos[&i]).norm()))
        .collect();
    let mut notes = Vec::new();
    let fallback = d_tr.len() < MIN_TRUSTED_LINKS;
    let base_raw = if fallback {
        let d_all: Vec<f64> = (0..nl)
            .filter(|&i| pos.contains_key(&i) && pos.contains_key(&(i + 1)))
            .map(|i| (pos[&(i + 1)] - pos[&i]).norm())
            .collect();
        let b = if d_all.len() >= 10 {
            let med = median(&d_all);
            let mad = 1.4826 * median(&d_all.iter().map(|d| (d - med).abs()).collect::<Vec<_>>());
            let lim = med + 6.0 * mad.max(0.02 * med);
            let bulk: Vec<f64> = d_all.iter().copied().filter(|&d| d <= lim).collect();
            percentile(&bulk, 95.0) * 1.25
        } else {
            FALLBACK_FRACTION * height
        };
        notes.push(format!(
            "Only {} trusted links; using a wider bound estimated from all positions.",
            d_tr.len()
        ));
        b
    } else {
        let d: Vec<f64> = d_tr.iter().map(|x| x.1).collect();
        let med = median(&d);
        let mad = 1.4826 * median(&d.iter().map(|v| (v - med).abs()).collect::<Vec<_>>());
        let lim = med + 6.0 * mad.max(0.02 * med);
        let bulk: Vec<f64> = d.iter().copied().filter(|&v| v <= lim).collect();
        percentile(&bulk, 95.0)
    };
    let base = base_raw * (1.0 + MARGIN);
    let mut bound = vec![base; nl];
    let mut kind = vec!["normal"; nl];
    let mut longs = Vec::new();
    if !fallback {
        for &(i, d) in &d_tr {
            let unc = slack(
                base,
                sigma.get(&i).copied().unwrap_or(0.0),
                sigma.get(&(i + 1)).copied().unwrap_or(0.0),
            );
            if d <= base + unc {
                continue;
            }
            if d <= LONG_FACTOR * base_raw {
                bound[i] = d * (1.0 + MARGIN);
                kind[i] = "long";
                longs.push(i);
            } else {
                bound[i] = f64::INFINITY;
                kind[i] = "break_data";
            }
        }
    }
    let mut period = None;
    if longs.len() >= 3 {
        let mut sl = longs.clone();
        super::stats::sort_by(&mut sl, &|a, b| a < b);
        // Counter.most_common(1): the highest count, first seen on ties
        let mut counts: Vec<(usize, usize)> = Vec::new();
        for w in sl.windows(2) {
            let d = w[1] - w[0];
            if d < 5 {
                continue;
            }
            match counts.iter_mut().find(|c| c.0 == d) {
                Some(c) => c.1 += 1,
                None => counts.push((d, 1)),
            }
        }
        if let Some(&(p, c)) = counts
            .iter()
            .fold(None, |b: Option<&(usize, usize)>, x| match b {
                Some(bb) if bb.1 >= x.1 => Some(bb),
                _ => Some(x),
            })
        {
            if c >= 2 {
                period = Some(p);
                let mut ph: Vec<(usize, usize)> = Vec::new();
                for &i in &longs {
                    match ph.iter_mut().find(|c| c.0 == i % p) {
                        Some(c) => c.1 += 1,
                        None => ph.push((i % p, 1)),
                    }
                }
                let phase = ph
                    .iter()
                    .fold(ph[0], |b, &x| if x.1 > b.1 { x } else { b })
                    .0;
                let long_len = median(&longs.iter().map(|&i| bound[i]).collect::<Vec<_>>());
                let tr: BTreeSet<usize> = d_tr.iter().map(|x| x.0).collect();
                let mut i = phase;
                while i < nl {
                    if kind[i] == "normal" && !tr.contains(&i) {
                        bound[i] = long_len * 1.05;
                        kind[i] = "long_predicted";
                    }
                    i += p;
                }
            }
        }
    }
    for &(i, d) in &d_tr {
        if bound[i].is_finite() && bound[i] < d {
            bound[i] = d;
        }
    }
    Bounds {
        base,
        base_raw,
        bound,
        kind,
        trusted_links: d_tr.len(),
        fallback,
        period,
        notes,
    }
}

#[derive(Clone, Debug)]
pub struct Node {
    pub x: V3,
    pub sigma: f64,
    pub cost: f64,
}

/// chain.select_chain: {led: hypothesis index}.
pub fn select_chain(
    n: usize,
    nodes: &BTreeMap<usize, Vec<Node>>,
    bounds: &Bounds,
) -> BTreeMap<usize, usize> {
    let (c_miss, c_break, window) = (2.5, 8.0, GAP_WINDOW);
    let inf = f64::INFINITY;
    let nl = bounds.bound.len();
    let mut csum = vec![0.0; nl + 1];
    let mut brk = vec![0usize; nl + 1];
    for k in 0..nl {
        let b = bounds.bound[k];
        csum[k + 1] = csum[k] + if b.is_finite() { b } else { 0.0 };
        brk[k + 1] = brk[k] + usize::from(!b.is_finite());
    }
    let empty: Vec<Node> = Vec::new();
    let mut best: Vec<Vec<f64>> = Vec::with_capacity(n);
    let mut back: Vec<Vec<(i64, i64)>> = Vec::with_capacity(n);
    let mut run_min = inf;
    let mut run_arg = (-1i64, -1i64);
    let mut hist_min: Vec<(f64, (i64, i64))> = Vec::with_capacity(n);
    let mut last_break_before = vec![-1i64; n];
    let mut lb = -1i64;
    for i in 0..n {
        last_break_before[i] = lb;
        if i + 1 < n && !bounds.bound[i].is_finite() {
            lb = i as i64;
        }
    }
    for i in 0..n {
        let hyps = nodes.get(&i).unwrap_or(&empty);
        let nh = hyps.len();
        let mut bi = vec![i as f64 * c_miss; nh];
        let mut bk = vec![(-1i64, -1i64); nh];
        if nh > 0 {
            for j in i.saturating_sub(window)..i {
                if best[j].is_empty() {
                    continue;
                }
                let skip = (i - j - 1) as f64 * c_miss;
                if brk[i] - brk[j] > 0 {
                    continue;
                }
                let hj = nodes.get(&j).unwrap_or(&empty);
                for (h, node) in hyps.iter().enumerate() {
                    // argmin over j's hypotheses (first on ties)
                    let mut vbest = inf;
                    let mut kbest = 0usize;
                    for (k, nj) in hj.iter().enumerate() {
                        let allowed =
                            (csum[i] - csum[j]) + slack(bounds.base, nj.sigma, node.sigma);
                        let dist = (node.x - nj.x).norm();
                        let c = if dist <= allowed {
                            best[j][k] + skip
                        } else {
                            inf
                        };
                        if c < vbest {
                            vbest = c;
                            kbest = k;
                        }
                    }
                    if vbest < bi[h] {
                        bi[h] = vbest;
                        bk[h] = (j as i64, kbest as i64);
                    }
                }
            }
            if run_min < inf {
                let v = run_min + (i as f64 - 1.0) * c_miss + c_break;
                for h in 0..nh {
                    if v < bi[h] {
                        bi[h] = v;
                        bk[h] = run_arg;
                    }
                }
            }
            let j_lim = last_break_before[i];
            if j_lim >= 0 && hist_min[j_lim as usize].0 < inf {
                let v = hist_min[j_lim as usize].0 + (i as f64 - 1.0) * c_miss;
                for h in 0..nh {
                    if v < bi[h] {
                        bi[h] = v;
                        bk[h] = hist_min[j_lim as usize].1;
                    }
                }
            }
            for (h, node) in hyps.iter().enumerate() {
                bi[h] += node.cost;
            }
        }
        if nh > 0 {
            let h = argmin(&bi);
            if bi[h] - i as f64 * c_miss < run_min {
                run_min = bi[h] - i as f64 * c_miss;
                run_arg = (i as i64, h as i64);
            }
        }
        best.push(bi);
        back.push(bk);
        hist_min.push((run_min, run_arg));
    }
    let mut end_cost = n as f64 * c_miss;
    let mut end = (-1i64, -1i64);
    for i in 0..n {
        if !best[i].is_empty() {
            let h = argmin(&best[i]);
            let v = best[i][h] + (n - 1 - i) as f64 * c_miss;
            if v < end_cost {
                end_cost = v;
                end = (i as i64, h as i64);
            }
        }
    }
    let mut out = BTreeMap::new();
    let mut cur = end;
    while cur.0 >= 0 {
        out.insert(cur.0 as usize, cur.1 as usize);
        cur = back[cur.0 as usize][cur.1 as usize];
    }
    out
}

fn argmin(v: &[f64]) -> usize {
    let mut b = 0;
    for (i, &x) in v.iter().enumerate() {
        if x < v[b] {
            b = i;
        }
    }
    b
}

/// chain.link_violations (count only).
pub fn link_violations(
    pos: &BTreeMap<usize, V3>,
    sigma: &HashMap<usize, f64>,
    bounds: &Bounds,
) -> usize {
    let mut n = 0;
    for i in 0..bounds.bound.len() {
        if let (Some(a), Some(b)) = (pos.get(&i), pos.get(&(i + 1))) {
            if bounds.bound[i].is_finite() {
                let d = (b - a).norm();
                let allowed = bounds.bound[i]
                    + slack(
                        bounds.base,
                        sigma.get(&i).copied().unwrap_or(0.0),
                        sigma.get(&(i + 1)).copied().unwrap_or(0.0),
                    );
                if d > allowed * 1.001 {
                    n += 1;
                }
            }
        }
    }
    n
}
