//! The full solve (reconstruction/solve.py with hypotheses.py and fill.py): observations ->
//! the map, then the features the effects use in the firmware's binary map (VMAP v1,
//! wled_volumetric.py: encode_map).

use std::collections::{BTreeMap, BTreeSet, HashMap};

use super::chain::{
    learn_bounds, link_violations, select_chain, slack, Bounds, Node, MIN_TRUSTED_LINKS,
};
use super::geom::{camera_center, undistort, Intr, M3, V3};
use super::json::J;
use super::orient::{
    rotation_to_y, tree_axis_xz, up_candidates, up_consensus, visibility_side_fraction,
};
use super::sfm::{solve_cameras, SegCam};
use super::stats::{interp, median, percentile, ptp};
use super::walk::{round3, Cand, SegObs};
use crate::Nd;

const MIN_SEGMENT_OBS: usize = 8;
const MIN_RAY_SNR: f64 = 15.0;
const COINCIDENT_FRAC: f64 = 0.2;

#[derive(Clone, Debug)]
pub struct Hyp {
    pub x: V3,
    pub segs: Vec<usize>, // view indices
    pub uv: Vec<[f64; 2]>,
    pub err_px: f64,
    pub angle_deg: f64,
    pub sigma: f64,
    pub score: f64,
    pub cost: f64,
    pub nerr: f64,
    pub diffuse: f64,
}

impl Hyp {
    fn n(&self) -> usize {
        self.segs.len()
    }
}

/// A registered keyframe in the y-up frame (fill.View).
#[derive(Clone)]
pub struct View {
    pub seg: usize,
    pub id: String,
    pub r: M3,
    pub t: V3,
    pub k: Intr,
    pub width: usize,
    pub height: usize,
}

impl View {
    fn center(&self) -> V3 {
        camera_center(&self.r, &self.t)
    }

    fn project(&self, p: &V3) -> ([f64; 2], f64) {
        super::geom::project(p, &self.r, &self.t, &self.k)
    }

    fn ray(&self, uv: [f64; 2]) -> (V3, V3) {
        let n = undistort(uv, &self.k);
        let d = self.r.transpose() * V3::new(n[0], n[1], 1.0);
        (self.center(), d / d.norm())
    }
}

pub struct Solved {
    pub map_json: String,
    pub vmap: Vec<u8>,
    pub counts: [usize; 4], // measured, single_view, estimated, unknown
    pub warnings: Vec<String>,
    pub median_err_px: Option<f64>,
}

fn unambiguous(c: &[Cand]) -> Option<[f64; 2]> {
    if c.is_empty() || !c[0].point {
        return None;
    }
    if c.len() == 1 || c[1].score < 0.5 * c[0].score {
        return Some([c[0].x, c[0].y]);
    }
    None
}

// ---- hypotheses (hypotheses.py) --------------------------------------------------------------

struct Prior {
    h: Vec<f64>,
    r_env: Vec<f64>,
    h_lo: f64,
    h_hi: f64,
    scale: f64,
}

impl Prior {
    fn penalty(&self, p: &V3) -> f64 {
        let r = p[0].hypot(p[2]);
        let env = interp(p[1], &self.h, &self.r_env);
        let excess = (r - env).max(0.0) + (p[1] - self.h_hi).max(0.0) + (self.h_lo - p[1]).max(0.0);
        1.5 * (excess / (0.1 * self.scale)).powi(2)
    }
}

/// hypotheses.radius_profile: (bin centres, outer radius) in a y-up frame.
pub fn radius_profile(p: &[V3]) -> (Vec<f64>, Vec<f64>) {
    let bins = 12;
    let h: Vec<f64> = p.iter().map(|v| v[1]).collect();
    let r: Vec<f64> = p.iter().map(|v| v[0].hypot(v[2])).collect();
    let lo = h.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = h.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    // numpy.linspace(lo, hi, bins + 1)
    let step = (hi - lo) / bins as f64;
    let mut edges: Vec<f64> = (0..=bins).map(|i| lo + i as f64 * step).collect();
    edges[bins] = hi;
    let centers: Vec<f64> = (0..bins).map(|k| 0.5 * (edges[k] + edges[k + 1])).collect();
    let mut prof = vec![f64::NAN; bins];
    for k in 0..bins {
        let sel: Vec<f64> = (0..p.len())
            .filter(|&i| h[i] >= edges[k] && h[i] <= edges[k + 1])
            .map(|i| r[i])
            .collect();
        if sel.len() >= 3 {
            prof[k] = percentile(&sel, 90.0);
        }
    }
    let ok: Vec<usize> = (0..bins).filter(|&k| !prof[k].is_nan()).collect();
    if ok.is_empty() {
        return (centers, vec![percentile(&r, 90.0); bins]);
    }
    let xp: Vec<f64> = ok.iter().map(|&k| centers[k]).collect();
    let fp: Vec<f64> = ok.iter().map(|&k| prof[k]).collect();
    let prof: Vec<f64> = centers.iter().map(|&c| interp(c, &xp, &fp)).collect();
    // edge-padded 3-tap mean
    let mut sm = vec![0.0; bins];
    for k in 0..bins {
        let a = prof[k.saturating_sub(1)];
        let b = prof[k];
        let c = prof[(k + 1).min(bins - 1)];
        sm[k] = a * (1.0 / 3.0) + b * (1.0 / 3.0) + c * (1.0 / 3.0);
    }
    // non-increasing toward the top
    for k in (0..bins - 1).rev() {
        sm[k] = sm[k].max(sm[k + 1]);
    }
    (centers, sm)
}

fn volume_prior(rel: &[V3]) -> Prior {
    let (h, prof) = radius_profile(rel);
    let ys: Vec<f64> = rel.iter().map(|v| v[1]).collect();
    let mut hh = ptp(&ys);
    if hh == 0.0 {
        hh = 1.0;
    }
    let lo = ys.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = ys.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Prior {
        h,
        r_env: prof.iter().map(|p| 1.3 * p + 0.1 * hh).collect(),
        h_lo: lo - 0.1 * hh,
        h_hi: hi + 0.1 * hh,
        scale: hh,
    }
}

fn hypothesis_cost(h: &Hyp, prior: &Prior) -> f64 {
    let mut c = h.nerr / 1.5
        + 0.5 * h.diffuse
        + 0.6 * (3.0 - h.n() as f64).max(0.0)
        + 0.5 * (1.0 - (h.angle_deg / 15.0).min(1.0))
        + 0.3 * (1.0 - h.score.min(1.0));
    c += prior.penalty(&h.x);
    c += (h.sigma / (0.01 * prior.scale)).min(3.0);
    c
}

fn cam_arrays(views: &[(M3, V3, Intr)]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut r = Vec::with_capacity(9 * views.len());
    let mut t = Vec::with_capacity(3 * views.len());
    let mut k = Vec::with_capacity(5 * views.len());
    for (rr, tt, kk) in views {
        for i in 0..3 {
            for j in 0..3 {
                r.push(rr[(i, j)]);
            }
        }
        t.extend_from_slice(tt.as_slice());
        k.extend_from_slice(&[kk.f, kk.cx, kk.cy, kk.k1, kk.k2]);
    }
    (r, t, k)
}

/// hypotheses.build_hypotheses with the native kernel. `cams`: per registered view
/// (segment index into `obs`, R, t, K), in registration order.
fn build_hypotheses(
    obs: &[SegObs],
    cams: &[(usize, M3, V3, Intr)],
    n_leds: usize,
    merge: f64,
) -> BTreeMap<usize, Vec<Hyp>> {
    let cv: Vec<(M3, V3, Intr)> = cams.iter().map(|c| (c.1, c.2, c.3)).collect();
    let (r, t, k) = cam_arrays(&cv);
    let (mut led, mut seg, mut xy, mut score, mut sig, mut dif) =
        (vec![], vec![], vec![], vec![], vec![], vec![]);
    for (ci, c) in cams.iter().enumerate() {
        for (i, cands) in &obs[c.0].leds {
            for cd in cands {
                led.push(*i as i64);
                seg.push(ci as i64);
                xy.extend_from_slice(&[cd.x, cd.y]);
                score.push(cd.score);
                sig.push(cd.sigma_px.max(1.0));
                dif.push(u8::from(!cd.point));
            }
        }
    }
    let nc = cams.len();
    let (rs, ts, ks) = ([nc, 3, 3], [nc, 3], [nc, 5]);
    let xs = [led.len(), 2];
    let out = crate::hyp::build_hypotheses(
        Nd::new(&r, &rs),
        Nd::new(&t, &ts),
        Nd::new(&k, &ks),
        &led,
        &seg,
        Nd::new(&xy, &xs),
        &score,
        &sig,
        &dif,
        n_leds as i64,
        merge,
    )
    .expect("hypotheses input");
    let mut res: BTreeMap<usize, Vec<Hyp>> = BTreeMap::new();
    for h in 0..out.led.len() {
        let (a, b) = (out.off[h] as usize, out.off[h + 1] as usize);
        let inl = &out.idx[a..b];
        let st = &out.stats[6 * h..6 * h + 6];
        res.entry(out.led[h] as usize).or_default().push(Hyp {
            x: V3::new(out.x[3 * h], out.x[3 * h + 1], out.x[3 * h + 2]),
            segs: inl.iter().map(|&j| seg[j as usize] as usize).collect(),
            uv: inl
                .iter()
                .map(|&j| [xy[2 * j as usize], xy[2 * j as usize + 1]])
                .collect(),
            err_px: st[0],
            angle_deg: st[1],
            sigma: st[2],
            score: st[3],
            cost: 0.0,
            nerr: st[4],
            diffuse: st[5],
        });
    }
    res
}

/// solve._drop_coincident: the LEDs that lost their best hypothesis.
fn drop_coincident(hyps: &mut BTreeMap<usize, Vec<Hyp>>) -> Vec<usize> {
    let top: BTreeMap<usize, Hyp> = hyps
        .iter()
        .filter(|(_, l)| !l.is_empty())
        .map(|(&i, l)| (i, l[0].clone()))
        .collect();
    if top.len() < 4 {
        return vec![];
    }
    let idx: Vec<usize> = top.keys().copied().collect();
    let steps: Vec<f64> = idx
        .iter()
        .filter(|i| top.contains_key(&(*i + 1)))
        .map(|i| (top[&(i + 1)].x - top[i].x).norm())
        .collect();
    if steps.len() < 3 {
        return vec![];
    }
    let l = median(&steps);
    if l <= 0.0 {
        return vec![];
    }
    let r = COINCIDENT_FRAC * l;
    let mut pairs = Vec::new();
    for a in 0..idx.len() {
        for b in a + 1..idx.len() {
            if (top[&idx[a]].x - top[&idx[b]].x).norm() <= r {
                pairs.push((a, b));
            }
        }
    }
    let misfit = |i: usize| -> f64 {
        let mut bad = 0.0;
        for k in [i.wrapping_sub(1), i + 1] {
            if let Some(tk) = top.get(&k) {
                bad += ((top[&i].x - tk.x).norm() / l - 1.5).max(0.0);
            }
        }
        bad
    };
    // "is" identity: the list's first hypothesis is still the original top one
    let mut removed: HashMap<usize, usize> = HashMap::new();
    let mut dropped = vec![];
    for (a, b) in pairs {
        let (i, j) = (idx[a], idx[b]);
        let still =
            |x: usize, removed: &HashMap<usize, usize>, hyps: &BTreeMap<usize, Vec<Hyp>>| {
                removed.get(&x).copied().unwrap_or(0) == 0 && !hyps[&x].is_empty()
            };
        if !still(i, &removed, hyps) || !still(j, &removed, hyps) {
            continue;
        }
        let (mi, mj) = (misfit(i), misfit(j));
        let loser = if (mi - mj).abs() > 1e-9 {
            if mi > mj {
                i
            } else {
                j
            }
        } else if top[&i].n() < top[&j].n() {
            i
        } else {
            j
        };
        hyps.get_mut(&loser).unwrap().remove(0);
        *removed.entry(loser).or_default() += 1;
        dropped.push(loser);
    }
    dropped
}

// ---- filling (fill.py) -----------------------------------------------------------------------

type Surface = (Vec<f64>, Vec<f64>);

fn coverage(p: &[V3], views: &[View], surface: &Surface) -> f64 {
    let mut out = 0.0;
    for q in p {
        let rs = interp(q[1], &surface.0, &surface.1);
        let r = q[0].hypot(q[2]);
        let outer = r >= 0.5 * rs.max(1e-6);
        for v in views {
            let (uv, z) = v.project(q);
            let inside = z > 0.0
                && uv[0] >= 0.0
                && uv[0] < v.width as f64
                && uv[1] >= 0.0
                && uv[1] < v.height as f64;
            let c = v.center();
            let facing = q[0] * c[0] + q[2] * c[2] > 0.0;
            if inside && facing && outer {
                out += 1.0;
            }
        }
    }
    out
}

fn cyl(p: &V3, s: &Surface) -> [f64; 3] {
    let rs = interp(p[1], &s.0, &s.1);
    let r = p[0].hypot(p[2]);
    [p[1], p[2].atan2(p[0]), r / rs.max(1e-6)]
}

fn from_cyl(h: f64, th: f64, rho: f64, s: &Surface) -> V3 {
    let rs = interp(h, &s.0, &s.1);
    let r = rho * rs;
    V3::new(r * th.cos(), h, r * th.sin())
}

fn surface_path(a: &V3, b: &V3, m: usize, s: &Surface, views: &[View], max_len: f64) -> Vec<V3> {
    let (ca, cb) = (cyl(a, s), cyl(b, s));
    let step = 1.0 / (m + 1) as f64;
    let sv: Vec<f64> = (1..=m).map(|i| i as f64 * step).collect();
    let tau = 2.0 * std::f64::consts::PI;
    let dth = (cb[1] - ca[1] + std::f64::consts::PI).rem_euclid(tau) - std::f64::consts::PI;
    let mut options: Vec<(f64, f64, Vec<V3>)> = Vec::new();
    for d in [dth, if dth > 0.0 { dth - tau } else { dth + tau }] {
        let p: Vec<V3> = sv
            .iter()
            .map(|&u| {
                from_cyl(
                    ca[0] + u * (cb[0] - ca[0]),
                    ca[1] + u * d,
                    ca[2] + u * (cb[2] - ca[2]),
                    s,
                )
            })
            .collect();
        let mut full = vec![*a];
        full.extend(p.iter().copied());
        full.push(*b);
        let length: f64 = full.windows(2).map(|w| (w[1] - w[0]).norm()).sum();
        if length <= max_len * 1.02 {
            options.push((coverage(&p, views, s), length, p));
        }
    }
    if !options.is_empty() {
        super::stats::sort_by(&mut options, &|x, y| x.0 < y.0 || (x.0 == y.0 && x.1 < y.1));
        return options.swap_remove(0).2;
    }
    sv.iter().map(|&u| a + (b - a) * u).collect()
}

type Ray = (V3, V3);

fn solve_gap(
    a: &V3,
    b: Option<&V3>,
    links: &[f64],
    path: &[V3],
    rays: &BTreeMap<usize, Ray>,
    scale_ref: f64,
) -> Vec<V3> {
    let m = path.len();
    let mut x0: Vec<f64> = path.iter().flat_map(|p| [p[0], p[1], p[2]]).collect();
    for (&k, (c, d)) in rays {
        let v = path[k] - c;
        let q = c + d * v.dot(d).max(0.0);
        x0[3 * k..3 * k + 3].copy_from_slice(q.as_slice());
    }
    let pathf: Vec<f64> = path.iter().flat_map(|p| [p[0], p[1], p[2]]).collect();
    let ks: Vec<i64> = rays.keys().map(|&k| k as i64).collect();
    let rc: Vec<f64> = rays
        .values()
        .flat_map(|r| [r.0[0], r.0[1], r.0[2]])
        .collect();
    let rd: Vec<f64> = rays
        .values()
        .flat_map(|r| [r.1[0], r.1[1], r.1[2]])
        .collect();
    let (ps, rsh) = ([m, 3], [ks.len(), 3]);
    let bv = b.map(|v| [v[0], v[1], v[2]]);
    let out = crate::fill::solve_gap(
        a.as_slice(),
        bv.as_ref().map(|v| &v[..]),
        links,
        Nd::new(&pathf, &ps),
        Nd::new(&x0, &ps),
        &ks,
        Nd::new(&rc, &rsh),
        Nd::new(&rd, &rsh),
        scale_ref,
    )
    .expect("gap input");
    (0..m)
        .map(|k| V3::new(out[3 * k], out[3 * k + 1], out[3 * k + 2]))
        .collect()
}

struct Filled {
    pos: BTreeMap<usize, V3>,
    status: BTreeMap<usize, &'static str>,
    sig: BTreeMap<usize, f64>,
}

#[allow(clippy::too_many_arguments)]
fn fill(
    n: usize,
    pos: &BTreeMap<usize, V3>,
    bounds: &Bounds,
    views: &[View],
    ray_cands: &BTreeMap<usize, Vec<(usize, [f64; 2])>>,
    surface: &Surface,
    height: f64,
) -> Filled {
    let mut f = Filled {
        pos: BTreeMap::new(),
        status: BTreeMap::new(),
        sig: BTreeMap::new(),
    };
    let measured: Vec<usize> = pos.keys().copied().collect();
    if measured.is_empty() {
        return f;
    }
    let best_ray = |i: usize, near: &V3| -> Option<Ray> {
        let mut best = None;
        let mut bd = f64::INFINITY;
        for &(vi, uv) in ray_cands.get(&i).map(|v| v.as_slice()).unwrap_or(&[]) {
            let (c, d) = views[vi].ray(uv);
            let v = near - c;
            let dist = (v - d * v.dot(&d)).norm();
            if dist < bd {
                best = Some((c, d));
                bd = dist;
            }
        }
        best
    };
    let link_b = |i: usize| bounds.bound[i];
    for w in measured.windows(2) {
        let (a, b) = (w[0], w[1]);
        if b - a < 2 {
            continue;
        }
        let lks: Vec<f64> = (a..b).map(link_b).collect();
        if lks.iter().all(|v| v.is_finite()) {
            let m = b - a - 1;
            let path = surface_path(&pos[&a], &pos[&b], m, surface, views, lks.iter().sum());
            let mut rays = BTreeMap::new();
            for k in 0..m {
                if let Some(r) = best_ray(a + 1 + k, &path[k]) {
                    rays.insert(k, r);
                }
            }
            let p = solve_gap(&pos[&a], Some(&pos[&b]), &lks, &path, &rays, height);
            for k in 0..m {
                let i = a + 1 + k;
                f.pos.insert(i, p[k]);
                let ray = rays.contains_key(&k);
                f.status
                    .insert(i, if ray { "single_view" } else { "estimated" });
                let depth = (k + 1).min(m - k) as f64;
                f.sig
                    .insert(i, bounds.base * if ray { 0.5 } else { 0.5 * depth.sqrt() });
            }
        } else {
            let j = a + lks.iter().position(|v| !v.is_finite()).unwrap();
            fill_end(a, (a + 1..=j).collect(), pos, bounds, &best_ray, &mut f);
            fill_end(
                b,
                (j + 1..b).rev().collect(),
                pos,
                bounds,
                &best_ray,
                &mut f,
            );
        }
    }
    let first = measured[0];
    fill_end(
        first,
        (0..first).rev().collect(),
        pos,
        bounds,
        &best_ray,
        &mut f,
    );
    let last = *measured.last().unwrap();
    fill_end(
        last,
        (last + 1..n).collect(),
        pos,
        bounds,
        &best_ray,
        &mut f,
    );
    f
}

fn fill_end(
    anchor: usize,
    run: Vec<usize>,
    pos: &BTreeMap<usize, V3>,
    bounds: &Bounds,
    best_ray: &dyn Fn(usize, &V3) -> Option<Ray>,
    f: &mut Filled,
) {
    let mut prev = pos[&anchor];
    let mut reach = 0.0;
    for (k, &i) in run.iter().enumerate() {
        let link = if i < anchor { i as i64 } else { i as i64 - 1 };
        let b = if link >= 0 && (link as usize) < bounds.bound.len() {
            bounds.bound[link as usize]
        } else {
            f64::INFINITY
        };
        if !b.is_finite() {
            for &j in &run[k..] {
                f.status.insert(j, "unknown");
            }
            return;
        }
        reach += b;
        let mut placed = false;
        if k < 5 {
            if let Some((c, d)) = best_ray(i, &prev) {
                let v = pos[&anchor] - c;
                let p = c + d * v.dot(&d).max(0.0);
                if (p - pos[&anchor]).norm() <= reach {
                    f.pos.insert(i, p);
                    f.status.insert(i, "single_view");
                    f.sig.insert(i, bounds.base * (1 + k) as f64);
                    prev = p;
                    placed = true;
                }
            }
        }
        if !placed {
            for &j in &run[k..] {
                f.status.insert(j, "unknown");
            }
            return;
        }
    }
}

fn refine_points(
    pos: &BTreeMap<usize, V3>,
    support: &BTreeMap<usize, Vec<(usize, [f64; 2])>>,
    views: &[View],
    bounds: &Bounds,
    sigma: &HashMap<usize, f64>,
) -> BTreeMap<usize, V3> {
    let leds: Vec<usize> = pos.keys().copied().collect();
    if leds.is_empty() {
        return pos.clone();
    }
    let li: HashMap<usize, usize> = leds.iter().enumerate().map(|(k, &l)| (l, k)).collect();
    let (mut ok, mut oc, mut ouv) = (vec![], vec![], vec![]);
    for &l in &leds {
        for &(vi, uv) in support.get(&l).map(|v| v.as_slice()).unwrap_or(&[]) {
            ok.push(li[&l] as i64);
            oc.push(vi as i64);
            ouv.extend_from_slice(&uv);
        }
    }
    let links: Vec<usize> = leds
        .iter()
        .copied()
        .filter(|&i| li.contains_key(&(i + 1)) && bounds.bound[i].is_finite())
        .collect();
    let scale = 1.0 / (0.005 * bounds.base);
    let cv: Vec<(M3, V3, Intr)> = views.iter().map(|v| (v.r, v.t, v.k)).collect();
    let (r, t, k) = cam_arrays(&cv);
    let allowed: Vec<f64> = links
        .iter()
        .map(|&i| {
            bounds.bound[i]
                + slack(
                    bounds.base,
                    sigma.get(&i).copied().unwrap_or(0.0),
                    sigma.get(&(i + 1)).copied().unwrap_or(0.0),
                )
        })
        .collect();
    let link_k: Vec<i64> = links.iter().map(|i| li[i] as i64).collect();
    let p0: Vec<f64> = leds
        .iter()
        .flat_map(|l| [pos[l][0], pos[l][1], pos[l][2]])
        .collect();
    let nv = views.len();
    let (rs, ts, ks, ps, us) = ([nv, 3, 3], [nv, 3], [nv, 5], [leds.len(), 3], [ok.len(), 2]);
    let p = crate::hyp::refine_points(
        Nd::new(&r, &rs),
        Nd::new(&t, &ts),
        Nd::new(&k, &ks),
        Nd::new(&p0, &ps),
        &ok,
        &oc,
        Nd::new(&ouv, &us),
        &link_k,
        &allowed,
        scale,
    )
    .expect("refine input");
    leds.iter()
        .enumerate()
        .map(|(k, &l)| (l, V3::new(p[3 * k], p[3 * k + 1], p[3 * k + 2])))
        .collect()
}

// ---- the solve -------------------------------------------------------------------------------

fn runs(idx: &[usize]) -> Vec<(usize, usize)> {
    let mut out: Vec<(usize, usize)> = Vec::new();
    for &i in idx {
        match out.last_mut() {
            Some(r) if r.1 + 1 == i => r.1 = i,
            _ => out.push((i, i)),
        }
    }
    out
}

/// numpy.round(x, 3).
fn np_round(x: f64, d: i32) -> f64 {
    let s = 10f64.powi(d);
    (x * s).round_ties_even() / s
}

/// The map from the walk's observations; Err with a message for the user.
pub fn solve(
    n: usize,
    obs: &[SegObs],
    ups: &[Option<V3>],
    tree_height_cm: Option<f64>,
    mut progress: impl FnMut(f64, &str),
) -> Result<Solved, String> {
    // keyframes with enough unambiguous observations
    let mut segs: Vec<SegCam> = Vec::new();
    let mut seg_obs: Vec<usize> = Vec::new(); // SegCam index -> obs index
    for (oi, o) in obs.iter().enumerate() {
        let leds: Vec<(usize, [f64; 2])> = o
            .leds
            .iter()
            .filter_map(|(i, c)| unambiguous(c).map(|p| (*i, p)))
            .collect();
        if leds.len() >= MIN_SEGMENT_OBS {
            segs.push(SegCam {
                id: o.id.clone(),
                width: o.width,
                height: o.height,
                leds,
            });
            seg_obs.push(oi);
        }
    }
    if segs.len() < 2 {
        return Err("At least 2 segments with detections are needed.".into());
    }
    #[allow(unused_mut)]
    let mut t0 = super::now();
    progress(0.0, "Solving camera positions");
    let cams = solve_cameras(&segs, |f| progress(0.55 * f, "Solving camera positions"));
    let cams = match cams {
        Some(c) if c.poses.len() >= 2 => c,
        _ => {
            return Err(
                "Couldn't work out the camera positions. More views with overlap are needed."
                    .into(),
            )
        }
    };
    super::prof("cameras", &mut t0);
    // orientation
    let pts: Vec<V3> = cams.points.values().copied().collect();
    let rots: Vec<M3> = cams.poses.iter().map(|p| p.1).collect();
    let centers: Vec<V3> = cams
        .poses
        .iter()
        .map(|p| camera_center(&p.1, &p.2))
        .collect();
    let pose_ups: Vec<Option<V3>> = cams
        .poses
        .iter()
        .map(|p| ups.get(seg_obs[p.0]).copied().flatten())
        .collect();
    let cand = up_candidates(&rots, &pose_ups, &centers, &pts);
    let (up, up_rep) = up_consensus(&cand);
    let r_up = rotation_to_y(&up);
    let centers_y: Vec<V3> = centers.iter().map(|c| r_up * c).collect();
    let pts_y: Vec<V3> = pts.iter().map(|p| r_up * p).collect();
    let (axis, axis_src) = tree_axis_xz(&centers_y, &pts_y);
    let y0 = pts_y.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    let origin = V3::new(axis[0], y0, axis[1]);
    let w = |x: &V3| r_up * x - origin;
    let views: Vec<View> = cams
        .poses
        .iter()
        .map(|&(s, r, t)| {
            let rw = r * r_up.transpose();
            View {
                seg: seg_obs[s],
                id: segs[s].id.clone(),
                r: rw,
                t: t + rw * origin,
                k: cams.intrinsics(&segs, s),
                width: segs[s].width,
                height: segs[s].height,
            }
        })
        .collect();
    // hypotheses
    progress(0.55, "Building LED hypotheses");
    let scene = {
        let mut m: f64 = 0.0;
        for a in 0..3 {
            m = m.max(ptp(&centers.iter().map(|c| c[a]).collect::<Vec<_>>()));
        }
        if m == 0.0 {
            1.0
        } else {
            m
        }
    };
    let hcams: Vec<(usize, M3, V3, Intr)> = cams
        .poses
        .iter()
        .map(|&(s, r, t)| (seg_obs[s], r, t, cams.intrinsics(&segs, s)))
        .collect();
    let mut hyps = build_hypotheses(obs, &hcams, n, 0.004 * scene);
    for lst in hyps.values_mut() {
        for h in lst.iter_mut() {
            h.x = w(&h.x);
        }
    }
    super::prof("hypotheses", &mut t0);
    let mut reliable: Vec<V3> = hyps
        .values()
        .filter(|l| l[0].n() >= 3 && l[0].err_px < 1.5)
        .map(|l| l[0].x)
        .collect();
    if (reliable.len() as f64) < 0.3 * hyps.len() as f64 {
        reliable = hyps.values().map(|l| l[0].x).collect();
    }
    if reliable.len() < 4 {
        return Err("Too few LEDs could be triangulated.".into());
    }
    let prior = volume_prior(&reliable);
    for lst in hyps.values_mut() {
        for h in lst.iter_mut() {
            h.cost = hypothesis_cost(h, &prior);
        }
    }
    let mut h_world = ptp(&reliable.iter().map(|v| v[1]).collect::<Vec<_>>());
    if h_world == 0.0 {
        h_world = 1.0;
    }
    let strong = |h: &Hyp, tier: u8| -> bool {
        let n_point = (h.n() as f64 * (1.0 - h.diffuse)).round_ties_even() as usize;
        if tier == 1 {
            n_point >= 3 && h.nerr < 1.5
        } else {
            n_point >= 2 && h.nerr < 1.0 && h.angle_deg >= 20.0
        }
    };
    let dominant = |l: &[Hyp], tier: u8| -> bool {
        let h0 = &l[0];
        if !strong(h0, tier) {
            return false;
        }
        l.len() == 1 || l[1].cost > h0.cost + 1.0 || h0.n() as i64 - l[1].n() as i64 >= 2
    };
    let links_in = |t: &BTreeSet<usize>| t.iter().filter(|&&i| t.contains(&(i + 1))).count();
    let dropped = drop_coincident(&mut hyps);
    hyps.retain(|_, l| !l.is_empty());
    let mut sel_pos: BTreeMap<usize, V3> = hyps.iter().map(|(&i, l)| (i, l[0].x)).collect();
    let mut sigma: HashMap<usize, f64> = hyps.iter().map(|(&i, l)| (i, l[0].sigma)).collect();
    let mut tier = 1u8;
    let mut trusted: BTreeSet<usize> = hyps
        .iter()
        .filter(|(_, l)| dominant(l, 1))
        .map(|(&i, _)| i)
        .collect();
    if links_in(&trusted) < MIN_TRUSTED_LINKS {
        tier = 2;
        trusted = hyps
            .iter()
            .filter(|(_, l)| dominant(l, 2))
            .map(|(&i, _)| i)
            .collect();
    }
    let strong_best: BTreeMap<usize, Hyp> = hyps
        .iter()
        .filter(|(_, l)| dominant(l, tier))
        .map(|(&i, l)| (i, l[0].clone()))
        .collect();
    let mut prev_kinds: Option<Vec<&'static str>> = None;
    let mut bounds: Option<Bounds> = None;
    let mut selected: BTreeMap<usize, usize> = BTreeMap::new();
    for it in 0..3 {
        progress(0.7, &format!("Selecting the chain (round {})", it + 1));
        let mut learn_pos: BTreeMap<usize, V3> =
            strong_best.iter().map(|(&i, h)| (i, h.x)).collect();
        learn_pos.extend(sel_pos.iter().map(|(&i, &p)| (i, p)));
        let mut learn_sigma: HashMap<usize, f64> =
            strong_best.iter().map(|(&i, h)| (i, h.sigma)).collect();
        learn_sigma.extend(sigma.iter().map(|(&i, &s)| (i, s)));
        let mut tr = trusted.clone();
        tr.extend(strong_best.keys().copied());
        let b = learn_bounds(n, &learn_pos, &learn_sigma, &tr, h_world);
        let nodes: BTreeMap<usize, Vec<Node>> = hyps
            .iter()
            .map(|(&i, l)| {
                (
                    i,
                    l.iter()
                        .map(|h| Node {
                            x: h.x,
                            sigma: h.sigma,
                            cost: h.cost,
                        })
                        .collect(),
                )
            })
            .collect();
        selected = select_chain(n, &nodes, &b);
        sel_pos = selected.iter().map(|(&i, &k)| (i, hyps[&i][k].x)).collect();
        sigma = selected
            .iter()
            .map(|(&i, &k)| (i, hyps[&i][k].sigma))
            .collect();
        let support: BTreeMap<usize, Vec<(usize, [f64; 2])>> = selected
            .iter()
            .map(|(&i, &k)| {
                (
                    i,
                    hyps[&i][k]
                        .segs
                        .iter()
                        .copied()
                        .zip(hyps[&i][k].uv.iter().copied())
                        .collect(),
                )
            })
            .collect();
        sel_pos = refine_points(&sel_pos, &support, &views, &b, &sigma);
        trusted = selected
            .iter()
            .filter(|(&i, &k)| strong(&hyps[&i][k], tier))
            .map(|(&i, _)| i)
            .collect();
        let kinds = b.kind.clone();
        let same = prev_kinds.as_ref() == Some(&kinds);
        bounds = Some(b);
        if same {
            break;
        }
        prev_kinds = Some(kinds);
    }
    let bounds = bounds.unwrap();
    if sel_pos.is_empty() {
        return Err("Too few LEDs could be triangulated.".into());
    }
    super::prof("chain", &mut t0);
    // surface and filling
    progress(0.9, "Filling in LEDs that weren't measured");
    let p_meas: Vec<V3> = sel_pos.values().copied().collect();
    let surface = radius_profile(&p_meas);
    let mut ray_cands: BTreeMap<usize, Vec<(usize, [f64; 2])>> = BTreeMap::new();
    for (vi, v) in views.iter().enumerate() {
        for (led, cands) in &obs[v.seg].leds {
            if sel_pos.contains_key(led) || cands.is_empty() {
                continue;
            }
            let strong_c: Vec<&Cand> = cands.iter().filter(|c| c.snr >= MIN_RAY_SNR).collect();
            let points: Vec<&Cand> = strong_c.iter().copied().filter(|c| c.point).collect();
            let use_c = if points.is_empty() {
                &strong_c
            } else {
                &points
            };
            ray_cands
                .entry(*led)
                .or_default()
                .extend(use_c.iter().map(|c| (vi, [c.x, c.y])));
        }
    }
    let filled = fill(n, &sel_pos, &bounds, &views, &ray_cands, &surface, h_world);
    super::prof("fill", &mut t0);
    let seen: Vec<Vec<V3>> = (0..views.len())
        .map(|vi| {
            selected
                .iter()
                .filter(|(&i, &k)| hyps[&i][k].segs.contains(&vi))
                .map(|(i, _)| sel_pos[i])
                .collect()
        })
        .collect();
    let vcenters: Vec<V3> = views.iter().map(|v| v.center()).collect();
    let side = visibility_side_fraction(&vcenters, &seen);
    // scale, front
    let ys: Vec<f64> = p_meas.iter().map(|p| p[1]).collect();
    let mut span = ptp(&ys);
    if span == 0.0 {
        span = 1.0;
    }
    let (scale, units) = match tree_height_cm {
        Some(h) => (h / span, "cm"),
        None => (1.0 / span, "tree_heights"),
    };
    let ymin = ys.iter().copied().fold(f64::INFINITY, f64::min);
    let first = views.iter().min_by(|a, b| a.id.cmp(&b.id)).unwrap();
    let c0 = first.center();
    let ang = c0[0].atan2(c0[2]);
    let ry = M3::new(
        (-ang).cos(),
        0.0,
        (-ang).sin(),
        0.0,
        1.0,
        0.0,
        -(-ang).sin(),
        0.0,
        (-ang).cos(),
    );
    let tt = V3::new(0.0, -ymin, 0.0);
    let to_map = |x: &V3| (ry * (x + tt)) * scale;
    let mut positions: Vec<Option<V3>> = vec![None; n];
    let mut statuses: Vec<&'static str> = vec!["unknown"; n];
    let mut sigmas: Vec<Option<f64>> = vec![None; n];
    for i in 0..n {
        if let Some(p) = sel_pos.get(&i) {
            let k = selected[&i];
            positions[i] = Some(to_map(p));
            statuses[i] = "measured";
            sigmas[i] = Some(hyps[&i][k].sigma * scale);
        } else if let Some(p) = filled.pos.get(&i) {
            positions[i] = Some(to_map(p));
            statuses[i] = filled.status[&i];
            sigmas[i] = Some(filled.sig[&i] * scale);
        }
    }
    let count = |k: &str| statuses.iter().filter(|&&s| s == k).count();
    let counts = [
        count("measured"),
        count("single_view"),
        count("estimated"),
        count("unknown"),
    ];
    let meas_pos: BTreeMap<usize, V3> = (0..n)
        .filter(|&i| statuses[i] == "measured")
        .map(|i| (i, positions[i].unwrap() / scale))
        .collect();
    let meas_sig: HashMap<usize, f64> = (0..n)
        .filter(|&i| statuses[i] == "measured")
        .map(|i| (i, sigmas[i].unwrap_or(0.0) / scale))
        .collect();
    let viol = link_violations(&meas_pos, &meas_sig, &bounds);
    let errs: Vec<f64> = selected.iter().map(|(&i, &k)| hyps[&i][k].err_px).collect();
    let mut warnings = bounds.notes.clone();
    if (counts[0] as f64) < 0.7 * n as f64 {
        warnings.push(format!(
            "Only {} of {} LEDs were measured from 2+ views.",
            counts[0], n
        ));
    }
    let med_err = if errs.is_empty() {
        None
    } else {
        Some(median(&errs))
    };
    if med_err.is_some_and(|e| e > 2.0) {
        warnings.push("High reprojection error; the picture may have moved during capture.".into());
    }
    if !up_rep.disagree.is_empty() {
        warnings.push(format!(
            "Up-direction estimates disagree: {}. Check the map orientation.",
            up_rep.disagree.join(", ")
        ));
    }
    if side < 0.55 {
        warnings.push("Visibility check failed: the map may be inside-out.".into());
    }
    if !dropped.is_empty() {
        let mut d = dropped.clone();
        super::stats::sort_by(&mut d, &|a, b| a < b);
        let s: Vec<String> = d.iter().map(|x| x.to_string()).collect();
        warnings.push(format!(
            "LED(s) {} were seen at the same spot as another LED (two LEDs overlapping in the picture); that position was set aside.",
            s.join(", ")
        ));
    }
    let unknown: Vec<usize> = (0..n).filter(|&i| statuses[i] == "unknown").collect();
    for (a, b) in runs(&unknown) {
        if b == n - 1 {
            warnings.push(format!(
                "LEDs {a}-{b} were never seen. If the string is shorter, lower WLED's LED count."
            ));
        } else {
            warnings.push(format!("LEDs {a}-{b} have no position."));
        }
    }
    // ---- the map (map.json) ----
    let pr: Vec<Option<[f64; 3]>> = positions
        .iter()
        .map(|p| p.map(|v| [round3(v[0]), round3(v[1]), round3(v[2])]))
        .collect();
    let surf_h: Vec<f64> = surface
        .0
        .iter()
        .map(|h| np_round((h - ymin) * scale, 3))
        .collect();
    let surf_r: Vec<f64> = surface.1.iter().map(|r| np_round(r * scale, 3)).collect();
    let mut j = J::new();
    j.raw("{")
        .key("format")
        .int(2)
        .raw(",")
        .key("id")
        .str("phone")
        .raw(",")
        .key("scan")
        .str("phone")
        .raw(",")
        .key("software")
        .str(concat!(
            "wled-volumetric-engine ",
            env!("CARGO_PKG_VERSION")
        ))
        .raw(",")
        .key("units")
        .str(units)
        .raw(",")
        .key("tree_height")
        .opt(tree_height_cm)
        .raw(",")
        .key("frame")
        .raw("{\"up\":\"+y\",\"front\":\"+z\",\"origin\":\"axis_at_lowest_led\"},");
    j.key("chain")
        .raw("{")
        .key("base_link")
        .num(round3(bounds.base * scale))
        .raw(",")
        .key("base_link_raw")
        .num(round3(bounds.base_raw * scale))
        .raw(",")
        .key("trusted_links")
        .int(bounds.trusted_links as i64)
        .raw(",")
        .key("trusted_tier")
        .int(tier as i64)
        .raw(",")
        .key("fallback")
        .bool(bounds.fallback)
        .raw(",")
        .key("period")
        .opt(bounds.period.map(|p| p as f64))
        .raw(",")
        .key("long_links")
        .raw("[");
    let mut first_l = true;
    for i in 0..bounds.bound.len() {
        if matches!(bounds.kind[i], "long" | "long_predicted") {
            if !first_l {
                j.raw(",");
            }
            first_l = false;
            j.raw("{")
                .key("from")
                .int(i as i64)
                .raw(",")
                .key("bound")
                .num(round3(bounds.bound[i] * scale))
                .raw(",")
                .key("kind")
                .str(bounds.kind[i])
                .raw("}");
        }
    }
    j.raw("],").key("breaks").raw("[");
    let mut first_b = true;
    for i in 0..bounds.bound.len() {
        if !bounds.bound[i].is_finite() {
            if !first_b {
                j.raw(",");
            }
            first_b = false;
            j.raw("{")
                .key("from")
                .int(i as i64)
                .raw(",")
                .key("reason")
                .str(bounds.kind[i])
                .raw("}");
        }
    }
    j.raw("],").key("link_bounds").raw("[");
    for (k, b) in bounds.bound.iter().enumerate() {
        if k > 0 {
            j.raw(",");
        }
        if b.is_finite() {
            j.num(round3(b * scale));
        } else {
            j.raw("null");
        }
    }
    j.raw("],").key("cap").raw("null},");
    j.key("surface")
        .raw("{")
        .key("h")
        .nums(&surf_h)
        .raw(",")
        .key("r")
        .nums(&surf_r)
        .raw("},");
    j.key("cameras").raw("[");
    for (k, v) in views.iter().enumerate() {
        if k > 0 {
            j.raw(",");
        }
        let rm = v.r * ry.transpose();
        let tm = v.t * scale - rm * (ry * tt * scale);
        let rr: Vec<f64> = (0..9).map(|q| np_round(rm[(q / 3, q % 3)], 6)).collect();
        j.raw("{")
            .key("segment")
            .str(&v.id)
            .raw(",")
            .key("size")
            .raw(&format!("[{},{}]", v.width, v.height))
            .raw(",")
            .key("f")
            .num(super::walk::round2(v.k.f))
            .raw(",")
            .key("k")
            .nums(&[np_round(v.k.k1, 5), np_round(v.k.k2, 5)])
            .raw(",")
            .key("R")
            .raw(&format!(
                "[[{},{},{}],[{},{},{}],[{},{},{}]]",
                rr[0], rr[1], rr[2], rr[3], rr[4], rr[5], rr[6], rr[7], rr[8]
            ))
            .raw(",")
            .key("t")
            .nums(&[np_round(tm[0], 3), np_round(tm[1], 3), np_round(tm[2], 3)])
            .raw("}");
    }
    j.raw("],").key("leds").raw("[");
    for i in 0..n {
        if i > 0 {
            j.raw(",");
        }
        let k = selected.get(&i);
        j.raw("{").key("i").int(i as i64).raw(",").key("p");
        match pr[i] {
            Some(p) => {
                j.nums(&p);
            }
            None => {
                j.raw("null");
            }
        }
        let segs_n = match k {
            Some(&k) => hyps[&i][k].n() as i64,
            None => i64::from(statuses[i] == "single_view"),
        };
        j.raw(",")
            .key("status")
            .str(statuses[i])
            .raw(",")
            .key("segments")
            .int(segs_n)
            .raw(",")
            .key("err_px")
            .opt(k.map(|&k| round3(hyps[&i][k].err_px)))
            .raw(",")
            .key("sigma")
            .opt(sigmas[i].map(round3))
            .raw("}");
    }
    j.raw("],")
        .key("quality")
        .raw("{")
        .key("registered_segments")
        .int(cams.poses.len() as i64)
        .raw(",")
        .key("segments_total")
        .int(obs.len() as i64)
        .raw(",")
        .key("focal_px")
        .num(np_round(
            median(&views.iter().map(|v| v.k.f).collect::<Vec<_>>()),
            1,
        ))
        .raw(",")
        .key("camera_rms_px")
        .num(round3(cams.rms_px))
        .raw(",")
        .key("median_err_px")
        .opt(med_err.map(round3))
        .raw(",")
        .key("counts")
        .raw(&format!(
            "{{\"measured\":{},\"single_view\":{},\"estimated\":{},\"unknown\":{},\"manual\":0}}",
            counts[0], counts[1], counts[2], counts[3]
        ))
        .raw(",")
        .key("measured")
        .num(np_round(counts[0] as f64 / n as f64, 4))
        .raw(",")
        .key("up_axis")
        .raw("{")
        .key("used")
        .strs(
            &up_rep
                .used
                .iter()
                .map(|s| s.to_string())
                .collect::<Vec<_>>(),
        )
        .raw(",")
        .key("angles_deg")
        .raw("{");
    for (k, (nm, a)) in up_rep.angles.iter().enumerate() {
        if k > 0 {
            j.raw(",");
        }
        j.key(nm).num(*a);
    }
    j.raw("},")
        .key("disagree")
        .strs(
            &up_rep
                .disagree
                .iter()
                .map(|s| s.to_string())
                .collect::<Vec<_>>(),
        )
        .raw("},")
        .key("tree_axis")
        .str(axis_src)
        .raw(",")
        .key("visibility_side")
        .num(round3(side))
        .raw(",")
        .key("violations")
        .int(viol as i64)
        .raw(",")
        .key("warnings")
        .strs(&warnings)
        .raw(",")
        .key("activation_blocked");
    if cams.poses.len() < 3 {
        j.str("Fewer than 3 segments were registered.");
    } else {
        j.raw("null");
    }
    j.raw("},").key("alignment").raw("null}");
    let vmap = encode_vmap(
        n,
        &pr,
        &statuses,
        &surf_h,
        &surf_r,
        units == "cm" && tree_height_cm.is_some(),
    );
    progress(1.0, "Done");
    Ok(Solved {
        map_json: j.0,
        vmap,
        counts,
        warnings,
        median_err_px: med_err.map(round3),
    })
}

// ---- features and VMAP v1 (wled_volumetric.py) ---------------------------------------------

fn crc32(data: &[u8]) -> u32 {
    let mut table = [0u32; 256];
    for (i, e) in table.iter_mut().enumerate() {
        let mut c = i as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
        }
        *e = c;
    }
    let mut c = 0xFFFF_FFFFu32;
    for &b in data {
        c = table[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8);
    }
    c ^ 0xFFFF_FFFF
}

fn status_code(s: &str) -> u8 {
    match s {
        "measured" => 1,
        "single_view" => 2,
        "estimated" => 3,
        "manual" => 4,
        _ => 0,
    }
}

/// encode_map: the features of TreeGeometry.from_map + Effect.setup from the map's rounded
/// positions and surface, quantised into VMAP v1.
fn encode_vmap(
    n: usize,
    p: &[Option<[f64; 3]>],
    status: &[&str],
    sh: &[f64],
    sr: &[f64],
    cm: bool,
) -> Vec<u8> {
    let has: Vec<bool> = p.iter().map(|x| x.is_some()).collect();
    let pos: Vec<[f64; 3]> = p.iter().map(|x| x.unwrap_or([0.0; 3])).collect();
    let hs: Vec<f64> = (0..n).filter(|&i| has[i]).map(|i| pos[i][1]).collect();
    let (lo, hi) = if hs.is_empty() {
        (0.0, 1.0)
    } else {
        (
            hs.iter().copied().fold(f64::INFINITY, f64::min),
            hs.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        )
    };
    let span = (hi - lo).max(1e-9);
    let r: Vec<f64> = pos.iter().map(|q| q[0].hypot(q[2])).collect();
    let rs: Vec<f64> = (0..n)
        .map(|i| {
            if sh.is_empty() {
                r[i].max(1e-9)
            } else {
                interp(pos[i][1], sh, sr)
            }
        })
        .collect();
    let rmax = {
        let m = (0..n)
            .filter(|&i| has[i])
            .map(|i| r[i] / span)
            .fold(f64::NEG_INFINITY, f64::max);
        let m = if has.iter().any(|&h| h) { m } else { 0.5 };
        m.max(1e-3)
    };
    let center_y = if has.iter().any(|&h| h) {
        (0..n)
            .filter(|&i| has[i])
            .map(|i| (pos[i][1] - lo) / span)
            .sum::<f64>()
            / hs.len() as f64
    } else {
        0.5
    };
    let q = |v: f64| -> i64 { (v * 8192.0).round_ties_even().clamp(-32768.0, 32767.0) as i64 };
    let mut rec = Vec::with_capacity(12 * n);
    let mut placed = 0u16;
    for i in 0..n {
        let st = if has[i] { status_code(status[i]) } else { 0 };
        let (mut x, mut y, mut z, mut rq, mut u) = (0i64, 0i64, 0i64, 0i64, 0i64);
        if st > 0 {
            placed += 1;
            x = q(pos[i][0] / span);
            y = q((pos[i][1] - lo) / span);
            z = q(pos[i][2] / span);
            rq = q(rs[i] / span);
            let theta = (-pos[i][2]).atan2(pos[i][0]);
            let uu = (theta / (2.0 * std::f64::consts::PI)).rem_euclid(1.0);
            u = ((uu * 65536.0).round_ties_even() as i64).rem_euclid(65536);
        }
        for v in [x, y, z, rq] {
            rec.extend_from_slice(&(v as i16).to_le_bytes());
        }
        rec.extend_from_slice(&(u as u16).to_le_bytes());
        rec.push(st);
        rec.push(0);
    }
    let mut out = Vec::with_capacity(32 + rec.len());
    out.extend_from_slice(b"VMAP");
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&32u16.to_le_bytes());
    out.extend_from_slice(&(n as u32).to_le_bytes());
    out.extend_from_slice(&(if cm { span as f32 } else { 0.0f32 }).to_le_bytes());
    out.extend_from_slice(&(rmax as f32).to_le_bytes());
    out.extend_from_slice(&(center_y as f32).to_le_bytes());
    out.extend_from_slice(&crc32(&rec).to_le_bytes());
    out.extend_from_slice(&placed.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&rec);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_zlib() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }
}
