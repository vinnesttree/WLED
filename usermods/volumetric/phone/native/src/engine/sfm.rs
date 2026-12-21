//! Camera poses and intrinsics from LED correspondences (reconstruction/sfm.py):
//! two-view seeds from essential matrices, PnP registration of the other keyframes,
//! triangulation and the robust bundle adjustment (crate::ba), with the same multi-start
//! over focal guesses and seed pairs.

use std::collections::{BTreeMap, HashMap};

use super::geom::{
    camera_center, find_essential, recover_pose, refine_pnp_lm, rodrigues, solve_pnp_ransac,
    to_rvec, triangulate_dlt, triangulate_rays, undistort, Intr, Rng, M3, V3,
};
use crate::ba::{ba_minimize, BaInput};
use crate::Nd;
use nalgebra::SMatrix;

const FOV_STARTS: [f64; 4] = [55.0, 65.0, 75.0, 85.0];
const FOCAL_PRIOR: f64 = 0.02;
const REPROJ_INLIER_PX: f64 = 4.0;
const MIN_PNP: usize = 12;
const GOOD_RMS_PX: f64 = 0.8;
const SEED_SCORINGS: [(f64, usize); 2] = [(10.0, 2), (25.0, 4)];
/// OpenCV's RANSAC starts every call from the same seed.
const RANSAC_SEED: u64 = 0xffff_ffff_ffff_ffff;

/// A keyframe's unambiguous observations (sfm.SegmentObs).
pub struct SegCam {
    pub id: String,
    pub width: usize,
    pub height: usize,
    pub leds: Vec<(usize, [f64; 2])>,
}

#[derive(Clone)]
pub struct Cameras {
    pub f0: f64,
    pub k1: f64,
    pub k2: f64,
    /// (segment index, R, t) in the order the segments were registered.
    pub poses: Vec<(usize, M3, V3)>,
    pub fdev: HashMap<usize, f64>,
    pub points: BTreeMap<usize, V3>,
    pub cost: f64,
    pub rms_px: f64,
    pub seed: (usize, usize),
}

impl Cameras {
    fn new(f0: f64) -> Cameras {
        Cameras {
            f0,
            k1: 0.0,
            k2: 0.0,
            poses: Vec::new(),
            fdev: HashMap::new(),
            points: BTreeMap::new(),
            cost: f64::INFINITY,
            rms_px: f64::INFINITY,
            seed: (0, 0),
        }
    }

    pub fn has(&self, s: usize) -> bool {
        self.poses.iter().any(|p| p.0 == s)
    }

    pub fn pose(&self, s: usize) -> (M3, V3) {
        let p = self
            .poses
            .iter()
            .find(|p| p.0 == s)
            .expect("registered segment");
        (p.1, p.2)
    }

    pub fn intrinsics(&self, segs: &[SegCam], s: usize) -> Intr {
        let (w, h) = (segs[s].width, segs[s].height);
        let f = self.f0 * w.max(h) as f64 * self.fdev.get(&s).copied().unwrap_or(0.0).exp();
        Intr {
            f,
            cx: (w as f64 - 1.0) / 2.0,
            cy: (h as f64 - 1.0) / 2.0,
            k1: self.k1,
            k2: self.k2,
        }
    }

    pub fn center(&self, s: usize) -> V3 {
        let (r, t) = self.pose(s);
        camera_center(&r, &t)
    }
}

fn base_k(seg: &SegCam, f0: f64) -> Intr {
    Intr {
        f: f0 * seg.width.max(seg.height) as f64,
        cx: (seg.width as f64 - 1.0) / 2.0,
        cy: (seg.height as f64 - 1.0) / 2.0,
        k1: 0.0,
        k2: 0.0,
    }
}

type Init = (M3, V3, BTreeMap<usize, V3>, f64);

fn pair_init(a: &SegCam, b: &SegCam, f0: f64) -> Option<Init> {
    let bm: HashMap<usize, [f64; 2]> = b.leds.iter().copied().collect();
    let mut common: Vec<usize> = a
        .leds
        .iter()
        .map(|l| l.0)
        .filter(|l| bm.contains_key(l))
        .collect();
    super::stats::sort_by(&mut common, &|a, b| a < b);
    if common.len() < 15 {
        return None;
    }
    let am: HashMap<usize, [f64; 2]> = a.leds.iter().copied().collect();
    let (ka, kb) = (base_k(a, f0), base_k(b, f0));
    let pa: Vec<[f64; 2]> = common.iter().map(|l| undistort(am[l], &ka)).collect();
    let pb: Vec<[f64; 2]> = common.iter().map(|l| undistort(bm[l], &kb)).collect();
    let thr = REPROJ_INLIER_PX / ka.f;
    let (e, mask) = find_essential(&pa, &pb, 0.999, thr, &mut Rng::new(RANSAC_SEED))?;
    let (n_in, r, t, mask2) = recover_pose(&e, &pa, &pb, &mask);
    if n_in < 12 {
        return None;
    }
    let p1 = SMatrix::<f64, 3, 4>::new(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    let mut p2 = SMatrix::<f64, 3, 4>::zeros();
    p2.fixed_view_mut::<3, 3>(0, 0).copy_from(&r);
    p2.fixed_view_mut::<3, 1>(0, 3).copy_from(&t);
    let mut pts = BTreeMap::new();
    for (k, &l) in common.iter().enumerate() {
        if !mask2[k] {
            continue;
        }
        let q = triangulate_dlt(&p1, &p2, pa[k], pb[k]);
        let x = V3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]);
        if x[2] > 0.0 && (r * x + t)[2] > 0.0 {
            pts.insert(l, x);
        }
    }
    if pts.len() < 12 {
        return None;
    }
    let c2 = -(r.transpose() * t);
    let mut angs: Vec<f64> = pts
        .values()
        .map(|x| {
            let v1 = x / x.norm();
            let v2 = (x - c2) / (x - c2).norm();
            v1.dot(&v2).clamp(-1.0, 1.0).acos()
        })
        .collect();
    let ang = super::stats::percentile_mut(&mut angs, 50.0).to_degrees();
    Some((r, t, pts, ang))
}

fn register(segs: &[SegCam], s: usize, cams: &mut Cameras) -> bool {
    let seg = &segs[s];
    let ids: Vec<&(usize, [f64; 2])> = seg
        .leds
        .iter()
        .filter(|l| cams.points.contains_key(&l.0))
        .collect();
    if ids.len() < MIN_PNP {
        return false;
    }
    let mut k = base_k(seg, cams.f0);
    k.k1 = cams.k1;
    k.k2 = cams.k2;
    let obj: Vec<V3> = ids.iter().map(|l| cams.points[&l.0]).collect();
    let img: Vec<[f64; 2]> = ids.iter().map(|l| l.1).collect();
    let Some((r, t, inl)) = solve_pnp_ransac(
        &obj,
        &img,
        &k,
        REPROJ_INLIER_PX,
        500,
        0.999,
        &mut Rng::new(RANSAC_SEED),
    ) else {
        return false;
    };
    if inl.len() < MIN_PNP {
        return false;
    }
    let oi: Vec<V3> = inl.iter().map(|&i| obj[i]).collect();
    let ii: Vec<[f64; 2]> = inl.iter().map(|&i| img[i]).collect();
    let (r, t) = refine_pnp_lm(&oi, &ii, &k, &r, &t);
    if !r.iter().chain(t.iter()).all(|v| v.is_finite()) {
        return false;
    }
    cams.poses.push((s, r, t));
    cams.fdev.insert(s, 0.0);
    true
}

fn triangulate_new(segs: &[SegCam], cams: &mut Cameras) {
    let mut by_led: Vec<(usize, Vec<(usize, [f64; 2])>)> = Vec::new();
    let mut bi: HashMap<usize, usize> = HashMap::new();
    for (si, s) in segs.iter().enumerate() {
        if !cams.has(si) {
            continue;
        }
        for &(led, uv) in &s.leds {
            let k = *bi.entry(led).or_insert_with(|| {
                by_led.push((led, Vec::new()));
                by_led.len() - 1
            });
            by_led[k].1.push((si, uv));
        }
    }
    for (led, ob) in by_led {
        if cams.points.contains_key(&led) || ob.len() < 2 {
            continue;
        }
        let (mut cs, mut ds) = (Vec::new(), Vec::new());
        for &(si, uv) in &ob {
            let (r, t) = cams.pose(si);
            let k = cams.intrinsics(segs, si);
            let n = undistort(uv, &k);
            let d = r.transpose() * V3::new(n[0], n[1], 1.0);
            cs.push(camera_center(&r, &t));
            ds.push(d / d.norm());
        }
        let x = triangulate_rays(&cs, &ds);
        let mut good: i64 = 0;
        for &(si, uv) in &ob {
            let (r, t) = cams.pose(si);
            let k = cams.intrinsics(segs, si);
            let xc = r * x + t;
            if xc[2] <= 0.0 {
                good = -99;
                break;
            }
            let (px, py) = (xc[0] / xc[2], xc[1] / xc[2]);
            let r2 = px * px + py * py;
            let d = (1.0 + k.k1 * r2 + k.k2 * r2 * r2) * k.f;
            let (u, v) = (px * d + k.cx, py * d + k.cy);
            if ((u - uv[0]).powi(2) + (v - uv[1]).powi(2)).sqrt() < 2.0 * REPROJ_INLIER_PX {
                good += 1;
            }
        }
        if good >= 2 && x.iter().all(|v| v.is_finite()) {
            cams.points.insert(led, x);
        }
    }
}

/// sfm.bundle_adjust (Cauchy loss, native minimiser). Returns false if the inputs were
/// rejected.
fn bundle_adjust(
    segs: &[SegCam],
    cams: &mut Cameras,
    fixed: usize,
    scale_ref: Option<usize>,
    max_nfev: usize,
    fix_f0: bool,
) -> bool {
    let sids: Vec<usize> = cams.poses.iter().map(|p| p.0).collect();
    let free: Vec<usize> = sids.iter().copied().filter(|&s| s != fixed).collect();
    let leds: Vec<usize> = cams.points.keys().copied().collect();
    let li: HashMap<usize, usize> = leds.iter().enumerate().map(|(k, &l)| (l, k)).collect();
    let si: HashMap<usize, usize> = sids.iter().enumerate().map(|(k, &s)| (s, k)).collect();
    let (mut obs_s, mut obs_p, mut obs_uv) = (Vec::new(), Vec::new(), Vec::new());
    for &s in &sids {
        for &(led, uv) in &segs[s].leds {
            if let Some(&p) = li.get(&led) {
                obs_s.push(si[&s] as i64);
                obs_p.push(p as i64);
                obs_uv.extend_from_slice(&uv);
            }
        }
    }
    if obs_s.is_empty() {
        return true;
    }
    let (nfree, npts, nseg) = (free.len(), leds.len(), sids.len());
    let fi: HashMap<usize, usize> = free.iter().enumerate().map(|(k, &s)| (s, k)).collect();
    let (r0, t0) = cams.pose(fixed);
    let scale0 = scale_ref.map(|s| (cams.center(s) - camera_center(&r0, &t0)).norm());
    let scale0 = scale0.filter(|&v| v != 0.0);
    let size: Vec<f64> = sids
        .iter()
        .map(|&s| segs[s].width.max(segs[s].height) as f64)
        .collect();
    let cx: Vec<f64> = sids
        .iter()
        .map(|&s| (segs[s].width as f64 - 1.0) / 2.0)
        .collect();
    let cy: Vec<f64> = sids
        .iter()
        .map(|&s| (segs[s].height as f64 - 1.0) / 2.0)
        .collect();
    let o_fd = 3;
    let o_pose = o_fd + nseg;
    let o_pts = o_pose + 6 * nfree;
    let mut x0 = vec![cams.f0.ln(), cams.k1, cams.k2];
    x0.extend(
        sids.iter()
            .map(|s| cams.fdev.get(s).copied().unwrap_or(0.0)),
    );
    for &s in &free {
        let (r, t) = cams.pose(s);
        x0.extend_from_slice(to_rvec(&r).as_slice());
        x0.extend_from_slice(t.as_slice());
    }
    for l in &leds {
        x0.extend_from_slice(cams.points[l].as_slice());
    }
    let free_idx: Vec<i64> = sids
        .iter()
        .map(|s| fi.get(s).map_or(-1, |&k| k as i64))
        .collect();
    let rfix: Vec<f64> = (0..9).map(|k| r0[(k / 3, k % 3)]).collect();
    let logf0 = cams.f0.ln();
    let uv_shape = [obs_s.len(), 2];
    let r_shape = [3, 3];
    let inp = BaInput {
        obs_s: &obs_s,
        obs_p: &obs_p,
        obs_uv: Nd::new(&obs_uv, &uv_shape),
        size: &size,
        cx: &cx,
        cy: &cy,
        free_idx: &free_idx,
        r_fix: Nd::new(&rfix, &r_shape),
        t_fix: t0.as_slice(),
        npts,
        fix_f0,
        logf0,
        focal_prior: FOCAL_PRIOR,
        scale_ref: match (scale0, scale_ref) {
            (Some(_), Some(s)) => si[&s] as i64,
            _ => -1,
        },
        scale0: scale0.unwrap_or(0.0),
    };
    let Ok(x) = ba_minimize(&inp, &x0, max_nfev, 2.0) else {
        return false;
    };
    if !x.iter().all(|v| v.is_finite()) {
        return false;
    }
    cams.f0 = if fix_f0 { logf0 } else { x[0] }.exp();
    cams.k1 = x[1];
    cams.k2 = x[2];
    let mut newposes = Vec::with_capacity(nseg);
    for (k, &s) in sids.iter().enumerate() {
        cams.fdev.insert(s, x[o_fd + k]);
        if s == fixed {
            newposes.push((s, r0, t0));
        } else {
            let o = o_pose + 6 * fi[&s];
            newposes.push((
                s,
                rodrigues(&V3::new(x[o], x[o + 1], x[o + 2])),
                V3::new(x[o + 3], x[o + 4], x[o + 5]),
            ));
        }
    }
    cams.poses = newposes;
    for (k, l) in leds.iter().enumerate() {
        let o = o_pts + 3 * k;
        cams.points.insert(*l, V3::new(x[o], x[o + 1], x[o + 2]));
    }
    // reprojection errors, rms and robust cost
    let lf0 = if fix_f0 { logf0 } else { x[0] };
    let mut e = Vec::with_capacity(obs_s.len());
    let mut bad = vec![false; npts];
    for i in 0..obs_s.len() {
        let sk = obs_s[i] as usize;
        let (_, r, t) = cams.poses[sk];
        let p = cams.points[&leds[obs_p[i] as usize]];
        let f = (lf0 + x[o_fd + sk]).exp() * size[sk];
        let xc = r * p + t;
        let z = if xc[2].abs() < 1e-9 { 1e-9 } else { xc[2] };
        let (px, py) = (xc[0] / z, xc[1] / z);
        let r2 = px * px + py * py;
        let d = 1.0 + x[1] * r2 + x[2] * r2 * r2;
        let (u, v) = (f * px * d + cx[sk], f * py * d + cy[sk]);
        let err = ((u - obs_uv[2 * i]).powi(2) + (v - obs_uv[2 * i + 1]).powi(2)).sqrt();
        e.push(err);
        if err > 3.0 * REPROJ_INLIER_PX {
            bad[obs_p[i] as usize] = true;
        }
    }
    let m = e.len() as f64;
    cams.rms_px = (e.iter().map(|v| v.min(10.0).powi(2)).sum::<f64>() / m).sqrt();
    cams.cost = e.iter().map(|v| (v / 2.0).powi(2).ln_1p()).sum::<f64>() / m;
    for (k, l) in leds.iter().enumerate() {
        if bad[k] {
            cams.points.remove(l);
        }
    }
    true
}

fn incremental(
    segs: &[SegCam],
    a: usize,
    b: usize,
    init: &Init,
    f0: f64,
    fix_f0: bool,
) -> Option<Cameras> {
    let (r, t, pts, _) = init;
    let mut cams = Cameras::new(f0);
    cams.poses.push((a, M3::identity(), V3::zeros()));
    cams.poses.push((b, *r, *t));
    cams.fdev.insert(a, 0.0);
    cams.fdev.insert(b, 0.0);
    cams.points = pts.clone();
    if !bundle_adjust(segs, &mut cams, a, Some(b), 15, fix_f0) {
        return None;
    }
    let mut remaining: Vec<usize> = (0..segs.len()).filter(|&s| !cams.has(s)).collect();
    while !remaining.is_empty() {
        let pts = &cams.points;
        let cnt = |s: usize| {
            segs[s]
                .leds
                .iter()
                .filter(|l| pts.contains_key(&l.0))
                .count()
        };
        super::stats::sort_by(&mut remaining, &|&a, &b| cnt(a) > cnt(b));
        let mut added = false;
        for k in 0..remaining.len() {
            let s = remaining[k];
            if register(segs, s, &mut cams) {
                remaining.remove(k);
                triangulate_new(segs, &mut cams);
                if !bundle_adjust(segs, &mut cams, a, Some(b), 10, fix_f0) {
                    return None;
                }
                added = true;
                break;
            }
        }
        if !added {
            break;
        }
    }
    triangulate_new(segs, &mut cams);
    if !bundle_adjust(segs, &mut cams, a, Some(b), 25, fix_f0) {
        return None;
    }
    cams.seed = (a, b);
    Some(cams)
}

type Cand = (usize, f64, usize, usize, Init);

fn seed_order(cand: &[Cand]) -> Vec<usize> {
    let mut order = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for (full, count) in SEED_SCORINGS {
        let key = |i: usize| -(cand[i].0 as f64) * (cand[i].1 / full).min(1.0);
        let ranked = super::stats::argsort(cand.len(), &|i, j| key(i) < key(j));
        for &i in ranked.iter().take(count) {
            if seen.insert((cand[i].2, cand[i].3)) {
                order.push(i);
            }
        }
    }
    order
}

/// sfm.solve_cameras without a focal-length prior (the phone's walk has no gyro calibration).
pub fn solve_cameras(segs: &[SegCam], mut progress: impl FnMut(f64)) -> Option<Cameras> {
    let mut best: Option<Cameras> = None;
    let n = segs.len();
    #[allow(unused_mut)]
    let mut t0 = super::now();
    for (si, &fov) in FOV_STARTS.iter().enumerate() {
        let f0 = 0.5 / (fov.to_radians() / 2.0).tan();
        let mut cand: Vec<Cand> = Vec::new();
        let mut done = 0usize;
        let total = n * (n.saturating_sub(1)) / 2;
        for a in 0..n {
            for b in a + 1..n {
                done += 1;
                if done % 64 == 0 {
                    progress(
                        (si as f64 + 0.5 * done as f64 / total.max(1) as f64)
                            / FOV_STARTS.len() as f64,
                    );
                }
                let Some(init) = pair_init(&segs[a], &segs[b], f0) else {
                    continue;
                };
                let (n_in, ang) = (init.2.len(), init.3);
                if ang < 3.0 {
                    continue;
                }
                cand.push((n_in, ang, a, b, init));
            }
        }
        super::prof("pair_init", &mut t0);
        for i in seed_order(&cand) {
            let (_, _, a, b, ref init) = cand[i];
            let Some(cams) = incremental(segs, a, b, init, f0, false) else {
                continue;
            };
            let better = match &best {
                None => true,
                Some(bb) => {
                    (cams.poses.len() > bb.poses.len())
                        || (cams.poses.len() == bb.poses.len() && cams.cost < bb.cost)
                }
            };
            let stop = cams.poses.len() == segs.len() && cams.rms_px < GOOD_RMS_PX;
            if better {
                best = Some(cams);
            }
            if stop {
                break;
            }
        }
        super::prof("incremental", &mut t0);
        progress((si + 1) as f64 / FOV_STARTS.len() as f64);
    }
    let mut best = best?;
    let (a, b) = best.seed;
    triangulate_new(segs, &mut best);
    if !bundle_adjust(segs, &mut best, a, Some(b), 300, false) {
        return None;
    }
    Some(best)
}
