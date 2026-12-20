//! World orientation: up axis by consensus, tree axis, visibility check
//! (reconstruction/orient.py), and scipy's Nelder-Mead for the outline axis.

use nalgebra::DMatrix;

use super::geom::{to_rvec, M3, V3};
use super::stats::{median, percentile, ptp};

const AGREE_DEG: f64 = 15.0;
const AXIS_AGREE: f64 = 0.08;
const OUTLINE_BANDS: usize = 6;
const OUTLINE_PCT: f64 = 90.0;

fn weight(name: &str) -> f64 {
    match name {
        "turning_axis" => 3.0,
        "gravity" => 2.0,
        "camera_up" => 1.0,
        "camera_plane" => 1.0,
        _ => 0.5, // point_cloud
    }
}

fn unit(v: &V3) -> V3 {
    v / v.norm().max(1e-12)
}

fn angle(a: &V3, b: &V3) -> f64 {
    unit(a).dot(&unit(b)).clamp(-1.0, 1.0).acos().to_degrees()
}

/// Right singular vectors (rows of V^T, sorted by singular value) and singular values of
/// an (n x 3) matrix, as numpy's svd(full_matrices=True)'s vt.
fn svd_vt(rows: &[V3]) -> (M3, [f64; 3]) {
    // V and the singular values from the 3x3 Gram matrix A^T A would square the
    // condition number; use the matrix itself (thin SVD gives the full 3x3 V^T when n >= 3).
    let n = rows.len();
    let mut a = DMatrix::<f64>::zeros(n.max(3), 3);
    for (i, r) in rows.iter().enumerate() {
        for j in 0..3 {
            a[(i, j)] = r[j];
        }
    }
    let svd = a.svd(false, true);
    let vt = svd.v_t.unwrap();
    let s = svd.singular_values;
    (M3::from_fn(|i, j| vt[(i, j)]), [s[0], s[1], s[2]])
}

/// orient.up_candidates. `ups[k]`: world up in camera k's coordinates, from the phone's
/// orientation sensor while the keyframe was taken (None without a reading).
pub fn up_candidates(
    rots: &[M3],
    ups: &[Option<V3>],
    centers: &[V3],
    points: &[V3],
) -> Vec<(&'static str, V3)> {
    let mut cand: Vec<(&'static str, V3)> = Vec::new();
    let mut m = V3::zeros();
    for r in rots {
        m -= V3::new(r[(1, 0)], r[(1, 1)], r[(1, 2)]);
    }
    let cam_up = unit(&(m / rots.len() as f64));
    cand.push(("camera_up", cam_up));
    let mut axes = Vec::new();
    for a in 0..rots.len() {
        for b in a + 1..rots.len() {
            let rrel = rots[a].transpose() * rots[b];
            let rv = to_rvec(&rrel);
            if rv.norm().to_degrees() > 15.0 {
                let ax = unit(&rv);
                axes.push(if ax.dot(&cam_up) >= 0.0 { ax } else { -ax });
            }
        }
    }
    if axes.len() >= 2 {
        let s = axes.iter().fold(V3::zeros(), |a, v| a + v) / axes.len() as f64;
        cand.push(("turning_axis", unit(&s)));
    }
    let g: Vec<V3> = rots
        .iter()
        .zip(ups)
        .filter_map(|(r, u)| u.map(|u| unit(&(r.transpose() * u))))
        .collect();
    if !g.is_empty() {
        let s = g.iter().fold(V3::zeros(), |a, v| a + v) / g.len() as f64;
        cand.push(("gravity", unit(&s)));
    }
    if centers.len() >= 3 {
        let mean = centers.iter().fold(V3::zeros(), |a, c| a + c) / centers.len() as f64;
        let d: Vec<V3> = centers.iter().map(|c| c - mean).collect();
        let (vt, sv) = svd_vt(&d);
        if sv[1] > 1e-6 && sv[2] < 0.5 * sv[1] {
            let nrm = V3::new(vt[(2, 0)], vt[(2, 1)], vt[(2, 2)]);
            cand.push((
                "camera_plane",
                if nrm.dot(&cam_up) >= 0.0 { nrm } else { -nrm },
            ));
        }
    }
    if points.len() >= 10 {
        let mean = points.iter().fold(V3::zeros(), |a, c| a + c) / points.len() as f64;
        let d: Vec<V3> = points.iter().map(|c| c - mean).collect();
        let (vt, _) = svd_vt(&d);
        let ax = V3::new(vt[(0, 0)], vt[(0, 1)], vt[(0, 2)]);
        cand.push(("point_cloud", if ax.dot(&cam_up) >= 0.0 { ax } else { -ax }));
    }
    cand
}

pub struct UpReport {
    pub used: Vec<&'static str>,
    pub angles: Vec<(&'static str, f64)>,
    pub disagree: Vec<&'static str>,
}

pub fn up_consensus(cand: &[(&'static str, V3)]) -> (V3, UpReport) {
    let mut best = 0;
    let mut best_w = -1.0;
    for (k, (_, v)) in cand.iter().enumerate() {
        let w: f64 = cand
            .iter()
            .filter(|(_, u)| angle(u, v) <= AGREE_DEG)
            .map(|(n, _)| weight(n))
            .sum();
        if w > best_w {
            best = k;
            best_w = w;
        }
    }
    let group: Vec<usize> = (0..cand.len())
        .filter(|&k| angle(&cand[k].1, &cand[best].1) <= AGREE_DEG)
        .collect();
    let up = unit(
        &group
            .iter()
            .fold(V3::zeros(), |a, &k| a + cand[k].1 * weight(cand[k].0)),
    );
    let rep = UpReport {
        used: group.iter().map(|&k| cand[k].0).collect(),
        angles: cand
            .iter()
            .map(|(n, u)| (*n, (angle(u, &up) * 10.0).round_ties_even() / 10.0))
            .collect(),
        disagree: (0..cand.len())
            .filter(|k| !group.contains(k))
            .map(|k| cand[k].0)
            .collect(),
    };
    (up, rep)
}

pub fn rotation_to_y(up: &V3) -> M3 {
    let a = unit(up);
    let b = V3::new(0.0, 1.0, 0.0);
    let v = a.cross(&b);
    let c = a.dot(&b);
    if v.norm() < 1e-9 {
        return if c > 0.0 {
            M3::identity()
        } else {
            M3::from_diagonal(&V3::new(1.0, -1.0, -1.0))
        };
    }
    let vx = M3::new(0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0);
    M3::identity() + vx + vx * vx * (1.0 / (1.0 + c))
}

/// Algebraic circle fit in the horizontal plane: (center xz, radius, rms residual).
fn fit_circle_xz(p: &[V3]) -> ([f64; 2], f64, f64) {
    let n = p.len();
    let mut a = DMatrix::<f64>::zeros(n, 3);
    let mut b = DMatrix::<f64>::zeros(n, 1);
    for (i, v) in p.iter().enumerate() {
        a[(i, 0)] = v[0];
        a[(i, 1)] = v[2];
        a[(i, 2)] = 1.0;
        b[(i, 0)] = v[0] * v[0] + v[2] * v[2];
    }
    let svd = a.svd(true, true);
    let s0 = svd.singular_values.max();
    let sol = svd
        .solve(&b, f64::EPSILON * n.max(3) as f64 * s0)
        .unwrap_or_else(|_| DMatrix::zeros(3, 1));
    let (cx, cz) = (sol[0] / 2.0, sol[1] / 2.0);
    let r = (sol[2] + cx * cx + cz * cz).max(0.0).sqrt();
    let rms = (p
        .iter()
        .map(|v| ((v[0] - cx).hypot(v[2] - cz) - r).powi(2))
        .sum::<f64>()
        / n as f64)
        .sqrt();
    ([cx, cz], r, rms)
}

/// orient.tree_axis_xz for a walk.
pub fn tree_axis_xz(centers_y: &[V3], points_y: &[V3]) -> ([f64; 2], &'static str) {
    let outline = outline_axis_xz(points_y);
    if centers_y.len() >= 3 {
        let (c, r, rms) = fit_circle_xz(centers_y);
        let angs: Vec<f64> = centers_y
            .iter()
            .map(|v| (v[2] - c[1]).atan2(v[0] - c[0]).to_degrees())
            .collect();
        let spread = ptp(&angs);
        if r > 0.0 && rms < 0.08 * r && spread > 60.0 {
            let radius = if points_y.is_empty() {
                0.0
            } else {
                percentile(
                    &points_y
                        .iter()
                        .map(|p| (p[0] - outline[0]).hypot(p[2] - outline[1]))
                        .collect::<Vec<_>>(),
                    OUTLINE_PCT,
                )
            };
            if radius > 0.0 && (c[0] - outline[0]).hypot(c[1] - outline[1]) < AXIS_AGREE * radius {
                return (c, "walk_circle");
            }
        }
    }
    (outline, "led_outline")
}

/// numpy.quantile(a, qs) (linear).
fn quantiles(a: &[f64], qs: &[f64]) -> Vec<f64> {
    let mut s = a.to_vec();
    super::stats::sort_f64(&mut s);
    qs.iter()
        .map(|&q| super::stats::percentile_sorted(&s, q * 100.0))
        .collect()
}

fn outline_axis_xz(p: &[V3]) -> [f64; 2] {
    let c0 = [
        median(&p.iter().map(|v| v[0]).collect::<Vec<_>>()),
        median(&p.iter().map(|v| v[2]).collect::<Vec<_>>()),
    ];
    if p.len() < 12 {
        return c0;
    }
    let qs: Vec<f64> = (0..=OUTLINE_BANDS)
        .map(|k| k as f64 / OUTLINE_BANDS as f64)
        .collect();
    let edges = quantiles(&p.iter().map(|v| v[1]).collect::<Vec<_>>(), &qs);
    let bands: Vec<Vec<[f64; 2]>> = (0..OUTLINE_BANDS)
        .map(|k| {
            p.iter()
                .filter(|v| v[1] >= edges[k] && v[1] <= edges[k + 1])
                .map(|v| [v[0], v[2]])
                .collect::<Vec<_>>()
        })
        .filter(|b: &Vec<[f64; 2]>| b.len() >= 4)
        .collect();
    if bands.is_empty() {
        return c0;
    }
    let spread = |c: &[f64; 2]| -> f64 {
        bands
            .iter()
            .map(|b| {
                percentile(
                    &b.iter()
                        .map(|q| (q[0] - c[0]).hypot(q[1] - c[1]))
                        .collect::<Vec<_>>(),
                    OUTLINE_PCT,
                )
            })
            .sum()
    };
    let per: Vec<f64> = bands
        .iter()
        .map(|b| {
            percentile(
                &b.iter()
                    .map(|q| (q[0] - c0[0]).hypot(q[1] - c0[1]))
                    .collect::<Vec<_>>(),
                OUTLINE_PCT,
            )
        })
        .collect();
    let mut scale = median(&per);
    if scale == 0.0 {
        scale = 1.0;
    }
    let (x, fx, success) = nelder_mead(&spread, c0, 1e-3 * scale, 1e-6 * scale, 400);
    if success || fx < spread(&c0) {
        x
    } else {
        c0
    }
}

/// scipy.optimize.minimize(method="Nelder-Mead") in 2-D with its defaults (initial simplex
/// 5% steps, or 0.00025 for zero coordinates; standard coefficients): (x, f(x), success).
fn nelder_mead(
    f: &dyn Fn(&[f64; 2]) -> f64,
    x0: [f64; 2],
    xatol: f64,
    fatol: f64,
    maxiter: usize,
) -> ([f64; 2], f64, bool) {
    let (rho, chi, psi, sigma) = (1.0, 2.0, 0.5, 0.5);
    // scipy: with maxiter given and maxfun not, maxfun is unlimited
    let maxfun = usize::MAX;
    let n = 2;
    let mut sim = vec![x0; n + 1];
    for k in 0..n {
        let mut y = x0;
        y[k] = if y[k] != 0.0 {
            (1.0 + 0.05) * y[k]
        } else {
            0.00025
        };
        sim[k + 1] = y;
    }
    let mut fcalls = 0usize;
    let mut fsim: Vec<f64> = sim
        .iter()
        .map(|x| {
            fcalls += 1;
            f(x)
        })
        .collect();
    let sort = |sim: &mut Vec<[f64; 2]>, fsim: &mut Vec<f64>| {
        let idx = super::stats::argsort(sim.len(), &|a, b| fsim[a] < fsim[b]);
        *sim = idx.iter().map(|&i| sim[i]).collect();
        *fsim = idx.iter().map(|&i| fsim[i]).collect();
    };
    sort(&mut sim, &mut fsim);
    let mut iterations = 1usize;
    while fcalls < maxfun && iterations < maxiter {
        let xs = (1..=n)
            .flat_map(|k| (0..n).map(move |j| (k, j)))
            .map(|(k, j)| (sim[k][j] - sim[0][j]).abs())
            .fold(0.0f64, f64::max);
        let fs = (1..=n)
            .map(|k| (fsim[0] - fsim[k]).abs())
            .fold(0.0f64, f64::max);
        if xs <= xatol && fs <= fatol {
            break;
        }
        let mut xbar = [0.0; 2];
        for k in 0..n {
            for j in 0..n {
                xbar[j] += sim[k][j] / n as f64;
            }
        }
        let lin = |a: f64, b: f64| -> [f64; 2] {
            [a * xbar[0] + b * sim[n][0], a * xbar[1] + b * sim[n][1]]
        };
        let xr = lin(1.0 + rho, -rho);
        let fxr = f(&xr);
        fcalls += 1;
        let mut doshrink = false;
        if fxr < fsim[0] {
            let xe = lin(1.0 + rho * chi, -rho * chi);
            let fxe = f(&xe);
            fcalls += 1;
            if fxe < fxr {
                sim[n] = xe;
                fsim[n] = fxe;
            } else {
                sim[n] = xr;
                fsim[n] = fxr;
            }
        } else if fxr < fsim[n - 1] {
            sim[n] = xr;
            fsim[n] = fxr;
        } else if fxr < fsim[n] {
            let xc = lin(1.0 + psi * rho, -psi * rho);
            let fxc = f(&xc);
            fcalls += 1;
            if fxc <= fxr {
                sim[n] = xc;
                fsim[n] = fxc;
            } else {
                doshrink = true;
            }
        } else {
            let xcc = lin(1.0 - psi, psi);
            let fxcc = f(&xcc);
            fcalls += 1;
            if fxcc < fsim[n] {
                sim[n] = xcc;
                fsim[n] = fxcc;
            } else {
                doshrink = true;
            }
        }
        if doshrink {
            for k in 1..=n {
                for j in 0..n {
                    sim[k][j] = sim[0][j] + sigma * (sim[k][j] - sim[0][j]);
                }
                fsim[k] = f(&sim[k]);
                fcalls += 1;
            }
        }
        iterations += 1;
        sort(&mut sim, &mut fsim);
    }
    let success = !(fcalls >= maxfun || iterations >= maxiter);
    (sim[0], fsim[0], success)
}

/// Share of detections on the camera's side of the tree (axis at x = z = 0).
pub fn visibility_side_fraction(centers: &[V3], seen: &[Vec<V3>]) -> f64 {
    let (mut good, mut total) = (0usize, 0usize);
    for (c, pts) in centers.iter().zip(seen) {
        for p in pts {
            let (px, pz) = (p[0], p[2]);
            if px.hypot(pz) > 1e-6 {
                total += 1;
                if px * c[0] + pz * c[2] > 0.0 {
                    good += 1;
                }
            }
        }
    }
    if total > 0 {
        good as f64 / total as f64
    } else {
        1.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nm_finds_minimum() {
        let f = |c: &[f64; 2]| (c[0] - 1.0).powi(2) + 2.0 * (c[1] + 0.5).powi(2);
        let (x, _, ok) = nelder_mead(&f, [0.3, 0.2], 1e-6, 1e-9, 400);
        assert!(ok && (x[0] - 1.0).abs() < 1e-4 && (x[1] + 0.5).abs() < 1e-4);
    }

    #[test]
    fn rotation_to_y_maps_up() {
        let up = V3::new(0.2, 0.9, -0.3);
        let r = rotation_to_y(&up);
        let y = r * unit(&up);
        assert!((y - V3::new(0.0, 1.0, 0.0)).norm() < 1e-12);
    }
}
