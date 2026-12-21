//! Camera geometry without OpenCV: the functions reconstruction/sfm.py, camera.py and
//! geometry.py take from cv2 (Rodrigues, undistortPoints, findEssentialMat with RANSAC,
//! recoverPose, triangulatePoints, solvePnPRansac with EPnP, solvePnPRefineLM), following
//! OpenCV's algorithms: Nister's five-point solver, OpenCV's RANSAC loop and stopping
//! rule, its cheirality test, its DLT triangulation, Lepetit's EPnP as in OpenCV's
//! epnp.cpp, and a Levenberg-Marquardt pose refinement.
//!
//! The random samples differ from OpenCV's (a fixed-seed generator here), so the RANSAC
//! results are equally good but not identical.

use nalgebra::{DMatrix, Matrix3, Matrix4, SMatrix, Vector3, Vector4};

pub type M3 = Matrix3<f64>;
pub type V3 = Vector3<f64>;

/// Pinhole camera with two radial distortion terms (reconstruction/camera.py: Intrinsics).
#[derive(Clone, Copy, Debug)]
pub struct Intr {
    pub f: f64,
    pub cx: f64,
    pub cy: f64,
    pub k1: f64,
    pub k2: f64,
}

/// A small deterministic random generator (xorshift64*).
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.max(1))
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545F4914F6CDD1D)
    }

    pub fn below(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }

    /// k distinct indices below n.
    pub fn subset(&mut self, n: usize, k: usize, out: &mut Vec<usize>) {
        out.clear();
        while out.len() < k {
            let i = self.below(n);
            if !out.contains(&i) {
                out.push(i);
            }
        }
    }
}

// ---- rotations ------------------------------------------------------------------------

pub fn rodrigues(r: &V3) -> M3 {
    let th = r.norm();
    if th < 1e-12 {
        return M3::identity();
    }
    let k = r / th;
    let kx = M3::new(0.0, -k[2], k[1], k[2], 0.0, -k[0], -k[1], k[0], 0.0);
    M3::identity() + kx * th.sin() + (kx * kx) * (1.0 - th.cos())
}

/// cv2.Rodrigues(R) -> rotation vector.
pub fn to_rvec(r: &M3) -> V3 {
    let (rx, ry, rz) = (
        r[(2, 1)] - r[(1, 2)],
        r[(0, 2)] - r[(2, 0)],
        r[(1, 0)] - r[(0, 1)],
    );
    let s = ((rx * rx + ry * ry + rz * rz) * 0.25).sqrt();
    let c = ((r.trace() - 1.0) * 0.5).clamp(-1.0, 1.0);
    let theta = c.acos();
    if s < 1e-5 {
        if c > 0.0 {
            return V3::zeros();
        }
        let mut x = ((r[(0, 0)] + 1.0) * 0.5).max(0.0).sqrt();
        let mut y =
            ((r[(1, 1)] + 1.0) * 0.5).max(0.0).sqrt() * if r[(0, 1)] < 0.0 { -1.0 } else { 1.0 };
        let mut z =
            ((r[(2, 2)] + 1.0) * 0.5).max(0.0).sqrt() * if r[(0, 2)] < 0.0 { -1.0 } else { 1.0 };
        if x.abs() < y.abs() && x.abs() < z.abs() && ((r[(1, 2)] > 0.0) != (y * z > 0.0)) {
            z = -z;
        }
        let v = V3::new(x, y, z);
        let n = v.norm();
        x = v[0];
        y = v[1];
        z = v[2];
        return V3::new(x, y, z) * (theta / n);
    }
    let vth = theta / (2.0 * s);
    V3::new(rx, ry, rz) * vth
}

// ---- projection -------------------------------------------------------------------------

/// Pixel of X for camera (R, t, K), and its depth.
pub fn project(x: &V3, r: &M3, t: &V3, k: &Intr) -> ([f64; 2], f64) {
    let c = r * x + t;
    let z = if c[2].abs() < 1e-9 { 1e-9 } else { c[2] };
    let (px, py) = (c[0] / z, c[1] / z);
    let r2 = px * px + py * py;
    let d = 1.0 + k.k1 * r2 + k.k2 * r2 * r2;
    ([k.f * px * d + k.cx, k.f * py * d + k.cy], c[2])
}

/// cv2.undistortPoints: pixel -> undistorted normalized coordinates (5 iterations).
pub fn undistort(uv: [f64; 2], k: &Intr) -> [f64; 2] {
    let x0 = (uv[0] - k.cx) / k.f;
    let y0 = (uv[1] - k.cy) / k.f;
    let (mut x, mut y) = (x0, y0);
    if k.k1 == 0.0 && k.k2 == 0.0 {
        return [x, y];
    }
    for _ in 0..5 {
        let r2 = x * x + y * y;
        let icdist = 1.0 / (1.0 + (k.k2 * r2 + k.k1) * r2);
        if icdist < 0.0 {
            return [x0, y0];
        }
        x = x0 * icdist;
        y = y0 * icdist;
    }
    [x, y]
}

pub fn camera_center(r: &M3, t: &V3) -> V3 {
    -(r.transpose() * t)
}

/// Least-squares intersection of rays C_k + s d_k (geometry.triangulate_rays; numpy's
/// lstsq, i.e. the minimum-norm solution of the 3x3 system).
pub fn triangulate_rays(cs: &[V3], ds: &[V3]) -> V3 {
    let mut a = M3::zeros();
    let mut b = V3::zeros();
    for (c, d) in cs.iter().zip(ds) {
        let d = d / d.norm();
        let p = M3::identity() - d * d.transpose();
        a += p;
        b += p * c;
    }
    lstsq3(&a, &b)
}

/// numpy.linalg.lstsq(A, b, rcond=None) for 3x3 A.
pub fn lstsq3(a: &M3, b: &V3) -> V3 {
    let svd = a.svd(true, true);
    let (u, vt, s) = (svd.u.unwrap(), svd.v_t.unwrap(), svd.singular_values);
    let tol = f64::EPSILON * 3.0 * s.max();
    let ub = u.transpose() * b;
    let mut y = V3::zeros();
    for i in 0..3 {
        if s[i] > tol {
            y[i] = ub[i] / s[i];
        }
    }
    vt.transpose() * y
}

/// cv2.triangulatePoints for one correspondence (DLT); homogeneous result.
pub fn triangulate_dlt(
    p1: &SMatrix<f64, 3, 4>,
    p2: &SMatrix<f64, 3, 4>,
    a: [f64; 2],
    b: [f64; 2],
) -> Vector4<f64> {
    let mut m = Matrix4::zeros();
    for (j, (p, x)) in [(p1, a), (p2, b)].iter().enumerate() {
        for k in 0..4 {
            m[(2 * j, k)] = x[0] * p[(2, k)] - p[(0, k)];
            m[(2 * j + 1, k)] = x[1] * p[(2, k)] - p[(1, k)];
        }
    }
    let svd = m.svd(false, true);
    let vt = svd.v_t.unwrap();
    // the right singular vector of the smallest singular value (sorted descending)
    Vector4::new(vt[(3, 0)], vt[(3, 1)], vt[(3, 2)], vt[(3, 3)])
}

// ---- the five-point solver (Nister) -------------------------------------------------------

/// Polynomial in x, y, z of degree <= 3, dense over the 20 monomials.
#[derive(Clone, Copy)]
struct Poly([f64; 20]);

/// Monomial exponents in the column order used for the elimination: the ten leading
/// monomials, then the basis.
const MONOS: [(u8, u8, u8); 20] = [
    (3, 0, 0),
    (0, 3, 0),
    (2, 1, 0),
    (1, 2, 0),
    (2, 0, 1),
    (2, 0, 0),
    (0, 2, 1),
    (0, 2, 0),
    (1, 1, 1),
    (1, 1, 0),
    (1, 0, 2),
    (1, 0, 1),
    (1, 0, 0),
    (0, 1, 2),
    (0, 1, 1),
    (0, 1, 0),
    (0, 0, 3),
    (0, 0, 2),
    (0, 0, 1),
    (0, 0, 0),
];

fn mono_index(e: (u8, u8, u8)) -> usize {
    MONOS.iter().position(|&m| m == e).expect("monomial")
}

impl Poly {
    fn zero() -> Poly {
        Poly([0.0; 20])
    }

    fn linear(x: f64, y: f64, z: f64, w: f64) -> Poly {
        let mut p = Poly::zero();
        p.0[mono_index((1, 0, 0))] = x;
        p.0[mono_index((0, 1, 0))] = y;
        p.0[mono_index((0, 0, 1))] = z;
        p.0[mono_index((0, 0, 0))] = w;
        p
    }

    fn add(&self, o: &Poly) -> Poly {
        let mut p = *self;
        for i in 0..20 {
            p.0[i] += o.0[i];
        }
        p
    }

    fn sub(&self, o: &Poly) -> Poly {
        let mut p = *self;
        for i in 0..20 {
            p.0[i] -= o.0[i];
        }
        p
    }

    fn scale(&self, s: f64) -> Poly {
        let mut p = *self;
        for v in p.0.iter_mut() {
            *v *= s;
        }
        p
    }

    /// Product; terms above degree 3 must not occur (they don't for the products used).
    fn mul(&self, o: &Poly) -> Poly {
        let mut p = Poly::zero();
        for (i, &a) in self.0.iter().enumerate() {
            if a == 0.0 {
                continue;
            }
            for (j, &b) in o.0.iter().enumerate() {
                if b == 0.0 {
                    continue;
                }
                let (ea, eb) = (MONOS[i], MONOS[j]);
                let e = (ea.0 + eb.0, ea.1 + eb.1, ea.2 + eb.2);
                if e.0 + e.1 + e.2 > 3 {
                    continue;
                }
                p.0[mono_index(e)] += a * b;
            }
        }
        p
    }
}

/// Polynomial in one variable, coefficients from the constant term up.
fn upoly_mul(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut r = vec![0.0; a.len() + b.len() - 1];
    for (i, &x) in a.iter().enumerate() {
        for (j, &y) in b.iter().enumerate() {
            r[i + j] += x * y;
        }
    }
    r
}

fn upoly_add(a: &[f64], b: &[f64], sign: f64) -> Vec<f64> {
    let n = a.len().max(b.len());
    (0..n)
        .map(|i| a.get(i).copied().unwrap_or(0.0) + sign * b.get(i).copied().unwrap_or(0.0))
        .collect()
}

fn upoly_eval(p: &[f64], x: f64) -> f64 {
    p.iter().rev().fold(0.0, |acc, &c| acc * x + c)
}

/// Real roots of a polynomial (coefficients from the constant term up): companion-matrix
/// eigenvalues, polished with Newton steps.
fn real_roots(p: &[f64]) -> Vec<f64> {
    let mut deg = p.len() - 1;
    let scale = p.iter().fold(0.0f64, |m, &v| m.max(v.abs()));
    if scale == 0.0 {
        return Vec::new();
    }
    while deg > 0 && p[deg].abs() <= 1e-14 * scale {
        deg -= 1;
    }
    if deg == 0 {
        return Vec::new();
    }
    let lead = p[deg];
    let mut c = DMatrix::<f64>::zeros(deg, deg);
    for i in 0..deg {
        c[(0, i)] = -p[deg - 1 - i] / lead;
        if i + 1 < deg {
            c[(i + 1, i)] = 1.0;
        }
    }
    let ev = c.complex_eigenvalues();
    let dp: Vec<f64> = (1..=deg).map(|i| i as f64 * p[i]).collect();
    let mut out = Vec::new();
    for z in ev.iter() {
        let tol = 1e-6 * (1.0 + z.re.abs());
        if z.im.abs() > tol {
            continue;
        }
        let mut x = z.re;
        for _ in 0..3 {
            let d = upoly_eval(&dp, x);
            if d == 0.0 {
                break;
            }
            let nx = x - upoly_eval(&p[..=deg], x) / d;
            if !nx.is_finite() {
                break;
            }
            x = nx;
        }
        out.push(x);
    }
    out
}

/// Essential matrices consistent with five correspondences of normalized points (x2^T E x1 = 0).
pub fn five_point(p1: &[[f64; 2]], p2: &[[f64; 2]]) -> Vec<M3> {
    // Null space of the 5x9 epipolar constraint matrix (padded to 9x9 for a full V).
    let mut q = SMatrix::<f64, 9, 9>::zeros();
    for i in 0..5 {
        let (x1, y1, x2, y2) = (p1[i][0], p1[i][1], p2[i][0], p2[i][1]);
        let row = [x2 * x1, x2 * y1, x2, y2 * x1, y2 * y1, y2, x1, y1, 1.0];
        for (j, v) in row.iter().enumerate() {
            q[(i, j)] = *v;
        }
    }
    let svd = q.svd(false, true);
    let vt = svd.v_t.unwrap();
    // basis vectors: the right singular vectors of the 4 smallest (zero) singular values
    let basis: Vec<[f64; 9]> = (5..9)
        .map(|r| std::array::from_fn(|j| vt[(r, j)]))
        .collect();
    let (bx, by, bz, bw) = (&basis[0], &basis[1], &basis[2], &basis[3]);
    let e: Vec<Poly> = (0..9)
        .map(|j| Poly::linear(bx[j], by[j], bz[j], bw[j]))
        .collect();
    let at = |r: usize, c: usize| &e[3 * r + c];
    // det(E) = 0
    let det = at(0, 0)
        .mul(&at(1, 1).mul(at(2, 2)).sub(&at(1, 2).mul(at(2, 1))))
        .sub(&at(0, 1).mul(&at(1, 0).mul(at(2, 2)).sub(&at(1, 2).mul(at(2, 0)))))
        .add(&at(0, 2).mul(&at(1, 0).mul(at(2, 1)).sub(&at(1, 1).mul(at(2, 0)))));
    // 2 E E^T E - tr(E E^T) E = 0
    let mut eet = [[Poly::zero(); 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let mut s = Poly::zero();
            for k in 0..3 {
                s = s.add(&at(i, k).mul(at(j, k)));
            }
            eet[i][j] = s;
        }
    }
    let tr = eet[0][0].add(&eet[1][1]).add(&eet[2][2]);
    let mut rows: Vec<Poly> = vec![det];
    for i in 0..3 {
        for j in 0..3 {
            let mut s = Poly::zero();
            for k in 0..3 {
                s = s.add(&eet[i][k].mul(at(k, j)));
            }
            rows.push(s.scale(2.0).sub(&tr.mul(at(i, j)).scale(0.5).scale(2.0)));
        }
    }
    // Gauss-Jordan on the 10x20 coefficient matrix: [I | R].
    let mut a = DMatrix::<f64>::zeros(10, 20);
    for (r, p) in rows.iter().enumerate() {
        for c in 0..20 {
            a[(r, c)] = p.0[c];
        }
    }
    let lead = a.columns(0, 10).into_owned();
    let Some(inv) = lead.try_inverse() else {
        return Vec::new();
    };
    let red = inv * a.columns(10, 10);
    // Columns of `red`: xz², xz, x, yz², yz, y, z³, z², z, 1.
    // Row r reads lead_r + sum_c red[r][c] m_c = 0.
    let group = |r: usize, cols: [usize; 3]| -> Vec<f64> {
        // the coefficient of x (or y) as a polynomial in z: c0 + c1 z + c2 z^2
        vec![red[(r, cols[2])], red[(r, cols[1])], red[(r, cols[0])]]
    };
    let one = |r: usize| -> Vec<f64> { vec![red[(r, 9)], red[(r, 8)], red[(r, 7)], red[(r, 6)]] };
    let z = [0.0, 1.0];
    // <a> - z <b>
    let row = |ra: usize, rb: usize| -> [Vec<f64>; 3] {
        let gx = [0, 1, 2];
        let gy = [3, 4, 5];
        [
            upoly_add(&group(ra, gx), &upoly_mul(&z, &group(rb, gx)), -1.0),
            upoly_add(&group(ra, gy), &upoly_mul(&z, &group(rb, gy)), -1.0),
            upoly_add(&one(ra), &upoly_mul(&z, &one(rb)), -1.0),
        ]
    };
    let k = row(4, 5);
    let l = row(6, 7);
    let m = row(8, 9);
    let b = [&k, &l, &m];
    let det3 = {
        let minor = |r1: &[Vec<f64>; 3], r2: &[Vec<f64>; 3], i: usize, j: usize| {
            upoly_add(&upoly_mul(&r1[i], &r2[j]), &upoly_mul(&r1[j], &r2[i]), -1.0)
        };
        let t0 = upoly_mul(&b[0][0], &minor(b[1], b[2], 1, 2));
        let t1 = upoly_mul(&b[0][1], &minor(b[1], b[2], 0, 2));
        let t2 = upoly_mul(&b[0][2], &minor(b[1], b[2], 0, 1));
        upoly_add(&upoly_add(&t0, &t1, -1.0), &t2, 1.0)
    };
    let mut out = Vec::new();
    for zr in real_roots(&det3) {
        let bm: Vec<[f64; 3]> = b
            .iter()
            .map(|r| {
                [
                    upoly_eval(&r[0], zr),
                    upoly_eval(&r[1], zr),
                    upoly_eval(&r[2], zr),
                ]
            })
            .collect();
        // [x, y, 1] spans the null space of B(z): the largest cross product of two rows
        let rv = |i: usize| V3::new(bm[i][0], bm[i][1], bm[i][2]);
        let cands = [
            rv(0).cross(&rv(1)),
            rv(0).cross(&rv(2)),
            rv(1).cross(&rv(2)),
        ];
        let v = cands
            .iter()
            .max_by(|a, b| a.norm().total_cmp(&b.norm()))
            .unwrap();
        if v[2].abs() < 1e-14 * v.norm() || !v.norm().is_finite() {
            continue;
        }
        let (xr, yr) = (v[0] / v[2], v[1] / v[2]);
        let ev: Vec<f64> = (0..9)
            .map(|j| xr * bx[j] + yr * by[j] + zr * bz[j] + bw[j])
            .collect();
        let em = M3::from_row_slice(&ev);
        let n = em.norm();
        if n > 0.0 && n.is_finite() {
            out.push(em / n);
        }
    }
    out
}

/// Squared Sampson error of a correspondence for E (OpenCV's EMEstimatorCallback).
fn sampson2(e: &M3, a: [f64; 2], b: [f64; 2]) -> f64 {
    let x1 = V3::new(a[0], a[1], 1.0);
    let x2 = V3::new(b[0], b[1], 1.0);
    let ex1 = e * x1;
    let etx2 = e.transpose() * x2;
    let v = x2.dot(&ex1);
    let d = ex1[0] * ex1[0] + ex1[1] * ex1[1] + etx2[0] * etx2[0] + etx2[1] * etx2[1];
    v * v / d
}

/// OpenCV's RANSACUpdateNumIters.
fn update_iters(p: f64, ep: f64, model_points: i32, max_iters: usize) -> usize {
    let num = (1.0 - p).max(f64::MIN_POSITIVE).ln();
    let denom = 1.0 - (1.0 - ep).powi(model_points);
    if denom < f64::MIN_POSITIVE {
        return 0;
    }
    let denom = denom.ln();
    if denom >= 0.0 || -num >= max_iters as f64 * (-denom) {
        max_iters
    } else {
        (num / denom).round() as usize
    }
}

/// cv2.findEssentialMat(p1, p2, I, RANSAC, prob, threshold): (E, inlier mask).
pub fn find_essential(
    p1: &[[f64; 2]],
    p2: &[[f64; 2]],
    prob: f64,
    thr: f64,
    rng: &mut Rng,
) -> Option<(M3, Vec<bool>)> {
    let n = p1.len();
    if n < 5 {
        return None;
    }
    let max_iters = 1000usize;
    let t2 = thr * thr;
    let mut niters = max_iters;
    let mut best: Option<(M3, Vec<bool>, usize)> = None;
    let mut idx = Vec::new();
    let mut it = 0;
    while it < niters {
        it += 1;
        rng.subset(n, 5, &mut idx);
        let a: Vec<[f64; 2]> = idx.iter().map(|&i| p1[i]).collect();
        let b: Vec<[f64; 2]> = idx.iter().map(|&i| p2[i]).collect();
        for e in five_point(&a, &b) {
            let mask: Vec<bool> = (0..n).map(|i| sampson2(&e, p1[i], p2[i]) <= t2).collect();
            let good = mask.iter().filter(|&&m| m).count();
            let cur = best.as_ref().map_or(0, |b| b.2);
            if good > cur.max(4) {
                niters = update_iters(prob, (n - good) as f64 / n as f64, 5, niters);
                best = Some((e, mask, good));
            }
        }
    }
    best.map(|(e, m, _)| (e, m))
}

/// cv2.recoverPose(E, p1, p2, I, mask): (inliers, R, t, mask).
pub fn recover_pose(
    e: &M3,
    p1: &[[f64; 2]],
    p2: &[[f64; 2]],
    mask: &[bool],
) -> (usize, M3, V3, Vec<bool>) {
    let svd = e.svd(true, true);
    let (mut u, mut vt) = (svd.u.unwrap(), svd.v_t.unwrap());
    if u.determinant() < 0.0 {
        u = -u;
    }
    if vt.determinant() < 0.0 {
        vt = -vt;
    }
    let w = M3::new(0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    let r1 = u * w * vt;
    let r2 = u * w.transpose() * vt;
    let t = V3::new(u[(0, 2)], u[(1, 2)], u[(2, 2)]);
    let dist = 50.0;
    let p0 = SMatrix::<f64, 3, 4>::new(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    let test = |r: &M3, t: &V3| -> Vec<bool> {
        let mut p = SMatrix::<f64, 3, 4>::zeros();
        p.fixed_view_mut::<3, 3>(0, 0).copy_from(r);
        p.fixed_view_mut::<3, 1>(0, 3).copy_from(t);
        (0..p1.len())
            .map(|i| {
                if !mask[i] {
                    return false;
                }
                let q = triangulate_dlt(&p0, &p, p1[i], p2[i]);
                if !(q[2] * q[3] > 0.0) {
                    return false;
                }
                let x = V3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]);
                if !(x[2] < dist) {
                    return false;
                }
                let x2 = r * x + t;
                x2[2] > 0.0 && x2[2] < dist
            })
            .collect()
    };
    let opts = [(r1, t), (r2, t), (r1, -t), (r2, -t)];
    let masks: Vec<Vec<bool>> = opts.iter().map(|(r, t)| test(r, t)).collect();
    let good: Vec<usize> = masks
        .iter()
        .map(|m| m.iter().filter(|&&b| b).count())
        .collect();
    let pick = if good[0] >= good[1] && good[0] >= good[2] && good[0] >= good[3] {
        0
    } else if good[1] >= good[0] && good[1] >= good[2] && good[1] >= good[3] {
        1
    } else if good[2] >= good[0] && good[2] >= good[1] && good[2] >= good[3] {
        2
    } else {
        3
    };
    (good[pick], opts[pick].0, opts[pick].1, masks[pick].clone())
}

// ---- EPnP (OpenCV's epnp.cpp) ------------------------------------------------------------

struct Epnp {
    alphas: Vec<[f64; 4]>,
    pws: Vec<V3>,
    us: Vec<[f64; 2]>,
    cws: [V3; 4],
    f: f64,
    cx: f64,
    cy: f64,
}

impl Epnp {
    fn new(pws: &[V3], us: &[[f64; 2]], f: f64, cx: f64, cy: f64) -> Epnp {
        let n = pws.len();
        // control points: centroid plus the principal directions
        let c0 = pws.iter().fold(V3::zeros(), |a, p| a + p) / n as f64;
        let mut m = M3::zeros();
        for p in pws {
            let d = p - c0;
            m += d * d.transpose();
        }
        let svd = m.svd(true, false);
        let (uc, dc) = (svd.u.unwrap(), svd.singular_values);
        let mut cws = [c0; 4];
        for i in 1..4 {
            let k = (dc[i - 1] / n as f64).sqrt();
            cws[i] = c0 + uc.column(i - 1) * k;
        }
        let mut cc = M3::zeros();
        for i in 0..3 {
            for j in 1..4 {
                cc[(i, j - 1)] = cws[j][i] - cws[0][i];
            }
        }
        let cci = cc.try_inverse().unwrap_or_else(M3::zeros);
        let alphas = pws
            .iter()
            .map(|p| {
                let a = cci * (p - cws[0]);
                [1.0 - a[0] - a[1] - a[2], a[0], a[1], a[2]]
            })
            .collect();
        Epnp {
            alphas,
            pws: pws.to_vec(),
            us: us.to_vec(),
            cws,
            f,
            cx,
            cy,
        }
    }

    fn solve(&self) -> (M3, V3) {
        let n = self.pws.len();
        let mut mtm = SMatrix::<f64, 12, 12>::zeros();
        for i in 0..n {
            let a = &self.alphas[i];
            let (u, v) = (self.us[i][0], self.us[i][1]);
            let mut m1 = [0.0; 12];
            let mut m2 = [0.0; 12];
            for j in 0..4 {
                m1[3 * j] = a[j] * self.f;
                m1[3 * j + 2] = a[j] * (self.cx - u);
                m2[3 * j + 1] = a[j] * self.f;
                m2[3 * j + 2] = a[j] * (self.cy - v);
            }
            for r in 0..12 {
                for c in 0..12 {
                    mtm[(r, c)] += m1[r] * m1[c] + m2[r] * m2[c];
                }
            }
        }
        let svd = mtm.svd(true, false);
        let u = svd.u.unwrap();
        // ut rows 11, 10, 9, 8 = eigenvectors of the 4 smallest eigenvalues
        let ut = |k: usize| -> [f64; 12] { std::array::from_fn(|j| u[(j, k)]) };
        let vs = [ut(11), ut(10), ut(9), ut(8)];
        let pairs = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
        let mut l = SMatrix::<f64, 6, 10>::zeros();
        let mut rho = [0.0; 6];
        for (i, &(a, b)) in pairs.iter().enumerate() {
            let dv: Vec<V3> = vs
                .iter()
                .map(|v| {
                    V3::new(
                        v[3 * a] - v[3 * b],
                        v[3 * a + 1] - v[3 * b + 1],
                        v[3 * a + 2] - v[3 * b + 2],
                    )
                })
                .collect();
            let row = [
                dv[0].dot(&dv[0]),
                2.0 * dv[0].dot(&dv[1]),
                dv[1].dot(&dv[1]),
                2.0 * dv[0].dot(&dv[2]),
                2.0 * dv[1].dot(&dv[2]),
                dv[2].dot(&dv[2]),
                2.0 * dv[0].dot(&dv[3]),
                2.0 * dv[1].dot(&dv[3]),
                2.0 * dv[2].dot(&dv[3]),
                dv[3].dot(&dv[3]),
            ];
            for (c, v) in row.iter().enumerate() {
                l[(i, c)] = *v;
            }
            rho[i] = (self.cws[a] - self.cws[b]).norm_squared();
        }
        let rho_v = SMatrix::<f64, 6, 1>::from_column_slice(&rho);
        let lsq = |cols: &[usize]| -> Vec<f64> {
            let mut a = DMatrix::<f64>::zeros(6, cols.len());
            for (j, &c) in cols.iter().enumerate() {
                for i in 0..6 {
                    a[(i, j)] = l[(i, c)];
                }
            }
            let svd = a.svd(true, true);
            let b = DMatrix::from_column_slice(6, 1, rho_v.as_slice());
            match svd.solve(&b, 1e-12) {
                Ok(x) => x.iter().copied().collect(),
                Err(_) => vec![0.0; cols.len()],
            }
        };
        let mut sols: Vec<([f64; 4], f64, M3, V3)> = Vec::new();
        // approx 1
        let b4 = lsq(&[0, 1, 3, 6]);
        let mut be = [0.0; 4];
        if b4[0] < 0.0 {
            be[0] = (-b4[0]).sqrt();
            for i in 1..4 {
                be[i] = -b4[i] / be[0];
            }
        } else {
            be[0] = b4[0].sqrt();
            for i in 1..4 {
                be[i] = b4[i] / be[0];
            }
        }
        sols.push(self.refine(&l, &rho, &vs, be));
        // approx 2
        let b3 = lsq(&[0, 1, 2]);
        let mut be = [0.0; 4];
        if b3[0] < 0.0 {
            be[0] = (-b3[0]).sqrt();
            be[1] = if b3[2] < 0.0 { (-b3[2]).sqrt() } else { 0.0 };
        } else {
            be[0] = b3[0].sqrt();
            be[1] = if b3[2] > 0.0 { b3[2].sqrt() } else { 0.0 };
        }
        if b3[1] < 0.0 {
            be[0] = -be[0];
        }
        sols.push(self.refine(&l, &rho, &vs, be));
        // approx 3
        let b5 = lsq(&[0, 1, 2, 3, 4]);
        let mut be = [0.0; 4];
        if b5[0] < 0.0 {
            be[0] = (-b5[0]).sqrt();
            be[1] = if b5[2] < 0.0 { (-b5[2]).sqrt() } else { 0.0 };
        } else {
            be[0] = b5[0].sqrt();
            be[1] = if b5[2] > 0.0 { b5[2].sqrt() } else { 0.0 };
        }
        if b5[1] < 0.0 {
            be[0] = -be[0];
        }
        be[2] = b5[3] / be[0];
        sols.push(self.refine(&l, &rho, &vs, be));
        let mut best = 0;
        for i in 1..3 {
            if sols[i].1 < sols[best].1 {
                best = i;
            }
        }
        (sols[best].2, sols[best].3)
    }

    fn refine(
        &self,
        l: &SMatrix<f64, 6, 10>,
        rho: &[f64; 6],
        vs: &[[f64; 12]; 4],
        mut b: [f64; 4],
    ) -> ([f64; 4], f64, M3, V3) {
        for _ in 0..5 {
            let mut a = SMatrix::<f64, 6, 4>::zeros();
            let mut r = SMatrix::<f64, 6, 1>::zeros();
            for i in 0..6 {
                let q: Vec<f64> = (0..10).map(|c| l[(i, c)]).collect();
                a[(i, 0)] = 2.0 * q[0] * b[0] + q[1] * b[1] + q[3] * b[2] + q[6] * b[3];
                a[(i, 1)] = q[1] * b[0] + 2.0 * q[2] * b[1] + q[4] * b[2] + q[7] * b[3];
                a[(i, 2)] = q[3] * b[0] + q[4] * b[1] + 2.0 * q[5] * b[2] + q[8] * b[3];
                a[(i, 3)] = q[6] * b[0] + q[7] * b[1] + q[8] * b[2] + 2.0 * q[9] * b[3];
                r[i] = rho[i]
                    - (q[0] * b[0] * b[0]
                        + q[1] * b[0] * b[1]
                        + q[2] * b[1] * b[1]
                        + q[3] * b[0] * b[2]
                        + q[4] * b[1] * b[2]
                        + q[5] * b[2] * b[2]
                        + q[6] * b[0] * b[3]
                        + q[7] * b[1] * b[3]
                        + q[8] * b[2] * b[3]
                        + q[9] * b[3] * b[3]);
            }
            let qr = a.qr();
            let qtb = qr.q().transpose() * r;
            let rr = qr.r();
            let mut x = [0.0; 4];
            let mut ok = true;
            for i in (0..4).rev() {
                let mut s = qtb[i];
                for j in i + 1..4 {
                    s -= rr[(i, j)] * x[j];
                }
                if rr[(i, i)].abs() < 1e-300 {
                    ok = false;
                    break;
                }
                x[i] = s / rr[(i, i)];
            }
            if !ok {
                break;
            }
            for i in 0..4 {
                b[i] += x[i];
            }
        }
        let (r, t) = self.r_and_t(vs, &b);
        let err = self.reproj_error(&r, &t);
        (b, err, r, t)
    }

    fn r_and_t(&self, vs: &[[f64; 12]; 4], b: &[f64; 4]) -> (M3, V3) {
        let mut ccs = [V3::zeros(); 4];
        for (i, c) in ccs.iter_mut().enumerate() {
            for j in 0..4 {
                *c += V3::new(vs[j][3 * i], vs[j][3 * i + 1], vs[j][3 * i + 2]) * b[j];
            }
        }
        let mut pcs: Vec<V3> = self
            .alphas
            .iter()
            .map(|a| ccs[0] * a[0] + ccs[1] * a[1] + ccs[2] * a[2] + ccs[3] * a[3])
            .collect();
        if pcs[0][2] < 0.0 {
            for p in pcs.iter_mut() {
                *p = -*p;
            }
        }
        let n = pcs.len() as f64;
        let pc0 = pcs.iter().fold(V3::zeros(), |a, p| a + p) / n;
        let pw0 = self.pws.iter().fold(V3::zeros(), |a, p| a + p) / n;
        let mut abt = M3::zeros();
        for (pc, pw) in pcs.iter().zip(&self.pws) {
            abt += (pc - pc0) * (pw - pw0).transpose();
        }
        let svd = abt.svd(true, true);
        let mut r = svd.u.unwrap() * svd.v_t.unwrap();
        if r.determinant() < 0.0 {
            for j in 0..3 {
                r[(2, j)] = -r[(2, j)];
            }
        }
        let t = pc0 - r * pw0;
        (r, t)
    }

    fn reproj_error(&self, r: &M3, t: &V3) -> f64 {
        let mut s = 0.0;
        for (p, u) in self.pws.iter().zip(&self.us) {
            let c = r * p + t;
            let iz = 1.0 / c[2];
            let ue = self.cx + self.f * c[0] * iz;
            let ve = self.cy + self.f * c[1] * iz;
            s += ((u[0] - ue).powi(2) + (u[1] - ve).powi(2)).sqrt();
        }
        s / self.pws.len() as f64
    }
}

/// solvePnP with EPnP: undistorted pixels, then EPnP with the pinhole part of K.
pub fn epnp(obj: &[V3], img: &[[f64; 2]], k: &Intr) -> (M3, V3) {
    let und: Vec<[f64; 2]> = img
        .iter()
        .map(|&p| {
            let n = undistort(p, k);
            [n[0] * k.f + k.cx, n[1] * k.f + k.cy]
        })
        .collect();
    Epnp::new(obj, &und, k.f, k.cx, k.cy).solve()
}

fn reproj_err2(r: &M3, t: &V3, k: &Intr, x: &V3, uv: [f64; 2]) -> f64 {
    let c = r * x + t;
    // projectPoints divides by z as is
    let iz = if c[2] != 0.0 { 1.0 / c[2] } else { 1.0 };
    let (px, py) = (c[0] * iz, c[1] * iz);
    let r2 = px * px + py * py;
    let d = 1.0 + k.k1 * r2 + k.k2 * r2 * r2;
    let (u, v) = (k.f * px * d + k.cx, k.f * py * d + k.cy);
    (u - uv[0]).powi(2) + (v - uv[1]).powi(2)
}

/// cv2.solvePnPRansac(obj, img, K, dist, reprojectionError=thr, iterationsCount=iters,
/// confidence=conf, flags=SOLVEPNP_EPNP): (R, t, inliers).
pub fn solve_pnp_ransac(
    obj: &[V3],
    img: &[[f64; 2]],
    k: &Intr,
    thr: f64,
    iters: usize,
    conf: f64,
    rng: &mut Rng,
) -> Option<(M3, V3, Vec<usize>)> {
    let n = obj.len();
    let mp = 5;
    if n < mp {
        return None;
    }
    let t2 = thr * thr;
    let mut niters = iters;
    let mut best: Option<(M3, V3, Vec<bool>, usize)> = None;
    let mut idx = Vec::new();
    let mut it = 0;
    while it < niters {
        it += 1;
        rng.subset(n, mp, &mut idx);
        let o: Vec<V3> = idx.iter().map(|&i| obj[i]).collect();
        let p: Vec<[f64; 2]> = idx.iter().map(|&i| img[i]).collect();
        let (r, t) = epnp(&o, &p, k);
        if !r.iter().all(|v| v.is_finite()) || !t.iter().all(|v| v.is_finite()) {
            continue;
        }
        let mask: Vec<bool> = (0..n)
            .map(|i| reproj_err2(&r, &t, k, &obj[i], img[i]) <= t2)
            .collect();
        let good = mask.iter().filter(|&&m| m).count();
        let cur = best.as_ref().map_or(0, |b| b.3);
        if good > cur.max(mp - 1) {
            niters = update_iters(conf, (n - good) as f64 / n as f64, mp as i32, niters);
            best = Some((r, t, mask, good));
        }
    }
    let (_, _, mask, _) = best?;
    let inl: Vec<usize> = (0..n).filter(|&i| mask[i]).collect();
    // refit on all inliers with EPnP
    let o: Vec<V3> = inl.iter().map(|&i| obj[i]).collect();
    let p: Vec<[f64; 2]> = inl.iter().map(|&i| img[i]).collect();
    let (r, t) = epnp(&o, &p, k);
    Some((r, t, inl))
}

/// cv2.solvePnPRefineLM: Levenberg-Marquardt on the reprojection error over (rvec, t).
pub fn refine_pnp_lm(obj: &[V3], img: &[[f64; 2]], k: &Intr, r0: &M3, t0: &V3) -> (M3, V3) {
    let n = obj.len();
    let mut x = [0.0f64; 6];
    let rv = to_rvec(r0);
    x[..3].copy_from_slice(rv.as_slice());
    x[3..].copy_from_slice(t0.as_slice());
    let res = |x: &[f64; 6]| -> Vec<f64> {
        let r = rodrigues(&V3::new(x[0], x[1], x[2]));
        let t = V3::new(x[3], x[4], x[5]);
        let mut out = Vec::with_capacity(2 * n);
        for (p, uv) in obj.iter().zip(img) {
            let c = r * p + t;
            let iz = if c[2] != 0.0 { 1.0 / c[2] } else { 1.0 };
            let (px, py) = (c[0] * iz, c[1] * iz);
            let r2 = px * px + py * py;
            let d = 1.0 + k.k1 * r2 + k.k2 * r2 * r2;
            out.push(k.f * px * d + k.cx - uv[0]);
            out.push(k.f * py * d + k.cy - uv[1]);
        }
        out
    };
    let cost = |r: &[f64]| r.iter().map(|v| v * v).sum::<f64>();
    let mut r = res(&x);
    let mut c = cost(&r);
    let mut lambda = 1e-3;
    for _ in 0..20 {
        // forward-difference Jacobian
        let mut j = vec![[0.0; 6]; 2 * n];
        for p in 0..6 {
            let h = 1e-7 * x[p].abs().max(1e-3);
            let mut xp = x;
            xp[p] += h;
            let rp = res(&xp);
            for i in 0..2 * n {
                j[i][p] = (rp[i] - r[i]) / h;
            }
        }
        let mut jtj = SMatrix::<f64, 6, 6>::zeros();
        let mut jtr = SMatrix::<f64, 6, 1>::zeros();
        for i in 0..2 * n {
            for a in 0..6 {
                jtr[a] += j[i][a] * r[i];
                for b in 0..6 {
                    jtj[(a, b)] += j[i][a] * j[i][b];
                }
            }
        }
        let mut improved = false;
        for _ in 0..10 {
            let mut a = jtj;
            for d in 0..6 {
                a[(d, d)] *= 1.0 + lambda;
            }
            let Some(step) = a.cholesky().map(|ch| ch.solve(&(-jtr))) else {
                lambda *= 10.0;
                continue;
            };
            let mut xn = x;
            for d in 0..6 {
                xn[d] += step[d];
            }
            let rn = res(&xn);
            let cn = cost(&rn);
            if cn < c {
                let rel = (c - cn) / c.max(1e-300);
                x = xn;
                r = rn;
                c = cn;
                lambda = (lambda / 10.0).max(1e-12);
                improved = true;
                if rel < f32::EPSILON as f64 || step.norm() < f32::EPSILON as f64 {
                    return (
                        rodrigues(&V3::new(x[0], x[1], x[2])),
                        V3::new(x[3], x[4], x[5]),
                    );
                }
                break;
            }
            lambda *= 10.0;
        }
        if !improved {
            break;
        }
    }
    (
        rodrigues(&V3::new(x[0], x[1], x[2])),
        V3::new(x[3], x[4], x[5]),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene(rng: &mut Rng, n: usize) -> (Vec<V3>, M3, V3) {
        let mut pts = Vec::new();
        for _ in 0..n {
            let u = |r: &mut Rng| (r.next_u64() % 10000) as f64 / 10000.0 - 0.5;
            pts.push(V3::new(u(rng), u(rng), 4.0 + u(rng)));
        }
        let r = rodrigues(&V3::new(0.05, 0.3, -0.02));
        let t = V3::new(-1.0, 0.1, 0.2);
        (pts, r, t)
    }

    #[test]
    fn rvec_roundtrip() {
        for v in [
            V3::new(0.1, -0.2, 0.3),
            V3::new(3.0, 0.1, 0.0),
            V3::new(0.0, 0.0, 0.0),
        ] {
            let r = rodrigues(&v);
            assert!((to_rvec(&r) - v).norm() < 1e-9, "{v:?}");
        }
    }

    #[test]
    fn five_point_finds_e() {
        let mut rng = Rng::new(7);
        let (pts, r, t) = scene(&mut rng, 5);
        let p1: Vec<[f64; 2]> = pts.iter().map(|p| [p[0] / p[2], p[1] / p[2]]).collect();
        let p2: Vec<[f64; 2]> = pts
            .iter()
            .map(|p| {
                let q = r * p + t;
                [q[0] / q[2], q[1] / q[2]]
            })
            .collect();
        let tx = M3::new(0.0, -t[2], t[1], t[2], 0.0, -t[0], -t[1], t[0], 0.0);
        let e_true = tx * r;
        let e_true = e_true / e_true.norm();
        let es = five_point(&p1, &p2);
        assert!(!es.is_empty());
        let best = es
            .iter()
            .map(|e| (e - e_true).norm().min((e + e_true).norm()))
            .fold(f64::INFINITY, f64::min);
        assert!(best < 1e-6, "best {best}, {} solutions", es.len());
    }

    #[test]
    fn essential_ransac_and_pose() {
        let mut rng = Rng::new(3);
        let (pts, r, t) = scene(&mut rng, 60);
        let p1: Vec<[f64; 2]> = pts.iter().map(|p| [p[0] / p[2], p[1] / p[2]]).collect();
        let mut p2: Vec<[f64; 2]> = pts
            .iter()
            .map(|p| {
                let q = r * p + t;
                [q[0] / q[2], q[1] / q[2]]
            })
            .collect();
        for k in 0..10 {
            p2[k][0] += 0.05; // outliers
        }
        let (e, mask) = find_essential(&p1, &p2, 0.999, 1e-3, &mut rng).unwrap();
        assert!(mask[10..].iter().all(|&m| m) && !mask[..10].iter().any(|&m| m));
        let (n, rr, tt, _m) = recover_pose(&e, &p1, &p2, &mask);
        assert_eq!(n, 50);
        assert!((rr - r).norm() < 1e-6);
        assert!((tt - t / t.norm()).norm() < 1e-6);
    }

    #[test]
    fn pnp() {
        let mut rng = Rng::new(5);
        let (pts, r, t) = scene(&mut rng, 40);
        let k = Intr {
            f: 800.0,
            cx: 320.0,
            cy: 240.0,
            k1: -0.05,
            k2: 0.01,
        };
        let mut img: Vec<[f64; 2]> = pts.iter().map(|p| project(p, &r, &t, &k).0).collect();
        img[0][0] += 30.0;
        let (r1, t1, inl) = solve_pnp_ransac(&pts, &img, &k, 4.0, 500, 0.999, &mut rng).unwrap();
        assert_eq!(inl.len(), 39);
        let (r2, t2) = refine_pnp_lm(
            &inl.iter().map(|&i| pts[i]).collect::<Vec<_>>(),
            &inl.iter().map(|&i| img[i]).collect::<Vec<_>>(),
            &k,
            &r1,
            &t1,
        );
        assert!(
            (r2 - r).norm() < 1e-6 && (t2 - t).norm() < 1e-6,
            "{} {}",
            (r2 - r).norm(),
            (t2 - t).norm()
        );
    }

    #[test]
    fn undistort_inverts_project() {
        let k = Intr {
            f: 900.0,
            cx: 500.0,
            cy: 300.0,
            k1: -0.08,
            k2: 0.02,
        };
        let p = V3::new(0.3, -0.2, 2.0);
        let (uv, _) = project(&p, &M3::identity(), &V3::zeros(), &k);
        let n = undistort(uv, &k);
        assert!((n[0] - 0.15).abs() < 1e-4 && (n[1] + 0.1).abs() < 1e-4);
    }
}
