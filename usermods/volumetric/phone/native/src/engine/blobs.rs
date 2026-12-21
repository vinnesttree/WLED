//! Per-frame blob detection (walk/blobs.py: detect_blobs), without OpenCV.
//!
//! The same steps as the Python version: the local background is removed with a wide
//! Gaussian blur (sigma 7), the difference is blurred a little (sigma 1), peaks above a
//! robust noise threshold are found (7x7 local maxima, one per plateau), and each peak's
//! core centroid, flux, sharpness and saturation are measured.
//!
//! The blurs are OpenCV's: the same float32 kernels (`getGaussianKernel`), a separable
//! filter with BORDER_REFLECT_101, row pass then column pass, summing the taps in order.
//! The inner loops run over pixels so that they vectorise (wasm simd128).

use super::stats::lerp;

pub const BG_SIGMA: f64 = 7.0;
pub const K_SIGMA: f64 = 6.0;
pub const FLOOR: f64 = 8.0;
pub const MAX_BLOBS: usize = 3000;
const FLUX_R: i64 = 2;
const R: i64 = 4;
const NMS: usize = 3;

/// Blob columns, as walk/blobs.py.
pub const X: usize = 0;
pub const Y: usize = 1;
pub const FLUX: usize = 2;
pub const SHARP: usize = 4;
pub const SAT: usize = 5;
pub const NCOL: usize = 6;

/// OpenCV's getGaussianKernel(ksize, sigma, CV_32F) with the ksize GaussianBlur picks for a
/// float image: round(sigma * 8 + 1) | 1.
fn gaussian_kernel(sigma: f64) -> Vec<f32> {
    let n = (((sigma * 4.0 * 2.0 + 1.0).round() as i64) | 1) as usize;
    let scale2x = -0.5 / (sigma * sigma);
    let mut k = vec![0f32; n];
    let mut sum = 0f64;
    for (i, v) in k.iter_mut().enumerate() {
        let x = i as f64 - (n as f64 - 1.0) * 0.5;
        *v = (scale2x * x * x).exp() as f32;
        sum += *v as f64;
    }
    let s = 1.0 / sum;
    for v in k.iter_mut() {
        *v = (*v as f64 * s) as f32;
    }
    k
}

/// BORDER_REFLECT_101 index.
#[inline]
fn reflect101(i: i64, n: i64) -> usize {
    if n == 1 {
        return 0;
    }
    let mut i = i;
    loop {
        if i < 0 {
            i = -i;
        } else if i >= n {
            i = 2 * n - 2 - i;
        } else {
            return i as usize;
        }
    }
}

/// Buffers reused from frame to frame (a 1080p frame needs ~40 MB of them).
#[derive(Default)]
pub struct Scratch {
    a: Vec<f32>,
    b: Vec<f32>,
    tmp: Vec<f32>,
    pad: Vec<f32>,
    lab: Vec<u32>,
}

/// out = c * a
#[inline(always)]
fn mul_into(out: &mut [f32], a: &[f32], c: f32) {
    let n = out.len();
    let a = &a[..n];
    let mut i = 0;
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        let cv = f32x4_splat(c);
        while i + 4 <= n {
            let v = v128_load(a.as_ptr().add(i) as *const v128);
            v128_store(out.as_mut_ptr().add(i) as *mut v128, f32x4_mul(cv, v));
            i += 4;
        }
    }
    while i < n {
        out[i] = c * a[i];
        i += 1;
    }
}

/// out += c * (a + b)
#[inline(always)]
fn add_pair(out: &mut [f32], a: &[f32], b: &[f32], c: f32) {
    let n = out.len();
    let (a, b) = (&a[..n], &b[..n]);
    let mut i = 0;
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        let cv = f32x4_splat(c);
        while i + 4 <= n {
            let va = v128_load(a.as_ptr().add(i) as *const v128);
            let vb = v128_load(b.as_ptr().add(i) as *const v128);
            let o = out.as_mut_ptr().add(i) as *mut v128;
            v128_store(o, f32x4_add(v128_load(o), f32x4_mul(cv, f32x4_add(va, vb))));
            i += 4;
        }
    }
    while i < n {
        out[i] += c * (a[i] + b[i]);
        i += 1;
    }
}

/// out = max(out, a)
#[inline(always)]
fn max_into(out: &mut [f32], a: &[f32]) {
    let n = out.len();
    let a = &a[..n];
    let mut i = 0;
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    unsafe {
        use core::arch::wasm32::*;
        while i + 4 <= n {
            let va = v128_load(a.as_ptr().add(i) as *const v128);
            let o = out.as_mut_ptr().add(i) as *mut v128;
            // pmax: b < a ? a : b, the same as f32::max for the finite values here
            v128_store(o, f32x4_pmax(v128_load(o), va));
            i += 4;
        }
    }
    while i < n {
        out[i] = out[i].max(a[i]);
        i += 1;
    }
}

/// Separable Gaussian blur of `src` (w x h) into `dst`, through `tmp`. The kernel is
/// symmetric, so each pair of taps shares one multiplication.
fn blur(
    src: &[f32],
    dst: &mut [f32],
    tmp: &mut Vec<f32>,
    pad: &mut Vec<f32>,
    w: usize,
    h: usize,
    sigma: f64,
) {
    let k = gaussian_kernel(sigma);
    let r = k.len() / 2;
    tmp.resize(w * h, 0.0);
    // Row pass.
    pad.resize(w + 2 * r, 0.0);
    for y in 0..h {
        let row = &src[y * w..(y + 1) * w];
        pad[r..r + w].copy_from_slice(row);
        for j in 0..r {
            pad[j] = row[reflect101(j as i64 - r as i64, w as i64)];
            pad[r + w + j] = row[reflect101((w + j) as i64, w as i64)];
        }
        let out = &mut tmp[y * w..(y + 1) * w];
        mul_into(out, &pad[r..], k[r]);
        for kk in 0..r {
            add_pair(out, &pad[kk..], &pad[2 * r - kk..], k[kk]);
        }
    }
    // Column pass.
    for y in 0..h {
        let out = &mut dst[y * w..(y + 1) * w];
        mul_into(out, &tmp[y * w..], k[r]);
        for kk in 0..r {
            let ya = reflect101(y as i64 + kk as i64 - r as i64, h as i64);
            let yb = reflect101(y as i64 + r as i64 - kk as i64, h as i64);
            add_pair(out, &tmp[ya * w..], &tmp[yb * w..], k[kk]);
        }
    }
}

/// 1.4826 * MAD of every 4th pixel in both directions (detection/detector.py: robust_sigma),
/// in float32 like numpy on a float32 image.
fn robust_sigma(a: &[f32], w: usize, h: usize) -> f64 {
    let mut s: Vec<f32> = Vec::with_capacity((w / 4 + 1) * (h / 4 + 1));
    for y in (0..h).step_by(4) {
        for x in (0..w).step_by(4) {
            s.push(a[y * w + x]);
        }
    }
    let med = median_f32(&mut s.clone());
    for v in s.iter_mut() {
        *v = (*v - med).abs();
    }
    (1.4826f32 * median_f32(&mut s)) as f64 // numpy: a Python float times a float32 stays float32
}

/// numpy's median of a float32 array (the mean of the two middle values in float32).
fn median_f32(v: &mut [f32]) -> f32 {
    let n = v.len();
    if n == 0 {
        return f32::NAN;
    }
    let (_, m, rest) = v.select_nth_unstable_by(n / 2, |a, b| a.total_cmp(b));
    let m = *m;
    if n % 2 == 1 {
        return m;
    }
    let _ = rest;
    let lo = v[..n / 2].iter().copied().fold(f32::NEG_INFINITY, f32::max);
    (lo + m) / 2.0
}

/// 7x7 grey dilation (max over the window, clipped at the image edges), separable; the
/// row pass reads a copy of the row padded with -inf so that its loops vectorise.
fn dilate(
    src: &[f32],
    dst: &mut [f32],
    tmp: &mut Vec<f32>,
    pad: &mut Vec<f32>,
    w: usize,
    h: usize,
    r: usize,
) {
    tmp.resize(w * h, 0.0);
    pad.resize(w + 2 * r, f32::NEG_INFINITY);
    for y in 0..h {
        pad[..r].fill(f32::NEG_INFINITY);
        pad[r + w..].fill(f32::NEG_INFINITY);
        pad[r..r + w].copy_from_slice(&src[y * w..(y + 1) * w]);
        let out = &mut tmp[y * w..(y + 1) * w];
        out.copy_from_slice(&pad[..w]);
        for kk in 1..=2 * r {
            max_into(out, &pad[kk..]);
        }
    }
    for y in 0..h {
        let a = y.saturating_sub(r);
        let b = (y + r).min(h - 1);
        let (head, rest) = dst.split_at_mut(y * w);
        let _ = head;
        let out = &mut rest[..w];
        out.copy_from_slice(&tmp[a * w..(a + 1) * w]);
        for yy in a + 1..=b {
            max_into(out, &tmp[yy * w..]);
        }
    }
}

fn find(p: &mut [u32], mut a: u32) -> u32 {
    while p[a as usize] != a {
        p[a as usize] = p[p[a as usize] as usize];
        a = p[a as usize];
    }
    a
}

/// Local maxima above `thresh`, one per plateau (8-connected components of the maxima
/// mask, at their rounded centroids), strongest first, at most `limit`: walk/blobs.py
/// fast_peaks. Only the (few) mask pixels are visited after the first scan.
fn fast_peaks(
    db: &[f32],
    dil: &[f32],
    lab: &mut Vec<u32>,
    w: usize,
    h: usize,
    thresh: f32,
    limit: usize,
) -> Vec<(i64, i64)> {
    const NONE: u32 = u32::MAX;
    // mask pixels in raster order
    let mut px: Vec<u32> = Vec::new();
    for (i, (&v, &m)) in db.iter().zip(dil).enumerate() {
        if v >= m && v > thresh {
            px.push(i as u32);
        }
    }
    if px.is_empty() {
        return Vec::new();
    }
    lab.resize(w * h, NONE);
    let mut parent: Vec<u32> = Vec::with_capacity(px.len());
    for &pi in &px {
        let i = pi as usize;
        let (x, y) = (i % w, i / w);
        let mut me = NONE;
        let nb = [
            (x > 0).then(|| i - 1),
            (x > 0 && y > 0).then(|| i - w - 1),
            (y > 0).then(|| i - w),
            (y > 0 && x + 1 < w).then(|| i - w + 1),
        ];
        for j in nb.into_iter().flatten() {
            let l = lab[j];
            if l == NONE {
                continue;
            }
            if me == NONE {
                me = find(&mut parent, l);
            } else {
                let (a, b) = (find(&mut parent, me), find(&mut parent, l));
                if a != b {
                    // keep the earlier label as the root: components are numbered by their
                    // first pixel in raster order, as OpenCV's are
                    let (lo, hi) = if a < b { (a, b) } else { (b, a) };
                    parent[hi as usize] = lo;
                    me = lo;
                }
            }
        }
        if me == NONE {
            me = parent.len() as u32;
            parent.push(me);
        }
        lab[i] = me;
    }
    let nl = parent.len();
    let mut comp = vec![u32::MAX; nl];
    let mut ncomp = 0usize;
    for l in 0..nl as u32 {
        let r = find(&mut parent, l);
        if comp[r as usize] == u32::MAX {
            comp[r as usize] = ncomp as u32;
            ncomp += 1;
        }
    }
    let mut sx = vec![0f64; ncomp];
    let mut sy = vec![0f64; ncomp];
    let mut cnt = vec![0f64; ncomp];
    for &pi in &px {
        let i = pi as usize;
        let c = comp[find(&mut parent, lab[i]) as usize] as usize;
        sx[c] += (i % w) as f64;
        sy[c] += (i / w) as f64;
        cnt[c] += 1.0;
        lab[i] = NONE; // leave the label image clear for the next frame
    }
    let mut pts: Vec<(i64, i64, f32)> = (0..ncomp)
        .map(|c| {
            let px = ((sx[c] / cnt[c]).round_ties_even() as i64).clamp(0, w as i64 - 1);
            let py = ((sy[c] / cnt[c]).round_ties_even() as i64).clamp(0, h as i64 - 1);
            (px, py, db[py as usize * w + px as usize])
        })
        .collect();
    super::stats::sort_by(&mut pts, &|a, b| a.2 > b.2);
    pts.truncate(limit);
    pts.into_iter().map(|(x, y, _)| (x, y)).collect()
}

/// Ring offsets of the 9x9 window (distance >= R - 0.5), in row-major order.
fn ring() -> Vec<(i64, i64)> {
    let mut v = Vec::new();
    for dy in -R..=R {
        for dx in -R..=R {
            if ((dx * dx + dy * dy) as f64).sqrt() >= R as f64 - 0.5 {
                v.push((dx, dy));
            }
        }
    }
    v
}

/// The blobs of one frame: (k * 6) f32 rows x, y, flux, peak, sharpness, saturated.
/// `green`: the green channel, w x h, row-major.
pub fn detect_blobs(green: &[u8], w: usize, h: usize, sc: &mut Scratch) -> Vec<f32> {
    let n = w * h;
    if n == 0 || green.len() < n {
        return Vec::new();
    }
    // Three float buffers and the label image (~33 MB at 1080p): the frame's floats become
    // the blurred difference once the background is subtracted, and the difference then
    // becomes the dilation.
    let Scratch {
        a,
        b,
        tmp,
        pad,
        lab,
    } = sc;
    a.resize(n, 0.0);
    b.resize(n, 0.0);
    for (o, &v) in a.iter_mut().zip(green) {
        *o = v as f32;
    }
    blur(a, b, tmp, pad, w, h, BG_SIGMA);
    for (o, &v) in b.iter_mut().zip(a.iter()) {
        *o = v - *o; // D = g - background
    }
    let (d, db) = (b, a);
    blur(d, db, tmp, pad, w, h, 1.0);
    let sigma = robust_sigma(db, w, h).max(0.3);
    let thresh = (K_SIGMA * sigma).max(FLOOR) as f32;
    let dil = d;
    dilate(db, dil, tmp, pad, w, h, NMS);
    let peaks = fast_peaks(db, dil, lab, w, h, thresh, MAX_BLOBS);
    measure_all(db, green, w, h, &peaks)
}

fn measure_all(db: &[f32], green: &[u8], w: usize, h: usize, peaks: &[(i64, i64)]) -> Vec<f32> {
    let ring = ring();
    let at = |x: i64, y: i64| -> f32 {
        if x < 0 || y < 0 || x >= w as i64 || y >= h as i64 {
            0.0
        } else {
            db[y as usize * w + x as usize]
        }
    };
    let mut out = Vec::with_capacity(peaks.len() * NCOL);
    let mut rv: Vec<f64> = Vec::with_capacity(ring.len());
    for &(x, y) in peaks {
        let peak = at(x, y);
        rv.clear();
        rv.extend(ring.iter().map(|&(dx, dy)| at(x + dx, y + dy) as f64));
        super::stats::sort_f64(&mut rv);
        let idx = 0.2 * (rv.len() - 1) as f64;
        let lo = idx.floor() as usize;
        let mut bg = lerp(rv[lo], rv[(lo + 1).min(rv.len() - 1)], idx - lo as f64) as f32;
        bg = bg.max(0.0).min(0.8 * peak);
        let half = bg + 0.5 * (peak - bg);
        let (mut tot, mut mx, mut my, mut area, mut flux) = (0f32, 0f64, 0f64, 0u32, 0f32);
        for dy in -R..=R {
            for dx in -R..=R {
                let v = at(x + dx, y + dy);
                if v >= half {
                    let wv = v - half;
                    tot += wv;
                    mx += wv as f64 * dx as f64;
                    my += wv as f64 * dy as f64;
                    area += 1;
                }
                if dx.abs() <= FLUX_R && dy.abs() <= FLUX_R {
                    flux += v.max(0.0);
                }
            }
        }
        let (cx, cy) = if tot > 0.0 {
            (x as f64 + mx / tot as f64, y as f64 + my / tot as f64)
        } else {
            (x as f64, y as f64)
        };
        let sharp = 1f32.min((6.0 / (area as f32).max(1.0)).sqrt());
        let mut sat = 0u8;
        for a in -1..=1i64 {
            for b in -1..=1i64 {
                let (xx, yy) = (x + b, y + a);
                if xx >= 0 && yy >= 0 && xx < w as i64 && yy < h as i64 {
                    sat = sat.max(green[yy as usize * w + xx as usize]);
                }
            }
        }
        out.extend_from_slice(&[
            cx as f32,
            cy as f32,
            flux,
            peak,
            sharp,
            if sat >= 250 { 1.0 } else { 0.0 },
        ]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kernel_sums_to_one() {
        let k = gaussian_kernel(7.0);
        assert_eq!(k.len(), 57);
        let s: f64 = k.iter().map(|&v| v as f64).sum();
        assert!((s - 1.0).abs() < 1e-6);
        assert_eq!(gaussian_kernel(1.0).len(), 9);
    }

    #[test]
    fn finds_a_point() {
        let (w, h) = (64, 48);
        let mut img = vec![10u8; w * h];
        for (dx, dy, v) in [
            (0i64, 0i64, 200u8),
            (1, 0, 120),
            (-1, 0, 120),
            (0, 1, 120),
            (0, -1, 120),
        ] {
            img[((20 + dy) as usize) * w + (30 + dx) as usize] = v;
        }
        let b = detect_blobs(&img, w, h, &mut Scratch::default());
        assert_eq!(b.len(), NCOL);
        assert!((b[X] - 30.0).abs() < 0.2 && (b[Y] - 20.0).abs() < 0.2);
    }
}

#[cfg(test)]
mod bench {
    use super::*;

    /// cargo test --release bench_blobs -- --ignored --nocapture (needs BLOB_FRAME=path to a 1920x1080 raw frame)
    #[test]
    #[ignore]
    fn bench_blobs() {
        let Some(p) = std::env::var_os("BLOB_FRAME") else {
            return;
        };
        let g = std::fs::read(p).unwrap();
        let (w, h) = (1920, 1080);
        let mut sc = Scratch::default();
        let n = w * h;
        let gf: Vec<f32> = g.iter().map(|&v| v as f32).collect();
        let mut d = vec![0f32; n];
        let mut db = vec![0f32; n];
        let (mut tmp, mut pad) = (Vec::new(), Vec::new());
        let t = std::time::Instant::now();
        for _ in 0..5 {
            blur(&gf, &mut d, &mut tmp, &mut pad, w, h, BG_SIGMA);
        }
        eprintln!("blur7 {:.1} ms", t.elapsed().as_secs_f64() * 200.0);
        let t = std::time::Instant::now();
        for _ in 0..5 {
            blur(&d, &mut db, &mut tmp, &mut pad, w, h, 1.0);
        }
        eprintln!("blur1 {:.1} ms", t.elapsed().as_secs_f64() * 200.0);
        let t = std::time::Instant::now();
        for _ in 0..5 {
            robust_sigma(&db, w, h);
        }
        eprintln!("sigma {:.1} ms", t.elapsed().as_secs_f64() * 200.0);
        let mut dil = vec![0f32; n];
        let t = std::time::Instant::now();
        for _ in 0..5 {
            dilate(&db, &mut dil, &mut tmp, &mut pad, w, h, NMS);
        }
        eprintln!("dilate {:.1} ms", t.elapsed().as_secs_f64() * 200.0);
        let mut lab = Vec::new();
        let t = std::time::Instant::now();
        for _ in 0..5 {
            fast_peaks(&db, &dil, &mut lab, w, h, 8.0, MAX_BLOBS);
        }
        eprintln!("peaks {:.1} ms", t.elapsed().as_secs_f64() * 200.0);
        let t = std::time::Instant::now();
        for _ in 0..5 {
            detect_blobs(&g, w, h, &mut sc);
        }
        eprintln!("total {:.1} ms", t.elapsed().as_secs_f64() * 200.0);
    }
}
