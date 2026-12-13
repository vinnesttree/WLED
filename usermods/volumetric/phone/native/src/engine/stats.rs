//! numpy-style statistics on f64 slices: median and percentile (linear interpolation, as
//! numpy's default method).

/// numpy's `percentile(a, q)` (method "linear") of unsorted data; NaN for empty input.
pub fn percentile(a: &[f64], q: f64) -> f64 {
    let mut v = a.to_vec();
    percentile_mut(&mut v, q)
}

/// `percentile` reordering `v` in place.
pub fn percentile_mut(v: &mut [f64], q: f64) -> f64 {
    let n = v.len();
    if n == 0 {
        return f64::NAN;
    }
    let idx = q / 100.0 * (n - 1) as f64;
    let lo = idx.floor() as usize;
    let hi = (lo + 1).min(n - 1);
    let frac = idx - lo as f64;
    let (_, a, rest) = v.select_nth_unstable_by(lo, |x, y| x.total_cmp(y));
    let a = *a;
    let b = if hi == lo {
        a
    } else {
        rest.iter().copied().fold(f64::INFINITY, f64::min)
    };
    lerp(a, b, frac)
}

/// numpy's `_lerp`: a + (b - a) t, computed from the nearer end.
#[inline]
pub fn lerp(a: f64, b: f64, t: f64) -> f64 {
    let d = b - a;
    if t >= 0.5 {
        b - d * (1.0 - t)
    } else {
        a + d * t
    }
}

/// Stable merge sort of the indices 0..n by `less`. One non-generic routine for all the
/// engine's sorts: each `sort_by` closure would otherwise add its own copy of the standard
/// library's sort to the WebAssembly module.
pub fn argsort(n: usize, less: &dyn Fn(usize, usize) -> bool) -> Vec<usize> {
    let mut a: Vec<usize> = (0..n).collect();
    let mut b = vec![0usize; n];
    let mut w = 1;
    while w < n {
        let mut i = 0;
        while i < n {
            let mid = (i + w).min(n);
            let hi = (i + 2 * w).min(n);
            let (mut p, mut q, mut k) = (i, mid, i);
            while p < mid && q < hi {
                if less(a[q], a[p]) {
                    b[k] = a[q];
                    q += 1;
                } else {
                    b[k] = a[p];
                    p += 1;
                }
                k += 1;
            }
            while p < mid {
                b[k] = a[p];
                p += 1;
                k += 1;
            }
            while q < hi {
                b[k] = a[q];
                q += 1;
                k += 1;
            }
            i = hi;
        }
        std::mem::swap(&mut a, &mut b);
        w *= 2;
    }
    a
}

/// Stable sort of `v` by `less`.
pub fn sort_by<T: Clone>(v: &mut [T], less: &dyn Fn(&T, &T) -> bool) {
    let c = v.to_vec();
    let idx = argsort(c.len(), &|i, j| less(&c[i], &c[j]));
    for (k, &i) in idx.iter().enumerate() {
        v[k] = c[i].clone();
    }
}

/// Ascending sort (NaN last).
pub fn sort_f64(v: &mut [f64]) {
    sort_by(v, &|a, b| a.total_cmp(b).is_lt());
}

/// numpy's `median`.
pub fn median(a: &[f64]) -> f64 {
    percentile(a, 50.0)
}

/// `percentile` of already sorted data.
pub fn percentile_sorted(v: &[f64], q: f64) -> f64 {
    let n = v.len();
    if n == 0 {
        return f64::NAN;
    }
    let idx = q / 100.0 * (n - 1) as f64;
    let lo = idx.floor() as usize;
    let hi = (lo + 1).min(n - 1);
    lerp(v[lo], v[hi], idx - lo as f64)
}

/// Python's float floor division `a // b` (CPython float_floor_div: fmod-based, which can differ
/// from floor(a / b) when a / b rounds to a whole number).
pub fn py_floordiv(a: f64, b: f64) -> f64 {
    let m = a % b; // fmod
    let mut div = (a - m) / b;
    if m != 0.0 && (b < 0.0) != (m < 0.0) {
        div -= 1.0;
    }
    if div != 0.0 {
        let mut fd = div.floor();
        if div - fd > 0.5 {
            fd += 1.0;
        }
        fd
    } else {
        (0.0f64).copysign(a / b)
    }
}

/// numpy's float64 `sum` of a contiguous array (pairwise summation: blocks of 128 in 8 lanes).
pub fn np_sum_f64(a: &[f64]) -> f64 {
    fn pw(a: &[f64]) -> f64 {
        let n = a.len();
        if n < 8 {
            let mut r = 0f64;
            for &v in a {
                r += v;
            }
            r
        } else if n <= 128 {
            let mut r = [0f64; 8];
            r.copy_from_slice(&a[..8]);
            let mut i = 8;
            while i < n - (n % 8) {
                for (j, v) in r.iter_mut().enumerate() {
                    *v += a[i + j];
                }
                i += 8;
            }
            let mut res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
            while i < n {
                res += a[i];
                i += 1;
            }
            res
        } else {
            let mut n2 = n / 2;
            n2 -= n2 % 8;
            pw(&a[..n2]) + pw(&a[n2..])
        }
    }
    0f64 + pw(a)
}

/// numpy's float32 `sum` (pairwise summation in float32, blocks of 128 summed in 8 lanes) of
/// `a[k * stride]`, k < n. The frames' total flux goes into the pattern timing's grid search, where
/// a last-bit difference can tip a near-tie to the neighbouring offset.
pub fn np_sum_f32(a: &[f32], n: usize, stride: usize) -> f32 {
    fn pw(a: &[f32], off: usize, n: usize, st: usize) -> f32 {
        let at = |i: usize| a[(off + i) * st];
        if n < 8 {
            let mut r = 0f32;
            for i in 0..n {
                r += at(i);
            }
            r
        } else if n <= 128 {
            let mut r = [0f32; 8];
            for (j, v) in r.iter_mut().enumerate() {
                *v = at(j);
            }
            let mut i = 8;
            while i < n - (n % 8) {
                for (j, v) in r.iter_mut().enumerate() {
                    *v += at(i + j);
                }
                i += 8;
            }
            let mut res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
            while i < n {
                res += at(i);
                i += 1;
            }
            res
        } else {
            let mut n2 = n / 2;
            n2 -= n2 % 8;
            pw(a, off, n2, st) + pw(a, off + n2, n - n2, st)
        }
    }
    0f32 + pw(a, 0, n, stride)
}

/// numpy's `ptp`.
pub fn ptp(a: &[f64]) -> f64 {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for &x in a {
        lo = lo.min(x);
        hi = hi.max(x);
    }
    if a.is_empty() {
        0.0
    } else {
        hi - lo
    }
}

/// numpy's `interp` (x increasing; clamped at the ends).
pub fn interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    let n = xp.len();
    if n == 0 {
        return f64::NAN;
    }
    if x.is_nan() {
        return f64::NAN;
    }
    if x <= xp[0] {
        return fp[0];
    }
    if x >= xp[n - 1] {
        return fp[n - 1];
    }
    // the last j with xp[j] <= x
    let j = match xp.binary_search_by(|v| v.total_cmp(&x)) {
        Ok(mut j) => {
            while j + 1 < n && xp[j + 1] <= x {
                j += 1;
            }
            j
        }
        Err(j) => j - 1,
    };
    if j + 1 >= n {
        return fp[n - 1];
    }
    let s = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    let r = s * (x - xp[j]) + fp[j];
    if r.is_nan() {
        // numpy: slope NaN (inf - inf) falls back to the other form
        let r2 = s * (x - xp[j + 1]) + fp[j + 1];
        if r2.is_nan() && fp[j] == fp[j + 1] {
            return fp[j];
        }
        return r2;
    }
    r
}

/// numpy's `searchsorted(a, v, side="left")`.
pub fn searchsorted_left(a: &[f64], v: f64) -> usize {
    a.partition_point(|&x| x < v)
}

/// numpy's `searchsorted(a, v, side="right")`.
pub fn searchsorted_right(a: &[f64], v: f64) -> usize {
    a.partition_point(|&x| x <= v)
}

/// Least-squares line fit (numpy.polyfit(x, y, 1)): (slope, intercept).
pub fn polyfit1(x: &[f64], y: &[f64]) -> (f64, f64) {
    let n = x.len() as f64;
    // numpy solves the scaled Vandermonde system by lstsq; centring gives the same
    // solution to rounding.
    let mx = x.iter().sum::<f64>() / n;
    let my = y.iter().sum::<f64>() / n;
    let (mut sxx, mut sxy) = (0.0, 0.0);
    for (&a, &b) in x.iter().zip(y) {
        sxx += (a - mx) * (a - mx);
        sxy += (a - mx) * (b - my);
    }
    let s = if sxx > 0.0 { sxy / sxx } else { 0.0 };
    (s, my - s * mx)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn percentiles() {
        let a = [3.0, 1.0, 4.0, 1.0, 5.0, 9.0, 2.0, 6.0];
        assert!((median(&a) - 3.5).abs() < 1e-12);
        assert!((percentile(&a, 20.0) - 1.4).abs() < 1e-12);
        assert!((percentile(&a, 100.0) - 9.0).abs() < 1e-12);
        assert!((percentile(&a, 0.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn floordiv_matches_python() {
        // values Python computes: 0.8 // 0.8 = 1.0, (24/30) // 0.8 = 1.0, 2.4 // 0.8 = 2.0, -1.0 // 0.3 = -4.0
        assert_eq!(py_floordiv(0.8, 0.8), 1.0);
        assert_eq!(py_floordiv(24.0 / 30.0, 0.8), 1.0);
        assert_eq!(py_floordiv(2.4, 0.8), 2.0);
        assert_eq!(py_floordiv(-1.0, 0.3), -4.0);
    }

    #[test]
    fn interp_matches_numpy() {
        let xp = [0.0, 1.0, 2.0];
        let fp = [0.0, 10.0, 0.0];
        assert_eq!(interp(-1.0, &xp, &fp), 0.0);
        assert_eq!(interp(0.5, &xp, &fp), 5.0);
        assert_eq!(interp(1.0, &xp, &fp), 10.0);
        assert_eq!(interp(1.5, &xp, &fp), 5.0);
        assert_eq!(interp(3.0, &xp, &fp), 0.0);
    }
}

#[cfg(test)]
mod sum_tests {
    use super::np_sum_f32;

    #[test]
    fn empty_and_small() {
        assert_eq!(np_sum_f32(&[], 0, 6), 0.0);
        let a = [1.5f32, 2.0, 3.25];
        assert_eq!(np_sum_f32(&a, 3, 1), 6.75);
    }
}
