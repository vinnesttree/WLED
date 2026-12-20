//! The phone-side scan engine: TreeLights' walk processing and solver in Rust, so that the
//! phone page needs only a small WebAssembly module (served by the ESP32) instead of
//! Pyodide, numpy, scipy and OpenCV.
//!
//! `blobs` per frame, then `walk` (timing, tracking, decoding, keyframes), `solve`
//! (cameras, hypotheses, chain, filling) and `vmap` (the features the effects use, in the
//! firmware's binary map format). Each part follows the Python module named in its header;
//! the Python package in phone/treelights stays the reference, and the tests compare the
//! two (phone/tests/test_engine.py).

/// Stage timings on stderr when TL_PROF is set (Python builds only, for profiling).
#[cfg(feature = "python")]
pub fn prof(what: &str, t0: &mut std::time::Instant) {
    if std::env::var_os("TL_PROF").is_some() {
        eprintln!("[prof] {what}: {:.3}s", t0.elapsed().as_secs_f64());
    }
    *t0 = std::time::Instant::now();
}
#[cfg(not(feature = "python"))]
pub fn prof(_: &str, _: &mut ()) {}

#[cfg(feature = "python")]
pub fn now() -> std::time::Instant {
    std::time::Instant::now()
}
#[cfg(not(feature = "python"))]
pub fn now() {}

pub mod blobs;
pub mod chain;
pub mod decode;
pub mod geom;
pub mod json;
pub mod live;
pub mod orient;
pub mod scan;
pub mod sfm;
pub mod solve;
pub mod stats;
pub mod timing;
pub mod walk;

#[cfg(feature = "python")]
pub(crate) mod py {
    use numpy::ndarray::Array2;
    use numpy::{PyArray1, PyArray2, PyReadonlyArray1, PyReadonlyArray2};
    use pyo3::prelude::*;

    use super::blobs::{detect_blobs, Scratch, NCOL};
    use super::json::J;
    use super::timing::estimate;
    use super::walk::analyze;
    use crate::pyarr::std;

    /// engine_detect_blobs(green (H,W) uint8) -> (k,6) float32
    #[pyfunction]
    fn engine_detect_blobs<'py>(
        py: Python<'py>,
        green: PyReadonlyArray2<'py, u8>,
    ) -> PyResult<Bound<'py, PyArray2<f32>>> {
        let g = std(&green);
        let (h, w) = (g.shape()[0], g.shape()[1]);
        let b = detect_blobs(g.as_slice().expect("std"), w, h, &mut Scratch::default());
        let k = b.len() / NCOL;
        Ok(PyArray2::from_owned_array(
            py,
            Array2::from_shape_vec((k, NCOL), b).expect("shape"),
        ))
    }

    /// engine_timing(t, flux) -> (a, b, contrast, cycles, ok)
    #[pyfunction]
    fn engine_timing(
        t: PyReadonlyArray1<'_, f64>,
        flux: PyReadonlyArray1<'_, f64>,
    ) -> (f64, f64, f64, usize, bool) {
        let tm = estimate(std(&t).as_slice().unwrap(), std(&flux).as_slice().unwrap());
        (tm.a, tm.b, tm.contrast, tm.cycles, tm.ok)
    }

    /// engine_walk(n_leds, t (F,), blobs (N,6) f32, offsets (F+1,), width, height) -> JSON:
    /// {"obs": {seg: {led: [cands]}}, "segments": {seg: {...}}, "decoded": k, "notes": [...]}
    #[pyfunction]
    fn engine_walk(
        n_leds: usize,
        t: PyReadonlyArray1<'_, f64>,
        blobs: PyReadonlyArray2<'_, f32>,
        offsets: PyReadonlyArray1<'_, i64>,
        width: usize,
        height: usize,
    ) -> String {
        let (t, b, off) = (std(&t), std(&blobs), std(&offsets));
        let (t, b, off) = (
            t.as_slice().unwrap(),
            b.as_slice().unwrap(),
            off.as_slice().unwrap(),
        );
        let mut frames: Vec<(f64, Vec<f32>)> = (0..t.len())
            .map(|k| {
                (
                    t[k],
                    b[off[k] as usize * NCOL..off[k + 1] as usize * NCOL].to_vec(),
                )
            })
            .collect();
        let w = analyze(n_leds, &mut frames, width, height, |_, _| {});
        let mut j = J::new();
        j.raw("{").key("obs").raw("{");
        for (si, s) in w.obs.iter().enumerate() {
            if si > 0 {
                j.raw(",");
            }
            j.key(&s.id).raw("{");
            for (li, (led, cands)) in s.leds.iter().enumerate() {
                if li > 0 {
                    j.raw(",");
                }
                j.key(&led.to_string()).raw("[");
                for (ci, c) in cands.iter().enumerate() {
                    if ci > 0 {
                        j.raw(",");
                    }
                    j.raw("{")
                        .key("x")
                        .num(c.x)
                        .raw(",")
                        .key("y")
                        .num(c.y)
                        .raw(",")
                        .key("score")
                        .num(c.score)
                        .raw(",")
                        .key("snr")
                        .num(c.snr)
                        .raw(",")
                        .key("kind")
                        .str(if c.point { "point" } else { "diffuse" })
                        .raw(",")
                        .key("sigma_px")
                        .num(c.sigma_px)
                        .raw("}");
                }
                j.raw("]");
            }
            j.raw("}");
        }
        j.raw("},").key("segments").raw("{");
        for (si, s) in w.obs.iter().enumerate() {
            if si > 0 {
                j.raw(",");
            }
            j.key(&s.id)
                .raw("{")
                .key("frame")
                .int(s.frame as i64)
                .raw(",")
                .key("t_phone")
                .num(s.t)
                .raw("}");
        }
        j.raw("},")
            .key("decoded")
            .int(w.decoded as i64)
            .raw(",")
            .key("notes")
            .strs(&w.notes)
            .raw(",")
            .key("timing")
            .nums(&[w.timing.a, w.timing.b, w.timing.contrast])
            .raw(",")
            .key("window_s")
            .num(w.window_s)
            .raw("}");
        j.0
    }

    /// For tests: the per-frame flux sums as the engine computes them.
    #[pyfunction]
    fn engine_flux<'py>(
        py: Python<'py>,
        blobs: PyReadonlyArray2<'_, f32>,
        offsets: PyReadonlyArray1<'_, i64>,
    ) -> Bound<'py, PyArray1<f64>> {
        let (b, off) = (std(&blobs), std(&offsets));
        let (b, off) = (b.as_slice().unwrap(), off.as_slice().unwrap());
        let v: Vec<f64> = (0..off.len() - 1)
            .map(|k| {
                let f = &b[off[k] as usize * NCOL..off[k + 1] as usize * NCOL];
                super::stats::np_sum_f32(&f[2.min(f.len())..], f.len() / NCOL, NCOL) as f64
            })
            .collect();
        PyArray1::from_vec(py, v)
    }

    /// engine_process(n_leds, t, blobs (N,6) f32, offsets, width, height, tree_height_cm or 0,
    /// ups=None (M,4) [t, x, y, z]) -> (map_json, summary_json, vmap bytes); raises ValueError
    /// with the user message.
    #[pyfunction]
    #[pyo3(signature = (n_leds, t, blobs, offsets, width, height, tree_height_cm, ups=None))]
    #[allow(clippy::too_many_arguments)]
    fn engine_process<'py>(
        py: Python<'py>,
        n_leds: usize,
        t: PyReadonlyArray1<'_, f64>,
        blobs: PyReadonlyArray2<'_, f32>,
        offsets: PyReadonlyArray1<'_, i64>,
        width: usize,
        height: usize,
        tree_height_cm: f64,
        ups: Option<PyReadonlyArray2<'_, f64>>,
    ) -> PyResult<(String, String, Bound<'py, pyo3::types::PyBytes>)> {
        let (t, b, off) = (std(&t), std(&blobs), std(&offsets));
        let (t, b, off) = (
            t.as_slice().unwrap(),
            b.as_slice().unwrap(),
            off.as_slice().unwrap(),
        );
        let mut sc = super::scan::Scan::new(n_leds).map_err(crate::pyarr::err)?;
        for k in 0..t.len() {
            sc.add_blobs(
                t[k],
                &b[off[k] as usize * NCOL..off[k + 1] as usize * NCOL],
                width,
                height,
            )
            .map_err(crate::pyarr::err)?;
        }
        if let Some(u) = ups {
            let u = std(&u);
            for r in u.as_slice().unwrap().chunks_exact(4) {
                sc.add_up(r[0], [r[1], r[2], r[3]]);
            }
        }
        let r = py
            .detach(|| sc.process(Some(tree_height_cm), |_, _, _| {}))
            .map_err(crate::pyarr::err)?;
        Ok((
            r.map_json,
            r.summary_json,
            pyo3::types::PyBytes::new(py, &r.vmap),
        ))
    }

    /// For tests: decode.decode_tracks on the tracker's rows (M,7) with a given timing:
    /// [(track, index, weakest, t0, t1)].
    #[pyfunction]
    fn engine_decode(
        n_leds: usize,
        rows: PyReadonlyArray2<'_, f64>,
        frame_t: PyReadonlyArray1<'_, f64>,
        a: f64,
        b: f64,
        ok: bool,
    ) -> Vec<(i64, usize, f64, f64, f64)> {
        let (r, t) = (std(&rows), std(&frame_t));
        let tm = super::timing::Timing {
            a,
            b,
            contrast: 0.0,
            cycles: 1,
            ok,
        };
        let table = super::timing::code_table(n_leds);
        let ids = super::decode::decode_tracks(
            r.as_slice().unwrap(),
            t.as_slice().unwrap(),
            &tm,
            &table,
            |_| {},
        );
        ids.iter()
            .flat_map(|(&k, v)| v.iter().map(move |i| (k, i.index, i.weakest, i.t0, i.t1)))
            .collect()
    }

    /// For tests: the live walk status. Frames (t (F,), blobs (N,6) f32, offsets (F+1,),
    /// heading (F,) degrees or NaN) are added in order; after frame k for each (k, elapsed) in
    /// `at`, the status JSON is taken. -> [status JSON]
    #[pyfunction]
    #[allow(clippy::too_many_arguments)]
    fn engine_live(
        n_leds: usize,
        width: usize,
        height: usize,
        t: PyReadonlyArray1<'_, f64>,
        blobs: PyReadonlyArray2<'_, f32>,
        offsets: PyReadonlyArray1<'_, i64>,
        heading: PyReadonlyArray1<'_, f64>,
        h0: f64,
        at: Vec<(usize, f64)>,
    ) -> Vec<String> {
        let (t, b, off, hd) = (std(&t), std(&blobs), std(&offsets), std(&heading));
        let (t, b, off, hd) = (
            t.as_slice().unwrap(),
            b.as_slice().unwrap(),
            off.as_slice().unwrap(),
            hd.as_slice().unwrap(),
        );
        let mut live = super::live::Live::new(n_leds, width, height);
        live.set_origin(h0);
        let mut out = Vec::new();
        let mut q = 0;
        for k in 0..t.len() {
            let h = if hd[k].is_finite() { Some(hd[k]) } else { None };
            live.add(
                t[k],
                &b[off[k] as usize * NCOL..off[k + 1] as usize * NCOL],
                h,
            );
            while q < at.len() && at[q].0 == k {
                out.push(live.status(at[q].1));
                q += 1;
            }
        }
        out
    }

    pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
        m.add_function(wrap_pyfunction!(engine_live, m)?)?;
        m.add_function(wrap_pyfunction!(engine_decode, m)?)?;
        m.add_function(wrap_pyfunction!(engine_process, m)?)?;
        m.add_function(wrap_pyfunction!(engine_detect_blobs, m)?)?;
        m.add_function(wrap_pyfunction!(engine_timing, m)?)?;
        m.add_function(wrap_pyfunction!(engine_walk, m)?)?;
        m.add_function(wrap_pyfunction!(engine_flux, m)?)?;
        Ok(())
    }
}
