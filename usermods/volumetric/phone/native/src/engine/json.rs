//! A small JSON writer (the engine's outputs: the map, the summary).

use std::fmt::Write;

#[derive(Default)]
pub struct J(pub String);

impl J {
    pub fn new() -> J {
        J(String::new())
    }

    pub fn raw(&mut self, s: &str) -> &mut Self {
        self.0.push_str(s);
        self
    }

    pub fn str(&mut self, s: &str) -> &mut Self {
        self.0.push('"');
        for c in s.chars() {
            match c {
                '"' => self.0.push_str("\\\""),
                '\\' => self.0.push_str("\\\\"),
                '\n' => self.0.push_str("\\n"),
                '\r' => self.0.push_str("\\r"),
                '\t' => self.0.push_str("\\t"),
                c if (c as u32) < 0x20 => {
                    let _ = write!(self.0, "\\u{:04x}", c as u32);
                }
                c => self.0.push(c),
            }
        }
        self.0.push('"');
        self
    }

    /// A number; NaN and infinities (not JSON) as null.
    pub fn num(&mut self, v: f64) -> &mut Self {
        if v.is_finite() {
            if v == v.trunc() && v.abs() < 1e15 {
                let _ = write!(self.0, "{:.1}", v);
            } else {
                let _ = write!(self.0, "{}", v);
            }
        } else {
            self.0.push_str("null");
        }
        self
    }

    pub fn int(&mut self, v: i64) -> &mut Self {
        let _ = write!(self.0, "{}", v);
        self
    }

    pub fn bool(&mut self, v: bool) -> &mut Self {
        self.0.push_str(if v { "true" } else { "false" });
        self
    }

    pub fn opt(&mut self, v: Option<f64>) -> &mut Self {
        match v {
            Some(x) => self.num(x),
            None => self.raw("null"),
        }
    }

    /// `"key":`
    pub fn key(&mut self, k: &str) -> &mut Self {
        self.str(k);
        self.0.push(':');
        self
    }

    pub fn nums(&mut self, v: &[f64]) -> &mut Self {
        self.0.push('[');
        for (i, &x) in v.iter().enumerate() {
            if i > 0 {
                self.0.push(',');
            }
            self.num(x);
        }
        self.0.push(']');
        self
    }

    pub fn strs(&mut self, v: &[String]) -> &mut Self {
        self.0.push('[');
        for (i, x) in v.iter().enumerate() {
            if i > 0 {
                self.0.push(',');
            }
            self.str(x);
        }
        self.0.push(']');
        self
    }
}
