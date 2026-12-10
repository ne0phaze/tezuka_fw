use std::collections::BTreeMap;
use std::fmt::Write as _;

#[derive(Clone, Debug)]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(BTreeMap<String, Json>),
}

impl Json {
    pub fn object() -> Self {
        Json::Obj(BTreeMap::new())
    }
    pub fn array() -> Self {
        Json::Arr(Vec::new())
    }
    pub fn is_obj(&self) -> bool {
        matches!(self, Json::Obj(_))
    }
    pub fn has(&self, k: &str) -> bool {
        match self {
            Json::Obj(m) => m.contains_key(k),
            _ => false,
        }
    }
    pub fn get(&self, k: &str) -> &Json {
        static NULL_REF: Json = Json::Null;
        match self {
            Json::Obj(m) => m.get(k).unwrap_or(&NULL_REF),
            _ => &NULL_REF,
        }
    }
    pub fn set<V: Into<Json>>(&mut self, k: impl Into<String>, v: V) {
        if let Json::Obj(m) = self {
            m.insert(k.into(), v.into());
        }
    }
    pub fn push<V: Into<Json>>(&mut self, v: V) {
        if let Json::Arr(a) = self {
            a.push(v.into());
        }
    }
    pub fn as_bool(&self, def: bool) -> bool {
        match self {
            Json::Bool(b) => *b,
            Json::Num(n) => *n != 0.0,
            Json::Str(s) => {
                let lo = s.trim().to_ascii_lowercase();
                if matches!(lo.as_str(), "1" | "true" | "yes" | "on") {
                    true
                } else if matches!(lo.as_str(), "0" | "false" | "no" | "off") {
                    false
                } else {
                    def
                }
            }
            _ => def,
        }
    }
    pub fn as_num(&self, def: f64) -> f64 {
        match self {
            Json::Num(n) => *n,
            Json::Bool(b) => if *b { 1.0 } else { 0.0 },
            Json::Str(s) => s.trim().parse::<f64>().unwrap_or(def),
            _ => def,
        }
    }
    pub fn as_int(&self, def: i64) -> i64 {
        match self {
            Json::Num(n) => *n as i64,
            Json::Bool(b) => if *b { 1 } else { 0 },
            Json::Str(s) => s.trim().parse::<i64>().unwrap_or(def),
            _ => def,
        }
    }
    pub fn as_str(&self, def: &str) -> String {
        match self {
            Json::Str(s) => s.clone(),
            Json::Num(n) => format_num(*n),
            Json::Bool(b) => if *b { "true".to_string() } else { "false".to_string() },
            _ => def.to_string(),
        }
    }

    pub fn dump(&self) -> String {
        let mut out = String::with_capacity(2048);
        self.write_fmt(&mut out, 0, 0);
        out
    }

    pub fn dump_pretty(&self, indent: usize) -> String {
        let mut out = String::with_capacity(2048);
        self.write_fmt(&mut out, indent, 0);
        out
    }

    fn write_fmt(&self, out: &mut String, indent: usize, depth: usize) {
        match self {
            Json::Null => out.push_str("null"),
            Json::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            Json::Num(n) => {
                if n.is_finite() {
                    write_num(out, *n);
                } else {
                    out.push('0');
                }
            }
            Json::Str(s) => write_escaped(out, s),
            Json::Arr(a) => {
                out.push('[');
                for (i, v) in a.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    if indent > 0 {
                        out.push('\n');
                        for _ in 0..((depth + 1) * indent) {
                            out.push(' ');
                        }
                    }
                    v.write_fmt(out, indent, depth + 1);
                }
                if indent > 0 && !a.is_empty() {
                    out.push('\n');
                    for _ in 0..(depth * indent) {
                        out.push(' ');
                    }
                }
                out.push(']');
            }
            Json::Obj(m) => {
                out.push('{');
                for (i, (k, v)) in m.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    if indent > 0 {
                        out.push('\n');
                        for _ in 0..((depth + 1) * indent) {
                            out.push(' ');
                        }
                    }
                    write_escaped(out, k);
                    out.push(':');
                    if indent > 0 {
                        out.push(' ');
                    }
                    v.write_fmt(out, indent, depth + 1);
                }
                if indent > 0 && !m.is_empty() {
                    out.push('\n');
                    for _ in 0..(depth * indent) {
                        out.push(' ');
                    }
                }
                out.push('}');
            }
        }
    }

    pub fn parse(input: &str) -> Option<Json> {
        let mut p = Parser {
            b: input.as_bytes(),
            pos: 0,
        };
        let v = p.parse_val(0)?;
        p.skip_ws();
        if p.pos == p.b.len() {
            Some(v)
        } else {
            None
        }
    }
}

fn write_num(out: &mut String, n: f64) {
    if n.fract() == 0.0 && n >= -9007199254740992.0 && n <= 9007199254740992.0 {
        let _ = write!(out, "{}", n as i64);
    } else {
        let _ = write!(out, "{}", n);
    }
}

fn format_num(n: f64) -> String {
    let mut s = String::with_capacity(24);
    write_num(&mut s, n);
    s
}

fn write_escaped(out: &mut String, s: &str) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\x08' => out.push_str("\\b"),
            '\x0c' => out.push_str("\\f"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

impl From<bool> for Json {
    fn from(v: bool) -> Self { Json::Bool(v) }
}
impl From<i32> for Json {
    fn from(v: i32) -> Self { Json::Num(v as f64) }
}
impl From<i64> for Json {
    fn from(v: i64) -> Self { Json::Num(v as f64) }
}
impl From<u64> for Json {
    fn from(v: u64) -> Self { Json::Num(v as f64) }
}
impl From<usize> for Json {
    fn from(v: usize) -> Self { Json::Num(v as f64) }
}
impl From<f64> for Json {
    fn from(v: f64) -> Self { Json::Num(v) }
}
impl From<&str> for Json {
    fn from(v: &str) -> Self { Json::Str(v.to_string()) }
}
impl From<String> for Json {
    fn from(v: String) -> Self { Json::Str(v) }
}

struct Parser<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn skip_ws(&mut self) {
        while self.pos < self.b.len() && matches!(self.b[self.pos], b' ' | b'\t' | b'\r' | b'\n') {
            self.pos += 1;
        }
    }
    fn peek(&self) -> Option<u8> {
        self.b.get(self.pos).copied()
    }
    fn parse_val(&mut self, depth: usize) -> Option<Json> {
        if depth > 64 {
            return None;
        }
        self.skip_ws();
        match self.peek()? {
            b'n' => {
                if self.b[self.pos..].starts_with(b"null") {
                    self.pos += 4;
                    Some(Json::Null)
                } else {
                    None
                }
            }
            b't' => {
                if self.b[self.pos..].starts_with(b"true") {
                    self.pos += 4;
                    Some(Json::Bool(true))
                } else {
                    None
                }
            }
            b'f' => {
                if self.b[self.pos..].starts_with(b"false") {
                    self.pos += 5;
                    Some(Json::Bool(false))
                } else {
                    None
                }
            }
            b'"' => Some(Json::Str(self.parse_str()?)),
            b'[' => self.parse_arr(depth + 1),
            b'{' => self.parse_obj(depth + 1),
            b'-' | b'0'..=b'9' => self.parse_num(),
            _ => None,
        }
    }
    fn parse_str(&mut self) -> Option<String> {
        if self.peek()? != b'"' {
            return None;
        }
        self.pos += 1;
        let mut out = String::new();
        while self.pos < self.b.len() {
            let c = self.b[self.pos];
            self.pos += 1;
            if c == b'"' {
                return Some(out);
            }
            if c == b'\\' {
                if self.pos >= self.b.len() {
                    return None;
                }
                let e = self.b[self.pos];
                self.pos += 1;
                match e {
                    b'"' => out.push('"'),
                    b'\\' => out.push('\\'),
                    b'/' => out.push('/'),
                    b'b' => out.push('\x08'),
                    b'f' => out.push('\x0c'),
                    b'n' => out.push('\n'),
                    b'r' => out.push('\r'),
                    b't' => out.push('\t'),
                    b'u' => {
                        if self.pos + 4 > self.b.len() {
                            return None;
                        }
                        let hex = std::str::from_utf8(&self.b[self.pos..self.pos + 4]).ok()?;
                        let code = u32::from_str_radix(hex, 16).ok()?;
                        self.pos += 4;
                        if let Some(ch) = char::from_u32(code) {
                            out.push(ch);
                        }
                    }
                    _ => return None,
                }
            } else if c < 0x80 {
                out.push(c as char);
            } else {
                // Multi-byte UTF-8 sequence
                let start = self.pos - 1;
                let width = if (c & 0xE0) == 0xC0 {
                    2
                } else if (c & 0xF0) == 0xE0 {
                    3
                } else if (c & 0xF8) == 0xF0 {
                    4
                } else {
                    return None;
                };
                if start + width > self.b.len() {
                    return None;
                }
                let s = std::str::from_utf8(&self.b[start..start + width]).ok()?;
                out.push_str(s);
                self.pos = start + width;
            }
        }
        None
    }
    fn parse_num(&mut self) -> Option<Json> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        while self.pos < self.b.len() && matches!(self.b[self.pos], b'0'..=b'9' | b'.' | b'e' | b'E' | b'+' | b'-') {
            self.pos += 1;
        }
        let s = std::str::from_utf8(&self.b[start..self.pos]).ok()?;
        let n = s.parse::<f64>().ok()?;
        Some(Json::Num(n))
    }
    fn parse_arr(&mut self, depth: usize) -> Option<Json> {
        self.pos += 1;
        let mut arr = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Some(Json::Arr(arr));
        }
        loop {
            arr.push(self.parse_val(depth)?);
            self.skip_ws();
            match self.peek()? {
                b',' => self.pos += 1,
                b']' => {
                    self.pos += 1;
                    return Some(Json::Arr(arr));
                }
                _ => return None,
            }
        }
    }
    fn parse_obj(&mut self, depth: usize) -> Option<Json> {
        self.pos += 1;
        let mut map = BTreeMap::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Some(Json::Obj(map));
        }
        loop {
            self.skip_ws();
            let k = self.parse_str()?;
            self.skip_ws();
            if self.peek()? != b':' {
                return None;
            }
            self.pos += 1;
            let v = self.parse_val(depth)?;
            map.insert(k, v);
            self.skip_ws();
            match self.peek()? {
                b',' => self.pos += 1,
                b'}' => {
                    self.pos += 1;
                    return Some(Json::Obj(map));
                }
                _ => return None,
            }
        }
    }
}
