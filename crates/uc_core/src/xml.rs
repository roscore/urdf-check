//! Small XML parser: elements, attributes (both quotes), self-closing tags, comments,
//! prolog / processing instructions, DOCTYPE (skipped), CDATA and entity decoding.
//! Iterative (explicit stack), so deeply nested garbage cannot overflow the stack.

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Node {
    pub name: String,
    pub attrs: Vec<(String, String)>,
    pub children: Vec<Node>,
    pub text: String,
    pub line: usize,
    pub col: usize,
}

impl Node {
    pub fn attr(&self, k: &str) -> Option<&str> {
        self.attrs.iter().find(|(n, _)| n == k).map(|(_, v)| v.as_str())
    }
    pub fn child(&self, name: &str) -> Option<&Node> {
        self.children.iter().find(|c| c.name == name)
    }
    pub fn all<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Node> + 'a {
        self.children.iter().filter(move |c| c.name == name)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum ErrKind {
    Empty,
    TooLarge,
    Unclosed(String),
    Mismatch { open: String, close: String },
    Syntax(&'static str),
    Entity(String),
    Xacro,
    UnknownRoot(String),
    Number { attr: String, value: String },
    Missing { tag: String, attr: String },
}

/// Parse / load error with 1-based position.
#[derive(Debug, Clone, PartialEq)]
pub struct Error {
    pub line: usize,
    pub col: usize,
    pub kind: ErrKind,
}

impl Error {
    pub fn new(line: usize, col: usize, kind: ErrKind) -> Self {
        Error { line, col, kind }
    }
    pub fn message(&self, en: bool) -> String {
        use ErrKind::*;
        let what = match (&self.kind, en) {
            (Empty, false) => "내용이 비어 있어요".into(),
            (Empty, true) => "the file is empty".into(),
            (TooLarge, false) => "파일이 너무 커요 (최대 5 MB)".into(),
            (TooLarge, true) => "file is too large (max 5 MB)".into(),
            (Unclosed(n), false) => format!("닫는 태그가 없어요 <{n}>"),
            (Unclosed(n), true) => format!("missing closing tag for <{n}>"),
            (Mismatch { open, close }, false) => format!("</{close}> 가 열린 <{open}> 와 맞지 않아요"),
            (Mismatch { open, close }, true) => format!("</{close}> does not match open <{open}>"),
            (Syntax(s), false) => format!("XML 문법 오류: {s}"),
            (Syntax(s), true) => format!("XML syntax error: {s}"),
            (Entity(e), false) => format!("알 수 없는 엔티티 &{e};"),
            (Entity(e), true) => format!("unknown entity &{e};"),
            (Xacro, false) => "xacro를 먼저 전개하세요 (xacro 파일.xacro > 파일.urdf)".into(),
            (Xacro, true) => "expand xacro first (xacro file.xacro > file.urdf)".into(),
            (UnknownRoot(r), false) => format!("<robot> 또는 <mujoco> 가 아니에요: <{r}>"),
            (UnknownRoot(r), true) => format!("root is not <robot> or <mujoco>: <{r}>"),
            (Number { attr, value }, false) => format!("숫자를 읽을 수 없어요: {attr}=\"{value}\""),
            (Number { attr, value }, true) => format!("not a finite number: {attr}=\"{value}\""),
            (Missing { tag, attr }, false) => format!("<{tag}> 에 {attr} 속성이 없어요"),
            (Missing { tag, attr }, true) => format!("<{tag}> is missing attribute {attr}"),
        };
        if en {
            format!("line {}, col {}: {what}", self.line, self.col)
        } else {
            format!("{}행 {}열: {what}", self.line, self.col)
        }
    }
}

pub const MAX_BYTES: usize = 6 * 1024 * 1024;

struct P<'a> {
    s: &'a [u8],
    i: usize,
    /// Byte offsets of line starts, so positions are O(log n) on 5 MB files.
    lines: Vec<usize>,
}

impl<'a> P<'a> {
    fn pos(&self, at: usize) -> (usize, usize) {
        let at = at.min(self.s.len());
        let line = self.lines.partition_point(|&s| s <= at).max(1);
        let start = self.lines[line - 1];
        // Count characters, not bytes, so Korean text gives a sensible column.
        let col = String::from_utf8_lossy(&self.s[start..at]).chars().count() + 1;
        (line, col)
    }
    fn err(&self, at: usize, kind: ErrKind) -> Error {
        let (l, c) = self.pos(at);
        Error::new(l, c, kind)
    }
    fn starts(&self, t: &str) -> bool {
        self.s[self.i..].starts_with(t.as_bytes())
    }
    fn skip_to(&mut self, t: &str, what: &'static str) -> Result<usize, Error> {
        let at = self.i;
        let f = self.s[self.i..].windows(t.len()).position(|w| w == t.as_bytes());
        match f {
            Some(p) => {
                self.i += p + t.len();
                Ok(at + p)
            }
            None => Err(self.err(at, ErrKind::Syntax(what))),
        }
    }
    fn ws(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn name(&mut self) -> Result<String, Error> {
        let st = self.i;
        while self.i < self.s.len() {
            let b = self.s[self.i];
            if b.is_ascii_whitespace() || b"/>=<\"'".contains(&b) {
                break;
            }
            self.i += 1;
        }
        if st == self.i {
            return Err(self.err(st, ErrKind::Syntax("이름이 없어요 / missing name")));
        }
        Ok(String::from_utf8_lossy(&self.s[st..self.i]).into_owned())
    }
}

/// Decode the five named entities and numeric references.
pub fn decode(raw: &str) -> Result<String, String> {
    let mut out = String::with_capacity(raw.len());
    let mut rest = raw;
    while let Some(p) = rest.find('&') {
        out.push_str(&rest[..p]);
        let tail = &rest[p + 1..];
        let end = tail.find(';').filter(|&e| e <= 12).ok_or_else(|| tail.chars().take(8).collect::<String>())?;
        let e = &tail[..end];
        let ch = match e {
            "lt" => Some('<'),
            "gt" => Some('>'),
            "amp" => Some('&'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ => {
                let n = if let Some(h) = e.strip_prefix("#x").or_else(|| e.strip_prefix("#X")) {
                    u32::from_str_radix(h, 16).ok()
                } else {
                    e.strip_prefix('#').and_then(|d| d.parse().ok())
                };
                n.and_then(char::from_u32)
            }
        };
        out.push(ch.ok_or_else(|| e.to_string())?);
        rest = &tail[end + 1..];
    }
    out.push_str(rest);
    Ok(out)
}

/// Parse a document and return its root element.
pub fn parse(src: &str) -> Result<Node, Error> {
    if src.len() > MAX_BYTES {
        return Err(Error::new(1, 1, ErrKind::TooLarge));
    }
    if src.trim().is_empty() {
        return Err(Error::new(1, 1, ErrKind::Empty));
    }
    let s = src.as_bytes();
    let lines = std::iter::once(0).chain(s.iter().enumerate().filter(|(_, &b)| b == b'\n').map(|(i, _)| i + 1)).collect();
    let mut p = P { s, i: 0, lines };
    // Open elements; the root is moved out when its end tag is seen.
    let mut stack: Vec<Node> = vec![];
    let mut root: Option<Node> = None;
    while p.i < p.s.len() {
        if p.s[p.i] != b'<' {
            let st = p.i;
            while p.i < p.s.len() && p.s[p.i] != b'<' {
                p.i += 1;
            }
            let raw = String::from_utf8_lossy(&p.s[st..p.i]);
            match stack.last_mut() {
                Some(n) => n.text.push_str(&decode(&raw).map_err(|e| p.err(st, ErrKind::Entity(e)))?),
                None if !raw.trim().is_empty() => return Err(p.err(st, ErrKind::Syntax("태그 밖의 글자 / text outside the root"))),
                None => {}
            }
            continue;
        }
        let at = p.i;
        if p.starts("<!--") {
            p.skip_to("-->", "주석이 닫히지 않았어요 / unclosed comment")?;
        } else if p.starts("<![CDATA[") {
            p.i += 9;
            let st = p.i;
            let end = p.skip_to("]]>", "CDATA가 닫히지 않았어요 / unclosed CDATA")?;
            let t = String::from_utf8_lossy(&p.s[st..end]).into_owned();
            match stack.last_mut() {
                Some(n) => n.text.push_str(&t),
                None => return Err(p.err(at, ErrKind::Syntax("태그 밖의 CDATA / CDATA outside the root"))),
            }
        } else if p.starts("<?") {
            p.skip_to("?>", "<? ?> 가 닫히지 않았어요 / unclosed <? ?>")?;
        } else if p.starts("<!") {
            p.skip_to(">", "<! 가 닫히지 않았어요 / unclosed <!")?;
        } else if p.starts("</") {
            p.i += 2;
            let name = p.name()?;
            p.ws();
            if p.s.get(p.i) != Some(&b'>') {
                return Err(p.err(p.i, ErrKind::Syntax("> 가 필요해요 / expected >")));
            }
            p.i += 1;
            let Some(n) = stack.pop() else {
                return Err(p.err(at, ErrKind::Syntax("여는 태그 없이 닫혔어요 / closing tag without opening")));
            };
            if n.name != name && stack.iter().any(|o| o.name == name) {
                // An inner element was never closed: point at it, not at the outer end tag.
                return Err(Error::new(n.line, n.col, ErrKind::Unclosed(n.name)));
            }
            if n.name != name {
                return Err(p.err(at, ErrKind::Mismatch { open: n.name, close: name }));
            }
            match stack.last_mut() {
                Some(parent) => parent.children.push(n),
                None => root = Some(n),
            }
        } else {
            p.i += 1;
            let name = p.name()?;
            if root.is_some() {
                return Err(p.err(at, ErrKind::Syntax("루트 요소가 둘 이상이에요 / more than one root element")));
            }
            let (line, col) = p.pos(at);
            let mut n = Node { name, line, col, ..Node::default() };
            let closed = loop {
                p.ws();
                match p.s.get(p.i) {
                    None => return Err(p.err(at, ErrKind::Unclosed(n.name))),
                    Some(b'>') => {
                        p.i += 1;
                        break false;
                    }
                    Some(b'/') if p.s.get(p.i + 1) == Some(&b'>') => {
                        p.i += 2;
                        break true;
                    }
                    _ => {
                        let k = p.name()?;
                        p.ws();
                        if p.s.get(p.i) != Some(&b'=') {
                            return Err(p.err(p.i, ErrKind::Syntax("속성에 = 가 필요해요 / expected = after attribute")));
                        }
                        p.i += 1;
                        p.ws();
                        let q = match p.s.get(p.i) {
                            Some(&q @ (b'"' | b'\'')) => q,
                            _ => return Err(p.err(p.i, ErrKind::Syntax("속성값에 따옴표가 필요해요 / expected quoted value"))),
                        };
                        p.i += 1;
                        let st = p.i;
                        while p.i < p.s.len() && p.s[p.i] != q {
                            p.i += 1;
                        }
                        if p.i >= p.s.len() {
                            return Err(p.err(st, ErrKind::Syntax("따옴표가 닫히지 않았어요 / unclosed quote")));
                        }
                        let raw = String::from_utf8_lossy(&p.s[st..p.i]).into_owned();
                        p.i += 1;
                        let v = decode(&raw).map_err(|e| p.err(st, ErrKind::Entity(e)))?;
                        n.attrs.push((k, v));
                    }
                }
            };
            if closed {
                match stack.last_mut() {
                    Some(parent) => parent.children.push(n),
                    None => root = Some(n),
                }
            } else if stack.len() >= 200 {
                return Err(p.err(at, ErrKind::Syntax("요소가 너무 깊게 중첩됐어요 / nesting too deep")));
            } else {
                stack.push(n);
            }
        }
    }
    if let Some(open) = stack.pop() {
        return Err(Error::new(open.line, open.col, ErrKind::Unclosed(open.name)));
    }
    root.ok_or(Error::new(1, 1, ErrKind::Empty))
}
