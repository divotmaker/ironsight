//! A non-blocking reader for the Mevo+ camera's live video: an MJPEG stream
//! over HTTP on port 8080.
//!
//! Requires the `feed` feature. [`FeedClient`] sends the HTTP request, reads
//! the `multipart/x-mixed-replace` response and hands out each part's bytes,
//! one JPEG image per [`poll`](FeedClient::poll). It does not decode the
//! images. The stream's frame rate follows the camera configuration
//! ([`CamConfig::streaming_framerate`](crate::protocol::camera::CamConfig));
//! [`CamConfig::alignment_preset`](crate::protocol::camera::CamConfig::alignment_preset)
//! streams at 20 fps.
//!
//! ```no_run
//! use std::time::Duration;
//! use ironsight::feed::FeedClient;
//!
//! let mut feed = FeedClient::connect([192, 168, 2, 1].into(), Duration::from_secs(5))?;
//! loop {
//!     if let Some(jpeg) = feed.poll()? {
//!         println!("frame: {} bytes", jpeg.len());
//!     }
//! }
//! # Ok::<(), ironsight::feed::FeedError>(())
//! ```

use std::io::{self, Read, Write};
use std::net::{IpAddr, SocketAddr, TcpStream};
use std::time::Duration;

/// The camera's HTTP port.
pub const DEFAULT_PORT: u16 = 8080;
/// The path of the MJPEG stream.
pub const STREAM_PATH: &str = "/?action=stream";
/// Longest response or part header block accepted.
pub const MAX_HEADER_LEN: usize = 16 * 1024;
/// Largest part accepted.
pub const MAX_FRAME_LEN: usize = 8 * 1024 * 1024;

/// Why the feed stopped.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum FeedError {
    /// An I/O error other than `WouldBlock`.
    #[error("feed I/O error: {0}")]
    Io(#[from] io::Error),
    /// The camera closed the stream, or ended it with the closing boundary.
    #[error("the camera closed the feed")]
    Disconnected,
    /// The response is not an MJPEG stream: a status other than 200, no
    /// `multipart/x-mixed-replace` content type or no boundary, or a header
    /// block longer than [`MAX_HEADER_LEN`].
    #[error("not an MJPEG stream: {0}")]
    Http(String),
    /// A part is longer than [`MAX_FRAME_LEN`].
    #[error("feed frame of {0} bytes or more is too large")]
    FrameTooLarge(usize),
}

/// Where the reader is in the response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Sending the request.
    Request,
    /// Reading the response's status line and headers.
    Response,
    /// Looking for the next boundary line and the part headers after it.
    Boundary,
    /// Reading a part's body: `Some(len)` from its `Content-Length`, `None`
    /// up to the next boundary.
    Body(Option<usize>),
}

/// A non-blocking reader for the camera's MJPEG stream. See the [module
/// docs](self).
///
/// Generic over the stream so a test can run it on an in-memory one. The
/// stream must not block on reads (return `WouldBlock` when it has
/// nothing); [`connect`](FeedClient::connect) sets a `TcpStream`
/// non-blocking.
pub struct FeedClient<S: Read + Write> {
    stream: S,
    state: State,
    /// The request bytes and how many of them are written.
    request: Vec<u8>,
    written: usize,
    /// Received bytes not yet consumed.
    buf: Vec<u8>,
    /// `--` and the boundary, once the response headers are read.
    delimiter: Vec<u8>,
    /// Where the search for the next boundary resumes in `buf`, so a part
    /// without a `Content-Length` is scanned once.
    scan_from: usize,
}

impl<S: Read + Write> std::fmt::Debug for FeedClient<S> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FeedClient")
            .field("state", &self.state)
            .field("buffered", &self.buf.len())
            .finish_non_exhaustive()
    }
}

impl FeedClient<TcpStream> {
    /// Connect to the camera's stream at `ip`, port [`DEFAULT_PORT`],
    /// waiting at most `timeout`, and set the stream non-blocking. The
    /// request goes out on the first [`poll`](Self::poll).
    ///
    /// # Errors
    ///
    /// [`FeedError::Io`] when the connect fails.
    pub fn connect(ip: IpAddr, timeout: Duration) -> Result<Self, FeedError> {
        let addr = SocketAddr::new(ip, DEFAULT_PORT);
        let stream = TcpStream::connect_timeout(&addr, timeout)?;
        let _ = stream.set_nodelay(true);
        stream.set_nonblocking(true)?;
        Ok(Self::new(stream, &addr.to_string()))
    }
}

impl<S: Read + Write> FeedClient<S> {
    /// Read the stream on `stream`, an open connection to the camera's HTTP
    /// port; `host` is the request's `Host` header (`"192.168.2.1:8080"`).
    /// The request goes out on the first [`poll`](Self::poll).
    pub fn new(stream: S, host: &str) -> Self {
        Self {
            stream,
            state: State::Request,
            request: format!("GET {STREAM_PATH} HTTP/1.1\r\nHost: {host}\r\n\r\n").into_bytes(),
            written: 0,
            buf: Vec::new(),
            delimiter: Vec::new(),
            scan_from: 0,
        }
    }

    /// Borrow the underlying stream.
    pub fn stream(&self) -> &S {
        &self.stream
    }

    /// The next JPEG image, or `None` when no whole one has arrived yet.
    /// Sends what is left of the request first. Images already received are
    /// handed out, one per call, before the stream is read again.
    ///
    /// # Errors
    ///
    /// Any [`FeedError`]. The feed is over after an error; connect again.
    pub fn poll(&mut self) -> Result<Option<Vec<u8>>, FeedError> {
        if self.state == State::Request && !self.send_request()? {
            return Ok(None);
        }
        let mut chunk = [0u8; 64 * 1024];
        loop {
            if let Some(frame) = self.parse()? {
                return Ok(Some(frame));
            }
            match self.stream.read(&mut chunk) {
                Ok(0) => return Err(FeedError::Disconnected),
                Ok(n) => self.buf.extend_from_slice(&chunk[..n]),
                Err(e) if is_would_block(&e) => return Ok(None),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e.into()),
            }
        }
    }

    /// Write what is left of the request. Returns whether it is all out.
    fn send_request(&mut self) -> Result<bool, FeedError> {
        while self.written < self.request.len() {
            match self.stream.write(&self.request[self.written..]) {
                Ok(0) => return Err(FeedError::Disconnected),
                Ok(n) => self.written += n,
                Err(e) if is_would_block(&e) => return Ok(false),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e.into()),
            }
        }
        self.stream.flush()?;
        self.state = State::Response;
        Ok(true)
    }

    /// Consume what `buf` holds; return an image once a whole one is there.
    fn parse(&mut self) -> Result<Option<Vec<u8>>, FeedError> {
        loop {
            match self.state {
                State::Request => return Ok(None),
                State::Response => {
                    let Some(headers) = self.take_headers(0)? else {
                        return Ok(None);
                    };
                    self.delimiter = response_delimiter(&headers)?;
                    self.state = State::Boundary;
                }
                State::Boundary => {
                    let Some(at) = find(&self.buf, &self.delimiter, 0) else {
                        // Keep what could be the start of a split boundary.
                        let keep = self.delimiter.len().saturating_sub(1);
                        let drop = self.buf.len().saturating_sub(keep);
                        self.buf.drain(..drop);
                        return Ok(None);
                    };
                    let line = at + self.delimiter.len();
                    if self.buf.len() < line + 2 {
                        self.buf.drain(..at);
                        return Ok(None);
                    }
                    if &self.buf[line..line + 2] == b"--" {
                        return Err(FeedError::Disconnected);
                    }
                    // The rest of the boundary line, then the part headers
                    // up to the empty line (none: the line ends at once).
                    let Some(eol) = find(&self.buf, b"\r\n", line) else {
                        if self.buf.len() - line > MAX_HEADER_LEN {
                            return Err(header_too_long());
                        }
                        self.buf.drain(..at);
                        return Ok(None);
                    };
                    let headers_at = eol + 2;
                    if self.buf.len() < headers_at + 2 {
                        self.buf.drain(..at);
                        return Ok(None);
                    }
                    let headers = if self.buf[headers_at..].starts_with(b"\r\n") {
                        self.buf.drain(..headers_at + 2);
                        String::new()
                    } else {
                        let Some(headers) = self.take_headers(headers_at)? else {
                            self.buf.drain(..at);
                            return Ok(None);
                        };
                        headers
                    };
                    let len = content_length(&headers)?;
                    self.scan_from = 0;
                    self.state = State::Body(len);
                }
                State::Body(Some(len)) => {
                    if self.buf.len() < len {
                        return Ok(None);
                    }
                    let frame = self.buf.drain(..len).collect();
                    self.state = State::Boundary;
                    return Ok(Some(frame));
                }
                State::Body(None) => {
                    let mut end = b"\r\n".to_vec();
                    end.extend_from_slice(&self.delimiter);
                    let Some(at) = find(&self.buf, &end, self.scan_from) else {
                        if self.buf.len() > MAX_FRAME_LEN {
                            return Err(FeedError::FrameTooLarge(self.buf.len()));
                        }
                        self.scan_from = self.buf.len().saturating_sub(end.len() - 1);
                        return Ok(None);
                    };
                    let frame = self.buf[..at].to_vec();
                    // Leave the boundary for the next part.
                    self.buf.drain(..at + 2);
                    self.state = State::Boundary;
                    return Ok(Some(frame));
                }
            }
        }
    }

    /// The header block at `from` in `buf`, up to and without the empty line
    /// that ends it, with `buf` drained past that line; `None` while the
    /// empty line has not arrived.
    fn take_headers(&mut self, from: usize) -> Result<Option<String>, FeedError> {
        let Some(end) = find(&self.buf, b"\r\n\r\n", from) else {
            if self.buf.len() - from > MAX_HEADER_LEN {
                return Err(header_too_long());
            }
            return Ok(None);
        };
        if end - from > MAX_HEADER_LEN {
            return Err(header_too_long());
        }
        let headers = String::from_utf8_lossy(&self.buf[from..end]).into_owned();
        self.buf.drain(..end + 4);
        Ok(Some(headers))
    }
}

fn is_would_block(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
    )
}

fn header_too_long() -> FeedError {
    FeedError::Http(format!("header block longer than {MAX_HEADER_LEN} bytes"))
}

/// The first position of `needle` in `hay` at or after `from`.
fn find(hay: &[u8], needle: &[u8], from: usize) -> Option<usize> {
    hay.get(from..)?
        .windows(needle.len())
        .position(|w| w == needle)
        .map(|i| i + from)
}

/// The value of header `name` (case-insensitive) in a header block.
fn header<'a>(headers: &'a str, name: &str) -> Option<&'a str> {
    headers.lines().find_map(|line| {
        let (key, value) = line.split_once(':')?;
        key.trim()
            .eq_ignore_ascii_case(name)
            .then_some(value.trim())
    })
}

/// `--` and the boundary of a 200 `multipart/x-mixed-replace` response.
fn response_delimiter(headers: &str) -> Result<Vec<u8>, FeedError> {
    let status = headers.lines().next().unwrap_or_default();
    let mut words = status.split_whitespace();
    let version = words.next().unwrap_or_default();
    let code = words.next().unwrap_or_default();
    if !version.starts_with("HTTP/") || code != "200" {
        return Err(FeedError::Http(format!("status line {status:?}")));
    }
    let content_type = header(headers, "content-type")
        .ok_or_else(|| FeedError::Http("no content type".to_owned()))?;
    let mut params = content_type.split(';');
    let media = params.next().unwrap_or_default().trim();
    if !media.eq_ignore_ascii_case("multipart/x-mixed-replace") {
        return Err(FeedError::Http(format!("content type {content_type:?}")));
    }
    let boundary = params
        .find_map(|p| {
            let (key, value) = p.split_once('=')?;
            key.trim()
                .eq_ignore_ascii_case("boundary")
                .then(|| value.trim().trim_matches('"'))
        })
        .filter(|b| !b.is_empty())
        .ok_or_else(|| FeedError::Http(format!("no boundary in {content_type:?}")))?;
    Ok(format!("--{boundary}").into_bytes())
}

/// A part's `Content-Length`, when it has one.
fn content_length(headers: &str) -> Result<Option<usize>, FeedError> {
    let Some(value) = header(headers, "content-length") else {
        return Ok(None);
    };
    let len: usize = value
        .parse()
        .map_err(|_| FeedError::Http(format!("content length {value:?}")))?;
    if len > MAX_FRAME_LEN {
        return Err(FeedError::FrameTooLarge(len));
    }
    Ok(Some(len))
}

#[cfg(test)]
mod tests;
