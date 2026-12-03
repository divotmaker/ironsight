//! [`FeedClient`] on a scripted in-memory stream.

use std::collections::VecDeque;
use std::io::{self, Read, Write};

use super::*;

/// A stream that hands out its chunks one per read, then `WouldBlock`, or
/// end of stream once closed, and records what is written to it.
#[derive(Default)]
struct Script {
    chunks: VecDeque<Vec<u8>>,
    closed: bool,
    written: Vec<u8>,
}

impl Script {
    /// `bytes` split into reads of `size` bytes.
    fn split(bytes: &[u8], size: usize) -> Self {
        Self {
            chunks: bytes.chunks(size).map(<[u8]>::to_vec).collect(),
            ..Self::default()
        }
    }

    fn closed(mut self) -> Self {
        self.closed = true;
        self
    }
}

impl Read for Script {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.chunks.pop_front() {
            Some(chunk) => {
                let n = chunk.len().min(buf.len());
                buf[..n].copy_from_slice(&chunk[..n]);
                if n < chunk.len() {
                    self.chunks.push_front(chunk[n..].to_vec());
                }
                Ok(n)
            }
            None if self.closed => Ok(0),
            None => Err(io::ErrorKind::WouldBlock.into()),
        }
    }
}

impl Write for Script {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.written.extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

const RESPONSE: &[u8] = b"HTTP/1.0 200 OK\r\n\
Connection: close\r\n\
Content-Type: multipart/x-mixed-replace;boundary=boundarydonotcross\r\n\
\r\n";

/// A made-up JPEG of `n` bytes: start and end markers around a body that
/// holds a CRLF and dashes, which only the boundary delimits.
fn jpeg(n: usize, fill: u8) -> Vec<u8> {
    let mut j = vec![0xFF, 0xD8];
    j.extend_from_slice(b"\r\n--boundary");
    j.resize(n - 2, fill);
    j.extend_from_slice(&[0xFF, 0xD9]);
    j
}

/// One part of the stream: the boundary line, the headers (with
/// `Content-Length` when `with_len`), the image and the CRLF after it.
fn part(image: &[u8], with_len: bool) -> Vec<u8> {
    let mut p = b"--boundarydonotcross\r\nContent-Type: image/jpeg\r\n".to_vec();
    if with_len {
        p.extend_from_slice(format!("Content-Length: {}\r\n", image.len()).as_bytes());
    }
    p.extend_from_slice(b"X-Timestamp: 1.5\r\n\r\n");
    p.extend_from_slice(image);
    p.extend_from_slice(b"\r\n");
    p
}

/// Poll until the stream has nothing more for now; every image handed out.
fn drain(feed: &mut FeedClient<Script>) -> Result<Vec<Vec<u8>>, FeedError> {
    let mut frames = Vec::new();
    while let Some(frame) = feed.poll()? {
        frames.push(frame);
    }
    Ok(frames)
}

/// The request is a GET of the stream path, and parts with and without a
/// `Content-Length` come out whole at every read size, down to one byte,
/// so every boundary and header is split across reads.
#[test]
fn parts_come_out_whole_however_the_reads_split_them() {
    let images = [jpeg(300, 0x11), jpeg(5, 0x22), jpeg(1000, 0x33)];
    for with_len in [true, false] {
        let mut stream = RESPONSE.to_vec();
        for image in &images {
            stream.extend_from_slice(&part(image, with_len));
        }
        // Without a length the last image ends at the next boundary.
        stream.extend_from_slice(b"--boundarydonotcross\r\n");
        for size in [1, 2, 3, 7, 22, 64, 4096] {
            let mut feed = FeedClient::new(Script::split(&stream, size), "192.168.2.1:8080");
            let frames = drain(&mut feed).expect("feed");
            assert_eq!(frames, images, "with_len {with_len} size {size}");
            assert_eq!(
                feed.stream().written,
                b"GET /?action=stream HTTP/1.1\r\nHost: 192.168.2.1:8080\r\n\r\n"
            );
        }
    }
}

/// Images that arrived in one read go out one per poll before the stream
/// is read again; a quoted boundary, header names in any case, a preamble
/// and a part with no headers are read as well.
#[test]
fn buffered_parts_go_out_one_per_poll() {
    let mut stream = b"HTTP/1.1 200 OK\r\ncontent-type: Multipart/X-Mixed-Replace; boundary=\"frame\"\r\n\r\npreamble\r\n".to_vec();
    stream.extend_from_slice(b"--frame\r\nCONTENT-LENGTH: 4\r\n\r\nabcd\r\n");
    stream.extend_from_slice(b"--frame\r\n\r\nefgh\r\n--frame\r\n");
    let mut feed = FeedClient::new(Script::split(&stream, stream.len()), "h");
    assert_eq!(feed.poll().expect("first"), Some(b"abcd".to_vec()));
    assert_eq!(feed.poll().expect("second"), Some(b"efgh".to_vec()));
    assert_eq!(feed.poll().expect("none"), None);
}

/// A closed connection is an error, not a panic: in the response headers,
/// in a part, after the last whole image, or at the closing boundary.
/// Images already received still come out first.
#[test]
fn a_closed_stream_is_an_error() {
    let image = jpeg(100, 0x44);
    let whole = [RESPONSE, &part(&image, true)].concat();
    let cases: [(&[u8], usize); 4] = [
        (&RESPONSE[..20], 0),
        (&whole[..whole.len() - 10], 0),
        (&whole, 1),
        (&[&whole[..], b"--boundarydonotcross--\r\n"].concat(), 1),
    ];
    for (bytes, images) in cases {
        let mut feed = FeedClient::new(Script::split(bytes, 16).closed(), "h");
        for _ in 0..images {
            assert_eq!(feed.poll().expect("image"), Some(image.clone()));
        }
        assert!(
            matches!(feed.poll(), Err(FeedError::Disconnected)),
            "{images}"
        );
    }
}

/// A response that is not an MJPEG stream, a header block that never ends
/// and a part that is too large are errors.
#[test]
fn a_response_that_is_not_a_stream_is_an_error() {
    let cases: [&[u8]; 4] = [
        b"HTTP/1.0 404 Not Found\r\nContent-Type: text/html\r\n\r\n",
        b"HTTP/1.0 200 OK\r\nContent-Type: image/jpeg\r\n\r\n",
        b"HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace\r\n\r\n",
        b"HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace;boundary=b\r\n\r\n--b\r\nContent-Length: 99999999\r\n\r\n",
    ];
    for bytes in cases {
        let mut feed = FeedClient::new(Script::split(bytes, bytes.len()), "h");
        let err = feed.poll().expect_err("not a stream");
        assert!(
            matches!(err, FeedError::Http(_) | FeedError::FrameTooLarge(_)),
            "{err}"
        );
    }
    let endless = [
        &b"HTTP/1.0 200 OK\r\nX: "[..],
        &vec![b'a'; MAX_HEADER_LEN + 1],
    ]
    .concat();
    let mut feed = FeedClient::new(Script::split(&endless, 4096), "h");
    assert!(matches!(drain(&mut feed), Err(FeedError::Http(_))));
}
