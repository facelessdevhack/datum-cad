//! Who may connect: requests as a browser or a program sends them, byte by byte. The server
//! itself always listens on 127.0.0.1.

use super::*;
use tokio::io::{AsyncReadExt, AsyncWriteExt};

const PAGE: &str = "GET / HTTP/1.1\r\nConnection: close\r\n";
const SOCKET: &str = "GET /ws HTTP/1.1\r\nConnection: Upgrade\r\nUpgrade: websocket\r\n\
                      Sec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n";

/// The answer to `ask` with these headers: its status and the start of the rest.
async fn answer(bench: &Bench, ask: &str, headers: &[(&str, &str)]) -> (u16, String) {
    let mut request = ask.to_string();
    for (name, value) in headers {
        request.push_str(&format!("{name}: {value}\r\n"));
    }
    request.push_str("\r\n");
    let address = bench.session.address();
    let mut stream = tokio::net::TcpStream::connect(address).await.unwrap();
    stream.write_all(request.as_bytes()).await.unwrap();
    let mut got = vec![0; 2048];
    let mut length = 0;
    // A connection for a WebSocket stays open.
    let headed = |got: &[u8]| ask == SOCKET && got.windows(4).any(|w| w == b"\r\n\r\n");
    while length < got.len() && !headed(&got[..length]) {
        match soon(stream.read(&mut got[length..])).await.unwrap() {
            0 => break,
            more => length += more,
        }
    }
    let got = String::from_utf8_lossy(&got[..length]).into_owned();
    let status = got.split(' ').nth(1).unwrap().parse().unwrap();
    (status, got.to_lowercase())
}

/// The status a browser gets for the WebSocket of a page at `origin`.
async fn connects(bench: &Bench, host: &str, origin: &str) -> u16 {
    let asked = [("Host", host), ("Origin", origin)];
    answer(bench, SOCKET, &asked).await.0
}

#[tokio::test]
async fn the_viewers_own_page_connects_at_every_local_address() {
    let bench = Bench::new().await;
    for (host, origin) in [
        ("10.0.0.56:1234", "http://10.0.0.56:1234"),
        ("[fd00::1]:1234", "http://[fd00::1]:1234"),
        ("localhost:1234", "http://localhost:1234"),
        ("127.0.0.1:1234", "http://127.0.0.1:1234"),
        ("my-desktop-pc:1234", "http://my-desktop-pc:1234"),
        ("mypc.local:1234", "http://mypc.local:1234"),
        ("MyPC.Local:1234", "http://mypc.local:1234"),
        // Behind a proxy that keeps the host.
        ("mypc.local", "https://mypc.local"),
    ] {
        assert_eq!(connects(&bench, host, origin).await, 101, "{host}");
        let (status, page) = answer(&bench, PAGE, &[("Host", host)]).await;
        assert!(status == 200 && page.contains("text/html"), "{host}");
    }
}

#[tokio::test]
async fn a_foreign_website_is_refused() {
    let bench = Bench::new().await;
    for origin in [
        "https://evil.example",
        "https://evil.example:1234",
        "http://127.0.0.1:1234",
        // Another server on this computer.
        "http://localhost:4321",
        "http://localhost",
    ] {
        let status = connects(&bench, "localhost:1234", origin).await;
        assert_eq!(status, 403, "{origin}");
    }
}

/// The website's own name leads to this computer.
#[tokio::test]
async fn a_full_domain_name_is_refused() {
    let bench = Bench::new().await;
    for host in [
        "evil.example:1234",
        "evil.example.:1234",
        "127.0.0.1.evil.example:1234",
        "mypc.local.evil.example:1234",
        "localhost.evil.example:1234",
        "evillocal.example:1234",
    ] {
        let status = connects(&bench, host, &format!("http://{host}")).await;
        assert_eq!(status, 403, "{host}");
        for path in ["/", "/datum_view.js"] {
            let ask = PAGE.replace("/ ", &format!("{path} "));
            let (status, page) = answer(&bench, &ask, &[("Host", host)]).await;
            assert_eq!(status, 403, "{host}{path}");
            for said in [
                "text/plain",
                "full domain name",
                "--any-origin",
                "datum_viewer_any_origin=1",
            ] {
                assert!(page.contains(said), "{said}: {page}");
            }
            assert!(!page.contains("evil"), "{page}");
        }
    }
}

#[tokio::test]
async fn a_program_that_is_no_browser_connects() {
    let bench = Bench::new().await;
    for host in ["localhost:1234", "evil.example:1234", "", "?"] {
        let (status, _) = answer(&bench, SOCKET, &[("Host", host)]).await;
        assert_eq!(status, 101, "{host}");
    }
    for ask in [SOCKET, PAGE] {
        let (status, _) = answer(&bench, ask, &[]).await;
        assert!(status < 300, "{status}");
    }
}

#[tokio::test]
async fn unclear_requests_are_refused() {
    let bench = Bench::new().await;
    let host = "localhost:1234";
    for origin in [
        "null",
        "",
        host,
        "http://",
        "http://localhost:1234/",
        "http://localhost:1234, http://localhost:1234",
        "http://localhost:1234 http://evil.example",
        "http://user@localhost:1234",
        "http://localhost:1234\u{e9}",
    ] {
        assert_eq!(connects(&bench, host, origin).await, 403, "{origin}");
    }
    let own = ("Origin", "http://localhost:1234");
    for headers in [
        &[own][..],
        &[("Host", host), own, own],
        &[("Host", host), own, ("Origin", "https://evil.example")],
        &[("Host", host), ("Host", host), own],
        &[("Host", host), ("Host", "evil.example")],
    ] {
        let (status, _) = answer(&bench, SOCKET, headers).await;
        assert_eq!(status, 403, "{headers:?}");
    }
    for headers in [&[("Host", "")][..], &[("Host", host), ("Host", host)]] {
        let (status, _) = answer(&bench, PAGE, headers).await;
        assert_eq!(status, 403, "{headers:?}");
    }
}

#[tokio::test]
async fn any_origin_lets_everybody_in() {
    let bench = Bench::with(|cfg| cfg.access.any_origin = true).await;
    for (host, origin) in [
        ("localhost:1234", "https://evil.example"),
        ("evil.example:1234", "http://evil.example:1234"),
        ("localhost:1234", "null"),
    ] {
        assert_eq!(connects(&bench, host, origin).await, 101, "{origin}");
    }
    let (status, _) = answer(&bench, PAGE, &[("Host", "evil.example")]).await;
    assert_eq!(status, 200);
}
