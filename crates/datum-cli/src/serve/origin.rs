//! Which websites the viewer answers. Any website can make the user's browser connect to this
//! computer; the browser then says where it connects to (`Host`) and who asked (`Origin`).

use std::net::{Ipv4Addr, Ipv6Addr};

use axum::extract::Request;
use axum::http::uri::Authority;
use axum::http::{header, HeaderMap, HeaderName, HeaderValue, StatusCode};
use axum::middleware::Next;
use axum::response::{IntoResponse, Response};

const FOREIGN: &str = "another website asked for it";
const DOMAIN: &str =
    "its address is a full domain name, and a website can point such a name at this computer";
const UNCLEAR: &str = "the request does not say clearly where it goes or who asked for it";

/// Answers with 403 what does not come from the viewer's own page.
pub(super) async fn own_page_only(request: Request, next: Next) -> Response {
    let asked = request.headers();
    let Err(why) = check(asked, request.uri().path() == "/ws") else {
        return next.run(request).await;
    };
    let said = |name| -> Vec<_> {
        let values = asked.get_all(name).into_iter();
        values
            .map(|v| String::from_utf8_lossy(v.as_bytes()))
            .collect()
    };
    // `?` escapes control characters.
    let (host, origin) = (said(header::HOST), said(header::ORIGIN));
    tracing::warn!(?host, ?origin, why, "connection refused");
    let page = format!(
        "The datum viewer refused this: {why}.\n\n\
         Open the viewer by an IP address, as localhost, or by a computer name that has no dot \
         or ends in .local.\n\n\
         To let in every website and every host name, start `datum mcp` or `datum configure` \
         with --any-origin, or set DATUM_VIEWER_ANY_ORIGIN=1 for it.\n"
    );
    (StatusCode::FORBIDDEN, page).into_response()
}

/// Whether a request is answered, else why not. A browser sends an `Origin` with every WebSocket
/// but none with a page it opens, so without one only a `socket` is surely asked for by a program
/// that is no browser.
fn check(asked: &HeaderMap, socket: bool) -> Result<(), &'static str> {
    let host = only(asked, header::HOST)?;
    let origin = only(asked, header::ORIGIN)?;
    if origin.is_none() && (socket || host.is_none()) {
        return Ok(());
    }
    let host = host.and_then(|h| Authority::try_from(h.as_bytes()).ok());
    let host = host.ok_or(UNCLEAR)?;
    if let Some(origin) = origin {
        let website = origin.to_str().ok().and_then(|o| o.split_once("://"));
        let website = website.and_then(|(_, at)| Authority::try_from(at).ok());
        if website.ok_or(UNCLEAR)? != host {
            return Err(FOREIGN);
        }
    }
    if is_local(host.host()) {
        Ok(())
    } else {
        Err(DOMAIN)
    }
}

fn only(asked: &HeaderMap, name: HeaderName) -> Result<Option<&HeaderValue>, &'static str> {
    let mut values = asked.get_all(name).into_iter();
    let first = values.next();
    values.next().map_or(Ok(first), |_| Err(UNCLEAR))
}

/// An IP address (v6 in brackets), or a name that nobody can register on the internet.
fn is_local(host: &str) -> bool {
    match host.strip_prefix('[').and_then(|h| h.strip_suffix(']')) {
        Some(v6) => v6.parse::<Ipv6Addr>().is_ok(),
        None => {
            !host.contains('.')
                || host.to_ascii_lowercase().ends_with(".local")
                || host.parse::<Ipv4Addr>().is_ok()
        }
    }
}
