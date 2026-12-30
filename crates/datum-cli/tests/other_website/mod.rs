//! A page of another website that the user has open in their browser.

use tokio_tungstenite::tungstenite::client::IntoClientRequest;
use tokio_tungstenite::tungstenite::http::HeaderValue;
use tokio_tungstenite::tungstenite::Error;

/// The status it gets when it connects to the viewer at `url`.
pub async fn connects(url: &str, origin: &str) -> u16 {
    let socket = format!("{}ws", url.replace("http", "ws"));
    let mut request = socket.into_client_request().unwrap();
    let origin = HeaderValue::from_bytes(origin.as_bytes()).unwrap();
    request.headers_mut().insert("Origin", origin);
    let answer = match tokio_tungstenite::connect_async(request).await {
        Ok((_, answer)) => answer.map(|_| None),
        Err(Error::Http(answer)) => *answer,
        Err(e) => panic!("{e}"),
    };
    answer.status().as_u16()
}
