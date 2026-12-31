//! An address that stays free when a test lets it go.

use std::net::{Ipv4Addr, TcpListener};

/// A listener at an IP address of this process alone. The system gives the free ports of 127.0.0.1 to every test that asks for
/// one, so a port that was let go there can belong to another a moment later. A port belongs to its IP address, though, and on
/// Linux each of 127.0.0.0/8 is this machine. (Other systems have 127.0.0.1 only.)
pub fn listener() -> TcpListener {
    let [_, a, b, c] = std::process::id().to_be_bytes();
    // The number of a process has 22 bits at most: 127.64.0.0 to 127.127.255.255.
    let own = Ipv4Addr::new(127, 64 | a, b, c);
    let ip = if cfg!(target_os = "linux") {
        own
    } else {
        Ipv4Addr::LOCALHOST
    };
    TcpListener::bind((ip, 0)).unwrap()
}
