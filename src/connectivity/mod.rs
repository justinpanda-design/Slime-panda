//! Offline Wi-Fi receive-side evaluation: a seeded virtual-time channel drives the
//! production `tracking::Board` the way `server.rs` does (2 ms ticks, arrival
//! time as the board clock). Test-only, no sockets, no wall clock except the
//! per-tick cost measurement. See docs/connectivity.md.
#![cfg(test)]
mod channel;
mod sim;
mod tests;
mod timing;
