#![cfg_attr(not(feature = "std"), no_std)]

#[cfg(feature = "std")]
mod schema;

#[cfg(feature = "std")]
pub use schema::*;

include!(concat!(env!("OUT_DIR"), "/card_consts.rs"));
