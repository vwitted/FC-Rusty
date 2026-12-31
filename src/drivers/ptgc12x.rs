// ptgc12x.rs — PTGC-12X laser rangefinder protocol.
//
// The parser, link monitor and uncertainty model live in the shared
// `range-proto` crate (range-proto/src/ptgc12x.rs), which the range-module
// firmware also uses. Re-exported here so FC code keeps its existing paths.

pub use range_proto::ptgc12x::*;
