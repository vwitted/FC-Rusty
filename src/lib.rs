// lib.rs — Library root for fc-rusty
//
// Exposes control algorithms and simulation modules for use by
// both the firmware binary and desktop simulation examples.
//
// The firmware binary (main.rs) has its own module declarations
// for drivers and embassy-specific code.

// no_std for embedded builds; fall back to std during `cargo test`
// so the test harness and panic handler are available on host.
#![cfg_attr(not(test), no_std)]

// Bench motor-test mode. The firmware `run()` lives in the binary's module
// tree (it needs the embassy DShot driver); here we expose only the pure
// config layer for host tests. `main.rs` declares the module under the
// `motor-test` feature for the firmware build.
#[cfg(test)]
pub mod motor_test;

// MPC solve-time bench. As with motor_test, the firmware run() is compiled
// into the binary under its feature; here only the pure parts are tested.
#[cfg(test)]
pub mod mpc_bench;

// Versioned flash config store. `record` is pure (host-tested); the
// firmware flash wrapper lives in main.rs's module tree (needs embassy).
pub mod persist {
    pub mod record;
}

// Aircraft descriptions. The controllers and the simulator are handed one;
// neither names a particular frame.
pub mod airframe;
pub mod airframes;

pub mod control {
    pub mod allocation;
    pub mod altitude;
    pub mod arm_origin;
    pub mod arming;
    pub mod attitude;
    pub mod cal_led;
    pub mod force_observer;
    pub mod indi;
    pub mod mag_cal;
    pub mod mixer;
    pub mod modes;
    pub mod online_id;
    pub mod pid;
    pub mod mpc;
    pub mod position;
    pub mod rotor;
    pub mod stack;
    pub mod sync_filter;
    pub mod traj_mpc;
    pub mod trajectory;
}

// Plant characterisation: the record format a capture writes, and the
// fit that turns one into Airframe figures. Both pure and host-tested; the
// capture that produces the data lives in the motor-test firmware.
pub mod blackbox;
pub mod flight_log;
pub mod imu_capture;
pub mod plant_capture;
pub mod plant_fit;
pub mod plant_log;

pub mod drivers {
    pub mod dshot_bb_decode;
    pub mod dshot_bb_frame;
    pub mod dshot_frame;
    pub mod orientation;
    pub mod nmea;
    // Host-testable halves of the magnetometer stack. The I2C
    // transactions inside qmc5883l/qmc5883p/hmc5883l are behind `firmware`; the register
    // packing and sample decoding are not, and those are the parts that
    // are worth testing against the datasheet.
    pub mod mag;
    pub mod qmc5883l;
    pub mod qmc5883p;
    pub mod hmc5883l;
    pub mod ist8310;
    // The UBX parser is pure too, and the M8030 on the SE100 speaks it.
    pub mod ubx;
    pub mod gps_adapt;
    // PTGC-12X rangefinder: protocol and link-state tracking are pure.
    pub mod ptgc12x;
    // Source-agnostic range reading published to the estimator.
    pub mod range;
}

pub mod estimation;
pub mod gps_accel;

pub mod attitude_mekf;
pub mod accel_mirror;
pub mod gps_latency;

pub mod imu_filter;

pub mod conventions;

pub mod sim {
    #[path = "sim.rs"]
    mod sim;
    #[path = "sensors.rs"]
    pub mod sensors;
    #[path = "mag_sim.rs"]
    pub mod mag_sim;
    #[path = "conditions.rs"]
    pub mod conditions;
    #[path = "degrade.rs"]
    pub mod degrade;
    #[path = "dual_imu.rs"]
    pub mod dual_imu;
    #[path = "harness.rs"]
    pub mod harness;
    #[path = "est_eval.rs"]
    pub mod est_eval;
    pub use sim::*;
}
