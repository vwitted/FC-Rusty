//! The `imu-capture` build: see `imu_capture`. In the binary only, because
//! the IMU driver is.

use crate::imu_capture::*;
use crate::drivers::icm42688::{Icm42688, RawImu};
use embassy_time::{Duration, Instant, Ticker, Timer};

/// `IMU_CAPTURE=tap` or `swing`, at build time. Anything else, or
/// nothing, does not build.
const SWING: bool = match option_env!("IMU_CAPTURE") {
    Some(v) => match v.as_bytes() {
        b"tap" => false,
        b"swing" => true,
        _ => panic!("IMU_CAPTURE must be tap or swing"),
    },
    None => panic!("set IMU_CAPTURE=tap or swing: use scripts/imu-capture.sh"),
};

async fn read(a: &mut Icm42688<'static>, b: &mut Option<Icm42688<'static>>) -> Option<Counts> {
    let one = a.read_raw().await.ok()?;
    let two = match b {
        Some(b) => b.read_raw().await.ok()?,
        None => one,
    };
    let f = RawImu::averaged(&one, &two);
    Some([f.gyro[0], f.gyro[1], f.gyro[2], f.accel[0], f.accel[1], f.accel[2]])
}

/// Capture, dump, and again, until power-off. Drives no motors.
pub async fn run(mut imu1: Icm42688<'static>, mut imu2: Option<Icm42688<'static>>) -> ! {
    static mut BUF: ImuCapture<SWING_LEN> = ImuCapture::new();
    // SAFETY: this build runs this one function, once.
    let cap = unsafe { &mut *(&raw mut BUF) };
    let mut run = 0u32;
    loop {
        run += 1;
        let mut lost = 0u32;
        let fs_hz;
        if SWING {
            cap.restart(SWING_LEN);
            for s in (1..=5).rev() {
                defmt::info!("swing {=u32}: twist about 10 deg and let go, recording in {=u32} s", run, s);
                Timer::after(Duration::from_secs(1)).await;
            }
            defmt::info!("swing {=u32}: recording for 60 s", run);
            cap.trigger(0);
            let mut ticker = Ticker::every(Duration::from_hz(FS_HZ as u64));
            let start = Instant::now();
            loop {
                let (mut sum, mut n) = ([0i32; 6], 0i32);
                for _ in 0..SWING_EVERY {
                    ticker.next().await;
                    match read(&mut imu1, &mut imu2).await {
                        Some(s) => {
                            n += 1;
                            for i in 0..6 {
                                sum[i] += s[i] as i32;
                            }
                        }
                        None => lost += 1,
                    }
                }
                if cap.push(sum.map(|v| (v / n.max(1)) as i16)) {
                    break;
                }
            }
            fs_hz = SWING_LEN as f32 * 1e6 / start.elapsed().as_micros() as f32;
        } else {
            cap.restart(TAP_LEN);
            let mut tap = TapDetector::new();
            defmt::info!("tap {=u32}: hold still, then tap once", run);
            let mut ticker = Ticker::every(Duration::from_hz(FS_HZ as u64));
            let mut start = None;
            loop {
                ticker.next().await;
                let Some(s) = read(&mut imu1, &mut imu2).await else {
                    lost += 1;
                    continue;
                };
                if start.is_none() && tap.push(&s) {
                    cap.trigger(TAP_BEFORE);
                    start = Some(Instant::now());
                }
                if cap.push(s) {
                    break;
                }
            }
            let after = (TAP_LEN - TAP_BEFORE) as f32;
            fs_hz = start.map_or(FS_HZ, |t| after * 1e6 / t.elapsed().as_micros() as f32);
        }
        if lost > 0 {
            defmt::warn!("{=u32} IMU readings failed; repeat this one", lost);
        }
        defmt::info!("IMUCAP_RUN,{=u32},{=str},{=f32}", run, if SWING { "swing" } else { "tap" }, fs_hz);
        for first in (0..cap.len() / PER_LINE * PER_LINE).step_by(PER_LINE) {
            let b = encode(core::array::from_fn(|i| cap.get(first + i)));
            defmt::info!("IMUCAP,{=u32},{=[u8; 48]:02x}", first as u32, b);
        }
        defmt::info!("IMUCAP_END,{=u32}", run);
        defmt::flush();
    }
}
