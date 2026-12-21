//! Local, bounded stdin/stdout bridge for the inert software simulation.
//! It never opens a socket or sends commands to a physical device.

use mecha_application::saved_rover_bench::{
    RoverBodies, SavedRoverBenchPlan, SimplifiedRoverMassAndShape,
};
use mecha_simulation::rover_bench::{AxleTorques, BenchConfig, RoverBench, STEP_S};
use std::{
    error::Error,
    io::{self, BufRead, Read, Write},
    path::Path,
};
use uuid::Uuid;

const SETTLE_TICKS: u32 = 120;
const MAX_HANDOFFS: usize = 100;
const MAX_LINE_BYTES: u64 = 96;
const MAX_ABS_TORQUE_NM: f64 = 0.25;
const USAGE: &str =
    "usage: rover_sil_host [PROJECT CHASSIS_BODY REAR_BODY FRONT_BODY REAR_AXLE FRONT_AXLE]";

fn input(line: &str) -> Result<(u32, f64), Box<dyn Error>> {
    if !line.ends_with('\n') || line.len() > MAX_LINE_BYTES as usize {
        return Err("unterminated or oversized bench input".into());
    }
    let mut fields = line.split_whitespace();
    let count: u32 = fields.next().ok_or("missing step count")?.parse()?;
    let torque: f64 = fields
        .next()
        .ok_or("missing signed simulated axle torque")?
        .parse()?;
    if fields.next().is_some()
        || !(2..=3).contains(&count)
        || !(-MAX_ABS_TORQUE_NM..=MAX_ABS_TORQUE_NM).contains(&torque)
    {
        return Err("bench input is outside the bounded experiment".into());
    }
    Ok((count, torque))
}

fn config() -> Result<BenchConfig, Box<dyn Error>> {
    let mut args = std::env::args_os().skip(1);
    let Some(path) = args.next() else {
        return Ok(BenchConfig::default());
    };
    let mut id = || -> Result<Uuid, Box<dyn Error>> {
        Ok(args.next().ok_or(USAGE)?.to_str().ok_or(USAGE)?.parse()?)
    };
    let ids = RoverBodies {
        chassis_body: id()?,
        rear_wheel_body: id()?,
        front_wheel_body: id()?,
        rear_axle_joint: id()?,
        front_axle_joint: id()?,
    };
    if args.next().is_some() {
        return Err(USAGE.into());
    }
    let project = mecha_project::load_project(Path::new(&path))?;
    Ok(SavedRoverBenchPlan::bind(&project, ids, SimplifiedRoverMassAndShape::default())?.config)
}

fn main() -> Result<(), Box<dyn Error>> {
    if (STEP_S - 1.0 / 120.0).abs() > f64::EPSILON {
        return Err("inert bridge requires the Rapier 120 Hz fixed step".into());
    }
    let mut bench = RoverBench::new(config()?)?;
    let settled = bench.advance(SETTLE_TICKS, AxleTorques::default())?;
    let mut stdin = io::stdin().lock();
    let mut stdout = io::stdout().lock();
    writeln!(
        stdout,
        "sample {} {:.15} {:.15}",
        settled.step, settled.chassis_xy_m[0], settled.wheel_axle_speed_rad_s[0]
    )?;
    stdout.flush()?;
    let mut line = String::new();
    for _ in 0..MAX_HANDOFFS {
        line.clear();
        if (&mut stdin).take(MAX_LINE_BYTES).read_line(&mut line)? == 0 {
            return Ok(());
        }
        let (count, torque) = input(&line)?;
        let sample = bench.advance(
            count,
            AxleTorques {
                rear_nm: torque,
                front_nm: 0.0,
            },
        )?;
        writeln!(
            stdout,
            "sample {} {:.15} {:.15}",
            sample.step, sample.chassis_xy_m[0], sample.wheel_axle_speed_rad_s[0]
        )?;
        stdout.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_only_bounded_simulator_frames() {
        assert_eq!(input("2 -0.125\n").unwrap(), (2, -0.125));
        assert_eq!(input("3 0.25\n").unwrap(), (3, 0.25));
        for invalid in [
            "2 0.2",
            "1 0\n",
            "4 0\n",
            "2 NaN\n",
            "2 0.26\n",
            "2 0 extra\n",
        ] {
            assert!(input(invalid).is_err(), "{invalid:?}");
        }
        assert!(input(&format!("{}\n", " ".repeat(96))).is_err());
    }
}
