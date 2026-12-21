//! Run the built-in mechanism or a verified saved assembly in native Rapier.
use mecha_application::native_assembly::{demo, read_saved};
use serde_json::json;
use std::path::PathBuf;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args_os().skip(1);
    let first = args.next();
    if args.next().is_some() {
        return Err("usage: native_assembly_check [SAVED_PROJECT]".into());
    }
    let input = if let Some(path) = first {
        read_saved(&PathBuf::from(path), None, 1.0)?
    } else {
        demo()
    };
    let run = || -> Result<_, String> {
        let mut world = input.start(true, 0.6)?;
        if input.saved_sha256.is_none() {
            world.impulse(3, [0.7, 0.0, 0.0]).map_err(str::to_owned)?;
        }
        for _ in 0..360 {
            world.step().map_err(str::to_owned)?;
        }
        Ok(world.frame())
    };
    let frame = run()?;
    if frame != run()? {
        return Err("native replay diverged".into());
    }
    if input.saved_sha256.is_none() {
        if frame.joint_coordinate.len() != 3
            || !(0.15..=0.185).contains(&frame.joint_coordinate[2])
            || !(0.2..=1.23).contains(&frame.joint_coordinate[1])
        {
            return Err("unexpected hinge or slider behavior in built-in mechanism".into());
        }
    } else if frame.active_contacts == 0 {
        return Err("expected floor contact in the saved CI fixture".into());
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "schema":"mechalab.native-assembly-check.v1",
            "manifest_sha256":input.saved_sha256,
            "bodies":input.bodies.iter().zip(&frame.bodies).map(|(b,p)| json!({
                "name":b.name,"id":b.id,"position_m":p.position_m
            })).collect::<Vec<_>>(),
            "joints":input.joints.iter().zip(&frame.joint_coordinate).map(|((n,j),x)| json!({
                "name":n,"kind":format!("{:?}",j.kind),"coordinate_si":x
            })).collect::<Vec<_>>(),
            "active_contact_pairs":frame.active_contacts,
            "exact_repeat":true
        }))?
    );
    Ok(())
}
