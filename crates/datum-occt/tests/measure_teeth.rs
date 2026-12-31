//! Run in release mode with --nocapture. All times are seconds.
#![cfg(not(debug_assertions))]

use datum_core::gear::GearTeeth;
use datum_core::geom::{gear_body, smooth_gear, GeometryBackend, GeometryResult, Handle};
use datum_occt::OcctBackend;
use std::f64::consts::PI;
use std::time::Instant;

fn build(b: &mut OcctBackend, g: GearTeeth, smooth: bool) -> GeometryResult<Handle> {
    let diameter = g.teeth as f64 + 16.0;
    if smooth {
        smooth_gear(b, g, diameter)
    } else {
        gear_body(b, g, diameter)
    }
}

fn trial(g: GearTeeth, smooth: bool) -> GeometryResult<[f64; 10]> {
    let mut b = OcctBackend::new();
    let start = Instant::now();
    let body = build(&mut b, g, smooth)?;
    let build_s = start.elapsed().as_secs_f64();
    let x = if g.ring { g.radii().pitch + 4.5 } else { 0.0 };
    let drill = b.cylinder(5.0, g.width + 2.0)?;
    let drill = b.translate(drill, x, 0.0, -1.0)?;
    let start = Instant::now();
    let bored = b.cut(body, drill)?;
    let cut_s = start.elapsed().as_secs_f64();
    assert!(b.valid_single_solid(bored)?);

    let mate = GearTeeth {
        teeth: if g.ring { (g.teeth / 2).min(18) } else { 18 },
        helix_angle: -g.helix_angle,
        ring: false,
        ..g
    };
    let other = build(&mut b, mate, smooth)?;
    let (other, d) = if g.ring {
        (other, g.radii().pitch - mate.radii().pitch)
    } else {
        (
            b.rotate_z(other, PI / mate.teeth as f64)?,
            g.radii().pitch + mate.radii().pitch,
        )
    };
    let other = b.translate(other, d, 0.0, 0.0)?;
    let start = Instant::now();
    let volume = b.common_volume(body, other)?;
    let common_s = start.elapsed().as_secs_f64();
    let start = Instant::now();
    let gap = b.distance(body, other)?;
    let distance_s = start.elapsed().as_secs_f64();
    let start = Instant::now();
    let mesh = b.collision_mesh(body);
    let mesh_s = start.elapsed().as_secs_f64();
    assert!(mesh.is_some(), "no mesh for {g:?}, smooth {smooth}");
    let faces = b.face_count(body)? as f64 / g.teeth as f64;
    let path = std::env::temp_dir().join(format!("gear-{}.step", std::process::id()));
    b.write_step(body, &path)?;
    let step = std::fs::read(&path).expect("STEP contents");
    let bytes = step.len() as f64;
    let cylinders = String::from_utf8_lossy(&step)
        .matches("CYLINDRICAL_SURFACE")
        .count() as f64;
    std::fs::remove_file(path).expect("temporary STEP");
    Ok([
        build_s, cut_s, common_s, distance_s, mesh_s, faces, bytes, volume, gap, cylinders,
    ])
}

#[test]
fn old_and_smooth() {
    println!(
        "kind teeth smooth build cut common distance mesh faces/tooth bytes common_mm3 gap_mm cylinders"
    );
    for (kind, ring, helix) in [
        ("spur", false, 0.0_f64),
        ("helix", false, 20.0),
        ("ring", true, 0.0),
    ] {
        for teeth in [18, 24, 60] {
            let g = GearTeeth {
                module: 1.0,
                teeth,
                pressure_angle: 20f64.to_radians(),
                width: 4.0,
                helix_angle: helix.to_radians(),
                backlash: 0.05,
                ring,
            };
            for smooth in [false, true] {
                let trials = [(); 3].map(|()| {
                    trial(g, smooth).unwrap_or_else(|e| panic!("{kind} {teeth} {smooth}: {e}"))
                });
                let [build, cut, common, distance, mesh, faces, bytes, volume, gap, cylinders] =
                    std::array::from_fn(|i| {
                        let mut column = trials.map(|v| v[i]);
                        column.sort_by(f64::total_cmp);
                        column[1]
                    });
                println!("{kind} {teeth} {smooth} {build:.6} {cut:.6} {common:.6} {distance:.6} {mesh:.6} {faces:.3} {bytes} {volume:.7} {gap:.6} {cylinders}");
            }
        }
    }
}
