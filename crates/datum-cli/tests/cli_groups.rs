//! A group that is moved as a whole (`move(union(a, b), …)`) says where its parts stand, not what they are:
//! `datum assembly` has to say of it what it says of the same parts listed by themselves. Where it does not
//! yet, [`OPEN`] has the design and its issue.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::Command;

mod designs;
mod groups;
#[macro_use]
mod in_parts;

use groups::cubes::Machine;

/// What `datum` says of a design.
struct Said {
    exit: Option<i32>,
    stdout: String,
    /// With what is on stderr behind it.
    text: String,
}

fn datum(command: &str, design: &Path, more: &[&Path]) -> Said {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg(command)
        .arg(design)
        .args(more)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let [stdout, stderr] = [&out.stdout, &out.stderr].map(|s| String::from_utf8_lossy(s));
    Said {
        exit: out.status.code(),
        text: format!("{stdout}{stderr}"),
        stdout: stdout.into_owned(),
    }
}

/// How the group of all parts of an example stands in the machine.
const STANDS: [(&str, &str, &str); 2] = [
    ("moved", "move(", ", 100mm, 20mm, 0mm)"),
    ("turned", "rotate(", ", 0, 0, 1, 90deg)"),
];

// What is not done in a group yet, or refused there.
const COLLISION: &str = "#529: its parts are not held against each other";
const ORDER: &str = "the order of its parts is not searched";
const MOTION: &str = "its joints are not swept";
const SCREWS: &str = "#436: its screws have no step and no tool room";
const NEST: &str = "#449: a nest that a cover closes is not proven";
const SPRINGS: &str = "#498: a spring is refused (E0831)";
const DOVETAIL: &str = "a dovetail is refused (E0794)";
const RIDE: &str = "a ride and its printed joints are refused (E0751, E0723)";
const PLATES: &str = "its plates are refused as one part (E0512)";
const MATERIAL: &str = "the material of the assembly does not reach its parts (E0804)";

/// The examples whose group is not told as their list is: the exit code of the group, moved or turned, and why.
/// One that is told alike must not be here.
const OPEN: &[(&str, i32, &[&str])] = &[
    ("bayonet_mount.datum", 0, &[ORDER]),
    ("blocked_screw.datum", 0, &[SCREWS]),
    ("bolted_assembly", 0, &[SCREWS, COLLISION]),
    ("colliding_gears.datum", 0, &[COLLISION]),
    ("compression_spring.datum", 1, &[SPRINGS]),
    ("compression_spring_travel.datum", 1, &[SPRINGS]),
    ("disc_spring.datum", 1, &[SPRINGS]),
    ("dovetail_split_block.datum", 1, &[DOVETAIL, SCREWS]),
    ("extension_spring.datum", 1, &[SPRINGS]),
    ("gear_chain.datum", 0, &[COLLISION, ORDER]),
    ("gear_pair", 0, &[COLLISION, ORDER]),
    ("gear_train.datum", 0, &[COLLISION, ORDER]),
    ("glued_assembly.datum", 3, &[NEST]),
    ("import_connect.datum", 1, &[COLLISION]),
    ("indeterminate_obligation.datum", 3, &[COLLISION, ORDER]),
    ("interference_demo.datum", 1, &[COLLISION, ORDER]),
    ("lap_dovetail_block.datum", 1, &[DOVETAIL, SCREWS]),
    ("laser_plate_stack.datum", 1, &[PLATES]),
    ("laser_slot_stand.datum", 1, &[PLATES]),
    ("loose_bracket.datum", 1, &[COLLISION, ORDER]),
    ("optimize_clearance.datum", 0, &[COLLISION, ORDER]),
    ("panel_mount_nut.datum", 0, &[COLLISION, ORDER]),
    ("path_rail_drive.datum", 0, &[MOTION, COLLISION, ORDER]),
    ("printed_coil_spring.datum", 1, &[SPRINGS]),
    ("printed_leaf_spring.datum", 1, &[SPRINGS]),
    ("printed_leaf_stem.datum", 1, &[SPRINGS]),
    ("printed_living_hinge.datum", 1, &[SPRINGS]),
    ("robot_arm.datum", 0, &[MOTION, COLLISION, ORDER]),
    ("spaced_gears.datum", 0, &[COLLISION, ORDER]),
    ("spring_o_ring.datum", 1, &[SPRINGS]),
    ("spring_plunger.datum", 1, &[SPRINGS]),
    ("stand_in_chain.datum", 1, &[RIDE]),
    ("stand_in_gate.datum", 1, &[MATERIAL, RIDE]),
    ("stand_in_locked_chain.datum", 1, &[RIDE]),
    ("torsion_spring.datum", 1, &[SPRINGS]),
    ("wave_spring.datum", 1, &[SPRINGS]),
];

/// Examples whose last assembly is not all of the machine, or has parts that a `union` does not take.
const NO_GROUP: [&str; 2] = ["gripper.datum", "sub_assembly.datum"];

/// The last `assembly(…)` of the source that an `emit`, a `return` or a `let` has, as a range of bytes.
fn last_assembly(source: &str) -> Option<std::ops::Range<usize>> {
    let is_code = |at: usize| {
        let line = &source[source[..at].rfind('\n').map_or(0, |i| i + 1)..at];
        let before = ["emit ", "return ", "= "];
        !line.contains("//") && before.iter().any(|b| line.ends_with(b))
    };
    let mut all = source.rmatch_indices("assembly(").map(|(at, _)| at);
    let from = all.find(|&at| is_code(at))?;
    let mut open = 0;
    let end = source[from..].char_indices().find(|(_, c)| {
        open += i32::from(*c == '(') - i32::from(*c == ')');
        *c == ')' && open == 0
    })?;
    Some(from..from + end.0 + 1)
}

/// The files of an example: itself, or those of its module.
fn files(example: &Path) -> Vec<PathBuf> {
    if example.is_file() {
        return vec![example.to_path_buf()];
    }
    let entries = std::fs::read_dir(example).expect("read a module");
    let mut files: Vec<PathBuf> = entries.map(|e| e.expect("an entry").path()).collect();
    files.retain(|f| f.extension().is_some_and(|x| x == "datum"));
    files.sort();
    files
}

/// The examples with an assembly, each with the file that has it.
fn assemblies() -> Vec<(PathBuf, PathBuf)> {
    let mut found = Vec::new();
    for example in in_parts::examples() {
        // (The files of a module are no designs by themselves.)
        let name = in_parts::example_name(&example);
        if name.contains('/') || NO_GROUP.contains(&name.as_str()) {
            continue;
        }
        let has_one = |f: &PathBuf| last_assembly(&read(f)).is_some();
        let file = files(&example).into_iter().rfind(has_one);
        found.extend(file.map(|file| (example, file)));
    }
    assert!(found.len() >= 40, "the list looks wrong: {found:?}");
    found
}

fn read(file: &Path) -> String {
    std::fs::read_to_string(file).expect("read a source")
}

fn copy_all(from: &Path, to: &Path) {
    std::fs::create_dir_all(to).expect("a directory");
    for entry in std::fs::read_dir(from).expect("read a directory") {
        let from = entry.expect("an entry").path();
        let to = to.join(from.file_name().expect("a name"));
        if from.is_dir() {
            copy_all(&from, &to);
        } else {
            std::fs::copy(&from, &to).expect("copy a file");
        }
    }
}

/// The lines of a report without what is another one for each way to write the machine: the names and the numbers
/// of shapes, the places in the source, and how many parts the assembly has.
fn verdict(said: &Said) -> Vec<String> {
    let lines = said.text.lines().filter(|l| !l.starts_with([' ', '\t']));
    let lines = lines.filter(|l| !(l.starts_with("OK: ") && l.contains(" compiled; ")));
    let without = |line: &str| {
        let mut line = line.to_string();
        while let Some(at) = line.find(" (shape ") {
            let end = at + line[at..].find(')').expect("the number ends") + 1;
            let name = line[..at].rfind(" `").filter(|_| line[..at].ends_with('`'));
            line.replace_range(name.unwrap_or(at)..end, "");
        }
        line
    };
    let lines = lines.filter(|l| !l.contains("` rejected with "));
    lines.map(without).collect()
}

/// What is bought and glued, without the list of the named parts: that counts the members of the assembly.
fn bought(design: &Path) -> Option<String> {
    let said = datum("bom", design, &[]);
    let whole = said.stdout.split("named parts:").next().map(str::to_string);
    whole.filter(|_| said.exit == Some(0))
}

/// The first line that only one of two reports has.
fn first_difference(list: &[String], group: &[String]) -> String {
    let shown = |line: Option<&String>| line.map_or("the end".into(), |l| format!("`{l}`"));
    let at = (0..)
        .find(|&i| list.get(i) != group.get(i))
        .expect("they differ");
    let [list, group] = [list, group].map(|all| shown(all.get(at)));
    format!("listed: {list}\n    group: {group}")
}

// Value: protects=what `datum assembly` and `datum bom` say of an example does not change when all its parts are put
// into one group that is moved or turned as a whole, and what is still told otherwise is written down with its issue;
// fails_when=an example gets another answer as a group than [`OPEN`] says, or an entry of it is told as its list
// is, or the group needs other screws; why_new=every check walked through groups by itself, and nothing held the two forms against each other;
// seam=none; no_claim=the lines of the designs in [`OPEN`], groups beside other parts (the machines of cubes)
check_in_parts!(an_example_as_one_group_is_told_as_its_list, as_one_group);

fn as_one_group(part: usize, parts: usize) {
    let cases = assemblies();
    let known = |name: &str| cases.iter().any(|(c, _)| in_parts::example_name(c) == name);
    for (name, ..) in OPEN {
        assert!(known(name), "{name} is no example with an assembly");
    }
    let dir = designs::scratch("as_one_group");
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    copy_all(&examples, &dir);
    let paths: Vec<PathBuf> = cases.iter().map(|(example, _)| example.clone()).collect();
    in_parts::check_part("as one group", &paths, part, parts, |n, example| {
        let name = in_parts::example_name(example);
        let below = |p: &Path| dir.join(in_parts::example_name(p));
        let (design, file) = (below(example), below(&cases[n].1));
        let list = datum("assembly", &design, &[]);
        let list_bought = bought(&design);
        let source = read(&file);
        let at = last_assembly(&source).expect("an assembly");
        let mut out = Vec::new();
        for (how, before, after) in STANDS {
            let parts = source[at.clone()]
                .strip_prefix("assembly")
                .expect("its name");
            let mut group = source.clone();
            group.replace_range(
                at.clone(),
                &format!("assembly({before}union{parts}{after})"),
            );
            std::fs::write(&file, group).expect("write the group");
            let group = datum("assembly", &design, &[]);
            // (A group that is refused has none: its exit code is in OPEN.)
            let group_bought = bought(&design);
            if group.exit != Some(1) && group_bought != list_bought {
                out.push(format!(
                    "{how}: bought {group_bought:?}, listed {list_bought:?}"
                ));
            }
            let [is, want] = [&group, &list].map(verdict);
            let alike = group.exit == list.exit && is == want;
            match OPEN.iter().find(|(open, ..)| *open == name) {
                None if !alike => out.push(format!(
                    "{how}: exit {:?}, listed {:?}\n    {}",
                    group.exit,
                    list.exit,
                    first_difference(&want, &is)
                )),
                Some((.., why)) if alike => out.push(format!(
                    "{how}: told as its list, take it out of OPEN ({})",
                    why.join("; ")
                )),
                Some((_, exit, _)) if group.exit != Some(*exit) => {
                    out.push(format!("{how}: exit {:?}, OPEN has {exit}", group.exit))
                }
                _ => {}
            }
        }
        out
    });
    let _ = std::fs::remove_dir_all(&dir);
}

/// The first number after `before`, and what is behind it.
fn number<'t>(text: &'t str, before: &str) -> Option<(usize, &'t str)> {
    let rest = &text[text.find(before)? + before.len()..];
    let end = rest
        .find(|c: char| !c.is_ascii_digit())
        .unwrap_or(rest.len());
    Some((rest[..end].parse().ok()?, &rest[end..]))
}

/// The bodies that a report calls loose; `members`: the member that each body is in.
fn told_loose(
    machine: &Machine,
    said: &Said,
    members: &[usize],
) -> Result<BTreeSet<usize>, String> {
    let mut found = BTreeSet::new();
    let lines = said.text.lines();
    for line in lines.filter(|l| l.starts_with("LOOSE") || l.starts_with("UNPROVEN")) {
        let (member, _) = number(line, "part #").ok_or(line)?;
        let own = line
            .split_once("no connector holds `")
            .and_then(|(_, own)| {
                let (own, rest) = own.split_once("` in the group `")?;
                let rest = rest.split(':').next()?;
                Some((
                    own.to_string(),
                    number(rest, "(copy ").map(|(copy, _)| copy),
                ))
            });
        let bodies = machine
            .bodies
            .iter()
            .enumerate()
            .filter(|(i, body)| members[*i] == member && (own.is_none() || body.own == own));
        let before = found.len();
        found.extend(bodies.map(|(i, _)| i));
        if found.len() == before || line.starts_with("UNPROVEN") {
            return Err(line.into());
        }
    }
    Ok(found)
}

/// The pairs of members that a report says run into each other.
fn told_colliding(said: &Said) -> BTreeSet<[usize; 2]> {
    let lines = said.text.lines().filter(|l| l.starts_with("FAIL: parts #"));
    let pair = |line| {
        let (a, rest) = number(line, "parts #")?;
        Some([a, number(rest, "/ #")?.0])
    };
    lines.filter_map(pair).collect()
}

/// The corners of every body in a STEP file, in thousandths of a millimetre, sorted.
fn boxes_of(step: &Path) -> Vec<[i64; 6]> {
    let said = datum("inspect", step, &[]);
    let lines = said.text.lines().filter_map(|l| l.strip_prefix("  box x "));
    let corners = |line: &str| {
        let line = line.split(" (").next().expect("the ranges");
        let ranges = line
            .split_whitespace()
            .filter_map(|word| word.split_once(".."));
        let [low, high]: [Vec<i64>; 2] = [0, 1].map(|end| {
            let ends = ranges.clone().map(|range| [range.0, range.1][end]);
            ends.map(|v| (1000.0 * v.parse::<f64>().expect(line)).round() as i64)
                .collect()
        });
        <[i64; 6]>::try_from([low, high].concat()).expect(line)
    };
    let mut boxes: Vec<[i64; 6]> = lines.map(corners).collect();
    boxes.sort();
    boxes
}

/// How many random designs of each kind are made: `DATUM_GROUPS_RANDOM` or this many.
fn how_many(usual: usize) -> usize {
    let given = std::env::var("DATUM_GROUPS_RANDOM").ok();
    given.map_or(usual, |n| n.parse().expect("a number"))
}

fn random_designs(
    what: &str,
    usual: usize,
    part: usize,
    parts: usize,
    check: impl Fn(usize) -> Vec<String>,
) {
    let seeds: Vec<PathBuf> = (0..how_many(usual))
        .map(|n| PathBuf::from(format!("{n}")))
        .collect();
    in_parts::check_part(what, &seeds, part, parts, |seed, _| check(seed));
}

// Value: protects=what is loose, what collides, where every body is in the STEP and how many joints are glued
// is the same for a machine whose parts are in groups (moved, turned, mirrored, inside one another, copied) and for
// its list, and is what follows from the cells the generator put them in; fails_when=a body is not listed, or at a
// wrong place, or a connector is told to be on another one; why_new=the generators of earlier repairs were scripts
// that nobody ran again; seam=none; no_claim=bought parts, connectors that leave a freedom, hardware
check_in_parts!(random_machines_of_cubes, cubes_in_groups);

fn cubes_in_groups(part: usize, parts: usize) {
    let dir = designs::scratch("cubes_in_groups");
    random_designs("cubes in groups", 60, part, parts, |seed| {
        let machine = groups::cubes::machine(seed);
        let numbers: Vec<usize> = (0..machine.bodies.len()).collect();
        let members: Vec<usize> = machine.bodies.iter().map(|b| b.member).collect();
        let mut boxes: Vec<[i64; 6]> = (machine.bodies.iter())
            .map(|body| {
                let corners = body.corners().concat();
                std::array::from_fn(|i| (1000.0 * corners[i]).round() as i64)
            })
            .collect();
        boxes.sort();
        let mut out = Vec::new();
        for (how, source, members) in [
            ("listed", &machine.listed, &numbers),
            ("in groups", &machine.grouped, &members),
        ] {
            let design = dir.join(format!("{seed}_{}.datum", how.replace(' ', "_")));
            std::fs::write(&design, source).expect("write a design");
            let step = design.with_extension("step");
            let said = datum("assembly", &design, &[Path::new("-o"), &step]);
            let mut wrong = |what: &str, is: String, want: String| {
                if is != want {
                    out.push(format!(
                        "{how}: {what} {is}, not {want}\n{}\n{source}",
                        said.text
                    ));
                }
            };
            let loose = told_loose(&machine, &said, members);
            wrong(
                "loose",
                format!("{loose:?}"),
                format!("{:?}", Ok::<_, String>(machine.loose())),
            );
            // Two bodies of one member are not held against each other: #529.
            let pairs = machine
                .colliding()
                .into_iter()
                .map(|p| p.map(|body| members[body]));
            let pairs = pairs
                .filter(|[a, b]| a != b)
                .map(|[a, b]| [a.min(b), a.max(b)]);
            let pairs: BTreeSet<[usize; 2]> = pairs.collect();
            wrong(
                "colliding",
                format!("{:?}", told_colliding(&said)),
                format!("{pairs:?}"),
            );
            let is_right = machine.loose().is_empty() && pairs.is_empty();
            wrong(
                "exit",
                format!("{:?}", said.exit),
                format!("{:?}", Some(i32::from(!is_right))),
            );
            // (`E0503`: there is no STEP of a machine with a loose member.)
            if step.is_file() || machine.loose().is_empty() {
                wrong(
                    "boxes",
                    format!("{:?}", boxes_of(&step)),
                    format!("{boxes:?}"),
                );
            }
            let bom = datum("bom", &design, &[]);
            let glued = number(&bom.text, "adhesive for ").map_or(0, |(n, _)| n);
            wrong(
                "glued joints",
                glued.to_string(),
                machine.joints.len().to_string(),
            );
        }
        out
    });
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=`datum bom` has the screws, washers, nuts, springs and glued joints of every copy of a pair,
// and none where only one of its parts is copied; fails_when=a copy is not found, found twice, or at a wrong
// place; why_new=as above; seam=none; no_claim=a spring whose pair is only there as a copy (#498)
check_in_parts!(random_copies_of_joined_pairs, copied_pairs);

fn copied_pairs(part: usize, parts: usize) {
    let dir = designs::scratch("copied_pairs");
    random_designs("copied pairs", 96, part, parts, |seed| {
        let made = groups::copies::copies(seed);
        let design = dir.join(format!("{seed}.datum"));
        std::fs::write(&design, &made.source).expect("write a design");
        let said = datum("bom", &design, &[]);
        let pieces = number(&said.text, "total: ").and_then(|(_, rest)| number(rest, ", "));
        let glued = number(&said.text, "adhesive for ");
        let told = [pieces, glued].map(|n| n.map_or(0, |(n, _)| n));
        let want = [made.pieces, made.glued];
        if told == want && said.exit == Some(0) {
            return Vec::new();
        }
        vec![format!(
            "pieces, glued: {told:?}, not {want:?}\n{}\n{}",
            said.text, made.source
        )]
    });
    let _ = std::fs::remove_dir_all(&dir);
}
