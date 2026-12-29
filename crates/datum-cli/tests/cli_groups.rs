//! A group that is moved as a whole (`move(union(a, b), …)`) says where its parts stand, not what they are:
//! `datum assembly` has to say of it what it says of the same parts listed by themselves. Where it does not
//! yet, [`OPEN`] has the design and its issue.

use std::collections::{BTreeMap, BTreeSet};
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

/// What a group is not told alike for: its issue, and the beginnings of the lines that may be others for it.
struct Why {
    issue: &'static str,
    lines: &'static [&'static str],
}

const fn why(issue: &'static str, lines: &'static [&'static str]) -> Why {
    Why { issue, lines }
}

const COLLISION: Why = why(
    "#529: its parts are not held against each other",
    &[
        "PASS: parts #",
        "FAIL: parts #",
        "collision: ",
        "OK: assembly is fully",
        "error: the assembly has colliding",
        "error: the assembly itself",
    ],
);
const ORDER: Why = why(
    "#551: the order of its parts is not searched",
    &[
        "ORDERED: ",
        "insertion order",
        "NO-ORDER: ",
        "INDETERMINATE: insertion order",
        "INDETERMINATE: no way found for ",
        "Mounting instructions",
        "[W0369] ",
    ],
);
const MOTION: Why = why(
    "#550: its joints are not swept",
    &[
        "PASS: motion of ",
        "can move: ",
        "joint ",
        "RETAINED: ",
        "body ",
        "note: ",
    ],
);
const SCREWS: Why = why(
    "#436: its screws have no step and no tool room",
    &[
        "REACHABLE: ",
        "OBSTRUCTED: ",
        "accessibility: ",
        "PASS: washer at ",
        "PASS: panel nut of ",
        "FAIL: `ISO ",
        "[W0560] ",
    ],
);
const NEST: Why = why(
    "#449: a nest that a cover closes is not proven",
    &["RETAINED: ", "no loose parts"],
);
/// Lines that are about the members, of which a group is one.
const OF_MEMBERS: &str = "note: ";
/// The lines that sum up a report: they are others where the exit code is.
const SUMS_UP: [&str; 3] = ["OK: assembly is fully", "error: ", "warning: "];

/// What `datum assembly` says of an example as a group.
enum Open {
    /// It is refused with these errors, so many of each, and says nothing else.
    Refused(&'static [(&'static str, usize)], &'static str),
    /// It ends with this exit code. Every line that no [`Why`] has is that of the list.
    Told(i32, &'static [Why]),
}

const SPRINGS: Open = Open::Refused(&[("E0831", 1)], "#498: a spring is refused");
const PLATES: Open = Open::Refused(&[("E0512", 1)], "#555: its plates are refused as one part");
const DOVETAIL: Open = Open::Refused(&[("E0794", 2)], "#552: a dovetail is refused");
const RIDE: Open = Open::Refused(
    &[("E0723", 8), ("E0751", 1)],
    "#554, #553: a ride and its printed joints are refused",
);

/// The examples whose group is not told as their list is, moved or turned. One that is told alike must not be here.
const OPEN: &[(&str, Open)] = &[
    ("bayonet_mount.datum", Open::Told(0, &[COLLISION, ORDER])),
    (
        "blocked_screw.datum",
        Open::Told(0, &[SCREWS, COLLISION, ORDER]),
    ),
    (
        "bolted_assembly",
        Open::Told(0, &[SCREWS, COLLISION, ORDER]),
    ),
    ("colliding_gears.datum", Open::Told(0, &[COLLISION, ORDER])),
    ("compression_spring.datum", SPRINGS),
    ("compression_spring_travel.datum", SPRINGS),
    ("disc_spring.datum", SPRINGS),
    ("dovetail_split_block.datum", DOVETAIL),
    ("extension_spring.datum", SPRINGS),
    ("gear_chain.datum", Open::Told(0, &[COLLISION, ORDER])),
    ("gear_pair", Open::Told(0, &[COLLISION, ORDER])),
    ("gear_train.datum", Open::Told(0, &[COLLISION, ORDER])),
    (
        "glued_assembly.datum",
        Open::Told(3, &[NEST, SCREWS, COLLISION, ORDER]),
    ),
    ("import_connect.datum", Open::Told(1, &[COLLISION, ORDER])),
    (
        "indeterminate_obligation.datum",
        Open::Told(3, &[COLLISION, ORDER]),
    ),
    (
        "interference_demo.datum",
        Open::Told(1, &[COLLISION, ORDER]),
    ),
    ("lap_dovetail_block.datum", DOVETAIL),
    ("laser_plate_stack.datum", PLATES),
    ("laser_slot_stand.datum", PLATES),
    ("loose_bracket.datum", Open::Told(1, &[COLLISION, ORDER])),
    (
        "optimize_clearance.datum",
        Open::Told(0, &[COLLISION, ORDER]),
    ),
    (
        "panel_mount_nut.datum",
        Open::Told(0, &[SCREWS, COLLISION, ORDER]),
    ),
    (
        "path_rail_drive.datum",
        Open::Told(0, &[MOTION, COLLISION, ORDER]),
    ),
    ("printed_coil_spring.datum", SPRINGS),
    ("printed_leaf_spring.datum", SPRINGS),
    ("printed_leaf_stem.datum", SPRINGS),
    ("printed_living_hinge.datum", SPRINGS),
    (
        "robot_arm.datum",
        Open::Told(0, &[MOTION, SCREWS, COLLISION, ORDER]),
    ),
    ("spaced_gears.datum", Open::Told(0, &[COLLISION, ORDER])),
    ("spring_o_ring.datum", SPRINGS),
    (
        "spring_plunger.datum",
        Open::Refused(&[("E0831", 1), ("E0841", 1)], "#498: a spring is refused"),
    ),
    ("stand_in_chain.datum", RIDE),
    (
        "stand_in_gate.datum",
        Open::Refused(
            &[("E0804", 1)],
            "#556: the material does not reach its parts",
        ),
    ),
    ("stand_in_locked_chain.datum", RIDE),
    ("torsion_spring.datum", SPRINGS),
    ("wave_spring.datum", SPRINGS),
];

/// The parts of `glued_assembly.datum` that [`NEST`] leaves unproven in its group.
const UNPROVEN_NEST: [&str; 2] = ["board", "disc"];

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

/// The first thing in `marks` of `text`.
fn marked<'t>(text: &'t str, before: &str, after: char) -> Option<&'t str> {
    let rest = &text[text.find(before)? + before.len()..];
    rest.split(after).next()
}

/// The loose parts of a report by their names, each with the motions that are left to it.
fn loose_by_name(said: &Said) -> BTreeSet<(String, String)> {
    let loose = said.text.lines().filter(|l| l.starts_with("LOOSE: "));
    let named = loose.map(|line| {
        let free = marked(line, "{", '}').unwrap_or_default().to_string();
        // A group names the part; a list has the name in the step of that number.
        let own = marked(line, "no connector holds `", '`');
        let own = own.or_else(|| marked(line, "): `", '`'));
        let name = own.or_else(|| {
            let part = format!("{} `", marked(line, "part ", ' ')?);
            let mut steps = said.text.lines().filter(|l| l.contains(". "));
            steps.find_map(|step| marked(step, &part, '`'))
        });
        (name.unwrap_or(line).to_string(), free)
    });
    named.collect()
}

/// The lines that are compared one by one: not those that count members, and not those on what is loose,
/// which are compared by the names.
fn compared(said: &Said) -> Vec<String> {
    let lines = verdict(said).into_iter().filter(|line| {
        let step = line.split_once(". ");
        let is_step = step.is_some_and(|(n, _)| n.parse::<usize>().is_ok());
        let on_loose = line.starts_with("LOOSE: ") || line.starts_with("UNPROVEN: ");
        !is_step && !on_loose && !(line.starts_with(OF_MEMBERS) && line.contains("redundant"))
    });
    lines.collect()
}

fn without(lines: &[String], beginnings: &[&str]) -> Vec<String> {
    let kept = lines
        .iter()
        .filter(|l| !beginnings.iter().any(|b| l.starts_with(b)));
    kept.cloned().collect()
}

/// What is not as `open` says, of what was said of a group and of its list.
fn not_as_open(open: &Open, group: &Said, list: &Said) -> Vec<String> {
    let mut wrong = Vec::new();
    let (exit, whys) = match *open {
        Open::Refused(errors, issue) => {
            let mut told = BTreeMap::new();
            let lines = verdict(group);
            for line in &lines {
                if let Some(code) = line.strip_prefix('[').and_then(|l| l.split(']').next()) {
                    if code.starts_with('E') {
                        *told.entry(code.to_string()).or_insert(0) += 1;
                    }
                }
            }
            let want: BTreeMap<String, i32> = errors
                .iter()
                .map(|&(code, n)| (code.to_string(), n as i32))
                .collect();
            if group.exit != Some(1) || told != want || lines.iter().any(|l| !l.starts_with('[')) {
                wrong.push(format!(
                    "exit {:?} with {told:?}, OPEN has it refused with {want:?} ({issue})",
                    group.exit
                ));
            }
            return wrong;
        }
        Open::Told(exit, whys) => (exit, whys),
    };
    if group.exit != Some(exit) {
        wrong.push(format!("exit {:?}, OPEN has {exit}", group.exit));
    }
    let is_nest = whys.iter().any(|w| w.issue == NEST.issue);
    let [mut group_loose, list_loose] = [group, list].map(loose_by_name);
    if group_loose != list_loose {
        wrong.push(format!("loose {group_loose:?}, listed {list_loose:?}"));
    }
    group_loose = group
        .text
        .lines()
        .filter(|l| l.starts_with("UNPROVEN: "))
        .map(|l| {
            let name = marked(l, "): `", '`').unwrap_or(l);
            (name.to_string(), String::new())
        })
        .collect();
    let want: &[&str] = if is_nest { &UNPROVEN_NEST } else { &[] };
    let is: Vec<&str> = group_loose.iter().map(|(name, _)| name.as_str()).collect();
    let listed_unproven = list.text.lines().any(|l| l.starts_with("UNPROVEN: "));
    if !listed_unproven && is != want {
        wrong.push(format!("unproven {is:?}, OPEN has {want:?}"));
    }
    let [is, want] = [group, list].map(compared);
    let mut may: Vec<&str> = whys.iter().flat_map(|w| w.lines.iter().copied()).collect();
    if group.exit != list.exit {
        may.extend(SUMS_UP);
    }
    let [is_rest, want_rest] = [&is, &want].map(|lines| without(lines, &may));
    if is_rest != want_rest {
        wrong.push(first_difference(&want_rest, &is_rest));
    }
    let none = "collision: 0 pair(s) clear, 0 colliding, 0 indeterminate";
    let counted = is.iter().find(|l| l.starts_with("collision: "));
    if whys.iter().any(|w| w.issue == COLLISION.issue) && counted.is_some_and(|l| l != none) {
        wrong.push(format!("{counted:?}, one group has no pair"));
    }
    for why in whys {
        let of_it = |lines: &[String]| -> Vec<String> {
            let kept = lines
                .iter()
                .filter(|l| why.lines.iter().any(|b| l.starts_with(b)));
            kept.cloned().collect()
        };
        if of_it(&is) == of_it(&want) && why.issue != NEST.issue {
            wrong.push(format!("nothing is another for {}: take it out", why.issue));
        }
    }
    wrong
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
    for (name, _) in OPEN {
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
            let open = OPEN.iter().find(|(open, _)| *open == name);
            // (A group that is refused has no bill; every other one has that of its list.)
            let group_bought = bought(&design);
            let is_refused = matches!(open, Some((_, Open::Refused(..))));
            if group_bought != list_bought && !(group_bought.is_none() && is_refused) {
                out.push(format!(
                    "{how}: bought {group_bought:?}, listed {list_bought:?}"
                ));
            }
            let [is, want] = [&group, &list].map(verdict);
            let alike = group.exit == list.exit && is == want;
            match open {
                None if !alike => out.push(format!(
                    "{how}: exit {:?}, listed {:?}\n    {}",
                    group.exit,
                    list.exit,
                    first_difference(&want, &is)
                )),
                Some(_) if alike => {
                    out.push(format!("{how}: told as its list, take it out of OPEN"))
                }
                Some((_, open)) => {
                    let wrong = not_as_open(open, &group, &list);
                    out.extend(wrong.into_iter().map(|w| format!("{how}: {w}")));
                }
                None => {}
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

/// The bought pieces of a bill by their kind and size; of a spring only the kind.
fn hardware(said: &Said) -> BTreeMap<String, usize> {
    let mut found = BTreeMap::new();
    for line in said.stdout.lines() {
        let columns: Vec<&str> = line
            .split("  ")
            .map(str::trim)
            .filter(|c| !c.is_empty())
            .collect();
        let [n, _, designation, kind] = columns[..] else {
            continue;
        };
        let Ok(n) = n.parse::<usize>() else {
            continue;
        };
        let what = match kind {
            "compression spring" => kind.to_string(),
            _ => format!("{kind} {designation}"),
        };
        *found.entry(what).or_insert(0) += n;
    }
    found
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
        let glued = number(&said.text, "adhesive for ").map_or(0, |(n, _)| n);
        let told = (hardware(&said), glued);
        let want = (made.bought, made.glued);
        if told == want && said.exit == Some(0) {
            return Vec::new();
        }
        vec![format!(
            "bought, glued: {told:?}, not {want:?}\n{}\n{}",
            said.text, made.source
        )]
    });
    let _ = std::fs::remove_dir_all(&dir);
}

/// `datum` on a design that is written here.
fn said_of(name: &str, command: &str, body: &str) -> Said {
    let dir = designs::scratch(name);
    let design = dir.join("design.datum");
    let source = format!("struct S {{ d: Length }}\nfn main() {{\n    process fdm;\n{body}}}\n");
    std::fs::write(&design, source).expect("write a design");
    let said = datum(command, &design, &[]);
    let _ = std::fs::remove_dir_all(&dir);
    said
}

const EMPTY: &str = "    let p0 = union(..[box(1mm, 1mm, 1mm) for i in 0..0]);\n";

// Value: protects=a moved or copied `union` of no parts is what every member without a part is, not a crash;
// fails_when=the check for loose parts looks for a first body where there is none; why_new=a second model
// found the panic; seam=none; no_claim=what is said of an empty member
#[test]
fn a_moved_group_without_parts_is_told_and_does_not_crash() {
    for (name, of) in [
        ("empty_moved", "move(p0, 1mm, 0mm, 0mm)"),
        ("empty_copied", "linear_pattern(p0, 3, 5mm, datum_z())"),
    ] {
        let body = format!("{EMPTY}    emit assembly({of});\n");
        let said = said_of(name, "assembly", &body);
        assert_eq!(said.exit, Some(3), "{}", said.text);
        assert!(said.text.contains("union has no members"), "{}", said.text);
        assert!(!said.text.contains("LOOSE"), "{}", said.text);
    }
}

// Value: protects=copies in copies of an empty group end, as too many; fails_when=a group without a part counts
// for nothing, so the walk goes through all of them; why_new=a second model ran out of memory with 40 such lines;
// seam=none; no_claim=memory
#[test]
fn copies_in_copies_of_an_empty_group_are_too_many() {
    let mut body = EMPTY.to_string();
    for i in 1..=20 {
        body += &format!(
            "    let p{i} = linear_pattern(p{}, 2, 10mm, datum_z());\n",
            i - 1
        );
    }
    let said = said_of(
        "empty_copies",
        "assembly",
        &format!("{body}    emit assembly(p20);\n"),
    );
    assert_eq!(said.exit, Some(3), "{}", said.text);
    assert!(said.text.contains("more than 2000 bodies"), "{}", said.text);
}

// Value: protects=the joint on a bought group in a group is counted, whatever the order of the parts; fails_when=
// a part whose leaves are all listed before it is not looked at for hardware and adhesive; why_new=found by a
// second model; seam=none; no_claim=bought parts that are no `union`
#[test]
fn a_bought_group_is_counted_wherever_it_stands() {
    let parts = "    let a = box(10mm, 10mm, 10mm);\n    let b = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 10mm);\n    \
                 let g = reference(union(a));\n    let at = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm);\n    \
                 glue(provide(g.top, S { d: 1mm }, at), provide(b.foot, S { d: 1mm }, at));\n";
    for (i, order) in ["a, g, b", "g, a, b", "a, b, g", "b, a, g"]
        .into_iter()
        .enumerate()
    {
        let body = format!(
            "{parts}    emit assembly(linear_pattern(union({order}), 2, 50mm, datum_z()));\n"
        );
        let said = said_of(&format!("bought_group_{i}"), "bom", &body);
        assert!(
            said.text.contains("adhesive for 2 bonded joints"),
            "{order}: {}",
            said.text
        );
    }
}

// Value: protects=a shape that a member has many times at one place is walked once for the bill; fails_when=every
// body of a group starts its walk anew; why_new=`datum bom` ended with E0359 for what it had counted; seam=none;
// no_claim=the time
#[test]
fn a_shared_row_of_pairs_is_counted() {
    let body = "    let a = box(10mm, 10mm, 10mm);\n    let b = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 10mm);\n    \
                let at = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm);\n    \
                glue(provide(a.top, S { d: 1mm }, at), provide(b.foot, S { d: 1mm }, at));\n    \
                let row = cut(linear_pattern(union(a, b), 5000, 40mm, datum_z()), move(box(1mm, 1mm, 1mm), -20mm, 0mm, 0mm));\n    \
                emit assembly(move(union(..[move(row, 1mm, 0mm, 0mm) for i in 0..500]), 1mm, 0mm, 0mm));\n";
    let said = said_of("shared_row", "bom", body);
    assert!(
        said.text.contains("adhesive for 5000 bonded joints"),
        "{}",
        said.text
    );
}
