//! A group that is moved as a whole (`move(union(a, b), …)`) says where its parts stand, not what they are:
//! `datum assembly` has to say of it what it says of the same parts listed by themselves, or that it did not
//! look inside. Where it does not yet, [`OPEN`] has the design and its issue.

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
struct Stands {
    how: &'static str,
    before: &'static str,
    after: &'static str,
    point: fn([f64; 3]) -> [f64; 3],
    direction: fn([f64; 3]) -> [f64; 3],
    /// The words for directions that say nothing there: of several ways a part can go in, the one is taken that is
    /// tried first, and they are tried along the axes of the machine.
    words: &'static [&'static str],
}

const STANDS: [Stands; 2] = [
    Stands {
        how: "moved",
        before: "move(",
        after: ", 100mm, 20mm, 0mm)",
        point: |[x, y, z]| [x + 100.0, y + 20.0, z],
        direction: |d| d,
        words: &[],
    },
    Stands {
        how: "turned",
        before: "rotate(",
        after: ", 0, 0, 1, 90deg)",
        point: |[x, y, z]| [-y, x, z],
        direction: |[x, y, z]| [-y, x, z],
        words: &["+X", "−X", "+Y", "−Y"],
    },
];

/// The examples with a connector without a locator: turned, their group is not looked into, and `datum assembly`
/// has to say that.
const WITHOUT_LOCATOR: [&str; 11] = [
    "bayonet_mount.datum",
    "colliding_gears.datum",
    "gear_chain.datum",
    "gear_pair",
    "gear_train.datum",
    "import_connect.datum",
    "indeterminate_obligation.datum",
    "interference_demo.datum",
    "loose_bracket.datum",
    "optimize_clearance.datum",
    "spaced_gears.datum",
];

/// The examples that take a minute as a list: these are not turned as well.
const LONG: [&str; 3] = [
    "path_rail_drive.datum",
    "robot_arm.datum",
    "stand_in_locked_chain.datum",
];

/// The examples whose group is refused although their list is not: with which errors, and the issue. One that is told
/// alike must not be here.
const OPEN: &[(&str, &str, &str)] = &[(
    "stand_in_gate.datum",
    "E0804",
    "#556: the material of the assembly does not reach the parts of a group",
)];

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

/// A line of a report, its places (mm) and directions by themselves.
#[derive(Clone, Debug)]
struct Line {
    text: String,
    points: Vec<[f64; 3]>,
    directions: Vec<[f64; 3]>,
}

impl Line {
    fn new(line: &str) -> Self {
        let mut found = Line {
            text: String::new(),
            points: Vec::new(),
            directions: Vec::new(),
        };
        let mut rest = line;
        while let Some(at) = rest.find('(') {
            let end = rest[at..].find(')').map_or(rest.len(), |n| at + n);
            let numbers = rest[at + 1..end].split(", ");
            let numbers = numbers.map(|n| n.trim_end_matches("mm").parse().ok());
            let numbers: Option<Vec<f64>> = numbers.collect();
            found.text += &rest[..=at];
            rest = &rest[at + 1..];
            if let Some(Ok(three)) = numbers.map(<[f64; 3]>::try_from) {
                match found.text.ends_with(" at (") {
                    true => found.points.push(three),
                    false => found.directions.push(three),
                }
                rest = &rest[end - at - 1..];
            }
        }
        found.text += rest;
        found
    }

    fn without(mut self, words: &[&str]) -> Self {
        for word in words {
            self.text = self.text.replace(word, "so");
        }
        self
    }

    /// The line of a list as a group has it that `stands` so.
    fn there(self, stands: &Stands) -> Self {
        Line {
            points: self.points.iter().map(|&p| (stands.point)(p)).collect(),
            directions: self
                .directions
                .iter()
                .map(|&d| (stands.direction)(d))
                .collect(),
            ..self.without(stands.words)
        }
    }

    /// (A report has places to four digits.)
    fn is(&self, other: &Line) -> bool {
        let near = |a: &[[f64; 3]], b: &[[f64; 3]], by: f64| {
            let pairs = a.as_flattened().iter().zip(b.as_flattened());
            a.len() == b.len() && pairs.into_iter().all(|(a, b)| (a - b).abs() <= by)
        };
        self.text == other.text
            && near(&self.points, &other.points, 0.11)
            && near(&self.directions, &other.directions, 2e-3)
    }
}

/// The lines of a report without what is another one for each way to write the machine: the names of the group
/// and the numbers of shapes, the places in the source, and how many boxes met on the way.
fn verdict(said: &Said) -> Vec<Line> {
    let lines = said.text.lines().filter(|l| !l.starts_with([' ', '\t']));
    let without = |line: &str| {
        let mut line = line.replace("`move/", "`").replace("`rotate/", "`");
        while let Some(at) = line.find(" (shape ") {
            let end = at + line[at..].find(')').expect("the number ends") + 1;
            let name = line[..at].rfind(" `").filter(|_| line[..at].ends_with('`'));
            line.replace_range(name.unwrap_or(at)..end, "");
        }
        // (A part name beside another name of the part.)
        while let Some(at) = line.find(" «") {
            let end = at + line[at..].find('»').expect("the name ends") + "»".len();
            line.replace_range(at..end, "");
        }
        if let Some(at) = line.find(" moving pair(s) certified clear") {
            let number = line[..at].rfind(' ').expect("a number");
            line.replace_range(number..at, "");
        }
        Line::new(&line)
    };
    let lines = lines.filter(|l| !l.contains("` rejected with "));
    lines.map(without).collect()
}

/// What `datum bom` lists.
fn bill(design: &Path) -> Option<String> {
    let said = datum("bom", design, &[]);
    let whole = said.stdout.replace("move/", "").replace("rotate/", "");
    (said.exit == Some(0)).then_some(whole)
}

/// The first line that only one of two reports has.
fn first_difference(list: &[Line], group: &[Line]) -> Option<String> {
    let at = (0..list.len().max(group.len())).find(|&i| match (list.get(i), group.get(i)) {
        (Some(list), Some(group)) => !group.is(list),
        _ => true,
    })?;
    let shown = |line: Option<&Line>| line.map_or("the end".into(), |l| format!("{l:?}"));
    let [list, group] = [list, group].map(|all| shown(all.get(at)));
    Some(format!("listed: {list}\n    group: {group}"))
}

// Value: protects=what `datum assembly`, `verify` and `bom` say of an example does not change when all its parts are put
// into one group that is moved or turned as a whole, but for its places and directions, which go with the group;
// fails_when=an example gets another answer as a group, or needs other screws, or an entry of [`OPEN`] is accepted; why_new=every check walked through groups by itself, and nothing held the two forms against each other;
// seam=none; no_claim=turned groups with a connector that has no locator, groups beside other parts (the machines of cubes)
check_in_parts!(an_example_as_one_group_is_told_as_its_list, as_one_group);

fn as_one_group(part: usize, parts: usize) {
    let cases = assemblies();
    let known = |name: &str| cases.iter().any(|(c, _)| in_parts::example_name(c) == name);
    for name in OPEN.iter().map(|o| o.0).chain(WITHOUT_LOCATOR).chain(LONG) {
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
        let is_long = LONG.contains(&name.as_str());
        let list_verified = (!is_long).then(|| datum("verify", &design, &[]));
        let list_bill = bill(&design);
        let source = read(&file);
        let at = last_assembly(&source).expect("an assembly");
        let mut out = Vec::new();
        for stands in &STANDS[..STANDS.len() - usize::from(is_long)] {
            let Stands {
                how, before, after, ..
            } = stands;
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
            if let Some((_, code, issue)) = OPEN.iter().find(|(open, ..)| *open == name) {
                let refused = group.text.contains(&format!("[{code}]"));
                if group.exit != Some(1) || !refused {
                    out.push(format!(
                        "{how}: exit {:?}, not {code}: take it out ({issue})",
                        group.exit
                    ));
                }
                continue;
            }
            let group_bill = bill(&design);
            if group_bill != list_bill {
                out.push(format!("{how}: bill {group_bill:?}, listed {list_bill:?}"));
            }
            if *how == "turned" && WITHOUT_LOCATOR.contains(&name.as_str()) {
                let said = "it is turned, and one of its connectors has no locator";
                let is_said = group.text.contains(said) && group.text.contains("UNPROVEN: part #0");
                let is_no_pass = matches!(group.exit, Some(1 | 3));
                if !is_said || !is_no_pass || group.exit == Some(1) && list.exit != Some(1) {
                    out.push(format!("{how}: exit {:?}, {}", group.exit, group.text));
                }
                continue;
            }
            let verified = list_verified.as_ref();
            let verified = verified.map(|list| (datum("verify", &design, &[]), list));
            for (group, list) in [Some((group, &list)), verified].into_iter().flatten() {
                let there: Vec<Line> = (verdict(list).into_iter())
                    .map(|line| line.there(stands))
                    .collect();
                let is: Vec<Line> = (verdict(&group).into_iter())
                    .map(|line| line.without(stands.words))
                    .collect();
                let differs = first_difference(&there, &is);
                if group.exit != list.exit || differs.is_some() {
                    out.push(format!(
                        "{how}: exit {:?}, listed {:?}\n    {}",
                        group.exit,
                        list.exit,
                        differs.unwrap_or_default()
                    ));
                }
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
            // (The parts of a group that stays one part are not held against each other.)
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
    let hole = "fn hole(d: Length, at: Length, z: Length) -> Solid { return move(cylinder(d, 20mm, datum_z()), at, at, z); }";
    let source =
        format!("struct S {{ d: Length }}\n{hole}\nfn main() {{\n    process fdm;\n{body}}}\n");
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

/// A machine, its parts, and what is wrong or right with it: the exit code and a line of the report.
struct Known {
    issue: usize,
    body: &'static str,
    parts: &'static str,
    exit: i32,
    says: &'static str,
}

const KNOWN: [Known; 7] = [
    Known {
        issue: 447,
        body: "    let pin = move(cylinder(6mm, 9mm, datum_z()), 10mm, 10mm, 5mm);
    let base = fuse(box(20mm, 20mm, 5mm), pin);
    let bore = move(cylinder(6.4mm, 6mm, datum_z()), 10mm, 10mm, 5mm);
    let hub = cut(move(cylinder(12mm, 5mm, datum_z()), 10mm, 10mm, 5mm), bore);
    pivot(provide(base.pin, S { d: 6mm }, pin), provide(hub.bore, S { d: 6.4mm }, bore));
",
        parts: "base, hub",
        exit: 1,
        says: "LOOSE: part #1 (free to slide off its pin / guide)",
    },
    Known {
        issue: 529,
        body: "    let a = box(14mm, 10mm, 10mm);
    let b = move(box(10mm, 10mm, 10mm), 10mm, 0mm, 0mm);
    let at = move(box(1mm, 1mm, 1mm), 10mm, 0mm, 0mm);
    glue(provide(a.side, S { d: 1mm }, at), provide(b.side, S { d: 1mm }, at));
",
        parts: "a, b",
        exit: 1,
        says: "FAIL: parts #0 / #1 — common volume 400mm³",
    },
    Known {
        issue: 550,
        body: "    let plate = move(box(100mm, 100mm, 10mm), -20mm, -20mm, -5mm);
    let wall = move(box(10mm, 10mm, 20mm), -5mm, 40mm, 5mm);
    let base = fuse(plate, move(cylinder(12mm, 19mm, datum_z()), 0mm, 0mm, 5mm), wall);
    let bore = cylinder(12.6mm, 6mm, datum_z());
    let lever = cut(move(box(76mm, 16mm, 6mm), -10mm, -8mm, 0mm), bore);
    let post = move(cylinder(12mm, 5.5mm, datum_z()), 0mm, 0mm, 10.5mm);
    pivot(provide(base.post, S { d: 12mm }, post), provide(lever.bore, S { d: 12.6mm }, bore), -10deg, 90deg, 0deg);
    let hood = fuse(move(cylinder(20mm, 2mm, datum_z()), 0mm, 0mm, 24mm), move(cylinder(16mm, 7mm, datum_z()), 0mm, 0mm, 17mm));
    let cup = cut(hood, move(cylinder(12mm, 8mm, datum_z()), 0mm, 0mm, 16mm));
    let top = move(cylinder(3mm, 1mm, datum_z()), 0mm, 0mm, 24mm);
    glue(provide(base.top, S { d: 3mm }, top), provide(cup.inner, S { d: 3mm }, top));
",
        parts: "base, lever, cup",
        exit: 1,
        says: "FAIL: motion of pivot #0 from -10.00° to 90.00°",
    },
    Known {
        issue: 551,
        body: "    let shell = cut(box(30mm, 30mm, 30mm), move(box(20mm, 20mm, 20mm), 5mm, 5mm, 5mm));
    let core = move(box(10mm, 10mm, 10mm), 10mm, 10mm, 5mm);
    let at = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 5mm);
    glue(provide(shell.floor, S { d: 1mm }, at), provide(core.foot, S { d: 1mm }, at));
",
        parts: "shell, core",
        exit: 1,
        says: "NO-ORDER: no insertion order: parts #1 are trapped",
    },
    Known {
        issue: 436,
        body: "    let base = cut(cut(box(30mm, 30mm, 12mm), hole(2.5mm, 8mm, 2mm)), hole(2.5mm, 22mm, 2mm));
    let lid = cut(cut(box(30mm, 30mm, 5mm), hole(3.4mm, 8mm, -5mm)), hole(3.4mm, 22mm, -5mm));
    bolt(provide(base.t1, S { d: 3mm }, hole(3mm, 8mm, 12mm)), provide(lid.h1, S { d: 3mm }, hole(3mm, 8mm, 0mm)), cap_screw(M3, 10));
    bolt(provide(base.t2, S { d: 3mm }, hole(3mm, 22mm, 12mm)), provide(lid.h2, S { d: 3mm }, hole(3mm, 22mm, 0mm)), cap_screw(M3, 10));
",
        parts: "base, lid",
        exit: 0,
        says: "accessibility: 2 fastener(s) reachable",
    },
    Known {
        issue: 448,
        body: "    let pin = move(cylinder(6mm, 9mm, datum_z()), 10mm, 10mm, 5mm);
    let base = fuse(box(20mm, 20mm, 5mm), pin);
    let bore = move(cylinder(6.4mm, 8mm, datum_z()), 10mm, 10mm, 6mm);
    let hub = cut(move(cylinder(12mm, 5mm, datum_z()), 10mm, 10mm, 7mm), bore);
    let spot = move(cylinder(1mm, 1mm, datum_z()), 10mm, 10mm, 5mm);
    rest(provide(base.top, S { d: 1mm }, spot), provide(hub.low, S { d: 1mm }, spot));
",
        parts: "base, hub",
        exit: 1,
        says: "[E0786]",
    },
    Known {
        issue: 449,
        body: "    let pocket = move(box(10mm, 10mm, 2mm), 10mm, 10mm, 8mm);
    let base = cut(box(30mm, 30mm, 10mm), pocket);
    let insert = box(9.8mm, 9.8mm, 4mm);
    nest(provide(base.seat, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 15mm, 15mm, 8mm)),
         provide(insert.foot, S { d: 1mm }, move(box(1mm, 1mm, 1mm), 4.9mm, 4.9mm, 0mm)));
    let frame = cut(move(box(30mm, 30mm, 2mm), 0mm, 0mm, 10mm), move(box(10mm, 10mm, 2mm), 10mm, 10mm, 10mm));
    let cover = fuse(move(box(30mm, 30mm, 4mm), 0mm, 0mm, 12mm), frame);
    let at = move(box(1mm, 1mm, 1mm), 2mm, 2mm, 10mm);
    glue(provide(base.top, S { d: 1mm }, at), provide(cover.low, S { d: 1mm }, at));
",
        parts: "base, insert, cover",
        exit: 0,
        says: "RETAINED: part #1 nest lift-out",
    },
];

// Value: protects=a fault between the parts of a moved group is found, and a right group passes, as the same parts
// do in a list; fails_when=a check reads the members of the source; why_new=each of these passed, or was undecided
// (#447, #529, #550, #551, #436, #448, #449); seam=none; no_claim=copies of a group
#[test]
fn what_is_wrong_inside_of_a_moved_group_is_found() {
    for known in &KNOWN {
        let Known {
            issue,
            body,
            parts,
            exit,
            says,
        } = known;
        let forms = [
            format!("assembly({parts})"),
            format!("assembly(move(union({parts}), 50mm, 0mm, 0mm))"),
            format!("assembly(move(rotate(union({parts}), 0, 0, 1, 90deg), 50mm, 0mm, 0mm))"),
        ];
        for (i, form) in forms.iter().enumerate() {
            let body = format!("{body}    emit {form};\n");
            let said = said_of(&format!("known_{issue}_{i}"), "assembly", &body);
            assert_eq!(said.exit, Some(*exit), "#{issue}, {form}: {}", said.text);
            assert!(said.text.contains(says), "#{issue}, {form}: {}", said.text);
        }
    }
}

/// Two plates with a lever between them that turns on a pin, in a function of their own, and a group of them.
const LEVER: &str = "struct S { d: Length }
fn rig(turn: Angle = 0deg) -> Part {
    let pin = cylinder(6mm, 14mm, datum_z());
    let base = fuse(move(box(40mm, 20mm, 5mm), -10mm, -10mm, 0mm), pin);
    let bore = move(cylinder(6.6mm, 5mm, datum_z()), 0mm, 0mm, 5.5mm);
    let lever = cut(move(box(20mm, 10mm, 5mm), -5mm, -5mm, 5.5mm), bore);
    let on = move(cylinder(6mm, 5mm, datum_z()), 0mm, 0mm, 5.5mm);
    pivot(provide(base.pin, S { d: 6mm }, on), provide(lever.bore, S { d: 6.6mm }, bore), 0deg, 40deg, turn);
    let cap = cut(move(cylinder(12mm, 3mm, datum_z()), 0mm, 0mm, 11mm), move(cylinder(6mm, 3mm, datum_z()), 0mm, 0mm, 11mm));
    glue(provide(base.top, S { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, 14mm)),
         provide(cap.top, S { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 0mm, 0mm, 14mm)));
    obligation(clearance(lever, cap) >= 0.4mm, fdm);
    return assembly(GROUP);
}
fn main() { process fdm; emit rig(30deg); }
";

// Value: protects=each command either takes the parts of a group one by one or says that it did not and does not end
// with 0; fails_when=a command reads the source and says nothing, or a file has the group as one print; why_new=the
// commands that write files take the listed form from now on; seam=none; no_claim=the viewer, what is simulated
#[test]
fn every_command_takes_the_parts_or_says_that_it_does_not() {
    let dir = designs::scratch("group_commands");
    let design = dir.join("rig.datum");
    let out = dir.join("out");
    let group = "move(union(base, lever, cap), 50mm, 0mm, 0mm)";
    std::fs::write(&design, LEVER.replace("GROUP", group)).expect("write a design");
    let run = |command: &str, more: &[&str]| {
        let more: Vec<&Path> = more.iter().map(Path::new).collect();
        datum(command, &design, &more)
    };
    let out = out.to_str().expect("a path");
    let sheet = dir.join("sheet.svg");
    let sheet = sheet.to_str().expect("a path");
    let step = dir.join("rig.step");
    let step = step.to_str().expect("a path");
    let plan = dir.join("plan.json");
    let plan = plan.to_str().expect("a path");
    for (command, more, exit, says) in [
        (
            "check",
            &[][..],
            0,
            "{assembly: 3 parts joined by 2 connector(s)",
        ),
        ("verify", &[], 0, "PASS: clearance(lever, cap)"),
        (
            "assembly",
            &["-o", step],
            0,
            "PASS: motion of pivot #0 from 0.00° to 40.00°",
        ),
        ("bom", &[], 0, "adhesive for 1 bonded joint"),
        ("export", &["-o", out], 0, "OK: wrote 3 parts"),
        (
            "draw",
            &["--exploded", "-o", sheet],
            0,
            "exploded: 3 bodies",
        ),
        ("robot-plan", &["-o", plan], 3, "[W0418]"),
        ("export", &["--target", "fusion", "-o", out], 1, "[E0921]"),
    ] {
        let said = run(command, more);
        assert_eq!(said.exit, Some(exit), "{command} {more:?}: {}", said.text);
        assert!(
            said.text.contains(says),
            "{command} {more:?}: {}",
            said.text
        );
    }
    // The lever stands at 30° in the machine, 50 mm along X.
    let boxes = boxes_of(Path::new(step));
    let widest = boxes.iter().map(|b| b[3]).max().expect("a body");
    let lever = boxes
        .iter()
        .find(|b| b[2] == 5_500 && b[5] == 10_500)
        .expect("the lever");
    let turned = |x: f64, y: f64| x * 30_f64.to_radians().cos() - y * 30_f64.to_radians().sin();
    let want = (1000.0 * (50.0 + turned(15.0, -5.0))).round() as i64;
    assert!((lever[3] - want).abs() <= 1, "{lever:?}, not {want}");
    assert_eq!(widest, 80_000, "{boxes:?}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a requirement on a group, on a part of it and on the assembly is measured where the machine has them;
// fails_when=the id of the group is lost with its list, or its parts are measured where they were built; why_new=the
// requirements name shapes of the source; seam=none; no_claim=load cases
#[test]
fn requirements_name_a_group_and_its_parts() {
    let body = "    let a = box(10mm, 10mm, 10mm);
    let b = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 10mm);
    let c = move(box(10mm, 10mm, 10mm), 35mm, 0mm, 0mm);
    glue(provide(a.t, S { d: 1mm }, hole(1mm, 5mm, 10mm)), provide(b.l, S { d: 1mm }, hole(1mm, 5mm, 10mm)));
    let pair = union(a, b);
    let one = move(pair, 5mm, 0mm, 0mm);
    let rig = assembly(one, c);
    glue(provide(a.s, S { d: 1mm }, hole(1mm, 0mm, 5mm)), provide(c.s, S { d: 1mm }, move(hole(1mm, 0mm, 5mm), 5mm, 0mm, 0mm)));
    obligation(clearance(one, c) >= 19mm, fdm);
    obligation(clearance(a, c) >= 19mm, fdm);
    obligation(clearance(pair, c) <= 21mm, fdm);
    obligation(volume(rig) <= 10mm * 10mm * 30.1mm, fdm);
    obligation(volume(rig) >= 10mm * 10mm * 29.9mm, fdm);
    obligation(volume(one) >= 10mm * 10mm * 19.9mm, fdm);
    obligation(interference(one) <= 0.1, fdm);
    emit rig;
";
    let said = said_of("group_requirements", "verify", body);
    assert!(
        said.text.contains("obligations: 7 passed, 0 failed"),
        "{}",
        said.text
    );
    assert_eq!(said.exit, Some(0), "{}", said.text);
}
