//! `datum fusion-push` into a folder that is there already, against a stand-in for the Fusion MCP
//! server on this machine: which documents get a new version, and how. The stand-in keeps what the
//! scripts stamp on each document and knows of each part whether a face lies elsewhere than the
//! export has it. It runs no script, so what a script does in Fusion is not shown here. It also
//! answers as the Fusion of a desktop does (`--local`).

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex, MutexGuard};

use serde_json::{json, Value};

/// Two parts, one with a fillet, which an edit in place by datum v0.36.0.0 could leave behind.
const RIG: &str = "\
struct Bond { w: Length }
fn main() { process fdm; emit rig(); }
fn rig(w: Length = 40mm) -> Part {
    let plate = fillet(box(w, 20mm, 5mm), 1mm);
    let block = box(10mm, 10mm, 10mm);
    let on = provide(plate.top, Bond { w: 5mm }, move(box(1mm, 1mm, 1mm), 5mm, 5mm, 5mm));
    glue(on, provide(block.foot, Bond { w: 5mm }, box(1mm, 1mm, 1mm)));
    return assembly(plate, block);
}
";

#[derive(Clone, Debug, Default)]
struct Doc {
    name: String,
    version: u64,
    attributes: BTreeMap<String, String>,
    /// A face lies elsewhere than datum's build has it, and no number datum reads tells.
    wrong: bool,
    /// A value that an edit in place sets is another one than in the export.
    off: bool,
    /// What it uses has a newer version.
    stale: bool,
    /// One of its sketches is visible.
    sketch: bool,
    /// Someone changed it in Fusion since datum saved it.
    edited: bool,
    /// The marks that its build set in the timeline: the group and the hash of what is before it.
    marks: Vec<(u64, String)>,
    /// What the saved versions say of themselves.
    said: Vec<String>,
}

/// The document a script works on.
#[derive(Clone, Debug, Default)]
enum Active {
    #[default]
    None,
    Saved(String),
    /// The last one of [`Fusion::unsaved`].
    New,
}

/// What the steps of the parameter checks say.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Checks {
    #[default]
    Pass,
    /// A document does not follow the parameter.
    Miss,
    /// The same, at this value of it alone.
    MissAt(&'static str),
    /// The step fails.
    Break,
}

#[derive(Debug, Default)]
struct Fusion {
    docs: BTreeMap<String, Doc>,
    /// The open documents that were never saved.
    unsaved: Vec<Doc>,
    active: Active,
    /// The part whose build comes out wrong, so that its check fails.
    misbuilt: Option<&'static str>,
    checks: Checks,
    /// What was done, one word and a document each.
    did: Vec<String>,
    /// The folder of the export that is pushed, and another one that takes its place as soon as
    /// something was done (or nothing does, if there is no such folder).
    meanwhile: Option<[PathBuf; 2]>,
    /// The parts tell their marks, so that a rebuild may go on after the groups that are the same.
    resumes: bool,
}

/// The string after the first `mark` in `code`: `Some(None)` for a `null`.
fn literal(code: &str, mark: &str) -> Option<Option<String>> {
    let rest = &code[code.find(mark)? + mark.len()..];
    if rest.starts_with("null") {
        return Some(None);
    }
    let rest = rest.strip_prefix('\'')?;
    Some(Some(rest[..rest.find('\'')?].to_string()))
}

/// The marks that a script sets.
fn marks_in(code: &str) -> Vec<(u64, String)> {
    let calls = code.split("TLM(").skip(1);
    let mark = |call: &str| {
        let (group, hash) = call.split_once(",'")?;
        Some((group.parse().ok()?, hash.split_once('\'')?.0.to_string()))
    };
    calls.filter_map(mark).collect()
}

impl Fusion {
    fn named(&mut self, name: &str) -> &mut Doc {
        let found = self.docs.values_mut().find(|d| d.name == name);
        found.unwrap_or_else(|| panic!("no `{name}`"))
    }

    fn doc(&mut self) -> &mut Doc {
        match &mut self.active {
            Active::Saved(id) => self.docs.get_mut(id).expect("the active document"),
            Active::New => self.unsaved.last_mut().expect("the new document"),
            Active::None => panic!("no active document"),
        }
    }

    fn tool(&mut self, name: &str, args: &Value) -> Value {
        let reply = self.reply(name, args);
        if let Some([pushed, other]) = self.meanwhile.take_if(|_| !self.did.is_empty()) {
            std::fs::remove_dir_all(&pushed).unwrap();
            if other.exists() {
                std::fs::rename(other, pushed).unwrap();
            }
        }
        reply
    }

    fn reply(&mut self, name: &str, args: &Value) -> Value {
        match (name, args["tool"].as_str()) {
            ("start_fusion", _) => json!({ "engine_session_id": "s" }),
            ("fusion_mcp_execute", _) => {
                let code = args["object"]["script"].as_str().expect("a script");
                match self.script(code) {
                    Ok(result) => json!({ "success": true, "result": result }),
                    Err(why) => json!({ "success": false, "error": why }),
                }
            }
            (_, Some("MCP.ExecuteTypeScript")) => {
                let code = args["arguments"]["code"].as_str().expect("a script");
                match self.script(code) {
                    Ok(result) => json!({ "ok": true, "result": result }),
                    Err(why) => json!({ "ok": false, "error": { "message": why } }),
                }
            }
            (_, Some("MCP.Documents")) => {
                let word = |k: &str| args["arguments"][k].as_str();
                self.save(word("name"), word("description"));
                json!({ "ok": true })
            }
            _ => json!({ "ok": true }),
        }
    }

    fn save(&mut self, name: Option<&str>, what: Option<&str>) {
        if let Active::New = self.active {
            let mut doc = self.unsaved.pop().expect("the new document");
            doc.name = name.expect("a name").to_string();
            let id = format!("urn:{}", doc.name.replace(' ', "-"));
            self.docs.insert(id.clone(), doc);
            self.active = Active::Saved(id);
        }
        let doc = self.doc();
        doc.version += 1;
        doc.said.extend(what.map(str::to_string));
        let did = format!("save {}", doc.name);
        self.did.push(did);
    }

    /// Close the documents that were never saved and are marked with one of these values.
    fn close_unsaved(&mut self, marks: &[Option<String>]) {
        let marked = |d: &Doc| {
            let of = |k: &str| d.attributes.get(k);
            let mut values = [of("scratch"), of("run")].into_iter().flatten();
            values.any(|v| marks.iter().flatten().any(|m| m == v))
        };
        self.unsaved.retain(|d| !marked(d));
        if let (Active::New, true) = (&self.active, self.unsaved.is_empty()) {
            self.active = Active::None;
        }
    }

    /// What a script would answer, told by what is in it.
    fn script(&mut self, code: &str) -> Result<Value, String> {
        // What a build does at its end, when the document is saved in the same call.
        if let Some((build, ending)) = code.split_once("const datumBuilt = ") {
            let built = self.script(build)?;
            let saved = self.script(ending)?;
            let save = self.did.pop().expect("the document is saved");
            self.did.push(format!("build and {save}"));
            return Ok(json!({ "ok": true, "built": built, "saved": saved }));
        }
        // (Some are minified.)
        let code = &code.replace(", ", ",").replace(['"', '`'], "'");
        let has = |text: &str| code.contains(text);
        let id = literal(code, "findFileById(").flatten();
        let id = id.filter(|id| self.docs.contains_key(id));
        if has("dataFiles.item(i)") && has("x.fileExtension") {
            let row = |(id, d): (&String, &Doc)| {
                json!([id, d.name, d.version, "f3d", "", format!("v{}", d.version)])
            };
            let files: Vec<Value> = self.docs.iter().map(row).collect();
            return Ok(json!({ "ok": true, "app": "1", "open": [], "files": files }));
        }
        if has("const IDS: string[][] =") {
            let rows = self.docs.iter().filter(|(id, _)| code.contains(*id));
            let rows: Vec<Value> = rows
                .map(|(id, d)| {
                    let mut row = json!({ "id": id, "name": d.name, "version": d.version,
                        "revision": format!("1|v{}", d.version), "vis": u8::from(d.sketch),
                        "stale": d.stale, "outdated": false, "lost": false, "refs": [] });
                    for (k, v) in &d.attributes {
                        row[k] = json!(v);
                    }
                    row["sig_now"] = match d.edited {
                        true => json!("2:edited"),
                        false => row["sig"].clone(),
                    };
                    row
                })
                .collect();
            return Ok(json!({ "ok": true, "rows": rows }));
        }
        if has("const UPS:") {
            let of = code.split_once("][] = ").expect("the uploads").1;
            let of = of
                .split_once(";const look")
                .or(of.split_once("; const look"));
            let list = of.expect("their end").0.replace('\'', "\"");
            let ups: Vec<Value> = serde_json::from_str(&list).expect("a list");
            let row = |up: &Value| {
                let (name, id) = (up[0].as_str().unwrap(), up[1].as_str().unwrap());
                let there =
                    |(k, d): &(&String, &Doc)| d.name == name || name.is_empty() && *k == id;
                let (id, doc) = self.docs.iter().find(there).expect("a saved document");
                json!({ "id": id, "name": doc.name, "version": doc.version, "revision": "" })
            };
            let rows: Vec<Value> = ups.iter().map(row).collect();
            return Ok(json!({ "ok": true, "rows": rows }));
        }
        if has("closed: ds.length") || has("closed: shut.length") {
            self.close_unsaved(
                &["a.value === ", "r.value === "].map(|m| literal(code, m).flatten()),
            );
            return Ok(json!({ "ok": true }));
        }
        if has("// Parameter check") {
            self.did.push("check".into());
            return match self.checks {
                Checks::Pass => Ok(json!({ "ok": true, "followed": true })),
                Checks::Miss => Ok(json!({ "ok": true, "followed": false })),
                Checks::MissAt(value) => {
                    let followed = !has(&format!("// Parameter check w = {value}: "));
                    Ok(json!({ "ok": true, "followed": followed }))
                }
                Checks::Break => Err("TypeError: x".into()),
            };
        }
        if has("datumEdit(DESIGN,S)") {
            let id = id.expect("the part that is edited");
            let name = self.docs[&id].name.clone();
            self.did.push(format!("compare {name}"));
            let mut builds = self
                .unsaved
                .iter()
                .filter_map(|d| d.attributes.get("scratch"));
            if !builds.any(|token| has(&format!("'{token}'"))) {
                return Err("datum: not editable: the new build is not open".into());
            }
            self.active = Active::Saved(id);
            if self.doc().wrong {
                return Err(
                    "datum: not editable: the finished part has a face elsewhere than the \
                            new build"
                        .into(),
                );
            }
            let changed = u8::from(std::mem::take(&mut self.doc().off));
            return Ok(json!({ "ok": true, "edit": { "changed": changed, "points": 0 } }));
        }
        if has("datumClear(d,0)") {
            self.active = Active::Saved(id.expect("the part that is cleared"));
            self.doc().wrong = false;
            let did = format!("rebuild {}", self.doc().name);
            self.did.push(did);
            return Ok(json!({ "ok": true, "kept": 0, "removed": 0 }));
        }
        if has("datumClear(d,POS)") {
            let did = format!("resume {}", self.doc().name);
            self.did.push(did);
            return Ok(json!({ "ok": true, "kept": 1, "removed": 1 }));
        }
        if has("set('key',") {
            for key in ["key", "fp", "structure", "parts", "passed", "checks"] {
                match literal(code, &format!("set('{key}',")) {
                    Some(Some(v)) => self.doc().attributes.insert(key.into(), v),
                    Some(None) => self.doc().attributes.remove(key),
                    None => None,
                };
            }
            let sig = "2:sig".to_string();
            self.doc().attributes.insert("sig".into(), sig);
            (self.doc().sketch, self.doc().edited) = (false, false);
            let [new, version] = ["doc.saveAs(", "doc.save("].map(|m| literal(code, m).flatten());
            if new.is_some() || version.is_some() {
                self.save(new.as_deref(), version.as_deref());
            }
            return Ok(json!({ "ok": true }));
        }
        // The stamp of the checks alone.
        let passed = literal(code, "attributes.add('datum','passed',").flatten();
        if passed.is_some() || has("itemByName('datum','passed'); if (a) a.deleteMe();") {
            let stamps = &mut self.doc().attributes;
            stamps.remove("passed");
            stamps.remove("checks");
            stamps.extend(passed.map(|checks| ("passed".to_string(), checks)));
            if let Some(what) = literal(code, "doc.save(").flatten() {
                self.save(None, Some(&what));
            }
            return Ok(json!({ "ok": true }));
        }
        let id_asked = id.clone();
        if has("documents.open(file,true)") {
            if let Some(id) = id {
                self.active = Active::Saved(id);
            }
            if has("const READS") {
                self.doc().stale = false;
                let did = format!("update {}", self.doc().name);
                self.did.push(did);
            }
        }
        if has("documents.add(") {
            self.unsaved.push(Doc::default());
            self.active = Active::New;
        }
        for (group, hash) in marks_in(code) {
            let marks = &mut self.doc().marks;
            marks.retain(|(g, _)| *g < group);
            marks.push((group, hash));
        }
        for key in ["export", "parameters", "scratch", "run"] {
            let stamp = literal(code, &format!("attributes.add('datum','{key}',"));
            if let Some(Some(stamp)) = stamp {
                self.doc().attributes.insert(key.into(), stamp);
            }
        }
        if let Some(name) = self.misbuilt.filter(|n| has(&format!("checkPart('{n}',"))) {
            self.doc().wrong = true;
            return Err(format!(
                "datum check: {name}: volume 3900 mm3, datum built 4000 mm3"
            ));
        }
        let (at, name) = match &self.active {
            Active::Saved(id) => (id.clone(), self.docs[id].name.clone()),
            _ => (String::new(), String::new()),
        };
        let v = id_asked.map_or(0, |id| self.docs[&id].version);
        let said = |k: &str| self.docs.get(&at).and_then(|d| d.attributes.get(k));
        let [fp, parts, passed] = ["fp", "parts", "passed"].map(said);
        let marks = match self.docs.get(&at).filter(|_| self.resumes) {
            Some(doc) => doc
                .marks
                .iter()
                .map(|(g, h)| json!([g, h, g + 1]))
                .collect(),
            None => Vec::new(),
        };
        Ok(
            json!({ "ok": true, "id": at, "name": name, "v": v, "marks": marks, "stale": [],
            "fp": fp, "parts": parts, "passed": passed }),
        )
    }
}

/// Answer the requests of one connection.
fn answer(fusion: &Mutex<Fusion>, stream: TcpStream) -> std::io::Result<()> {
    let mut from = BufReader::new(stream.try_clone()?);
    let mut to = stream;
    loop {
        let mut len = 0;
        loop {
            let mut line = String::new();
            if from.read_line(&mut line)? == 0 {
                return Ok(());
            }
            if line.trim().is_empty() {
                break;
            }
            if let Some(n) = line.to_ascii_lowercase().strip_prefix("content-length:") {
                len = n.trim().parse().expect("a length");
            }
        }
        let mut body = vec![0; len];
        from.read_exact(&mut body)?;
        let ask: Value = serde_json::from_slice(&body).expect("a JSON-RPC message");
        let result = match ask["method"].as_str() {
            Some("tools/call") => {
                let (name, args) = (&ask["params"]["name"], &ask["params"]["arguments"]);
                let mut fusion = fusion.lock().unwrap();
                json!({ "structuredContent": fusion.tool(name.as_str().unwrap(), args) })
            }
            Some("tools/list") => json!({ "tools": [{ "name": "fusion_mcp_execute" }] }),
            _ => json!({}),
        };
        let reply = json!({ "jsonrpc": "2.0", "id": ask["id"], "result": result }).to_string();
        write!(
            to,
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{reply}",
            reply.len()
        )?;
    }
}

/// A folder in Fusion and an export to push into it.
struct Bench {
    dir: PathBuf,
    url: String,
    fusion: Arc<Mutex<Fusion>>,
    /// The Fusion is one on this machine.
    local: bool,
    /// Where datum keeps what it read of the documents.
    scans: PathBuf,
    /// The bytes that one call of Fusion takes.
    call: usize,
}

impl Bench {
    fn new(name: &str) -> Self {
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("fusion_push_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let server = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/mcp", server.local_addr().unwrap());
        let fusion = Arc::new(Mutex::new(Fusion::default()));
        let shared = fusion.clone();
        std::thread::spawn(move || {
            for stream in server.incoming().flatten() {
                let fusion = shared.clone();
                std::thread::spawn(move || answer(&fusion, stream));
            }
        });
        Bench {
            dir,
            url,
            fusion,
            local: false,
            scans: "off".into(),
            call: 30_000,
        }
    }

    fn datum(&self, args: &[&str]) -> String {
        let (good, said, wrong) = self.run(args);
        assert!(good, "{args:?}\n{said}\n{wrong}");
        said
    }

    /// Whether it ended well, and its two outputs.
    fn run(&self, args: &[&str]) -> (bool, String, String) {
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(args)
            .current_dir(&self.dir)
            .env("DATUM_FUSION_MCP_URL", &self.url)
            .env("DATUM_FUSION_LOCAL_URL", &self.url)
            .env("DATUM_FUSION_TOKEN", "none")
            .env("DATUM_FUSION_SCAN_CACHE", &self.scans)
            .env("DATUM_FUSION_CALL_BYTES", self.call.to_string())
            .env("DATUM_GATE_CACHE", "off")
            .env("NO_COLOR", "1")
            .output()
            .expect("run datum");
        let [said, wrong] = [out.stdout, out.stderr].map(|b| String::from_utf8(b).unwrap());
        (out.status.success(), said, wrong)
    }

    fn export(&self, source: &str) {
        self.export_with(source, &[]);
    }

    fn export_with(&self, source: &str, more: &[&str]) {
        let _ = std::fs::remove_dir_all(self.dir.join("out"));
        std::fs::write(self.dir.join("rig.datum"), source).unwrap();
        let args = ["export", "rig.datum", "--target", "fusion", "--documents"];
        self.datum(&[&args[..], &["-o", "out"], more].concat());
    }

    /// The export as datum v0.36.0.0 wrote it: an edit in place compares no face.
    fn export_of_an_older_datum(&self, source: &str) {
        self.export(source);
        for part in ["plate", "block"] {
            let edit = self.dir.join(format!("out/rig.{part}.fusion.edit.ts"));
            let script = std::fs::read_to_string(&edit).unwrap();
            assert!(script.contains("datumFaces("));
            std::fs::write(&edit, script.replace("datumFaces(", "older(")).unwrap();
        }
    }

    fn try_push(&self, more: &[&str]) -> (bool, String, String) {
        self.fusion().did.clear();
        let push = ["fusion-push", "out/rig.fusion.ts", "--folder", "urn:f"];
        let local: &[&str] = if self.local { &["--local"] } else { &[] };
        self.run(&[&push[..], local, more].concat())
    }

    /// What a push of the export did.
    fn push(&self, more: &[&str]) -> (Vec<String>, String) {
        let (good, said, wrong) = self.try_push(more);
        assert!(good, "{more:?}\n{said}\n{wrong}");
        (self.fusion().did.clone(), said)
    }

    /// Whether the part says of itself that each of its faces was compared.
    fn is_compared(&self, name: &str) -> bool {
        let fusion = &mut self.fusion();
        let said = &fusion.named(name).attributes;
        said.contains_key("fp") && said.get("parts") == said.get("fp")
    }

    fn fusion(&self) -> MutexGuard<'_, Fusion> {
        self.fusion.lock().unwrap()
    }

    /// The checks that the assembly says have passed (without the parts hash they passed for).
    fn passed(&self) -> Option<String> {
        let fusion = &mut self.fusion();
        let stamp = fusion.named("rig").attributes.get("passed")?.clone();
        let checks = stamp.split_once(' ').expect("a parts hash").1;
        // (each with what it expects, `<param>=<value>#<hash>`)
        let names = checks.split(' ').map(|c| c.split('#').next().unwrap_or(c));
        Some(names.collect::<Vec<_>>().join(" "))
    }
}

// Value: protects=a part that an older datum may have edited in place and left with a face at its old
// place is compared face by face once, rebuilt whole only where a face is elsewhere, and stamped, so
// that the push after it touches nothing; fails_when=it stays `unchanged` for ever (issue #62), is
// compared again by every push, or keeps the wrong face; why_new=nothing pushed twice against one
// folder; seam=the scripts sent to the server; no_claim=that Fusion's faces compare as the script
// expects (docs/targets/FUSION.md §14.3)
#[test]
fn a_part_an_older_datum_may_have_edited_is_compared_once() {
    let bench = Bench::new("compared");
    bench.export(RIG);
    bench.push(&[]);
    assert_eq!(bench.push(&[]).0, [""; 0]);

    for name in ["plate", "block"] {
        bench.fusion().named(name).attributes.remove("parts");
    }
    bench.fusion().named("plate").wrong = true;
    let (did, said) = bench.push(&["--dry-run"]);
    assert_eq!(did, [""; 0]);
    assert!(said.contains("rebuild   part       `block`"), "{said}");
    assert!(said.contains("compared with a new build once"), "{said}");

    let (did, said) = bench.push(&[]);
    assert_eq!(
        did,
        [
            "compare plate",
            "rebuild plate",
            "save plate",
            "compare block",
            "save block",
            "save rig"
        ],
        "{said}"
    );
    assert!(!bench.fusion().named("plate").wrong);
    assert_eq!(bench.fusion().named("plate").said, ["datum: rebuilt"]);
    let block = bench.fusion().named("block").clone();
    assert_eq!(block.said, ["datum: compared face by face"]);
    assert_eq!(block.attributes["parts"], block.attributes["fp"]);
    assert_eq!(bench.push(&[]).0, [""; 0]);

    // The older datum saved it again, with other values and then with these: `fp` is what it was,
    // but `parts` goes with every part it saves.
    bench.fusion().named("block").attributes.remove("parts");
    let (did, said) = bench.push(&[]);
    assert_eq!(did, ["compare block", "save block", "save rig"], "{said}");
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=a part whose values change is only updated when it was compared before, and stays
// stamped then; one that was not is held against a new build; fails_when=an update stamps a part
// whose faces nobody looked at (its checks see volume, area and box only); why_new=the test above
// changes nothing in the design; seam=as above; no_claim=as above
#[test]
fn a_value_updates_a_compared_part_and_compares_another() {
    let bench = Bench::new("values");
    // (The block reads no parameter: what happens to it is not asked here.)
    let push = || {
        let (mut did, said) = bench.push(&[]);
        did.retain(|d| !d.ends_with(" block"));
        (did, said)
    };
    bench.export(RIG);
    push();

    bench.export(&RIG.replace("40mm", "45mm"));
    let (did, said) = push();
    let updated = [
        "save rig parameters",
        "update plate",
        "save plate",
        "save rig",
    ];
    assert_eq!(did, updated, "{said}");
    assert_eq!(push().0, [""; 0]);

    bench.fusion().named("plate").attributes.remove("parts");
    bench.export(&RIG.replace("40mm", "50mm"));
    let (did, said) = push();
    let compared = [
        "save rig parameters",
        "compare plate",
        "save plate",
        "save rig",
    ];
    assert_eq!(did, compared, "{said}");
    assert_eq!(push().0, [""; 0]);
}

// Value: protects=a part keeps its fingerprint and the marks of its groups when a parameter changes
// that it does not read, whatever the parameters say of themselves and in both forms of the scripts, so
// that the push neither updates it nor starts it anew later; a part that reads the parameter gets
// another one; fails_when=the values that every part declares are not masked: in the marks, after an
// apostrophe in a comment, or in datum's conditions (issue #96); why_new=the tests above look away from
// the block; seam=sync::fingerprint, stages::with_marks; no_claim=that Fusion gives the part no new
// version: it derives every parameter, and the last step brings that reference up to date (§15.7)
#[test]
fn a_part_keeps_its_fingerprint_when_a_parameter_it_does_not_read_changes() {
    let mut bench = Bench::new("unread");
    let told = RIG.replace(
        "fn rig(w: Length = 40mm)",
        "fn thick(w: Length, d: Length) -> Length {
    if w > d { return 6mm; }
    return 5mm;
}
fn rig(
    /// The plate's \"width\"
    w: Length = 40mm,
    /// Where the plate's thicker
    d: Length = 42mm,
)",
    );
    let told = told.replace("box(w, 20mm, 5mm)", "box(w, 20mm, thick(w, d))");
    assert!(told.contains("thick(w, d)") && told.contains("d: Length = 42mm"));
    // A value that `fn main` computes is said in what the parameter says of itself, too.
    let main = "process fdm; let base = 40mm; emit rig(2 * base);";
    let computed = RIG.replace("process fdm; emit rig();", main);
    let computed = computed.replace("w: Length = 40mm", "w: Length = 10mm");
    assert!(computed.contains(main) && computed.contains("w: Length = 10mm"));
    // The fingerprint of a part and the marks of its groups.
    let out = bench.dir.join("out");
    let known = |part: &str| {
        let script = |of: &str| {
            let path = out.join(format!("rig.{part}.fusion{of}.ts"));
            std::fs::read_to_string(path).unwrap()
        };
        let main = script("");
        let line = main.lines().find_map(|l| l.strip_prefix("// DATUM-DOC "));
        let line: Value = serde_json::from_str(line.expect("a manifest")).unwrap();
        let marks = marks_in(&script(".resume").replace(", ", ","));
        assert!(marks.len() > 1, "{marks:?}");
        (line["fp"].as_str().unwrap().to_string(), marks)
    };
    for (rig, more) in [
        (RIG, &[][..]),
        (RIG, &["--readable"]),
        (&told, &[]),
        (&told, &["--readable"]),
        (&computed, &[]),
        (&computed, &["--readable"]),
    ] {
        bench.export_with(rig, more);
        let said = std::fs::read_to_string(out.join("rig.block.fusion.resume.ts")).unwrap();
        let is_computed = said.contains("`2 * base` = 80mm at export");
        assert_eq!(is_computed, rig == computed, "{more:?}\n{rig}");
        let (plate, block) = (known("plate"), known("block"));
        bench.export_with(&rig.replace("40mm", "45mm"), more);
        assert_eq!(known("block"), block, "{more:?}\n{rig}");
        let reads = known("plate");
        assert!(reads.0 != plate.0 && reads.1 != plate.1, "{more:?}\n{rig}");
    }

    // The longer value takes more than a call: the script of the block is cut in two.
    bench.export(RIG);
    let block = known("block");
    let script = std::fs::read_to_string(out.join("rig.block.fusion.ts")).unwrap();
    // (The first two lines are written after the cut.)
    bench.call = script.splitn(3, '\n').last().unwrap().len();
    let cut = out.join("rig.block.fusion.stage-01.ts");
    for (w, is_cut) in [("40mm", false), ("45.5mm", true)] {
        bench.export(&RIG.replace("40mm", w));
        assert_eq!(cut.exists(), is_cut, "{w}");
        assert_eq!(known("block"), block, "{w}");
    }
    bench.call = 30_000;

    bench.export(RIG);
    bench.push(&[]);
    bench.export(&RIG.replace("40mm", "45mm"));
    let (did, said) = bench.push(&[]);
    let updated = [
        "save rig parameters",
        "update plate",
        "save plate",
        "save rig",
    ];
    assert_eq!(did, updated, "{said}");
    assert!(said.contains("unchanged part       `block`"), "{said}");
}

// Value: protects=an export of a datum whose edit in place compares no face makes no part of a folder
// anew, which would break every joint on a raw face of it: where a part needs to be compared, or was
// changed and needs the edit, the push ends before it touches anything and says to export again; a new
// folder, parts that were compared and new values go on, and `--force` rebuilds; fails_when=such a part
// is rebuilt whole without a word, also when the update of a compared one does not follow, or an old
// export is refused where it does no harm; why_new=the other exports are of this datum; seam=
// refuse_blind_edits; no_claim=as above
#[test]
fn an_export_of_an_older_datum_makes_no_part_anew() {
    let bench = Bench::new("older");
    bench.export_of_an_older_datum(RIG);
    bench.push(&[]);
    assert!(bench.is_compared("plate") && bench.is_compared("block"));
    assert_eq!(bench.push(&[]).0, [""; 0]);
    bench.export_of_an_older_datum(&RIG.replace("40mm", "45mm"));
    let (did, said) = bench.push(&[]);
    assert!(did.contains(&"update plate".into()), "{said}");
    assert!(!did.iter().any(|d| d.starts_with("rebuild")), "{did:?}");

    let refused = |parts: &str, more: &[&str]| {
        let before = bench.fusion().docs.clone();
        let (good, said, wrong) = bench.try_push(more);
        let why =
            format!("the export was written by an older datum, whose edit in place of {parts} ");
        assert!(
            !good && wrong.contains("[E0929]") && wrong.contains(&why),
            "{said}\n{wrong}"
        );
        assert!(wrong.contains("export the design again"), "{wrong}");
        let versions = |docs: &BTreeMap<String, Doc>| -> Vec<u64> {
            docs.values().map(|d| d.version).collect()
        };
        assert_eq!(versions(&before), versions(&bench.fusion().docs));
        bench.fusion().did.clone()
    };
    for name in ["plate", "block"] {
        bench.fusion().named(name).attributes.remove("parts");
    }
    for more in [&[][..], &["--dry-run"], &["--keep-going"]] {
        assert_eq!(refused("`plate`, `block`", more), [""; 0]);
    }
    assert_eq!(refused("`block`", &["--only", "block"]), [""; 0]);
    // The first exports had no script for an edit in place at all.
    let index = bench.dir.join("out/rig.fusion.ts");
    let listed = std::fs::read_to_string(&index).unwrap();
    let left = listed.lines().filter(|l| !l.starts_with("//   EDIT "));
    let left = left.collect::<Vec<_>>().join("\n");
    assert!(left.len() < listed.len());
    std::fs::write(&index, left).unwrap();
    assert_eq!(refused("`plate`, `block`", &[]), [""; 0]);
    let (did, said) = bench.push(&["--force"]);
    let anew = [
        "rebuild plate",
        "save plate",
        "rebuild block",
        "save block",
        "save rig",
    ];
    assert_eq!(did, anew, "{said}");
    assert!(bench.is_compared("plate") && bench.is_compared("block"));

    // Compared, but another design now, which an edit in place may follow. (Its structure is told by
    // a recipe that is not compared.)
    let structure = "1:0".to_string();
    let mut fusion = bench.fusion();
    let plate = &mut fusion.named("plate").attributes;
    let known = plate.insert("structure".into(), structure).unwrap();
    drop(fusion);
    bench.export_of_an_older_datum(
        &RIG.replace("40mm", "45mm")
            .replace("5mm), 1mm", "5mm), 2mm"),
    );
    assert_eq!(refused("`plate`", &[]), [""; 0]);
    let mut fusion = bench.fusion();
    let plate = &mut fusion.named("plate").attributes;
    plate.insert("structure".into(), known);
    drop(fusion);

    // The checks of the update fail: nobody knew that before.
    bench.export_of_an_older_datum(&RIG.replace("40mm", "50mm"));
    bench.fusion().misbuilt = Some("plate");
    let before = bench.fusion().named("plate").version;
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(!good && wrong.contains("[E0929]"), "{said}\n{wrong}");
    assert!(wrong.contains("in place of `plate` "), "{wrong}");
    let did = bench.fusion().did.clone();
    assert!(did.contains(&"update plate".into()), "{did:?}");
    assert!(!did.contains(&"rebuild plate".into()), "{did:?}");
    assert_eq!(bench.fusion().named("plate").version, before);
}

// Value: protects=a push of some parts (`--only`) names those that the design does not have any more, and none
// that it only leaves out; fails_when=what is left out, the assembly too, is "no longer part of the export …
// delete it yourself if nothing uses it" (issue #336), or a part that is gone is not named; why_new=the pushes
// with `--only` were asked what they do and not what they say; seam=incremental, Plan::removed;
// no_claim=what the folder holds of other exports
#[test]
fn a_part_that_is_left_out_is_still_part_of_the_export() {
    let bench = Bench::new("only");
    let lid = "\
    let lid = box(20mm, 20mm, 2mm);
    glue(provide(block.top, Bond { w: 5mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 10mm)),
        provide(lid.foot, Bond { w: 5mm }, box(1mm, 1mm, 1mm)));
    return assembly(plate, block, lid);";
    bench.export(&RIG.replace("    return assembly(plate, block);", lid));
    bench.push(&[]);
    bench.export(&RIG.replace("5mm), 1mm", "5mm), 2mm"));
    let gone = |more: &[&str]| -> Vec<String> {
        let (_, said) = bench.push(more);
        let notes = said
            .lines()
            .filter(|l| l.contains("no longer part of the export"));
        let names = notes.filter_map(|l| l.split('`').nth(1));
        names.map(str::to_string).collect()
    };
    assert_eq!(gone(&["--only", "plate", "--dry-run"]), ["lid"]);
    assert_eq!(gone(&["--only", "plate"]), ["lid"]);
    assert_eq!(gone(&["--only", "block"]), ["lid"]);
    assert_eq!(gone(&[]), ["lid"]);
}

// Value: protects=no document is named as gone, to be deleted, while datum cannot tell which of two
// documents is a part that is still exported; fails_when=the two of an older export (or the two that
// carry one identity) are both "no longer part of the export" (issue #370), also with `--only`, which
// shows no refusal for the part it leaves out; why_new=no folder here held two documents for one part;
// seam=plan_scoped, incremental; no_claim=which of them Fusion's other designs use
#[test]
fn documents_that_cannot_be_told_apart_are_not_told_to_be_deleted() {
    for keyed in [false, true] {
        let bench = Bench::new(if keyed { "twins_keyed" } else { "twins" });
        bench.export(RIG);
        bench.push(&[]);
        {
            let mut fusion = bench.fusion();
            let doc = fusion.named("block");
            if !keyed {
                // as an export before part names left it: its export stamp alone
                let stamp = "rig.block.fusion (component #1 block) 77".to_string();
                doc.attributes = [("export".to_string(), stamp)].into();
            }
            let mut copy = doc.clone();
            copy.name = "block copy".into();
            fusion.docs.insert("urn:block-copy".into(), copy);
        }
        for more in [&["--dry-run"][..], &["--only", "plate", "--dry-run"]] {
            let (_, said, wrong) = bench.try_push(more);
            let all = format!("{said}{wrong}");
            assert!(!all.contains("delete it"), "{all}");
            assert!(!all.contains("no longer part"), "{all}");
            assert!(!all.contains("another part"), "{all}");
            assert!(all.contains("`block`, `block copy`"), "{all}");
            assert!(all.contains("cannot tell them apart"), "{all}");
        }
    }
}

/// A spring between two parts: the export keeps every parameter at its value by a condition
/// (`===`), also `depth`, which the floor's sketch follows.
const SPRUNG: &str = "\
struct Seat { d: Length }
fn rig(depth: Length = 30mm) -> Part {
    let floor = move(box(42mm, depth, 3mm), -15mm, -15mm, -3mm);
    let post = move(box(8mm, 30mm, 1.5mm), 19mm, -15mm, 0mm);
    let base = fuse(floor, post);
    let lid = move(box(42mm, 30mm, 3mm), -15mm, -15mm, 0mm);
    let origin = cylinder(1mm, 1mm, datum_z());
    let support = move(origin, 23mm, 0mm, 1.5mm);
    let underside = move(origin, 23mm, 0mm, 0mm);
    glue(provide(base.post, Seat { d: 1mm }, support), provide(lid.mount, Seat { d: 1mm }, underside));
    let a = provide(base.rim, Seat { d: 25mm }, origin);
    let b = provide(lid.rim, Seat { d: 12.5mm }, origin);
    let stock = spring_strip(206000MPa, 0.30, 1600MPa);
    let washer = disc_spring(25mm, 12.5mm, 1.25mm, 0.5mm, stock);
    let bias = spring(a, b, washer);
    obligation(spring_force(bias) >= 1000N, fdm);
    return assembly(base, lid);
}
fn main() { process fdm; emit rig(); }
";

// Value: protects=a new value of a parameter that a condition holds at it updates the part that reads
// it, and a part that an older datum stamped with the value in its structure is updated as before;
// fails_when=the value of the condition is structure again (issue #330: a rebuild), or leaving it out
// makes a document that has nothing but another description a rebuild; why_new=no export here holds a
// parameter; seam=documents export + plan_scoped; no_claim=that the update follows in Fusion
#[test]
fn a_held_value_updates_a_part_instead_of_rebuilding_it() {
    let bench = Bench::new("held");
    let deeper = SPRUNG.replace("= 30mm)", "= 31mm)");
    let planned = |said: &str| -> String {
        let line = said.lines().find(|l| l.contains("part       `base`"));
        line.expect("the part in the plan").trim().to_string()
    };
    bench.export(SPRUNG);
    bench.push(&[]);
    bench.export(&deeper);
    let (_, said) = bench.push(&["--dry-run"]);
    assert!(planned(&said).starts_with("update "), "{said}");

    // As an older datum stamped it: the value inside the structure.
    let manifest = |source: &str| {
        bench.export(source);
        let script = std::fs::read_to_string(bench.dir.join("out/rig.base.fusion.ts")).unwrap();
        let line = script.lines().find(|l| l.starts_with("// DATUM-DOC "));
        let line = line
            .expect("a manifest")
            .strip_prefix("// DATUM-DOC ")
            .unwrap();
        serde_json::from_str::<Value>(line).unwrap()
    };
    let older = manifest(SPRUNG)["structure_held"].clone();
    let older = older.as_str().expect("another one").to_string();
    bench
        .fusion()
        .named("base")
        .attributes
        .insert("structure".into(), older);
    let described = SPRUNG.replace("fn rig(", "fn rig(\n    /// The floor's depth.\n    ");
    bench.export(&described);
    let (_, said) = bench.push(&["--dry-run"]);
    assert!(planned(&said).starts_with("update "), "{said}");
}

// Value: protects=a part that is saved although its check failed (`--keep-going`) does not count as
// compared, so that the next push holds it against a new build and mends it; fails_when=it is stamped
// like one that was built well: every later push calls the wrong part `unchanged`; why_new=no build of the
// stand-in failed its check; seam=as above; no_claim=as above
#[test]
fn a_part_that_failed_its_check_does_not_count_as_compared() {
    let bench = Bench::new("failed");
    bench.export(RIG);
    let failing = |name| {
        bench.fusion().misbuilt = Some(name);
        let (good, said, wrong) = bench.try_push(&["--keep-going"]);
        assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
        bench.fusion().misbuilt = None;
        let part = bench.fusion().named(name).clone();
        assert!(part.wrong);
        assert_ne!(part.attributes["parts"], part.attributes["fp"]);
    };
    // New, and then rebuilt in its document.
    failing("plate");
    let mends = |rebuilt: &str| {
        let (did, said) = bench.push(&[]);
        assert_eq!(did[..2], ["compare plate", "rebuild plate"], "{said}");
        assert!(did.contains(&"save rig".to_string()), "{rebuilt}: {did:?}");
        assert!(!bench.fusion().named("plate").wrong);
        assert_eq!(bench.push(&[]).0, [""; 0]);
    };
    mends("new");
    bench.export(&RIG.replace("20mm, 5mm), 1mm", "20mm, 5mm), 2mm"));
    // (Its edit in place is refused.)
    bench.fusion().named("plate").wrong = true;
    failing("plate");
    mends("changed");
}

// Value: protects=a part whose check fails in Fusion every time holds nothing else up with
// `--keep-going`: the other parts and the assembly are pushed and it is named at the end, whether it was
// saved so before (then it is left as it is), its values changed, or an older datum saved it; without
// the option the push stops there; fails_when=the failed check of a scratch build ends the push (no
// part after it is ever updated again), each push makes a new version of the part, or leaves the failed
// build open in the session; why_new=the failed part above is mended before the next push; seam=
// edit_part, Found::failed_check; no_claim=as above
#[test]
fn a_part_that_fails_its_check_every_time_holds_nothing_up() {
    let bench = Bench::new("failing");
    let push = |more: &[&str]| {
        let (good, said, wrong) = bench.try_push(more);
        assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
        assert!(wrong.contains("part `plate`") || more.is_empty(), "{wrong}");
        let fusion = bench.fusion();
        assert_eq!(fusion.unsaved.len(), 0, "{:?}", fusion.unsaved);
        (fusion.did.clone(), said)
    };
    let keep = &["--keep-going"][..];
    bench.fusion().misbuilt = Some("plate");
    bench.export(RIG);
    push(keep);
    let failed = bench.fusion().named("plate").clone();

    let thicker = RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)");
    bench.export(&thicker);
    let (did, said) = push(keep);
    let others = ["rebuild block", "save block", "save rig"];
    assert_eq!(did, others, "{said}");
    assert!(said.contains("left as it is"), "{said}");
    assert_eq!(bench.fusion().named("plate").version, failed.version);
    assert_eq!(push(keep).0, [""; 0]);
    assert_eq!(push(&[]).0, [""; 0]);

    // Its values change (the block reads none of them, but it has the parameter in its document).
    bench.export(&thicker.replace("40mm", "45mm"));
    let (mut did, said) = push(keep);
    did.retain(|d| !d.ends_with(" block") && d != "save rig parameters");
    let rebuilt = ["rebuild plate", "save plate", "save rig"];
    assert_eq!(did, rebuilt, "{said}");
    assert_eq!(push(keep).0, [""; 0]);

    // Saved by a datum that says nothing of its faces.
    bench.fusion().named("plate").attributes.remove("parts");
    let (did, said) = push(keep);
    assert_eq!(did, rebuilt, "{said}");
    assert_eq!(push(keep).0, [""; 0]);
}

// Value: protects=the last step of a push (stale references, a visible sketch) saves a part with what is
// known of its faces: one that was compared stays so, one that was not becomes nothing better;
// fails_when=it takes the stamp off (the next push compares the part again, for ever) or gives it to
// a part whose faces nobody looked at; why_new=no document of the other tests is tidied; seam=
// finalize; no_claim=as above
#[test]
fn the_last_step_changes_nothing_of_what_is_known_of_the_faces() {
    let bench = Bench::new("last");
    bench.export(RIG);
    bench.push(&[]);
    bench.fusion().named("block").attributes.remove("parts");
    for stale in [true, false] {
        for name in ["plate", "block"] {
            let mut fusion = bench.fusion();
            let part = fusion.named(name);
            (part.stale, part.sketch) = (stale, !stale);
        }
        // (It goes to the last step at once.)
        let (did, said) = bench.push(&["--checks-only"]);
        let tidied: &[&str] = match stale {
            true => &["update plate", "save plate", "update block", "save block"],
            false => &["save plate", "save block"],
        };
        assert_eq!(did, [tidied, &["save rig"]].concat(), "{said}");
        assert!(bench.is_compared("plate") && !bench.is_compared("block"));
    }
}

// Value: protects=in the user's own Fusion a part is built, stamped and saved in one call, with the stamp
// that its faces are known, and one whose check fails is neither saved nor left open; fails_when=the
// stamp of that call is another one than that of a cloud session, so that the next push compares every
// part again; why_new=the other pushes go to a cloud session; seam=desktop::after_build, stamp_js;
// no_claim=as above
#[test]
fn a_fusion_on_this_machine_stamps_a_part_in_the_call_that_builds_it() {
    let mut bench = Bench::new("local");
    bench.local = true;
    bench.export(RIG);
    bench.fusion().misbuilt = Some("plate");
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
    let mut fusion = bench.fusion();
    assert_eq!(fusion.did, ["save rig parameters"]);
    assert_eq!(fusion.unsaved.len(), 0, "{:?}", fusion.unsaved);
    fusion.misbuilt = None;
    drop(fusion);

    let (did, said) = bench.push(&[]);
    let built = ["build and save plate", "build and save block", "save rig"];
    assert_eq!(did, built, "{said}");
    assert!(bench.is_compared("plate") && bench.is_compared("block"));
    assert_eq!(bench.push(&[]).0, [""; 0]);

    bench.fusion().named("block").attributes.remove("parts");
    let (did, said) = bench.push(&[]);
    assert_eq!(did, ["compare block", "save block", "save rig"], "{said}");
    assert!(bench.is_compared("block"));
    bench.export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)"));
    let (did, said) = bench.push(&[]);
    let anew = ["rebuild block", "build and save block", "save rig"];
    assert_eq!(did, anew, "{said}");
    assert!(bench.is_compared("block"));
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=the parameter checks, which take minutes, run after a part was changed and not after
// one was only compared and stamped; fails_when=the stamp that every part of an older datum gets once
// starts them, or an edit that did change something counts as a stamp and they are left out;
// why_new=no other export here has a parameter check; seam=only_stamped; no_claim=as above
#[test]
fn only_a_real_change_starts_the_parameter_checks() {
    let bench = Bench::new("checks");
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    // What a push did, and how many steps of the checks ran.
    let push = || {
        let (mut did, said) = bench.push(&[]);
        let all = did.len();
        did.retain(|d| d != "check");
        (all - did.len(), did, said)
    };
    let (every, _, said) = push();
    assert!(every > 0, "{said}");
    assert_eq!(push().0, 0);
    for off in [false, true] {
        let mut fusion = bench.fusion();
        let block = fusion.named("block");
        block.attributes.remove("parts");
        block.off = off;
        drop(fusion);
        let (checks, did, said) = push();
        // (The assembly says first that nothing has passed: the comparison may find a face
        // elsewhere.)
        let mut saved = vec!["save rig", "compare block", "save block", "save rig"];
        // (The assembly says that they passed.)
        saved.extend(off.then_some("save rig"));
        assert_eq!(did, saved, "{said}");
        assert_eq!(checks, if off { every } else { 0 }, "{said}");
    }
}

// Value: protects=parameter checks that a push left out, or that did not pass, are owed: the first push
// that finds every part right runs them, also when no part gets a new version, and it fails until they
// pass; then they are not run again; fails_when=the push after one with a failed part, a failed check, a
// check that broke off or one part alone (`--only`) says that all is well without them (issue #109), or
// checks that passed run in every push; why_new=no other test leaves checks out; seam=incremental,
// finalize; no_claim=what a check does in Fusion
#[test]
fn parameter_checks_that_were_left_out_are_made_up_for() {
    let bench = Bench::new("owed");
    let export = |rig: &str| bench.export_with(rig, &["--param-check", "w=45mm"]);
    let steps = |did: &[String]| did.iter().filter(|d| *d == "check").count();
    // The number of steps that a push ran, which ends well.
    let push = |more: &[&str]| {
        let (did, said) = bench.push(more);
        (steps(&did), did, said)
    };
    // The same of one that fails.
    let fails = |more: &[&str], why: &str| {
        let (good, said, wrong) = bench.try_push(more);
        assert!(!good && wrong.contains(why), "{said}\n{wrong}");
        (steps(&bench.fusion().did), said)
    };

    // A part fails its check, and the next push finds it to be right after all.
    export(RIG);
    bench.fusion().misbuilt = Some("plate");
    let (ran, said) = fails(&["--keep-going"], "E0926");
    assert_eq!(ran, 0, "{said}");
    assert!(said.contains("parameter checks are owed"), "{said}");
    // (Again, and it is left as it is.)
    assert_eq!(fails(&["--keep-going"], "E0926").0, 0);
    let mut fusion = bench.fusion();
    fusion.misbuilt = None;
    fusion.named("plate").wrong = false;
    drop(fusion);
    let (did, said) = bench.push(&["--dry-run"]);
    assert_eq!(did, [""; 0]);
    assert!(said.contains("parameter checks are owed"), "{said}");
    let (every, did, said) = push(&[]);
    assert!(every > 0, "{did:?}\n{said}");
    assert_eq!(did[..3], ["compare plate", "save plate", "save rig"]);
    assert_eq!(push(&[]).1, [""; 0]);

    // A check that does not pass is a failure until it does.
    bench.export_with(
        &RIG.replace("1mm);\n    let block", "2mm);\n    let block"),
        &["--param-check", "w=45mm"],
    );
    for (checks, why) in [
        (Checks::Miss, "E0926"),
        (Checks::Miss, "did not follow datum"),
        (Checks::Break, "TypeError"),
    ] {
        bench.fusion().checks = checks;
        let (ran, said) = fails(&[], why);
        assert!(ran > 0, "{said}");
    }
    bench.fusion().checks = Checks::Pass;
    let (ran, did, said) = push(&[]);
    assert_eq!(ran, every, "{said}");
    assert_eq!(did.last().unwrap(), "save rig", "{did:?}");
    assert_eq!(push(&[]).1, [""; 0]);

    // One part alone is pushed without them.
    export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)"));
    assert_eq!(push(&["--only", "block"]).0, 0);
    assert_eq!(push(&["--only", "plate"]).0, 0);
    let (ran, _, said) = push(&[]);
    assert_eq!(ran, every, "{said}");
    assert_eq!(push(&[]).1, [""; 0]);

    // `--checks-only` makes up for them too, when it runs them all.
    export(RIG);
    bench.fusion().checks = Checks::Miss;
    fails(&[], "E0926");
    bench.fusion().checks = Checks::Pass;
    assert!(push(&["--checks-only", "--start-at", "2"]).0 < every);
    assert_eq!(push(&[]).0, every);
    assert_eq!(push(&[]).1, [""; 0]);
    bench.fusion().checks = Checks::Miss;
    export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)"));
    fails(&[], "E0926");
    bench.fusion().checks = Checks::Pass;
    assert_eq!(push(&["--checks-only"]).0, every);
    assert_eq!(push(&[]).1, [""; 0]);

    // An export without checks has none to run, and leaves the debt to the next one with them.
    bench.fusion().checks = Checks::Miss;
    export(RIG);
    fails(&[], "E0926");
    bench.fusion().checks = Checks::Pass;
    bench.export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 14mm)"));
    assert_eq!(push(&[]).0, 0);
    export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 14mm)"));
    assert_eq!(push(&[]).0, every);
    assert_eq!(push(&[]).1, [""; 0]);
}

// Value: protects=a parameter check that did not pass is owed by its name, until it has passed itself: a
// run of fewer checks that all pass does not stand for it, whatever their order in the export; an export
// with checks that has it no more owes it no longer; fails_when=the checks that did pass speak for the
// one that did not, so that the push of all of them says that all is well; why_new=the export above has
// one check; seam=run_checks, incremental, finalize; no_claim=as above
#[test]
fn a_parameter_check_is_owed_until_it_passes_itself() {
    let bench = Bench::new("named");
    let export = |values: &[&str]| {
        let checks = values.iter().flat_map(|v| ["--param-check", v]);
        bench.export_with(RIG, &checks.collect::<Vec<_>>());
    };
    let both = Some("w=45mm w=50mm".to_string());
    let one = Some("w=45mm".to_string());
    let steps = || bench.fusion().did.iter().filter(|d| *d == "check").count();
    let fails = || {
        let (good, said, wrong) = bench.try_push(&[]);
        assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
        assert!(wrong.contains("are owed (w=45mm, w=50mm)"), "{wrong}");
        steps()
    };

    bench.fusion().checks = Checks::MissAt("50 mm");
    export(&["w=50mm", "w=45mm"]);
    let every = fails();
    assert_eq!(bench.passed(), None);
    export(&["w=45mm"]);
    let (_, said) = bench.push(&["--checks-only"]);
    assert!(steps() < every && steps() > 0, "{said}");
    assert_eq!(bench.passed(), one);
    export(&["w=45mm", "w=50mm"]);
    let (_, said) = bench.push(&["--dry-run"]);
    assert!(said.contains("are owed (w=50mm)"), "{said}");
    assert_eq!(fails(), every);
    assert_eq!(bench.passed(), None);
    bench.fusion().checks = Checks::Pass;
    bench.push(&[]);
    assert_eq!((steps(), bench.passed()), (every, both.clone()));
    assert_eq!(bench.push(&[]).0, [""; 0]);

    // An export with fewer of them, or with none, owes nothing and leaves what passed.
    for fewer in [&["w=45mm"][..], &[]] {
        export(fewer);
        let (did, said) = bench.push(&[]);
        assert_eq!((did, bench.passed()), (vec![], both.clone()), "{said}");
        assert!(!said.contains("are owed"), "{said}");
    }
}

// Value: protects=whatever starts parameter checks or leaves them out says so on the assembly first, and
// changes nothing else of it: `--checks-only`, also of another export than the folder holds and in the
// Fusion of this machine, and `--only`, also where the part that is built anew was changed in Fusion
// alone; fails_when=a check fails, or a part is built anew, and the next push finds the same scripts and
// says that all is well; why_new=above the assembly owes the checks already, or a part has other scripts;
// seam=restamp_checks; no_claim=that Fusion saves a document of which only a stamp is new
#[test]
fn checks_are_owed_before_the_first_step() {
    for local in [false, true] {
        let mut bench = Bench::new(if local { "first_local" } else { "first" });
        bench.local = local;
        let checked = ["--param-check", "w=45mm"];
        let rig = || bench.fusion().named("rig").clone();
        let passed = || bench.passed();
        let one = Some("w=45mm".to_string());
        let fails = |more: &[&str], why: &str| {
            let (good, said, wrong) = bench.try_push(more);
            assert!(!good && wrong.contains(why), "{said}\n{wrong}");
            bench.fusion().did.clone()
        };
        bench.export_with(RIG, &checked);
        let (did, _) = bench.push(&[]);
        let steps = |did: &[String]| did.iter().filter(|d| *d == "check").count();
        let every = steps(&did);
        assert_eq!((every > 0, passed()), (true, one.clone()), "{did:?}");

        for (checks, why) in [(Checks::Miss, "E0926"), (Checks::Break, "TypeError")] {
            bench.fusion().checks = checks;
            let did = fails(&["--checks-only"], why);
            assert_eq!((&did[0][..], &did[1][..]), ("save rig", "check"));
            assert_eq!(passed(), None);
            assert!(steps(&fails(&[], why)) > 0);
            bench.fusion().checks = Checks::Pass;
            assert_eq!(steps(&bench.push(&[]).0), every);
            assert_eq!(passed(), one);
            assert_eq!(bench.push(&[]).0, [""; 0]);
        }
        // A part of the steps is no check that passed.
        let (did, said) = bench.push(&["--checks-only", "--start-at", "2"]);
        assert_eq!((steps(&did), passed()), (every - 1, None), "{said}");
        let (did, said) = bench.push(&["--checks-only"]);
        assert_eq!((steps(&did), passed()), (every, one.clone()), "{said}");

        // In several folders, whose documents another push brings up to date.
        let several = |more: &[&str]| {
            bench.fusion().did.clear();
            let mut args = vec!["fusion-push", "out/rig.fusion.ts", "--checks-only"];
            args.extend(["--folder", "urn:f urn:g"]);
            args.extend(local.then_some("--local"));
            args.extend(more);
            let (good, said, wrong) = bench.run(&args);
            assert!(good, "{said}\n{wrong}");
            (bench.fusion().did.clone(), said)
        };
        let (did, said) = several(&["--start-at", "2"]);
        assert_eq!((steps(&did), passed()), (every - 1, None), "{said}");
        assert!(said.contains("are owed (w=45mm)"), "{said}");
        let (did, said) = several(&[]);
        assert_eq!((steps(&did), passed()), (every, one.clone()), "{said}");
        assert_eq!(bench.push(&[]).0, [""; 0]);

        // The checks of another design say nothing of the one that is there.
        let thicker = RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)");
        bench.export_with(&thicker, &checked);
        let mut before = rig().attributes;
        bench.push(&["--checks-only"]);
        assert!(before.remove("passed").is_some());
        assert_eq!(rig().attributes, before);
        bench.export_with(RIG, &checked);
        assert_eq!(steps(&bench.push(&[]).0), every);
        assert_eq!(passed(), one);

        // Nothing to do, a part that was changed in Fusion, and the same without checks.
        assert_eq!(bench.push(&["--only", "plate"]).0, [""; 0]);
        for with in [&checked[..], &[]] {
            // (the checks of the export with them have passed)
            bench.export_with(RIG, &checked);
            bench.push(&[]);
            bench.export_with(RIG, with);
            let before = rig();
            bench.fusion().named("plate").edited = true;
            let (did, said) = bench.push(&["--only", "plate", "--force"]);
            assert_eq!(did[0], "save rig", "{did:?}\n{said}");
            assert!(did.last().unwrap().ends_with("save plate"), "{did:?}");
            assert_eq!(passed(), None);
            assert_eq!(rig().attributes["fp"], before.attributes["fp"]);
            let (did, said) = bench.push(&[]);
            let with_steps = if with.is_empty() { 0 } else { every };
            assert_eq!(steps(&did), with_steps, "{said}");
            assert_eq!(bench.push(&[]).0, [""; 0]);
        }

        // Without an assembly nothing can say it, and nothing starts.
        bench.export_with(RIG, &checked);
        let mut fusion = bench.fusion();
        fusion.docs.retain(|_, d| d.name != "rig");
        drop(fusion);
        assert_eq!(fails(&["--checks-only"], "no document `rig`"), [""; 0]);
    }
}

/// How many steps of the parameter checks a push that ends well runs.
fn check_steps_run(bench: &Bench, more: &[&str]) -> (usize, String) {
    let (did, said) = bench.push(more);
    (did.iter().filter(|d| *d == "check").count(), said)
}

// Value: protects=checks that nobody has run for the documents as they are run with the next push that
// asks for them, also when nothing else is new; fails_when=a design that was pushed without
// `--param-check` and then with it says that all is well without a single check (issue #331);
// why_new=every other design with checks had them from its first push; seam=incremental; no_claim=what
// a check does in Fusion
#[test]
fn a_check_that_was_added_to_a_pushed_design_runs() {
    let bench = Bench::new("added");
    bench.export(RIG);
    bench.push(&[]);
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    assert!(check_steps_run(&bench, &[]).0 > 0);
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=a check that failed stays owed when a push of an export without it comes between;
// fails_when=that push ends the debt and the next one with the check says `up to date` (issue #337,
// case 1); why_new=the test above of a check that leaves the export pinned that its debt ends;
// seam=incremental, finalize; no_claim=as above
#[test]
fn a_check_that_failed_is_owed_after_an_export_without_it() {
    let bench = Bench::new("between");
    let export = |v: &[&str]| {
        let checks = v.iter().flat_map(|v| ["--param-check", v]);
        bench.export_with(RIG, &checks.collect::<Vec<_>>());
    };
    bench.fusion().checks = Checks::MissAt("50 mm");
    export(&["w=50mm"]);
    assert!(!bench.try_push(&[]).0);
    export(&["w=45mm"]);
    bench.push(&[]);
    export(&["w=45mm", "w=50mm"]);
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
}

// Value: protects=a part that is built anew clears what had passed before it is changed, so a push
// that breaks off halfway leaves the checks owed; fails_when=`--force` rebuilds one part, fails at the
// next, that one is put right by hand and the next push runs no check (issue #337, case 2);
// why_new=no push here broke off after it had saved a part; seam=incremental; no_claim=as above
#[test]
fn a_push_that_breaks_off_after_a_part_leaves_the_checks_owed() {
    let bench = Bench::new("broke_off");
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    let (every, _) = check_steps_run(&bench, &[]);
    assert!(every > 0);
    {
        let mut fusion = bench.fusion();
        fusion.named("plate").edited = true;
        fusion.named("block").edited = true;
        fusion.misbuilt = Some("block");
    }
    let (good, said, wrong) = bench.try_push(&["--force"]);
    assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
    let did = bench.fusion().did.clone();
    assert!(did.iter().any(|d| d.ends_with("save plate")), "{did:?}");
    {
        let mut fusion = bench.fusion();
        fusion.misbuilt = None;
        let block = fusion.named("block");
        (block.edited, block.wrong) = (false, false);
    }
    let (ran, said) = check_steps_run(&bench, &[]);
    assert_eq!(ran, every, "{said}");
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=checks that run on a part that someone changed in Fusion are not recorded as passed
// for datum's; fails_when=`--checks-only` stamps them, and after the edit is undone no push runs them;
// why_new=no check ran on an edited document; seam=finalize; no_claim=as above
#[test]
fn checks_of_an_edited_part_do_not_count() {
    let bench = Bench::new("edited_checks");
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    let (every, _) = check_steps_run(&bench, &[]);
    bench.fusion().named("plate").edited = true;
    assert_eq!(check_steps_run(&bench, &["--checks-only"]).0, every);
    assert_eq!(bench.passed(), None);
    bench.fusion().named("plate").edited = false;
    assert_eq!(check_steps_run(&bench, &[]).0, every);
}

// Value: protects=the stamp of datum v0.45.26.0, the checks that are owed, is read as owed, and
// checks that passed for other fingerprints than the documents have now (an older datum changed a part
// and left the stamp) do not count; fails_when=either is taken for passed; why_new=no document here was
// stamped by another datum; seam=read_row; no_claim=as above
#[test]
fn a_stamp_of_another_datum_is_read_as_owed() {
    let bench = Bench::new("stamps");
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    let (every, _) = check_steps_run(&bench, &[]);
    bench
        .fusion()
        .named("rig")
        .attributes
        .insert("checks".into(), "w=45mm".into());
    assert_eq!(check_steps_run(&bench, &[]).0, every);
    assert!(!bench
        .fusion()
        .named("rig")
        .attributes
        .contains_key("checks"));
    assert_eq!(bench.push(&[]).0, [""; 0]);
    bench
        .fusion()
        .named("rig")
        .attributes
        .insert("passed".into(), "0123456789abcdef w=45mm".into());
    assert_eq!(check_steps_run(&bench, &[]).0, every);
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=a check that datum expects another result of than the one that passed is owed,
// also where every script of the documents is the same; fails_when=a change that shows at the check
// value alone says `up to date`; why_new=every other change here is one of a document; seam=checks_of;
// no_claim=what a check does in Fusion
#[test]
fn a_check_that_expects_something_else_has_not_passed() {
    let bench = Bench::new("expects");
    let rig = |thicker: &str| {
        let rig = RIG.replace(
            "fn rig(w: Length = 40mm)",
            &format!(
                "fn thick(w: Length, d: Length) -> Length {{
    if w > d {{ return {thicker}; }}
    return 5mm;
}}
fn rig(w: Length = 40mm, d: Length = 42mm)"
            ),
        );
        rig.replace("box(w, 20mm, 5mm)", "box(w, 20mm, thick(w, d))")
    };
    bench.export_with(&rig("5mm"), &["--param-check", "w=45mm"]);
    let (every, _) = check_steps_run(&bench, &[]);
    assert!(every > 0);
    bench.export_with(&rig("5mm"), &["--param-check", "w=45mm"]);
    assert_eq!(bench.push(&[]).0, [""; 0]);
    bench.export_with(&rig("6mm"), &["--param-check", "w=45mm"]);
    bench.fusion().checks = Checks::Miss;
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
    assert!(wrong.contains("are owed (w=45mm)"), "{wrong}");
    bench.fusion().checks = Checks::Pass;
    assert!(check_steps_run(&bench, &[]).0 > 0);
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=checks that run in several folders on a part that someone changed in Fusion are not
// recorded as passed; fails_when=a tree's `--checks-only` stamps them, and after the edit is undone no
// push runs them; why_new=the test of an edited part has one folder; seam=push; no_claim=as above
#[test]
fn checks_of_an_edited_part_in_several_folders_do_not_count() {
    let bench = Bench::new("edited_folders");
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    bench.fusion().checks = Checks::Miss;
    assert!(!bench.try_push(&[]).0);
    bench.fusion().checks = Checks::Pass;
    for force in [&[][..], &["--force"]] {
        bench.fusion().named("plate").edited = true;
        let args = ["fusion-push", "out/rig.fusion.ts", "--checks-only"];
        let folders = ["--folder", "urn:f urn:g"];
        let (good, said, wrong) = bench.run(&[&args[..], &folders, force].concat());
        assert!(good, "{said}\n{wrong}");
        assert_eq!(bench.passed(), None, "{force:?}\n{said}");
    }
    bench.fusion().named("plate").edited = false;
    assert!(check_steps_run(&bench, &[]).0 > 0);
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=a part that was changed in Fusion and that `--force` signs as datum's takes what
// had passed before it with it, and one that stays edited gets nothing recorded; fails_when=a check
// that ran before the edit, or one that ran on an edited document, still counts; why_new=no
// `--checks-only --force` here; seam=finalize; no_claim=as above
#[test]
fn signing_an_edited_part_takes_the_passed_checks_with_it() {
    let bench = Bench::new("signed");
    let export = |values: &[&str]| {
        let checks = values.iter().flat_map(|v| ["--param-check", v]);
        bench.export_with(RIG, &checks.collect::<Vec<_>>());
    };
    export(&["w=45mm", "w=50mm"]);
    let (every, _) = check_steps_run(&bench, &[]);
    export(&["w=50mm"]);
    {
        let mut fusion = bench.fusion();
        let plate = fusion.named("plate");
        (plate.edited, plate.sketch) = (true, true);
    }
    bench.push(&["--checks-only", "--force"]);
    assert_eq!(bench.passed(), Some("w=50mm".to_string()));
    export(&["w=45mm", "w=50mm"]);
    assert_eq!(check_steps_run(&bench, &[]).0, every);

    // Nothing of it is saved: it stays edited.
    export(&["w=45mm"]);
    bench.fusion().checks = Checks::Miss;
    assert!(!bench.try_push(&["--checks-only"]).0);
    bench.fusion().checks = Checks::Pass;
    bench.fusion().named("plate").edited = true;
    bench.push(&["--checks-only", "--force"]);
    assert_eq!(bench.passed(), Some("w=50mm".to_string()));
}

// Value: protects=a part that `--only` builds anew, because its comparison found a face elsewhere,
// takes what had passed with it, and one that is only compared does not; fails_when=the push after
// it runs no check; why_new=the other `--only` changes a script; seam=incremental; no_claim=as above
#[test]
fn a_part_that_one_part_alone_builds_anew_leaves_the_checks_owed() {
    let bench = Bench::new("only_rebuilt");
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    let (every, _) = check_steps_run(&bench, &[]);
    for wrong in [false, true] {
        let mut fusion = bench.fusion();
        let plate = fusion.named("plate");
        plate.attributes.remove("parts");
        plate.wrong = wrong;
        drop(fusion);
        let (did, said) = bench.push(&["--only", "plate"]);
        assert!(did.contains(&"compare plate".to_string()), "{said}");
        let ran = check_steps_run(&bench, &[]).0;
        assert_eq!(ran, if wrong { every } else { 0 }, "{said}");
    }
}

// Value: protects=a scan opens no part again that it read at this version; fails_when=the stamp of a
// part's faces keeps its record out of the store, as that of an assembly does, and every push opens
// every part; why_new=the store is switched off in the other tests; seam=scan_cache::eligible;
// no_claim=how long Fusion takes to open one
#[test]
fn a_scan_opens_a_part_it_has_read_only_once() {
    let mut bench = Bench::new("scans");
    bench.scans = bench.dir.join("scans");
    bench.export(RIG);
    bench.push(&[]);
    // (The assembly is walked again.)
    let (_, said) = bench.push(&["--dry-run"]);
    assert!(
        said.contains("scan: reused 3 of 4 saved document(s)"),
        "{said}"
    );
}

// Value: protects=a push runs the files that it checked and stamps what it built, whatever happens to the
// export's folder while it runs: another export is written there, or it is deleted; and a file it cannot
// read ends it before it does anything; fails_when=a file is read again after a decision, so that a part
// is built anew without `--force` since its edit now compares no face, or one that was only tidied gets
// the stamp of the next export and stays as it is for ever; why_new=nothing touches the export in the
// other tests; seam=fusion_push::files; no_claim=an export that is written while a push starts
#[test]
fn a_push_runs_the_files_that_it_checked() {
    let bench = Bench::new("meanwhile");
    let [out, other] = ["out", "other"].map(|d| bench.dir.join(d));
    bench.export(RIG);
    bench.push(&[]);

    let compared = [
        "compare plate",
        "save plate",
        "compare block",
        "save block",
        "save rig",
    ];
    for older in [true, false] {
        if older {
            bench.export_of_an_older_datum(RIG);
            std::fs::rename(&out, &other).unwrap();
        }
        bench.export(RIG);
        let mut fusion = bench.fusion();
        for name in ["plate", "block"] {
            fusion.named(name).attributes.remove("parts");
        }
        fusion.meanwhile = Some([out.clone(), other.clone()]);
        drop(fusion);
        let (did, said) = bench.push(&[]);
        assert_eq!(did, compared, "{said}");
        assert!(bench.fusion().meanwhile.is_none() && out.exists() == older);
    }

    // The next export has a thicker block. This push only hides a sketch of the block.
    bench.export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)"));
    std::fs::rename(&out, &other).unwrap();
    bench.export(RIG);
    let mut fusion = bench.fusion();
    fusion.named("plate").attributes.remove("parts");
    fusion.named("block").sketch = true;
    fusion.meanwhile = Some([out.clone(), other]);
    drop(fusion);
    let (did, said) = bench.push(&[]);
    let hidden = [&compared[..2], &["save rig", "save block", "save rig"]].concat();
    assert_eq!(did, hidden, "{said}");
    let (did, said) = bench.push(&[]);
    assert!(did.contains(&"save block".to_string()), "{did:?}\n{said}");
    assert_eq!(bench.push(&[]).0, [""; 0]);

    std::fs::remove_file(out.join("rig.block.fusion.edit.ts")).unwrap();
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(
        !good && wrong.contains("[E0925]") && wrong.contains("cannot read"),
        "{said}\n{wrong}"
    );
    assert_eq!(bench.fusion().did, [""; 0]);
}

// Value: protects=a rebuild that goes on after the groups which are the same needs no folder and leaves
// nothing in the user's: the scripts for the rest are made and run; fails_when=they are written beside the
// export, or the push fails there after it has cleared the open part; why_new=no part of the stand-in was
// ever resumed; seam=resume_part, Files::put; no_claim=what the scripts do in Fusion
#[test]
fn a_resumed_part_writes_nothing_beside_the_export() {
    let bench = Bench::new("resumed");
    bench.fusion().resumes = true;
    bench.export(RIG);
    bench.push(&[]);
    let out = bench.dir.join("out");
    let files = || -> Vec<PathBuf> {
        let listed = std::fs::read_dir(&out).unwrap();
        let mut files: Vec<PathBuf> = listed.map(|f| f.unwrap().path()).collect();
        files.sort();
        files
    };
    let plate = "fillet(box(w, 20mm, 5mm), 1mm)";
    for (hole, stays) in [("30mm", true), ("20mm", false)] {
        let hole = format!("cut({plate}, move(box(4mm, 4mm, 20mm), {hole}, 8mm, -5mm))");
        bench.export(&RIG.replace(plate, &hole));
        let exported = files();
        if !stays {
            // The folder goes as soon as the part is cleared.
            bench.fusion().meanwhile = Some([out.clone(), bench.dir.join("none")]);
        }
        let (did, said) = bench.push(&[]);
        assert_eq!(did, ["resume plate", "save plate", "save rig"], "{said}");
        assert!(said.contains("rig.plate.fusion.resume-01.ts"), "{said}");
        assert_eq!(out.exists(), stays);
        if stays {
            assert_eq!(files(), exported);
        }
    }
}
