//! What two reports of one design may differ in where one of them had no collision meshes.

const BOUND: &str = "; elsewhere it may be down to ";

/// `report` without how small a gap may be where nobody measured it: a mesh knows a round part a few
/// hundredths of a millimetre less well than the kernel. The gap and its place stay, and a bound
/// above the gap is no bound.
pub fn left_out(report: &str) -> String {
    let told = |line: &str| {
        let gap = line.trim_start().starts_with("gap: ");
        let Some((told, bound)) = line.split_once(BOUND).filter(|_| gap) else {
            return line.to_string();
        };
        let mm = |text: &str| -> f64 {
            let number = text.split("mm").next().unwrap_or(text);
            number.parse().unwrap_or_else(|_| panic!("{line}"))
        };
        let seen = told.split_once("smallest gap seen ").map(|(_, s)| mm(s));
        assert!(seen.is_some_and(|seen| mm(bound) <= seen), "{line}");
        told.to_string()
    };
    report.lines().map(|l| told(l) + "\n").collect()
}
