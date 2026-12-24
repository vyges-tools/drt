//! Kani proof for interval tests: every pair of intervals, with and without touching ends. Run: `cargo kani`.
use super::*;

#[kani::proof]
fn intersect_narrows_only_when_they_meet() {
    let ends: [i32; 4] = kani::any();
    let (l0, r) = (ivl(ends[0], ends[1]), ivl(ends[2], ends[3]));
    let touch: bool = kani::any();
    let mut l = l0;
    let met = intersect(&mut l, r, touch);
    let (lo, hi) = (l0.0.max(r.0), l0.1.min(r.1));
    assert!(met == if touch { lo <= hi } else { lo < hi });
    assert!(l == if met { (lo, hi) } else { l0 });
    let inside = if touch { r.0 >= l0.0 && r.1 <= l0.1 } else { r.0 > l0.0 && r.1 < l0.1 };
    assert!(contains(l0, r, touch) == inside);
}
