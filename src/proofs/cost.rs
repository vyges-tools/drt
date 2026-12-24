//! Kani proofs for the router's box and spacing arithmetic: every coordinate below 2^28 in size. Run: `cargo kani`.
use super::*;

const COORD: i32 = 1 << 28;

fn coord() -> i32 {
    let v: i32 = kani::any();
    kani::assume(v > -COORD && v < COORD);
    v
}

fn rect() -> Rect {
    let r = Rect { xl: coord(), yl: coord(), xh: coord(), yh: coord() };
    kani::assume(r.xl <= r.xh && r.yl <= r.yh);
    r
}

/// Four rising x coordinates: with a box's two ends they reach every order that decides an index.
fn grid() -> GridGraph {
    let xs: [i32; 4] = [coord(), coord(), coord(), coord()];
    kani::assume(xs[0] < xs[1] && xs[1] < xs[2] && xs[2] < xs[3]);
    GridGraph { xs: xs.to_vec(), ys: vec![0], zs: vec![0], nodes: Vec::new() }
}

fn flat() -> Rect {
    let r = Rect { xl: coord(), yl: 0, xh: coord(), yh: 0 };
    kani::assume(r.xl <= r.xh);
    r
}

/// The walk over an enclosed box visits the coordinates inside it and no others. One exception: a box below the first
/// coordinate visits the first.
#[kani::proof]
#[kani::unwind(6)]
fn the_enclosed_walk_is_the_coordinates_inside() {
    let (g, b) = (grid(), flat());
    let (x1, _, x2, _) = g.idx_box_is_enclosed(&b);
    for (i, &c) in g.xs.iter().enumerate() {
        let inside = b.xl <= c && c <= b.xh;
        assert!((x1 <= i && i <= x2) == inside || (b.xh < g.xs[0] && i == 0));
    }
}

/// The low index moves out to the last coordinate at or below the box's edge, when there is one; the high index stays.
#[kani::proof]
#[kani::unwind(6)]
fn the_enclosing_index_starts_at_or_below_the_box() {
    let (g, b) = (grid(), flat());
    kani::assume(b.xl <= g.xs[3]);
    let (x1, _, x2, _) = g.idx_box_enclose(&b);
    assert!(g.xs[x1] <= b.xl || x1 == 0);
    assert!(x1 == 3 || g.xs[x1 + 1] > b.xl);
    assert!(x2 == g.idx_box(&b).2);
}

#[kani::proof]
fn a_point_is_as_far_as_its_gaps() {
    let (b, p) = (rect(), (coord(), coord()));
    let gap = |v: i32, lo: i32, hi: i32| i64::from(if v < lo { lo - v } else if v > hi { v - hi } else { 0 });
    let (gx, gy) = (gap(p.0, b.xl, b.xh), gap(p.1, b.yl, b.yh));
    assert!(pt_box_d2(p, &b) == gx * gx + gy * gy);
}

/// Symmetric; the gaps are negative on both axes exactly when boxes with area overlap.
#[kani::proof]
fn box_gaps_are_symmetric_and_agree_with_overlap() {
    let (a, b) = (rect(), rect());
    let (_, dx, dy) = box_box_d2(&a, &b);
    let (_, ex, ey) = box_box_d2(&b, &a);
    assert!((dx, dy) == (ex, ey));
    let area = a.xl < a.xh && a.yl < a.yh && b.xl < b.xh && b.yl < b.yh;
    assert!(!area || (dx < 0 && dy < 0) == overlaps(&a, &b));
}

/// Each square touches the pin with one corner only and has the reach as its side.
#[kani::proof]
fn corner_squares_sit_on_the_corners() {
    let b = rect();
    let bloat: i32 = kani::any();
    kani::assume((0..=1 << 17).contains(&bloat));
    let s = corner_squares(&b, bloat);
    for q in &s {
        assert!(q.xh - q.xl == bloat && q.yh - q.yl == bloat);
    }
    assert!((s[0].xh, s[0].yh) == (b.xl, b.yl));
    assert!((s[1].xh, s[1].yl) == (b.xl, b.yh));
    assert!((s[2].xl, s[2].yl) == (b.xh, b.yh));
    assert!((s[3].xl, s[3].yh) == (b.xh, b.yl));
}
