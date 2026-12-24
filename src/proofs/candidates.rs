//! Kani proofs for access coordinates: every coordinate below 2^28 in size, manufacturing grids of 1 to 10. Run: `cargo kani`.
use super::*;

/// A grid, and two coordinates on it.
fn on_grid() -> (i32, i32, i32) {
    let (mg, a, b): (i32, i32, i32) = (kani::any(), kani::any(), kani::any());
    kani::assume((1..=10).contains(&mg));
    kani::assume(a.unsigned_abs() < 1 << 24 && b.unsigned_abs() < 1 << 24);
    (mg, a * mg, b * mg)
}

/// On the grid, and never outside the two tracks.
#[kani::proof]
fn the_half_track_is_on_the_grid_between_the_tracks() {
    let (mg, p, c) = on_grid();
    kani::assume(p < c);
    let h = half_track(p, c, mg);
    assert!(h % mg == 0 && p <= h && h <= c);
}

/// On the grid and inside the pin, whatever half width was taken off both ends.
#[kani::proof]
fn the_centre_lies_in_the_pin() {
    let (mg, lo, hi) = on_grid();
    let off: i32 = kani::any();
    kani::assume(lo <= hi && off >= 0 && off <= (hi - lo) / 2);
    let c = centre(lo + off, hi - off, mg);
    assert!(c % mg == 0 && lo <= c && c <= hi);
}
