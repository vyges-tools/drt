// SPDX-License-Identifier: Apache-2.0
//! Pin geometry shared with the global router (OpenROAD #12534 moved it into the database
//! library, `odb/pinGeometry.h`, so both routers apply one rule): which edge of its cell a pad or
//! macro pin faces, how far a point lies toward that edge, and whether a same-net instance
//! terminal's metal covers a port.
//!
//! Pure: the database walk hands over the boxes; the rules are here, in the reference's order.
//! The same rules live in the global router (`vyges-grt` `pin_geometry`).

use crate::polygon90::Rect;

/// The edge of a cell (or of the die) a pin lies on, in the reference's declaration order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinEdge {
    North,
    South,
    East,
    West,
    None,
}

/// `isPadOrMacro`: a PAD or BLOCK master (any subclass) — not a RING, unlike the pin-access
/// macro class.
pub fn is_pad_or_macro(master_type: &str) -> bool {
    master_type.starts_with("PAD") || master_type.starts_with("BLOCK")
}

/// How far a box lies inside the bounds from one edge (`None`: `i32::MAX`).
fn distance_to_edge(bounds: Rect, b: Rect, edge: PinEdge) -> i32 {
    match edge {
        PinEdge::North => bounds.yh - b.yh,
        PinEdge::South => b.yl - bounds.yl,
        PinEdge::East => bounds.xh - b.xh,
        PinEdge::West => b.xl - bounds.xl,
        PinEdge::None => i32::MAX,
    }
}

/// `isClosestEdge`: the box is at least as near `edge` as any other edge (a tie counts).
pub fn is_closest_edge(bounds: Rect, b: Rect, edge: PinEdge) -> bool {
    let min = [PinEdge::North, PinEdge::South, PinEdge::East, PinEdge::West].into_iter().map(|e| distance_to_edge(bounds, b, e)).min().expect("four edges");
    distance_to_edge(bounds, b, edge) == min
}

/// The first closest edge in the order north, south, east, west.
fn find_closest_edge(bounds: Rect, b: Rect) -> PinEdge {
    [PinEdge::North, PinEdge::South, PinEdge::East].into_iter().find(|&e| is_closest_edge(bounds, b, e)).unwrap_or(PinEdge::West)
}

/// `findPinEdge`: each box votes for its closest edge; the most votes wins, ties in the order
/// north, south, east, west (no box: north).
pub fn find_pin_edge(bounds: Rect, boxes: &[Rect]) -> PinEdge {
    let (mut n, mut s, mut e, mut w) = (0, 0, 0, 0);
    for &b in boxes {
        match find_closest_edge(bounds, b) {
            PinEdge::North => n += 1,
            PinEdge::South => s += 1,
            PinEdge::East => e += 1,
            _ => w += 1,
        }
    }
    let most = n.max(s).max(e).max(w);
    if most == n {
        PinEdge::North
    } else if most == s {
        PinEdge::South
    } else if most == e {
        PinEdge::East
    } else {
        PinEdge::West
    }
}

/// `coordinateTowardEdge`: larger is nearer the edge (y for north, -y for south, x for east, -x
/// for west; 0 for none).
pub fn coordinate_toward_edge(edge: PinEdge, (x, y): (i32, i32)) -> i32 {
    match edge {
        PinEdge::North => y,
        PinEdge::South => -y,
        PinEdge::East => x,
        PinEdge::West => -x,
        PinEdge::None => 0,
    }
}

/// `findCoveringITerm`, the rule: whether some candidate (the net's instance terminals) on a
/// placed instance has shapes containing EVERY port shape, each by a shape on the same layer
/// (inclusive). A port with no shape is covered by none.
///
/// `port_shapes`: the port's routing-layer boxes over its PLACED pins, as `(layer, rect)`;
/// `candidates`: per instance terminal, whether its instance is placed and its master pin boxes
/// transformed, as `(layer, rect)`.
pub fn is_covered(port_shapes: &[(i64, Rect)], candidates: &[(bool, Vec<(i64, Rect)>)]) -> bool {
    if port_shapes.is_empty() {
        return false;
    }
    let contains = |o: Rect, r: Rect| o.xl <= r.xl && o.yl <= r.yl && o.xh >= r.xh && o.yh >= r.yh;
    candidates.iter().any(|(placed, pin_shapes)| *placed && port_shapes.iter().all(|&(pl, pr)| pin_shapes.iter().any(|&(l, r)| l == pl && contains(r, pr))))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Rule (`findPinEdge`): a box votes for its closest edge, a corner tie for the first of north,
    /// south, east, west; the most votes win, ties in that order.
    #[test]
    fn the_edge_most_boxes_are_closest_to_wins() {
        let bounds = Rect::new(0, 0, 1000, 1000);
        assert_eq!(find_pin_edge(bounds, &[Rect::new(400, 0, 500, 10), Rect::new(600, 0, 700, 10), Rect::new(990, 400, 1000, 500)]), PinEdge::South);
        assert_eq!(find_pin_edge(bounds, &[Rect::new(990, 990, 1000, 1000)]), PinEdge::North, "a corner box votes north");
        assert_eq!(find_pin_edge(bounds, &[Rect::new(990, 400, 1000, 500), Rect::new(0, 400, 10, 500)]), PinEdge::East, "east before west on a tie");
        assert_eq!(find_pin_edge(bounds, &[]), PinEdge::North);
        assert_eq!(coordinate_toward_edge(PinEdge::West, (5, 7)), -5);
    }

    /// Rule (`isPadOrMacro`): pads and blocks of every subclass; a ring or a core cell is neither.
    #[test]
    fn pads_and_blocks_are_pads_or_macros_and_rings_are_not() {
        assert!(is_pad_or_macro("PAD_INOUT") && is_pad_or_macro("PAD") && is_pad_or_macro("BLOCK_BLACKBOX"));
        assert!(!is_pad_or_macro("RING") && !is_pad_or_macro("CORE") && !is_pad_or_macro("ENDCAP_PRE"));
    }

    /// Rule (`findCoveringITerm`): every port shape inside a same-layer shape of one terminal on a
    /// placed instance; another layer, an unplaced instance or a shape poking out does not cover.
    #[test]
    fn a_port_on_same_net_pad_metal_is_covered() {
        let port = [(5, Rect::new(10, 10, 20, 20))];
        let pad = (true, vec![(5, Rect::new(0, 0, 100, 100))]);
        assert!(is_covered(&port, std::slice::from_ref(&pad)));
        assert!(!is_covered(&port, &[(false, pad.1.clone())]), "unplaced");
        assert!(!is_covered(&port, &[(true, vec![(7, Rect::new(0, 0, 100, 100))])]), "another layer");
        assert!(!is_covered(&[(5, Rect::new(90, 90, 110, 110))], std::slice::from_ref(&pad)), "pokes out");
        assert!(!is_covered(&[], &[pad]), "no port shape");
    }
}
