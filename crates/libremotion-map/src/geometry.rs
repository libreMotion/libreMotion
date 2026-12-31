use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

pub type Point2 = [f64; 2];

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct BBox {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

impl BBox {
    pub fn width(&self) -> f64 {
        (self.max_x - self.min_x).max(0.0)
    }

    pub fn height(&self) -> f64 {
        (self.max_y - self.min_y).max(0.0)
    }

    pub fn center(&self) -> Point2 {
        [
            (self.min_x + self.max_x) * 0.5,
            (self.min_y + self.max_y) * 0.5,
        ]
    }

    pub fn expand(&mut self, p: Point2) {
        if p[0] < self.min_x {
            self.min_x = p[0];
        }
        if p[0] > self.max_x {
            self.max_x = p[0];
        }
        if p[1] < self.min_y {
            self.min_y = p[1];
        }
        if p[1] > self.max_y {
            self.max_y = p[1];
        }
    }

    pub fn pad(&self, margin: f64) -> Self {
        Self {
            min_x: self.min_x - margin,
            min_y: self.min_y - margin,
            max_x: self.max_x + margin,
            max_y: self.max_y + margin,
        }
    }
}

pub fn bbox(points: &[Point2]) -> Option<BBox> {
    let first = *points.first()?;
    let mut b = BBox {
        min_x: first[0],
        min_y: first[1],
        max_x: first[0],
        max_y: first[1],
    };
    for &p in &points[1..] {
        b.expand(p);
    }
    Some(b)
}

pub fn flat_to_points(flat: &[f64]) -> Vec<Point2> {
    flat.chunks_exact(2).map(|c| [c[0], c[1]]).collect()
}

pub fn points_to_flat(pts: &[Point2]) -> Vec<f64> {
    let mut out = Vec::with_capacity(pts.len() * 2);
    for p in pts {
        out.push(p[0]);
        out.push(p[1]);
    }
    out
}

/// Signed area via shoelace formula (> 0 for counter-clockwise winding).
pub fn polygon_signed_area(poly: &[Point2]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let j = (i + 1) % n;
        sum += poly[i][0] * poly[j][1] - poly[j][0] * poly[i][1];
    }
    sum * 0.5
}

pub fn polygon_area(poly: &[Point2]) -> f64 {
    polygon_signed_area(poly).abs()
}

pub fn is_ccw(poly: &[Point2]) -> bool {
    polygon_signed_area(poly) > 0.0
}

pub fn normalize_ccw(poly: &[Point2]) -> Vec<Point2> {
    let mut out = poly.to_vec();
    if out.len() >= 3 && !is_ccw(&out) {
        out.reverse();
    }
    out
}

pub fn polygon_perimeter(poly: &[Point2]) -> f64 {
    let n = poly.len();
    if n < 2 {
        return 0.0;
    }
    let mut total = 0.0;
    for i in 0..n {
        let j = (i + 1) % n;
        total += dist(poly[i], poly[j]);
    }
    total
}

pub fn polyline_length(pts: &[Point2]) -> f64 {
    pts.windows(2).map(|w| dist(w[0], w[1])).sum()
}

#[inline]
pub fn dist(a: Point2, b: Point2) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    (dx * dx + dy * dy).sqrt()
}

/// Ray-casting point-in-polygon check.
pub fn point_in_polygon(pt: Point2, poly: &[Point2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let [px, py] = pt;
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let [xi, yi] = poly[i];
        let [xj, yj] = poly[j];
        let crosses = (yi > py) != (yj > py);
        if crosses {
            let x_int = (xj - xi) * (py - yi) / (yj - yi) + xi;
            if px < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Check if point is strictly inside outer polygon and outside all holes.
pub fn point_in_region(pt: Point2, outer: &[Point2], holes: &[Vec<Point2>]) -> bool {
    if !point_in_polygon(pt, outer) {
        return false;
    }
    !holes.iter().any(|h| h.len() >= 3 && point_in_polygon(pt, h))
}

fn orient(a: Point2, b: Point2, c: Point2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Returns parameter `t` in `[0, 1]` along segment `a -> b` if it intersects `c -> d`.
pub fn segment_intersection_t(a: Point2, b: Point2, c: Point2, d: Point2) -> Option<f64> {
    let rx = b[0] - a[0];
    let ry = b[1] - a[1];
    let sx = d[0] - c[0];
    let sy = d[1] - c[1];
    let denom = rx * sy - ry * sx;
    if denom.abs() < 1e-12 {
        return None;
    }
    let qpx = c[0] - a[0];
    let qpy = c[1] - a[1];
    let t = (qpx * sy - qpy * sx) / denom;
    let u = (qpx * ry - qpy * rx) / denom;
    if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
        Some(t)
    } else {
        None
    }
}

pub fn segments_intersect(a: Point2, b: Point2, c: Point2, d: Point2) -> bool {
    if segment_intersection_t(a, b, c, d).is_some() {
        return true;
    }
    let eps = 1e-9;
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    o1.abs() < eps && on_segment(a, c, b) || o2.abs() < eps && on_segment(a, d, b)
}

fn segments_intersect_proper(a: Point2, b: Point2, c: Point2, d: Point2) -> bool {
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    (o1 * o2 < -1e-10) && (o3 * o4 < -1e-10)
}

/// Returns true if a closed polygon has at least 3 vertices and no proper intersections
/// between non-adjacent edges.
pub fn polygon_is_simple(poly: &[Point2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let c = poly[j];
            let d = poly[(j + 1) % n];
            if segments_intersect_proper(a, b, c, d) {
                return false;
            }
        }
    }
    true
}

fn on_segment(a: Point2, p: Point2, b: Point2) -> bool {
    p[0] >= a[0].min(b[0]) - 1e-9
        && p[0] <= a[0].max(b[0]) + 1e-9
        && p[1] >= a[1].min(b[1]) - 1e-9
        && p[1] <= a[1].max(b[1]) + 1e-9
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlanOptions {
    pub angle_deg: f64,
    pub spacing_m: f64,
    pub border_laps: u8,
    pub speed_mps: f64,
}

impl Default for PlanOptions {
    fn default() -> Self {
        Self {
            angle_deg: 90.0,
            spacing_m: 0.12,
            border_laps: 2,
            speed_mps: 0.4,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CoveragePlan {
    pub zone_id: Option<i64>,
    pub angle_deg: f64,
    pub spacing_m: f64,
    pub border_laps: u8,
    pub speed_mps: f64,
    pub border_paths: Vec<Vec<Point2>>,
    pub stripes: Vec<[Point2; 2]>,
    /// Ordered continuous execution path connecting border laps and boustrophedon stripes.
    pub execution_path: Vec<Point2>,
    pub total_length_m: f64,
    pub estimated_minutes: f64,
    pub area_m2: f64,
}

fn rotate(p: Point2, cos_a: f64, sin_a: f64) -> Point2 {
    [p[0] * cos_a - p[1] * sin_a, p[0] * sin_a + p[1] * cos_a]
}

fn collect_scanline_x(poly: &[Point2], y: f64, out: &mut Vec<f64>) {
    let n = poly.len();
    if n < 3 {
        return;
    }
    let mut j = n - 1;
    for i in 0..n {
        let [xi, yi] = poly[i];
        let [xj, yj] = poly[j];
        // Half-open rule avoids double-counting vertices on the scanline.
        if (yi <= y && yj > y) || (yj <= y && yi > y) {
            let t = (y - yi) / (yj - yi);
            out.push(xi + t * (xj - xi));
        }
        j = i;
    }
}

/// Simple normal-offset inset polygon for border perimeter laps.
/// Self-intersections are filtered by keeping points inside the original polygon.
fn inset_polygon(poly: &[Point2], offset: f64) -> Vec<Point2> {
    let ccw = normalize_ccw(poly);
    let n = ccw.len();
    if n < 3 || offset <= 1e-6 {
        return ccw;
    }
    let orig_signed = polygon_signed_area(&ccw);
    if !orig_signed.is_finite() || orig_signed <= 1e-6 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = ccw[(i + n - 1) % n];
        let curr = ccw[i];
        let next = ccw[(i + 1) % n];
        let v1 = [curr[0] - prev[0], curr[1] - prev[1]];
        let v2 = [next[0] - curr[0], next[1] - curr[1]];
        let l1 = (v1[0] * v1[0] + v1[1] * v1[1]).sqrt();
        let l2 = (v2[0] * v2[0] + v2[1] * v2[1]).sqrt();
        if l1 < 1e-8 || l2 < 1e-8 {
            continue;
        }
        // Inward left normals for CCW polygon.
        let n1 = [-v1[1] / l1, v1[0] / l1];
        let n2 = [-v2[1] / l2, v2[0] / l2];
        let mut bx = n1[0] + n2[0];
        let mut by = n1[1] + n2[1];
        let bl = (bx * bx + by * by).sqrt();
        let candidate = if bl < 1e-5 {
            [curr[0] + n1[0] * offset, curr[1] + n1[1] * offset]
        } else {
            bx /= bl;
            by /= bl;
            let dot = (n1[0] * bx + n1[1] * by).clamp(0.4, 1.0);
            let scale = (offset / dot).min(offset * 2.5);
            [curr[0] + bx * scale, curr[1] + by * scale]
        };
        if candidate[0].is_finite() && candidate[1].is_finite() && point_in_polygon(candidate, &ccw)
        {
            out.push(candidate);
        }
    }
    // 2.3.35.18 area-collapse / winding-inversion guard.
    if out.len() >= 3 {
        let new_signed = polygon_signed_area(&out);
        if new_signed.is_finite() && new_signed > 1e-4 && new_signed <= orig_signed {
            out
        } else {
            Vec::new()
        }
    } else {
        Vec::new()
    }
}

/// Expand an obstacle hole polygon outward by `offset` meters so surround laps
/// trace cleanly around tree rings and no-go islands without shrinking into them.
fn expand_hole_polygon(hole_ccw: &[Point2], offset: f64) -> Vec<Point2> {
    let ccw = normalize_ccw(hole_ccw);
    let n = ccw.len();
    if n < 3 || offset <= 1e-6 {
        return Vec::new();
    }
    let orig_area = polygon_area(&ccw);
    if !orig_area.is_finite() || orig_area <= 1e-6 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = ccw[(i + n - 1) % n];
        let curr = ccw[i];
        let next = ccw[(i + 1) % n];
        let v1 = [curr[0] - prev[0], curr[1] - prev[1]];
        let v2 = [next[0] - curr[0], next[1] - curr[1]];
        let l1 = (v1[0] * v1[0] + v1[1] * v1[1]).sqrt();
        let l2 = (v2[0] * v2[0] + v2[1] * v2[1]).sqrt();
        if l1 < 1e-8 || l2 < 1e-8 {
            continue;
        }
        // Outward right normals for CCW hole polygon.
        let n1 = [v1[1] / l1, -v1[0] / l1];
        let n2 = [v2[1] / l2, -v2[0] / l2];
        let mut bx = n1[0] + n2[0];
        let mut by = n1[1] + n2[1];
        let bl = (bx * bx + by * by).sqrt();
        let candidate = if bl < 1e-5 {
            [curr[0] + n1[0] * offset, curr[1] + n1[1] * offset]
        } else {
            bx /= bl;
            by /= bl;
            let dot = (n1[0] * bx + n1[1] * by).clamp(0.45, 1.0);
            let scale = (offset / dot).min(offset * 2.2);
            [curr[0] + bx * scale, curr[1] + by * scale]
        };
        if candidate[0].is_finite()
            && candidate[1].is_finite()
            && !point_in_polygon(candidate, &ccw)
        {
            out.push(candidate);
        }
    }
    if out.len() >= 3 && polygon_signed_area(&out) > orig_area {
        out
    } else {
        Vec::new()
    }
}

/// Split a single horizontal rotated stripe interval against virtual wall segments.
fn split_by_virtual_walls(
    start: Point2,
    end: Point2,
    walls: &[[Point2; 2]],
    clearance: f64,
) -> Vec<[Point2; 2]> {
    let seg_len = dist(start, end);
    if seg_len < 1e-6 || walls.is_empty() {
        return vec![[start, end]];
    }
    let mut cuts: Vec<f64> = Vec::new();
    let pad_t = (clearance / seg_len).clamp(0.0, 0.45);
    for w in walls {
        if let Some(t) = segment_intersection_t(start, end, w[0], w[1]) {
            cuts.push(t);
        }
    }
    if cuts.is_empty() {
        return vec![[start, end]];
    }
    cuts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut result = Vec::new();
    let mut cursor = 0.0;
    for t in cuts {
        let stop = (t - pad_t).max(cursor);
        if stop - cursor > 1e-4 {
            let p0 = lerp(start, end, cursor);
            let p1 = lerp(start, end, stop);
            if dist(p0, p1) > 0.08 {
                result.push([p0, p1]);
            }
        }
        cursor = (t + pad_t).min(1.0);
    }
    if 1.0 - cursor > 1e-4 {
        let p0 = lerp(start, end, cursor);
        if dist(p0, end) > 0.08 {
            result.push([p0, end]);
        }
    }
    result
}

#[inline]
fn lerp(a: Point2, b: Point2, t: f64) -> Point2 {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

/// Shift each edge `i -> (i + 1) % n` of a polygon inward by `edge_offsets_m[i]`
/// (clamped to `[0.0, 0.60]`), intersecting consecutive shifted lines.
pub fn inset_polygon_per_edge(poly: &[Point2], edge_offsets_m: &[f64]) -> Vec<Point2> {
    let ccw = normalize_ccw(poly);
    let n = ccw.len();
    if n < 3 || edge_offsets_m.is_empty() {
        return ccw;
    }
    let mut normals: Vec<Point2> = Vec::with_capacity(n);
    let mut offsets: Vec<f64> = Vec::with_capacity(n);
    for i in 0..n {
        let a = ccw[i];
        let b = ccw[(i + 1) % n];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = dx.hypot(dy).max(1e-9);
        normals.push([-dy / len, dx / len]);
        offsets.push(edge_offsets_m.get(i).copied().unwrap_or(0.0).clamp(0.0, 0.60));
    }

    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let curr = i;
        let p_prev = [
            ccw[i][0] + normals[prev][0] * offsets[prev],
            ccw[i][1] + normals[prev][1] * offsets[prev],
        ];
        let p_curr = [
            ccw[i][0] + normals[curr][0] * offsets[curr],
            ccw[i][1] + normals[curr][1] * offsets[curr],
        ];
        let d_prev = {
            let a = ccw[prev];
            let b = ccw[i];
            let l = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
            [(b[0] - a[0]) / l, (b[1] - a[1]) / l]
        };
        let d_curr = {
            let a = ccw[i];
            let b = ccw[(i + 1) % n];
            let l = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
            [(b[0] - a[0]) / l, (b[1] - a[1]) / l]
        };
        let denom = d_prev[0] * d_curr[1] - d_prev[1] * d_curr[0];
        let max_shift = offsets[prev].max(offsets[curr]) * 2.5;
        let candidate = if denom.abs() < 1e-6 {
            let avg_d = 0.5 * (offsets[prev] + offsets[curr]);
            let mut bx = normals[prev][0] + normals[curr][0];
            let mut by = normals[prev][1] + normals[curr][1];
            let bl = bx.hypot(by);
            if bl < 1e-6 {
                [ccw[i][0] + normals[curr][0] * avg_d, ccw[i][1] + normals[curr][1] * avg_d]
            } else {
                bx /= bl;
                by /= bl;
                [ccw[i][0] + bx * avg_d, ccw[i][1] + by * avg_d]
            }
        } else {
            let qpx = p_curr[0] - p_prev[0];
            let qpy = p_curr[1] - p_prev[1];
            let t = (qpx * d_curr[1] - qpy * d_curr[0]) / denom;
            let hit = [p_prev[0] + t * d_prev[0], p_prev[1] + t * d_prev[1]];
            let shift = (hit[0] - ccw[i][0]).hypot(hit[1] - ccw[i][1]);
            if shift > max_shift && shift > 1e-6 {
                let s = max_shift / shift;
                [
                    ccw[i][0] + (hit[0] - ccw[i][0]) * s,
                    ccw[i][1] + (hit[1] - ccw[i][1]) * s,
                ]
            } else {
                hit
            }
        };
        if candidate[0].is_finite()
            && candidate[1].is_finite()
            && (point_in_or_on_polygon(candidate, &ccw, 1e-6) || max_shift < 1e-6)
        {
            out.push(candidate);
        } else {
            out.push(ccw[i]);
        }
    }
    let orig_signed = polygon_signed_area(&ccw);
    if out.len() >= 3 {
        let new_signed = polygon_signed_area(&out);
        if new_signed.is_finite()
            && new_signed > 0.2
            && orig_signed > 0.0
            && new_signed <= orig_signed * 1.001
        {
            out
        } else {
            ccw
        }
    } else {
        ccw
    }
}

fn point_in_or_on_polygon(pt: Point2, poly: &[Point2], eps: f64) -> bool {
    if point_in_polygon(pt, poly) {
        return true;
    }
    let eps_sq = eps * eps;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let abx = b[0] - a[0];
        let aby = b[1] - a[1];
        let len_sq = abx * abx + aby * aby;
        let t = if len_sq < 1e-12 {
            0.0
        } else {
            (((pt[0] - a[0]) * abx + (pt[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0)
        };
        let dx = pt[0] - (a[0] + t * abx);
        let dy = pt[1] - (a[1] + t * aby);
        if dx * dx + dy * dy <= eps_sq {
            return true;
        }
    }
    false
}

#[derive(Clone, Copy)]
struct HeapNode {
    f: f64,
    g: f64,
    idx: usize,
}

impl PartialEq for HeapNode {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f && self.g == other.g && self.idx == other.idx
    }
}

impl Eq for HeapNode {}

impl Ord for HeapNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .partial_cmp(&self.f)
            .unwrap_or(Ordering::Equal)
            .then_with(|| other.g.partial_cmp(&self.g).unwrap_or(Ordering::Equal))
    }
}

impl PartialOrd for HeapNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

struct RegionRouter<'a> {
    outer: &'a [Point2],
    holes: &'a [Vec<Point2>],
    wall_segs: &'a [[Point2; 2]],
    min_x: f64,
    min_y: f64,
    res: f64,
    gw: usize,
    gh: usize,
    free: Vec<bool>,
    near_edge: Vec<bool>,
}

impl<'a> RegionRouter<'a> {
    fn new(outer: &'a [Point2], holes: &'a [Vec<Point2>], wall_segs: &'a [[Point2; 2]]) -> Option<Self> {
        let bb = bbox(outer)?.pad(0.5);
        let max_dim = 320.0_f64;
        let res = (bb.width().max(bb.height()) / max_dim).max(0.15);
        let gw = ((bb.width() / res).ceil() as usize).clamp(4, 340);
        let gh = ((bb.height() / res).ceil() as usize).clamp(4, 340);
        let mut free = vec![false; gw * gh];
        let mut xs = Vec::with_capacity(64);
        let mut h_int: Vec<(f64, f64)> = Vec::with_capacity(16);

        for gy in 0..gh {
            let wy = bb.min_y + (gy as f64 + 0.5) * res;
            xs.clear();
            collect_scanline_x(outer, wy, &mut xs);
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
            h_int.clear();
            for h in holes {
                let mut hx = Vec::new();
                collect_scanline_x(h, wy, &mut hx);
                hx.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
                for pair in hx.chunks_exact(2) {
                    if pair[1] > pair[0] {
                        h_int.push((pair[0] - 0.04, pair[1] + 0.04));
                    }
                }
            }
            for pair in xs.chunks_exact(2) {
                let gx0 = (((pair[0] - bb.min_x) / res).floor() as isize).max(0) as usize;
                let gx1 = (((pair[1] - bb.min_x) / res).ceil() as isize)
                    .min(gw as isize - 1)
                    .max(0) as usize;
                for gx in gx0..=gx1 {
                    let wx = bb.min_x + (gx as f64 + 0.5) * res;
                    if wx >= pair[0]
                        && wx <= pair[1]
                        && !h_int.iter().any(|&(a, b)| wx >= a && wx <= b)
                    {
                        free[gy * gw + gx] = true;
                    }
                }
            }
        }

        // Block cells within 0.08 m of any virtual wall segment.
        if !wall_segs.is_empty() {
            for w in wall_segs {
                let wx0 = w[0][0].min(w[1][0]) - 0.12;
                let wx1 = w[0][0].max(w[1][0]) + 0.12;
                let wy0 = w[0][1].min(w[1][1]) - 0.12;
                let wy1 = w[0][1].max(w[1][1]) + 0.12;
                let gx0 = (((wx0 - bb.min_x) / res).floor() as isize).clamp(0, gw as isize - 1) as usize;
                let gx1 = (((wx1 - bb.min_x) / res).ceil() as isize).clamp(0, gw as isize - 1) as usize;
                let gy0 = (((wy0 - bb.min_y) / res).floor() as isize).clamp(0, gh as isize - 1) as usize;
                let gy1 = (((wy1 - bb.min_y) / res).ceil() as isize).clamp(0, gh as isize - 1) as usize;
                for gy in gy0..=gy1 {
                    let py = bb.min_y + (gy as f64 + 0.5) * res;
                    for gx in gx0..=gx1 {
                        if !free[gy * gw + gx] {
                            continue;
                        }
                        let px = bb.min_x + (gx as f64 + 0.5) * res;
                        if point_to_segment_dist([px, py], w[0], w[1]) <= 0.08 {
                            free[gy * gw + gx] = false;
                        }
                    }
                }
            }
        }

        let mut near_edge = vec![false; gw * gh];
        let mut mark_seg_cells = |a: Point2, b: Point2| {
            let pad = res * 1.25;
            let x0 = a[0].min(b[0]) - pad;
            let x1 = a[0].max(b[0]) + pad;
            let y0 = a[1].min(b[1]) - pad;
            let y1 = a[1].max(b[1]) + pad;
            let gx0 = (((x0 - bb.min_x) / res).floor() as isize).clamp(0, gw as isize - 1) as usize;
            let gx1 = (((x1 - bb.min_x) / res).ceil() as isize).clamp(0, gw as isize - 1) as usize;
            let gy0 = (((y0 - bb.min_y) / res).floor() as isize).clamp(0, gh as isize - 1) as usize;
            let gy1 = (((y1 - bb.min_y) / res).ceil() as isize).clamp(0, gh as isize - 1) as usize;
            for gy in gy0..=gy1 {
                for gx in gx0..=gx1 {
                    near_edge[gy * gw + gx] = true;
                }
            }
        };
        for i in 0..outer.len() {
            mark_seg_cells(outer[i], outer[(i + 1) % outer.len()]);
        }
        for h in holes {
            for i in 0..h.len() {
                mark_seg_cells(h[i], h[(i + 1) % h.len()]);
            }
        }
        for w in wall_segs {
            mark_seg_cells(w[0], w[1]);
        }

        Some(Self {
            outer,
            holes,
            wall_segs,
            min_x: bb.min_x,
            min_y: bb.min_y,
            res,
            gw,
            gh,
            free,
            near_edge,
        })
    }

    fn cell_center(&self, gx: usize, gy: usize) -> Point2 {
        [
            self.min_x + (gx as f64 + 0.5) * self.res,
            self.min_y + (gy as f64 + 0.5) * self.res,
        ]
    }

    fn nearest_free(&self, pt: Point2) -> Option<(usize, usize)> {
        let gx0 = (((pt[0] - self.min_x) / self.res).floor() as isize).clamp(0, self.gw as isize - 1) as usize;
        let gy0 = (((pt[1] - self.min_y) / self.res).floor() as isize).clamp(0, self.gh as isize - 1) as usize;
        if self.free[gy0 * self.gw + gx0] && self.los_clear(pt, self.cell_center(gx0, gy0)) {
            return Some((gx0, gy0));
        }
        for r in 1..=10isize {
            let mut best: Option<(f64, (usize, usize))> = None;
            for dy in -r..=r {
                for dx in -r..=r {
                    let nx = gx0 as isize + dx;
                    let ny = gy0 as isize + dy;
                    if nx < 0 || ny < 0 || nx >= self.gw as isize || ny >= self.gh as isize {
                        continue;
                    }
                    let (ux, uy) = (nx as usize, ny as usize);
                    if !self.free[uy * self.gw + ux] {
                        continue;
                    }
                    let cc = self.cell_center(ux, uy);
                    if !self.los_clear(pt, cc) {
                        continue;
                    }
                    let d = dist(cc, pt);
                    if best.map_or(true, |(bd, _)| d < bd) {
                        best = Some((d, (ux, uy)));
                    }
                }
            }
            if let Some((_, c)) = best {
                return Some(c);
            }
        }
        None
    }

    fn los_clear(&self, a: Point2, b: Point2) -> bool {
        let l = dist(a, b);
        if l < 1e-4 {
            return point_in_region(a, self.outer, self.holes);
        }
        if !point_in_region(a, self.outer, self.holes) || !point_in_region(b, self.outer, self.holes)
        {
            return false;
        }
        for w in self.wall_segs {
            if segments_intersect(a, b, w[0], w[1]) {
                return false;
            }
        }
        let om = self.outer.len();
        for k in 0..om {
            if segments_intersect(a, b, self.outer[k], self.outer[(k + 1) % om]) {
                return false;
            }
        }
        for h in self.holes {
            let m = h.len();
            for k in 0..m {
                if segments_intersect(a, b, h[k], h[(k + 1) % m]) {
                    return false;
                }
            }
        }
        let steps = (l / 0.03).ceil().max(4.0) as usize;
        for s in 1..steps {
            let t = s as f64 / steps as f64;
            let p = lerp(a, b, t);
            if !point_in_region(p, self.outer, self.holes) {
                return false;
            }
        }
        point_in_region(lerp(a, b, 0.5), self.outer, self.holes)
    }

    fn route_safe(&self, a: Point2, b: Point2) -> (Vec<Point2>, f64) {
        if self.los_clear(a, b) {
            return (vec![a, b], dist(a, b));
        }
        let (Some(sa), Some(sb)) = (self.nearest_free(a), self.nearest_free(b)) else {
            return (vec![a, b], dist(a, b) + 1e3);
        };
        let n = self.gw * self.gh;
        let start = sa.1 * self.gw + sa.0;
        let goal = sb.1 * self.gw + sb.0;
        let mut g_cost = vec![f64::INFINITY; n];
        let mut parent = vec![usize::MAX; n];
        let mut heap = BinaryHeap::new();
        g_cost[start] = 0.0;
        heap.push(HeapNode {
            f: 0.0,
            g: 0.0,
            idx: start,
        });

        const DIRS: [(isize, isize, f64); 8] = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, std::f64::consts::SQRT_2),
            (-1, 1, std::f64::consts::SQRT_2),
            (1, -1, std::f64::consts::SQRT_2),
            (1, 1, std::f64::consts::SQRT_2),
        ];

        while let Some(node) = heap.pop() {
            if node.idx == goal {
                break;
            }
            if node.g > g_cost[node.idx] + 1e-12 {
                continue;
            }
            let ux = (node.idx % self.gw) as isize;
            let uy = (node.idx / self.gw) as isize;
            for &(dx, dy, w) in &DIRS {
                let nx = ux + dx;
                let ny = uy + dy;
                if nx < 0 || ny < 0 || nx >= self.gw as isize || ny >= self.gh as isize {
                    continue;
                }
                let (nxu, nyu) = (nx as usize, ny as usize);
                let ni = nyu * self.gw + nxu;
                if !self.free[ni] {
                    continue;
                }
                // Prevent diagonal corner cutting through blocked cells.
                if dx != 0 && dy != 0 {
                    let s1 = uy as usize * self.gw + nxu;
                    let s2 = nyu * self.gw + ux as usize;
                    if !self.free[s1] || !self.free[s2] {
                        continue;
                    }
                }
                let ng = node.g + w * self.res;
                if ng < g_cost[ni] {
                    if (self.near_edge[node.idx] || self.near_edge[ni])
                        && !self.los_clear(
                            self.cell_center(ux as usize, uy as usize),
                            self.cell_center(nxu, nyu),
                        )
                    {
                        continue;
                    }
                    g_cost[ni] = ng;
                    parent[ni] = node.idx;
                    let h = ((nx - sb.0 as isize) as f64).hypot((ny - sb.1 as isize) as f64) * self.res;
                    heap.push(HeapNode {
                        f: ng + h,
                        g: ng,
                        idx: ni,
                    });
                }
            }
        }

        if !g_cost[goal].is_finite() {
            return (vec![a, b], dist(a, b) + 1e3);
        }

        let mut raw_pts = Vec::new();
        let mut cur = goal;
        while cur != usize::MAX {
            let cx = cur % self.gw;
            let cy = cur / self.gw;
            raw_pts.push(self.cell_center(cx, cy));
            if cur == start {
                break;
            }
            cur = parent[cur];
        }
        raw_pts.reverse();
        let mut chain = Vec::with_capacity(raw_pts.len() + 2);
        chain.push(a);
        chain.extend(raw_pts);
        chain.push(b);

        // String-pull while keeping every segment strictly inside `outer \ holes` and clear of walls.
        let mut pulled = Vec::with_capacity(chain.len());
        pulled.push(chain[0]);
        let mut idx = 0usize;
        while idx + 1 < chain.len() {
            let mut next = idx + 1;
            for k in (idx + 2..chain.len()).rev() {
                if self.los_clear(chain[idx], chain[k]) {
                    next = k;
                    break;
                }
            }
            pulled.push(chain[next]);
            idx = next;
        }
        let length = polyline_length(&pulled);
        (pulled, length)
    }
}

fn point_to_segment_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-12 {
        return dist(p, a);
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len_sq).clamp(0.0, 1.0);
    dist(p, [a[0] + t * dx, a[1] + t * dy])
}

fn min_poly_edge_dist(pt: Point2, poly: &[Point2]) -> f64 {
    let n = poly.len();
    if n < 2 {
        return f64::INFINITY;
    }
    let mut best = f64::INFINITY;
    for i in 0..n {
        let d = point_to_segment_dist(pt, poly[i], poly[(i + 1) % n]);
        if d < best {
            best = d;
        }
    }
    best
}

fn poly_crosses_segment(a: Point2, b: Point2, poly: &[Point2]) -> bool {
    let n = poly.len();
    if n < 2 {
        return false;
    }
    for i in 0..n {
        if segments_intersect(a, b, poly[i], poly[(i + 1) % n]) {
            return true;
        }
    }
    false
}

fn avoid_circle_blocked(
    pt: Point2,
    avoid_circles: &[([f64; 2], f64)],
    start: Point2,
    goal: Point2,
) -> bool {
    for &(c, r) in avoid_circles {
        if r <= 0.0 {
            continue;
        }
        let d = dist(pt, c);
        if d < r + 0.02 {
            let start_d = dist(start, c);
            let can_exit_start =
                start_d < r + 0.02 && dist(pt, start) <= 0.45 && d >= start_d - 0.06;
            let can_enter_goal = dist(goal, c) < r + 0.02 && dist(pt, goal) <= 0.25;
            if !can_exit_start && !can_enter_goal {
                return true;
            }
        }
    }
    false
}

fn corridor_point_ok(
    pt: Point2,
    outer: &[Point2],
    holes: &[Vec<Point2>],
    avoid_circles: &[([f64; 2], f64)],
    hard_margin: f64,
    start: Point2,
    goal: Point2,
    start_inside_outer: bool,
    goal_inside_outer: bool,
) -> bool {
    for h in holes {
        if h.len() < 3 {
            continue;
        }
        if point_in_polygon(pt, h) || min_poly_edge_dist(pt, h) < hard_margin {
            return false;
        }
    }
    if avoid_circle_blocked(pt, avoid_circles, start, goal) {
        return false;
    }
    if outer.len() >= 3 {
        let in_outer = point_in_polygon(pt, outer);
        if in_outer && min_poly_edge_dist(pt, outer) >= hard_margin {
            return true;
        }
        // Allow exiting/entering dock or connect_road endpoints located outside the zone polygon,
        // or stepping away when `start` starts closer than `hard_margin` to a zone edge.
        if !start_inside_outer && dist(pt, start) <= 0.75 {
            return true;
        }
        if !goal_inside_outer && dist(pt, goal) <= 0.75 {
            return true;
        }
        if start_inside_outer && in_outer && dist(pt, start) <= hard_margin + 0.10 {
            return true;
        }
        if goal_inside_outer && in_outer && dist(pt, goal) <= hard_margin + 0.10 {
            return true;
        }
        return false;
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn corridor_segment_ok(
    a: Point2,
    b: Point2,
    outer: &[Point2],
    holes: &[Vec<Point2>],
    avoid_circles: &[([f64; 2], f64)],
    hard_margin: f64,
    start: Point2,
    goal: Point2,
    start_inside_outer: bool,
    goal_inside_outer: bool,
) -> bool {
    let l = dist(a, b);
    if l < 1e-4 {
        return corridor_point_ok(
            a,
            outer,
            holes,
            avoid_circles,
            hard_margin,
            start,
            goal,
            start_inside_outer,
            goal_inside_outer,
        );
    }
    for h in holes {
        if h.len() >= 3 && poly_crosses_segment(a, b, h) {
            return false;
        }
    }
    let tube_active = (!start_inside_outer && (dist(a, start) <= 0.75 || dist(b, start) <= 0.75))
        || (!goal_inside_outer && (dist(a, goal) <= 0.75 || dist(b, goal) <= 0.75));
    if outer.len() >= 3 && !tube_active && poly_crosses_segment(a, b, outer) {
        return false;
    }
    let steps = (l / 0.05).ceil().max(2.0) as usize;
    for s in 0..=steps {
        let pt = lerp(a, b, s as f64 / steps as f64);
        if !corridor_point_ok(
            pt,
            outer,
            holes,
            avoid_circles,
            hard_margin,
            start,
            goal,
            start_inside_outer,
            goal_inside_outer,
        ) {
            return false;
        }
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn run_corridor_astar(
    start: Point2,
    goal: Point2,
    outer: &[Point2],
    holes: &[Vec<Point2>],
    avoid_circles: &[([f64; 2], f64)],
    hard_margin: f64,
    soft_clearance_m: f64,
    start_inside_outer: bool,
    goal_inside_outer: bool,
) -> Option<Vec<Point2>> {
    let mut bb = BBox {
        min_x: start[0].min(goal[0]),
        min_y: start[1].min(goal[1]),
        max_x: start[0].max(goal[0]),
        max_y: start[1].max(goal[1]),
    };
    for &p in outer {
        bb.expand(p);
    }
    for &(c, r) in avoid_circles {
        bb.expand([c[0] - r, c[1] - r]);
        bb.expand([c[0] + r, c[1] + r]);
    }
    let bb = bb.pad(0.85);
    let max_span = bb.width().max(bb.height()).max(1.0);
    let mut res = (max_span / 300.0).max(0.14);
    let mut gw = ((bb.width() / res).ceil() as usize).max(2);
    let mut gh = ((bb.height() / res).ceil() as usize).max(2);
    if gw * gh > 60_000 {
        let scale = ((gw * gh) as f64 / 55_000.0).sqrt();
        res *= scale;
        gw = ((bb.width() / res).ceil() as usize).max(2);
        gh = ((bb.height() / res).ceil() as usize).max(2);
    }

    let n = gw * gh;
    let cell_xy = |gx: usize, gy: usize| -> Point2 {
        [
            bb.min_x + (gx as f64 + 0.5) * res,
            bb.min_y + (gy as f64 + 0.5) * res,
        ]
    };
    let to_cell = |pt: Point2| -> (usize, usize) {
        let gx = (((pt[0] - bb.min_x) / res).floor() as isize).clamp(0, gw as isize - 1) as usize;
        let gy = (((pt[1] - bb.min_y) / res).floor() as isize).clamp(0, gh as isize - 1) as usize;
        (gx, gy)
    };

    let mut free = vec![false; n];
    let mut penalty = vec![0.0f64; n];
    for gy in 0..gh {
        for gx in 0..gw {
            let pt = cell_xy(gx, gy);
            if corridor_point_ok(
                pt,
                outer,
                holes,
                avoid_circles,
                hard_margin,
                start,
                goal,
                start_inside_outer,
                goal_inside_outer,
            ) {
                let idx = gy * gw + gx;
                free[idx] = true;
                if soft_clearance_m > 1e-3 {
                    let mut wd = if outer.len() >= 3 {
                        min_poly_edge_dist(pt, outer)
                    } else {
                        f64::INFINITY
                    };
                    for h in holes {
                        if h.len() >= 3 {
                            wd = wd.min(min_poly_edge_dist(pt, h));
                        }
                    }
                    if wd < soft_clearance_m {
                        penalty[idx] = 1.8 * (1.0 - (wd / soft_clearance_m).clamp(0.0, 1.0));
                    }
                }
            }
        }
    }

    let snap_free = |pt: Point2| -> Option<(usize, usize)> {
        let (gx0, gy0) = to_cell(pt);
        if free[gy0 * gw + gx0] {
            return Some((gx0, gy0));
        }
        for rad in 1..=8isize {
            let mut best: Option<(f64, (usize, usize))> = None;
            for dy in -rad..=rad {
                for dx in -rad..=rad {
                    let nx = gx0 as isize + dx;
                    let ny = gy0 as isize + dy;
                    if nx < 0 || ny < 0 || nx >= gw as isize || ny >= gh as isize {
                        continue;
                    }
                    let (ux, uy) = (nx as usize, ny as usize);
                    if !free[uy * gw + ux] {
                        continue;
                    }
                    let d = dist(cell_xy(ux, uy), pt);
                    if best.map_or(true, |(bd, _)| d < bd) {
                        best = Some((d, (ux, uy)));
                    }
                }
            }
            if let Some((_, c)) = best {
                return Some(c);
            }
        }
        None
    };

    let (sa, sb) = (snap_free(start)?, snap_free(goal)?);
    let s_idx = sa.1 * gw + sa.0;
    let g_idx = sb.1 * gw + sb.0;

    let mut g_cost = vec![f64::INFINITY; n];
    let mut parent = vec![usize::MAX; n];
    let mut heap = BinaryHeap::new();
    g_cost[s_idx] = 0.0;
    let h_est = |gx: usize, gy: usize| -> f64 {
        let dx = (gx as f64 - sb.0 as f64).abs();
        let dy = (gy as f64 - sb.1 as f64).abs();
        let dmin = dx.min(dy);
        let dmax = dx.max(dy);
        (dmax - dmin + dmin * std::f64::consts::SQRT_2) * res
    };
    heap.push(HeapNode {
        f: h_est(sa.0, sa.1),
        g: 0.0,
        idx: s_idx,
    });

    const DIRS: [(isize, isize, f64); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (-1, -1, std::f64::consts::SQRT_2),
    ];

    let mut found = false;
    while let Some(node) = heap.pop() {
        if node.idx == g_idx {
            found = true;
            break;
        }
        if node.g > g_cost[node.idx] + 1e-9 {
            continue;
        }
        let gx = node.idx % gw;
        let gy = node.idx / gw;
        for (dx, dy, mult) in DIRS {
            let nx = gx as isize + dx;
            let ny = gy as isize + dy;
            if nx < 0 || ny < 0 || nx >= gw as isize || ny >= gh as isize {
                continue;
            }
            let (ux, uy) = (nx as usize, ny as usize);
            let n_idx = uy * gw + ux;
            if !free[n_idx] {
                continue;
            }
            // Prevent diagonal corner cutting through blocked cells.
            if dx != 0 && dy != 0 {
                if !free[gy * gw + ux] || !free[uy * gw + gx] {
                    continue;
                }
            }
            let step_len = mult * res;
            let ng = node.g + step_len * (1.0 + penalty[n_idx]);
            if ng + 1e-9 < g_cost[n_idx] {
                g_cost[n_idx] = ng;
                parent[n_idx] = node.idx;
                heap.push(HeapNode {
                    f: ng + h_est(ux, uy),
                    g: ng,
                    idx: n_idx,
                });
            }
        }
    }
    if !found {
        return None;
    }

    let mut raw: Vec<Point2> = Vec::new();
    let mut cur = g_idx;
    while cur != usize::MAX {
        raw.push(cell_xy(cur % gw, cur / gw));
        if cur == s_idx {
            break;
        }
        cur = parent[cur];
    }
    raw.reverse();
    let mut poly: Vec<Point2> = Vec::with_capacity(raw.len() + 2);
    push_dedup(&mut poly, start);
    for p in raw {
        push_dedup(&mut poly, p);
    }
    push_dedup(&mut poly, goal);
    if poly.len() <= 2 {
        return Some(poly);
    }

    // Greedy line-of-sight string-pulling keeping >= hard_margin clearance.
    let mut pulled: Vec<Point2> = vec![poly[0]];
    let mut i = 0usize;
    while i + 1 < poly.len() {
        let mut best_j = i + 1;
        for j in (i + 2..poly.len()).rev() {
            if corridor_segment_ok(
                poly[i],
                poly[j],
                outer,
                holes,
                avoid_circles,
                hard_margin,
                start,
                goal,
                start_inside_outer,
                goal_inside_outer,
            ) {
                best_j = j;
                break;
            }
        }
        push_dedup(&mut pulled, poly[best_j]);
        i = best_j;
    }
    Some(pulled)
}

/// Polygon- and obstacle-constrained 2D octile A* corridor planner (stock `AstarPlanner` parity).
/// Returns a string-pulled waypoint list `[start, ..., goal]` favoring corridor centerlines.
pub fn plan_corridor_path(
    start: Point2,
    goal: Point2,
    outer: &[Point2],
    holes: &[Vec<Point2>],
    avoid_circles: &[([f64; 2], f64)],
    clearance_m: f64,
) -> Option<Vec<Point2>> {
    if dist(start, goal) < 1e-3 {
        return Some(vec![start, goal]);
    }
    if outer.len() < 3 && holes.is_empty() {
        let blocked = avoid_circles.iter().any(|&(c, r)| {
            r > 0.0 && point_to_segment_dist(c, start, goal) < r
        });
        if !blocked {
            return Some(vec![start, goal]);
        }
    }
    let start_inside_outer = outer.len() >= 3 && point_in_polygon(start, outer);
    let goal_inside_outer = outer.len() >= 3 && point_in_polygon(goal, outer);
    let soft_clear = clearance_m.max(0.20);
    if corridor_segment_ok(
        start,
        goal,
        outer,
        holes,
        avoid_circles,
        soft_clear,
        start,
        goal,
        start_inside_outer,
        goal_inside_outer,
    ) {
        return Some(vec![start, goal]);
    }
    if let Some(path) = run_corridor_astar(
        start,
        goal,
        outer,
        holes,
        avoid_circles,
        0.20,
        soft_clear,
        start_inside_outer,
        goal_inside_outer,
    ) {
        return Some(path);
    }
    run_corridor_astar(
        start,
        goal,
        outer,
        holes,
        avoid_circles,
        0.06,
        soft_clear,
        start_inside_outer,
        goal_inside_outer,
    )
}

fn push_dedup(path: &mut Vec<Point2>, pt: Point2) {
    if let Some(&last) = path.last() {
        if dist(last, pt) < 1e-4 {
            return;
        }
    }
    path.push(pt);
}

fn pull_stripe_inward(a: Point2, b: Point2, inset_m: f64) -> [Point2; 2] {
    let l = dist(a, b);
    if l <= 0.06 {
        return [a, b];
    }
    let shift = inset_m.min(l * 0.15);
    let ux = (b[0] - a[0]) / l;
    let uy = (b[1] - a[1]) / l;
    [
        [a[0] + ux * shift, a[1] + uy * shift],
        [b[0] - ux * shift, b[1] - uy * shift],
    ]
}

/// Generate a boustrophedon coverage mowing plan clipped against outer boundary,
/// obstacle holes (inner_boundary + manual_no_go_zones), and virtual walls, routing all
/// border chords, U-turns, and inter-swath transitions strictly inside the free region.
pub fn plan_coverage(
    zone_id: Option<i64>,
    outer: &[Point2],
    holes: &[Vec<Point2>],
    virtual_walls: &[Vec<Point2>],
    options: &PlanOptions,
) -> CoveragePlan {
    plan_coverage_with_edge_margins(zone_id, outer, None, holes, virtual_walls, options)
}

/// Generate a boustrophedon coverage plan after optionally applying per-edge inward margins
/// (for example `0.0 m` on flush patio pavers and `+0.22 m` along gravel beds).
pub fn plan_coverage_with_edge_margins(
    zone_id: Option<i64>,
    raw_outer: &[Point2],
    edge_margins_m: Option<&[f64]>,
    holes: &[Vec<Point2>],
    virtual_walls: &[Vec<Point2>],
    options: &PlanOptions,
) -> CoveragePlan {
    let adjusted_outer: Vec<Point2>;
    let outer: &[Point2] = match edge_margins_m {
        Some(margins) if raw_outer.len() >= 3 && !margins.is_empty() => {
            adjusted_outer = inset_polygon_per_edge(raw_outer, margins);
            &adjusted_outer
        }
        _ => raw_outer,
    };
    let spacing = options.spacing_m.clamp(0.08, 0.50);
    let speed = options.speed_mps.clamp(0.1, 1.2);
    let border_laps = options.border_laps.min(8);

    if outer.len() < 3 {
        return CoveragePlan {
            zone_id,
            angle_deg: options.angle_deg,
            spacing_m: spacing,
            border_laps,
            speed_mps: speed,
            border_paths: Vec::new(),
            stripes: Vec::new(),
            execution_path: Vec::new(),
            total_length_m: 0.0,
            estimated_minutes: 0.0,
            area_m2: 0.0,
        };
    }

    let ccw_outer = normalize_ccw(outer);
    let ccw_holes: Vec<Vec<Point2>> = holes
        .iter()
        .filter(|h| h.len() >= 3)
        .map(|h| normalize_ccw(h))
        .collect();

    let mut wall_segs: Vec<[Point2; 2]> = Vec::new();
    for wall in virtual_walls {
        for w in wall.windows(2) {
            wall_segs.push([w[0], w[1]]);
        }
    }

    let router = RegionRouter::new(&ccw_outer, &ccw_holes, &wall_segs);

    let outer_area = polygon_area(&ccw_outer);
    let holes_area: f64 = ccw_holes.iter().map(|h| polygon_area(h)).sum();
    let net_area = (outer_area - holes_area).max(0.0);

    // Build border perimeter laps and route any chord that cuts a concavity or hole.
    let mut border_paths = Vec::new();
    for lap in 0..border_laps {
        let inset = (lap as f64 + 0.5) * spacing;
        let ring = if lap == 0 {
            let mut r = inset_polygon(&ccw_outer, inset);
            if r.is_empty() {
                r = ccw_outer.clone();
            }
            r
        } else {
            inset_polygon(&ccw_outer, inset)
        };
        if ring.len() >= 3 {
            let safe_ring: Vec<Point2> = ring
                .into_iter()
                .filter(|&p| point_in_region(p, &ccw_outer, &ccw_holes))
                .collect();
            if safe_ring.len() >= 3 {
                let mut closed = Vec::with_capacity(safe_ring.len() + 1);
                push_dedup(&mut closed, safe_ring[0]);
                for i in 1..=safe_ring.len() {
                    let b = safe_ring[i % safe_ring.len()];
                    let Some(a) = closed.last().copied() else {
                        push_dedup(&mut closed, b);
                        continue;
                    };
                    if let Some(ref rt) = router {
                        if !rt.los_clear(a, b) {
                            let (detour, dlen) = rt.route_safe(a, b);
                            if dlen < 999.0 {
                                for p in detour.into_iter().skip(1) {
                                    push_dedup(&mut closed, p);
                                }
                            }
                            continue;
                        }
                    }
                    push_dedup(&mut closed, b);
                }
                if closed.len() >= 3 {
                    border_paths.push(closed);
                }
            }
        }
    }

    // Stock `forbiddenAreaCircleTimes = 3`: surround laps around inner obstacle islands.
    let hole_laps = border_laps.min(3);
    for hole in &ccw_holes {
        for lap in 0..hole_laps {
            let offset = (lap as f64 + 0.5) * spacing;
            let ring = expand_hole_polygon(hole, offset);
            if ring.len() >= 3 {
                let safe_ring: Vec<Point2> = ring
                    .into_iter()
                    .filter(|&p| point_in_region(p, &ccw_outer, &ccw_holes))
                    .collect();
                if safe_ring.len() >= 3 {
                    let mut closed = Vec::with_capacity(safe_ring.len() + 1);
                    push_dedup(&mut closed, safe_ring[0]);
                    for i in 1..=safe_ring.len() {
                        let b = safe_ring[i % safe_ring.len()];
                        let Some(a) = closed.last().copied() else {
                            push_dedup(&mut closed, b);
                            continue;
                        };
                        if let Some(ref rt) = router {
                            if !rt.los_clear(a, b) {
                                let (detour, dlen) = rt.route_safe(a, b);
                                if dlen < 999.0 {
                                    for p in detour.into_iter().skip(1) {
                                        push_dedup(&mut closed, p);
                                    }
                                }
                                continue;
                            }
                        }
                        push_dedup(&mut closed, b);
                    }
                    if closed.len() >= 3 {
                        border_paths.push(closed);
                    }
                }
            }
        }
    }

    // Rotate geometry so stripes run horizontally along X.
    let rad = -options.angle_deg.to_radians();
    let cos_r = rad.cos();
    let sin_r = rad.sin();
    let inv_cos = (-rad).cos();
    let inv_sin = (-rad).sin();

    // 2.3.35.18 overlapCirclePathNumber = 4: when border_laps > 4, pull stripe endpoints inward
    // so bow stripes don't redundantly re-mow outer perimeter laps.
    let stripe_inset_m = if border_laps > 4 {
        ((border_laps - 4) as f64 * spacing).min(spacing * 3.0)
    } else {
        0.0
    };
    let stripe_outer_owned: Vec<Point2>;
    let stripe_outer: &[Point2] = if stripe_inset_m > 1e-6 {
        let candidate = inset_polygon(&ccw_outer, stripe_inset_m);
        if candidate.len() >= 3 && polygon_area(&candidate) >= 0.20 * outer_area {
            stripe_outer_owned = candidate;
            &stripe_outer_owned
        } else {
            &ccw_outer
        }
    } else {
        &ccw_outer
    };

    let rot_outer: Vec<Point2> = stripe_outer
        .iter()
        .map(|&p| rotate(p, cos_r, sin_r))
        .collect();
    let rot_holes: Vec<Vec<Point2>> = ccw_holes
        .iter()
        .map(|h| h.iter().map(|&p| rotate(p, cos_r, sin_r)).collect())
        .collect();

    // Group scanline intervals into monotone connected swaths (cellular boustrophedon).
    let mut active: Vec<Vec<(f64, f64, f64)>> = Vec::new();
    let mut swaths: Vec<Vec<(f64, f64, f64)>> = Vec::new();
    let mut xs: Vec<f64> = Vec::with_capacity(64);
    let mut hole_intervals: Vec<(f64, f64)> = Vec::with_capacity(32);

    if let Some(bb) = bbox(&rot_outer) {
        let mut y = bb.min_y + spacing * 0.5;
        while y < bb.max_y - spacing * 0.25 {
            xs.clear();
            collect_scanline_x(&rot_outer, y, &mut xs);
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));

            hole_intervals.clear();
            for h in &rot_holes {
                let mut hxs = Vec::new();
                collect_scanline_x(h, y, &mut hxs);
                hxs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));
                for pair in hxs.chunks_exact(2) {
                    if pair[1] > pair[0] {
                        hole_intervals.push((pair[0], pair[1]));
                    }
                }
            }
            hole_intervals.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal));

            let mut row_segs: Vec<(f64, f64)> = Vec::new();
            for pair in xs.chunks_exact(2) {
                let mut segs = vec![(pair[0], pair[1])];
                for &(hx0, hx1) in &hole_intervals {
                    let mut next = Vec::with_capacity(segs.len() + 1);
                    for (sx0, sx1) in segs {
                        if hx1 <= sx0 || hx0 >= sx1 {
                            next.push((sx0, sx1));
                        } else {
                            if hx0 > sx0 {
                                next.push((sx0, hx0));
                            }
                            if hx1 < sx1 {
                                next.push((hx1, sx1));
                            }
                        }
                    }
                    segs = next;
                }
                for (sx0, sx1) in segs {
                    if sx1 - sx0 > 0.08 {
                        // Split interval by virtual walls in world coordinates before swath grouping.
                        let p0 = rotate([sx0, y], inv_cos, inv_sin);
                        let p1 = rotate([sx1, y], inv_cos, inv_sin);
                        for piece in split_by_virtual_walls(p0, p1, &wall_segs, 0.05) {
                            let r0 = rotate(piece[0], cos_r, sin_r);
                            let r1 = rotate(piece[1], cos_r, sin_r);
                            let lo = r0[0].min(r1[0]);
                            let hi = r0[0].max(r1[0]);
                            if hi - lo > 0.08 {
                                row_segs.push((lo, hi));
                            }
                        }
                    }
                }
            }
            row_segs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal));

            if active.is_empty() {
                active = row_segs.into_iter().map(|(s0, s1)| vec![(y, s0, s1)]).collect();
            } else {
                let mut a_to_b: Vec<Vec<usize>> = vec![Vec::new(); active.len()];
                let mut b_to_a: Vec<Vec<usize>> = vec![Vec::new(); row_segs.len()];
                for (ai, sw) in active.iter().enumerate() {
                    let (_, ps0, ps1) = *sw.last().unwrap();
                    for (bi, &(s0, s1)) in row_segs.iter().enumerate() {
                        let overlap = ps1.min(s1) - ps0.max(s0);
                        if overlap > 0.04 {
                            a_to_b[ai].push(bi);
                            b_to_a[bi].push(ai);
                        }
                    }
                }
                let mut new_active: Vec<Vec<(f64, f64, f64)>> = Vec::new();
                let mut used_b = vec![false; row_segs.len()];
                for (ai, mut sw) in active.into_iter().enumerate() {
                    if a_to_b[ai].len() == 1 {
                        let bi = a_to_b[ai][0];
                        if b_to_a[bi].len() == 1 {
                            let (s0, s1) = row_segs[bi];
                            let (_, ps0, ps1) = *sw.last().unwrap();
                            if (s0 - ps0).abs() <= 1.5 && (s1 - ps1).abs() <= 1.5 {
                                sw.push((y, s0, s1));
                                new_active.push(sw);
                                used_b[bi] = true;
                                continue;
                            }
                        }
                    }
                    swaths.push(sw);
                }
                for (bi, &(s0, s1)) in row_segs.iter().enumerate() {
                    if !used_b[bi] {
                        new_active.push(vec![(y, s0, s1)]);
                    }
                }
                active = new_active;
            }

            y += spacing;
        }
    }
    swaths.extend(active);

    // Build continuous safe execution path: border laps followed by greedily chained swaths.
    let mut execution_path: Vec<Point2> = Vec::new();
    for ring in &border_paths {
        for &p in ring {
            if let (Some(prev), Some(ref rt)) = (execution_path.last().copied(), router.as_ref()) {
                if dist(prev, p) > 1e-4 && !rt.los_clear(prev, p) {
                    let (detour, dlen) = rt.route_safe(prev, p);
                    if dlen < 999.0 {
                        for dp in detour.into_iter().skip(1) {
                            push_dedup(&mut execution_path, dp);
                        }
                    }
                    continue;
                }
            }
            push_dedup(&mut execution_path, p);
        }
    }

    let mut cur_pt = execution_path.last().copied().unwrap_or(ccw_outer[0]);
    let mut remaining: Vec<usize> = (0..swaths.len()).collect();
    let mut stripes: Vec<[Point2; 2]> = Vec::new();

    while !remaining.is_empty() {
        let mut cands: Vec<(f64, usize, bool, bool)> = Vec::with_capacity(remaining.len() * 4);
        for &idx in &remaining {
            let sw = &swaths[idx];
            if sw.is_empty() {
                continue;
            }
            for &rev_rows in &[false, true] {
                let row = if rev_rows { sw[sw.len() - 1] } else { sw[0] };
                for &start_right in &[false, true] {
                    let sx = if start_right { row.2 } else { row.1 };
                    let entry = rotate([sx, row.0], inv_cos, inv_sin);
                    cands.push((dist(cur_pt, entry), idx, rev_rows, start_right));
                }
            }
        }
        if cands.is_empty() {
            break;
        }
        cands.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal));

        let mut best: Option<(f64, Vec<Point2>, usize, bool, bool)> = None;
        for &(_, idx, rev_rows, start_right) in cands.iter().take(4) {
            let sw = &swaths[idx];
            let row = if rev_rows { sw[sw.len() - 1] } else { sw[0] };
            let (a0, b0) = if start_right {
                (
                    rotate([row.2, row.0], inv_cos, inv_sin),
                    rotate([row.1, row.0], inv_cos, inv_sin),
                )
            } else {
                (
                    rotate([row.1, row.0], inv_cos, inv_sin),
                    rotate([row.2, row.0], inv_cos, inv_sin),
                )
            };
            let [entry, _] = pull_stripe_inward(a0, b0, 0.015);
            let (rpath, rlen) = if let Some(ref rt) = router {
                rt.route_safe(cur_pt, entry)
            } else {
                (vec![cur_pt, entry], dist(cur_pt, entry))
            };
            if best.as_ref().map_or(true, |(bl, _, _, _, _)| rlen < *bl) {
                best = Some((rlen, rpath, idx, rev_rows, start_right));
            }
        }

        let Some((rlen, rpath, chosen_idx, rev_rows, start_right)) = best else {
            break;
        };
        remaining.retain(|&i| i != chosen_idx);

        // Skip disconnected unreachable slivers (for example a pocket pinched behind a hole touching the fence).
        if rlen >= 999.0 {
            continue;
        }

        // Append intermediate transit waypoints (without duplicating cur_pt or entry).
        if rpath.len() > 2 {
            for &p in &rpath[1..rpath.len() - 1] {
                push_dedup(&mut execution_path, p);
            }
        }

        let sw = &swaths[chosen_idx];
        let mut dir_right = start_right;
        let mut prev_end: Option<Point2> = None;
        let row_count = sw.len();
        for step in 0..row_count {
            let (yr, s0, s1) = if rev_rows {
                sw[row_count - 1 - step]
            } else {
                sw[step]
            };
            let (a_raw, b_raw) = if dir_right {
                (
                    rotate([s1, yr], inv_cos, inv_sin),
                    rotate([s0, yr], inv_cos, inv_sin),
                )
            } else {
                (
                    rotate([s0, yr], inv_cos, inv_sin),
                    rotate([s1, yr], inv_cos, inv_sin),
                )
            };
            let [a, b] = pull_stripe_inward(a_raw, b_raw, 0.015);
            if let (Some(pe), Some(ref rt)) = (prev_end, router.as_ref()) {
                if !rt.los_clear(pe, a) {
                    let (upath, ulen) = rt.route_safe(pe, a);
                    if ulen >= 999.0 {
                        continue;
                    }
                    if upath.len() > 2 {
                        for &p in &upath[1..upath.len() - 1] {
                            push_dedup(&mut execution_path, p);
                        }
                    }
                }
            }
            push_dedup(&mut execution_path, a);
            push_dedup(&mut execution_path, b);
            stripes.push([a, b]);
            prev_end = Some(b);
            dir_right = !dir_right;
        }
        if let Some(pe) = prev_end {
            cur_pt = pe;
        }
    }

    let total_length_m = polyline_length(&execution_path);
    let estimated_minutes = (total_length_m / speed) / 60.0;

    CoveragePlan {
        zone_id,
        angle_deg: options.angle_deg,
        spacing_m: spacing,
        border_laps,
        speed_mps: speed,
        border_paths,
        stripes,
        execution_path,
        total_length_m,
        estimated_minutes,
        area_m2: net_area,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inset_polygon_per_edge_preserves_flush_and_insets_gravel() {
        let sq = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        // Edge 0 (bottom y=0): 0.0 m (flush pavers)
        // Edge 1 (right x=10): 0.25 m (gravel)
        // Edge 2 (top y=10): 0.0 m
        // Edge 3 (left x=0): 0.20 m (mulch)
        let margins = [0.0, 0.25, 0.0, 0.20];
        let inset = inset_polygon_per_edge(&sq, &margins);
        assert_eq!(inset.len(), 4);
        assert!((inset[0][0] - 0.20).abs() < 1e-6);
        assert!((inset[0][1] - 0.00).abs() < 1e-6);
        assert!((inset[1][0] - 9.75).abs() < 1e-6);
        assert!((inset[1][1] - 0.00).abs() < 1e-6);
        assert!((inset[2][0] - 9.75).abs() < 1e-6);
        assert!((inset[2][1] - 10.00).abs() < 1e-6);
        assert!((inset[3][0] - 0.20).abs() < 1e-6);
        assert!((inset[3][1] - 10.00).abs() < 1e-6);
    }

    #[test]
    fn inset_collapse_guard_and_overlap_circle_path_inset() {
        // Tiny polygon cannot be inset by 2.0 m without collapsing.
        let tiny = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        assert!(inset_polygon(&tiny, 2.0).is_empty());

        // Concave/inverted merge collapse rejects bad inset safely.
        assert_eq!(inset_polygon_per_edge(&tiny, &[0.6, 0.6, 0.6, 0.6]), tiny);

        // border_laps > 4 insets stripe endpoints (overlapCirclePathNumber = 4).
        let big = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let p4 = plan_coverage(
            Some(1),
            &big,
            &[],
            &[],
            &PlanOptions {
                angle_deg: 0.0,
                spacing_m: 0.25,
                border_laps: 4,
                speed_mps: 0.4,
            },
        );
        let p6 = plan_coverage(
            Some(1),
            &big,
            &[],
            &[],
            &PlanOptions {
                angle_deg: 0.0,
                spacing_m: 0.25,
                border_laps: 6,
                speed_mps: 0.4,
            },
        );
        let max_len = |p: &CoveragePlan| {
            p.stripes
                .iter()
                .map(|s| dist(s[0], s[1]))
                .fold(0.0_f64, f64::max)
        };
        assert!(max_len(&p6) < max_len(&p4) - 0.5, "p6={} vs p4={}", max_len(&p6), max_len(&p4));
    }

    #[test]
    fn plan_corridor_path_routes_around_l_corridor_and_yucca_avoid_zone() {
        // Real YUKA mini 2 corridor west indentation (v068..v070) and East hedge (v028..v030).
        let outer = vec![
            [4.18, -0.94],
            [3.99, 0.07],
            [3.78, 0.69],
            [3.74, 1.53],
            [1.32, 1.49],
            [1.41, 1.04],
            [1.41, 0.28],
            [0.49, -0.26],
            [0.49, -0.94],
        ];
        let avoid = [([2.26, 0.67], 0.45)];
        let path = plan_corridor_path([2.98, 0.80], [1.45, -0.057], &outer, &[], &avoid, 0.42)
            .expect("corridor path");
        assert!(path.len() >= 3, "expected detour waypoints, got {:?}", path);
        // Verify dense samples stay clear of the Yucca avoid circle and stay East until y <= 0.22.
        for w in path.windows(2) {
            for s in 0..=20 {
                let p = lerp(w[0], w[1], s as f64 / 20.0);
                assert!(
                    dist(p, [2.26, 0.67]) >= 0.44,
                    "path cut through Yucca circle at {:?}",
                    p
                );
                if p[1] > 0.25 {
                    assert!(
                        p[0] >= 2.55,
                        "path should stay East of Yucca while y>0.25, got {:?}",
                        p
                    );
                }
            }
        }
        assert!(dist(*path.last().unwrap(), [1.45, -0.057]) < 1e-3);
    }
}
