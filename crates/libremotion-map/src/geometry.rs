use serde::{Deserialize, Serialize};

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
        if point_in_polygon(candidate, &ccw) {
            out.push(candidate);
        }
    }
    if out.len() >= 3 {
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

/// Generate a boustrophedon coverage mowing plan clipped against outer boundary,
/// obstacle holes (inner_boundary + manual_no_go_zones), and virtual walls.
pub fn plan_coverage(
    zone_id: Option<i64>,
    outer: &[Point2],
    holes: &[Vec<Point2>],
    virtual_walls: &[Vec<Point2>],
    options: &PlanOptions,
) -> CoveragePlan {
    let spacing = options.spacing_m.clamp(0.08, 0.50);
    let speed = options.speed_mps.clamp(0.1, 1.2);
    let border_laps = options.border_laps.min(3);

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

    let outer_area = polygon_area(outer);
    let holes_area: f64 = holes.iter().map(|h| polygon_area(h)).sum();
    let net_area = (outer_area - holes_area).max(0.0);

    // Build border perimeter laps.
    let mut border_paths = Vec::new();
    for lap in 0..border_laps {
        let inset = (lap as f64 + 0.5) * spacing;
        let ring = if lap == 0 && outer.len() >= 3 {
            let mut r = inset_polygon(outer, inset);
            if r.is_empty() {
                r = normalize_ccw(outer);
            }
            r
        } else {
            inset_polygon(outer, inset)
        };
        if ring.len() >= 3 {
            let mut closed = ring;
            closed.push(closed[0]);
            border_paths.push(closed);
        }
    }

    // Rotate geometry so stripes run horizontally along X.
    let rad = -options.angle_deg.to_radians();
    let cos_r = rad.cos();
    let sin_r = rad.sin();
    let inv_cos = (-rad).cos();
    let inv_sin = (-rad).sin();

    let rot_outer: Vec<Point2> = outer.iter().map(|&p| rotate(p, cos_r, sin_r)).collect();
    let rot_holes: Vec<Vec<Point2>> = holes
        .iter()
        .filter(|h| h.len() >= 3)
        .map(|h| h.iter().map(|&p| rotate(p, cos_r, sin_r)).collect())
        .collect();

    let mut wall_segs: Vec<[Point2; 2]> = Vec::new();
    for wall in virtual_walls {
        for w in wall.windows(2) {
            wall_segs.push([w[0], w[1]]);
        }
    }

    let mut stripes: Vec<[Point2; 2]> = Vec::new();
    let mut xs: Vec<f64> = Vec::with_capacity(64);
    let mut hole_intervals: Vec<(f64, f64)> = Vec::with_capacity(32);

    if let Some(bb) = bbox(&rot_outer) {
        let mut y = bb.min_y + spacing * 0.5;
        let mut row_idx: usize = 0;

        while y < bb.max_y - spacing * 0.25 {
            xs.clear();
            collect_scanline_x(&rot_outer, y, &mut xs);
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));

            hole_intervals.clear();
            for h in &rot_holes {
                let mut hxs = Vec::new();
                collect_scanline_x(h, y, &mut hxs);
                hxs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                for pair in hxs.chunks_exact(2) {
                    if pair[1] > pair[0] {
                        hole_intervals.push((pair[0], pair[1]));
                    }
                }
            }
            hole_intervals
                .sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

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
                        row_segs.push((sx0, sx1));
                    }
                }
            }

            if row_idx % 2 == 1 {
                row_segs.reverse();
            }

            for (sx0, sx1) in row_segs {
                let (a_r, b_r) = if row_idx % 2 == 1 {
                    ([sx1, y], [sx0, y])
                } else {
                    ([sx0, y], [sx1, y])
                };
                let p0 = rotate(a_r, inv_cos, inv_sin);
                let p1 = rotate(b_r, inv_cos, inv_sin);
                for piece in split_by_virtual_walls(p0, p1, &wall_segs, 0.05) {
                    stripes.push(piece);
                }
            }

            y += spacing;
            row_idx += 1;
        }
    }

    // Build continuous execution path: border laps followed by stripes.
    let mut execution_path: Vec<Point2> = Vec::new();
    for ring in &border_paths {
        for &p in ring {
            execution_path.push(p);
        }
    }

    let mut cur = execution_path.last().copied();
    for mut seg in stripes.iter().copied() {
        if let Some(last) = cur {
            if dist(last, seg[1]) < dist(last, seg[0]) {
                seg.swap(0, 1);
            }
        }
        execution_path.push(seg[0]);
        execution_path.push(seg[1]);
        cur = Some(seg[1]);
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
