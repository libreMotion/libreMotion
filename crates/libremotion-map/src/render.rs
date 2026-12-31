use crate::garden::GardenMap;
use crate::geometry::{BBox, CoveragePlan, Point2};
use std::io::BufWriter;

#[derive(Debug, Clone, Copy)]
pub struct RobotMarker {
    pub x: f64,
    pub y: f64,
    pub yaw_rad: f64,
    pub blades_on: bool,
}

#[derive(Debug, Clone)]
pub struct RenderOptions {
    pub width: u32,
    pub height: u32,
    pub show_lidar: bool,
    pub show_history: bool,
    pub padding_m: f64,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width: 800,
            height: 800,
            show_lidar: true,
            show_history: true,
            padding_m: 1.5,
        }
    }
}

struct Canvas {
    w: usize,
    h: usize,
    /// RGBA pixels.
    buf: Vec<u8>,
}

impl Canvas {
    fn new(w: u32, h: u32, bg: [u8; 4]) -> Self {
        let count = (w as usize) * (h as usize);
        let mut buf = Vec::with_capacity(count * 4);
        for _ in 0..count {
            buf.extend_from_slice(&bg);
        }
        Self {
            w: w as usize,
            h: h as usize,
            buf,
        }
    }

    #[inline]
    fn blend_px(&mut self, x: i32, y: i32, rgba: [u8; 4]) {
        if x < 0 || y < 0 || x >= self.w as i32 || y >= self.h as i32 {
            return;
        }
        let idx = ((y as usize) * self.w + (x as usize)) * 4;
        let sa = rgba[3] as u32;
        if sa == 0 {
            return;
        }
        if sa == 255 {
            self.buf[idx..idx + 4].copy_from_slice(&rgba);
            return;
        }
        let inv = 255 - sa;
        self.buf[idx] = ((rgba[0] as u32 * sa + self.buf[idx] as u32 * inv) / 255) as u8;
        self.buf[idx + 1] = ((rgba[1] as u32 * sa + self.buf[idx + 1] as u32 * inv) / 255) as u8;
        self.buf[idx + 2] = ((rgba[2] as u32 * sa + self.buf[idx + 2] as u32 * inv) / 255) as u8;
        self.buf[idx + 3] = 255;
    }

    fn fill_polygon_even_odd(&mut self, rings: &[Vec<[f32; 2]>], rgba: [u8; 4]) {
        let mut min_y = f32::MAX;
        let mut max_y = f32::MIN;
        for r in rings {
            for p in r {
                if p[1] < min_y {
                    min_y = p[1];
                }
                if p[1] > max_y {
                    max_y = p[1];
                }
            }
        }
        if min_y > max_y {
            return;
        }
        let y0 = (min_y.floor() as i32).max(0);
        let y1 = (max_y.ceil() as i32).min(self.h as i32 - 1);
        let mut xs: Vec<f32> = Vec::with_capacity(64);
        for y in y0..=y1 {
            let fy = y as f32 + 0.5;
            xs.clear();
            for ring in rings {
                let n = ring.len();
                if n < 3 {
                    continue;
                }
                let mut j = n - 1;
                for i in 0..n {
                    let [xi, yi] = ring[i];
                    let [xj, yj] = ring[j];
                    if (yi <= fy && yj > fy) || (yj <= fy && yi > fy) {
                        let t = (fy - yi) / (yj - yi);
                        xs.push(xi + t * (xj - xi));
                    }
                    j = i;
                }
            }
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            for pair in xs.chunks_exact(2) {
                let x_start = (pair[0].ceil() as i32).max(0);
                let x_end = (pair[1].floor() as i32).min(self.w as i32 - 1);
                for x in x_start..=x_end {
                    self.blend_px(x, y, rgba);
                }
            }
        }
    }

    fn draw_line(&mut self, a: [f32; 2], b: [f32; 2], radius: f32, rgba: [u8; 4]) {
        let min_x = (a[0].min(b[0]) - radius - 1.0).floor() as i32;
        let max_x = (a[0].max(b[0]) + radius + 1.0).ceil() as i32;
        let min_y = (a[1].min(b[1]) - radius - 1.0).floor() as i32;
        let max_y = (a[1].max(b[1]) + radius + 1.0).ceil() as i32;
        let x0 = min_x.max(0);
        let x1 = max_x.min(self.w as i32 - 1);
        let y0 = min_y.max(0);
        let y1 = max_y.min(self.h as i32 - 1);

        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len_sq = dx * dx + dy * dy;
        let r_pad = radius + 0.6;

        for y in y0..=y1 {
            for x in x0..=x1 {
                let px = x as f32 + 0.5;
                let py = y as f32 + 0.5;
                let t = if len_sq < 1e-6 {
                    0.0
                } else {
                    (((px - a[0]) * dx + (py - a[1]) * dy) / len_sq).clamp(0.0, 1.0)
                };
                let cx = a[0] + t * dx;
                let cy = a[1] + t * dy;
                let dist = ((px - cx).powi(2) + (py - cy).powi(2)).sqrt();
                if dist <= r_pad {
                    let edge = ((r_pad - dist) / 0.8).clamp(0.0, 1.0);
                    let mut c = rgba;
                    c[3] = ((c[3] as f32) * edge) as u8;
                    self.blend_px(x, y, c);
                }
            }
        }
    }

    fn draw_circle(&mut self, center: [f32; 2], radius: f32, rgba: [u8; 4]) {
        let min_x = (center[0] - radius - 1.0).floor() as i32;
        let max_x = (center[0] + radius + 1.0).ceil() as i32;
        let min_y = (center[1] - radius - 1.0).floor() as i32;
        let max_y = (center[1] + radius + 1.0).ceil() as i32;
        for y in min_y.max(0)..=max_y.min(self.h as i32 - 1) {
            for x in min_x.max(0)..=max_x.min(self.w as i32 - 1) {
                let dx = x as f32 + 0.5 - center[0];
                let dy = y as f32 + 0.5 - center[1];
                let d = (dx * dx + dy * dy).sqrt();
                if d <= radius + 0.6 {
                    let edge = ((radius + 0.6 - d) / 0.8).clamp(0.0, 1.0);
                    let mut c = rgba;
                    c[3] = ((c[3] as f32) * edge) as u8;
                    self.blend_px(x, y, c);
                }
            }
        }
    }

    fn encode_png(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(self.w * self.h / 4);
        {
            let w = BufWriter::new(&mut out);
            let mut encoder = png::Encoder::new(w, self.w as u32, self.h as u32);
            encoder.set_color(png::ColorType::Rgba);
            encoder.set_depth(png::BitDepth::Eight);
            encoder.set_compression(png::Compression::Fast);
            let mut writer = encoder.write_header().expect("valid PNG header");
            writer
                .write_image_data(&self.buf)
                .expect("valid PNG pixel buffer");
        }
        out
    }
}

fn compute_world_bounds(garden: &GardenMap, padding_m: f64) -> BBox {
    let mut b: Option<BBox> = None;
    let mut expand = |p: Point2| {
        if let Some(ref mut bb) = b {
            bb.expand(p);
        } else {
            b = Some(BBox {
                min_x: p[0],
                min_y: p[1],
                max_x: p[0],
                max_y: p[1],
            });
        }
    };
    for z in &garden.zones.elements {
        for p in z.polygon() {
            expand(p);
        }
    }
    for o in garden
        .inner_boundary
        .elements
        .iter()
        .chain(garden.manual_no_go_zones.elements.iter())
    {
        for p in o.polygon() {
            expand(p);
        }
    }
    let ch = &garden.charger_pose.charge_pos_0;
    expand([ch.x, ch.y]);
    let bb = b.unwrap_or(BBox {
        min_x: -10.0,
        min_y: -10.0,
        max_x: 10.0,
        max_y: 10.0,
    });
    bb.pad(padding_m)
}

fn height_color(z: f32) -> [u8; 4] {
    let t = ((z + 0.3) / 2.8).clamp(0.0, 1.0);
    if t < 0.35 {
        let u = t / 0.35;
        [
            (30.0 + u * 26.0) as u8,
            (85.0 + u * 100.0) as u8,
            (130.0 + u * 110.0) as u8,
            95,
        ]
    } else if t < 0.72 {
        let u = (t - 0.35) / 0.37;
        [
            (56.0 + u * 120.0) as u8,
            (185.0 + u * 35.0) as u8,
            (240.0 - u * 120.0) as u8,
            110,
        ]
    } else {
        let u = (t - 0.72) / 0.28;
        [
            (176.0 + u * 68.0) as u8,
            (220.0 - u * 90.0) as u8,
            (120.0 - u * 60.0) as u8,
            125,
        ]
    }
}

pub fn render_map_png(
    garden: &GardenMap,
    plan: Option<&CoveragePlan>,
    completed_trail: &[Point2],
    robot: Option<RobotMarker>,
    opts: &RenderOptions,
) -> Vec<u8> {
    let w = opts.width.max(128);
    let h = opts.height.max(128);
    let mut canvas = Canvas::new(w, h, [11, 16, 23, 255]);

    let bounds = compute_world_bounds(garden, opts.padding_m);
    let bw = bounds.width().max(1.0);
    let bh = bounds.height().max(1.0);
    let scale = ((w as f64 - 24.0) / bw).min((h as f64 - 24.0) / bh);
    let ox = (w as f64 - bw * scale) * 0.5;
    let oy = (h as f64 - bh * scale) * 0.5;

    let to_px = |p: Point2| -> [f32; 2] {
        [
            (ox + (p[0] - bounds.min_x) * scale) as f32,
            (h as f64 - (oy + (p[1] - bounds.min_y) * scale)) as f32,
        ]
    };

    // Subtle 2m grid.
    let grid_step = 2.0;
    let gx0 = (bounds.min_x / grid_step).floor() as i32;
    let gx1 = (bounds.max_x / grid_step).ceil() as i32;
    for gx in gx0..=gx1 {
        let wx = gx as f64 * grid_step;
        let a = to_px([wx, bounds.min_y]);
        let b = to_px([wx, bounds.max_y]);
        let col = if gx == 0 {
            [45, 62, 85, 160]
        } else {
            [24, 34, 48, 120]
        };
        canvas.draw_line(a, b, 0.5, col);
    }
    let gy0 = (bounds.min_y / grid_step).floor() as i32;
    let gy1 = (bounds.max_y / grid_step).ceil() as i32;
    for gy in gy0..=gy1 {
        let wy = gy as f64 * grid_step;
        let a = to_px([bounds.min_x, wy]);
        let b = to_px([bounds.max_x, wy]);
        let col = if gy == 0 {
            [45, 62, 85, 160]
        } else {
            [24, 34, 48, 120]
        };
        canvas.draw_line(a, b, 0.5, col);
    }

    // LiDAR point cloud height projection.
    if opts.show_lidar {
        if let Some(cloud) = &garden.global_map {
            let stride = (cloud.points.len() / 28_000).max(1);
            for p in cloud.points.iter().step_by(stride) {
                let px = to_px([p[0] as f64, p[1] as f64]);
                canvas.blend_px(px[0] as i32, px[1] as i32, height_color(p[2]));
            }
        }
    }

    // Mowing zones filled with holes punched out via even-odd rule.
    for zone in &garden.zones.elements {
        let outer: Vec<[f32; 2]> = zone.polygon().into_iter().map(to_px).collect();
        if outer.len() < 3 {
            continue;
        }
        let mut rings = vec![outer.clone()];
        for hole in garden.zone_holes(zone.id) {
            rings.push(hole.into_iter().map(to_px).collect());
        }
        canvas.fill_polygon_even_odd(&rings, [32, 130, 82, 115]);
        for pair in outer.windows(2) {
            canvas.draw_line(pair[0], pair[1], 1.2, [58, 224, 140, 235]);
        }
        if let (Some(last), Some(first)) = (outer.last(), outer.first()) {
            canvas.draw_line(*last, *first, 1.2, [58, 224, 140, 235]);
        }
    }

    // Inner boundaries and no-go zones.
    for obs in garden.inner_boundary.elements.iter() {
        let ring: Vec<[f32; 2]> = obs.polygon().into_iter().map(to_px).collect();
        if ring.len() < 3 {
            continue;
        }
        canvas.fill_polygon_even_odd(&[ring.clone()], [30, 38, 52, 225]);
        for pair in ring.windows(2) {
            canvas.draw_line(pair[0], pair[1], 1.0, [245, 158, 11, 220]);
        }
        if let (Some(last), Some(first)) = (ring.last(), ring.first()) {
            canvas.draw_line(*last, *first, 1.0, [245, 158, 11, 220]);
        }
    }

    for ng in garden
        .manual_no_go_zones
        .elements
        .iter()
        .chain(garden.no_go_zones.elements.iter())
    {
        let ring: Vec<[f32; 2]> = ng.polygon().into_iter().map(to_px).collect();
        if ring.len() < 3 {
            continue;
        }
        canvas.fill_polygon_even_odd(&[ring.clone()], [180, 42, 42, 130]);
        for pair in ring.windows(2) {
            canvas.draw_line(pair[0], pair[1], 1.1, [239, 68, 68, 240]);
        }
        if let (Some(last), Some(first)) = (ring.last(), ring.first()) {
            canvas.draw_line(*last, *first, 1.1, [239, 68, 68, 240]);
        }
    }

    // Virtual walls.
    for wall in garden.virtual_wall_polylines() {
        let pts: Vec<[f32; 2]> = wall.into_iter().map(to_px).collect();
        for pair in pts.windows(2) {
            canvas.draw_line(pair[0], pair[1], 1.8, [244, 63, 94, 245]);
        }
    }

    // Historical work report path.
    if opts.show_history {
        if let Some(wr) = &garden.latest_work_report {
            for seg in &wr.paths {
                let pts: Vec<[f32; 2]> = seg.iter().copied().map(to_px).collect();
                for pair in pts.windows(2) {
                    canvas.draw_line(pair[0], pair[1], 0.55, [148, 163, 184, 75]);
                }
            }
        }
    }

    // Planned stripes.
    if let Some(p) = plan {
        for stripe in &p.stripes {
            canvas.draw_line(to_px(stripe[0]), to_px(stripe[1]), 0.55, [56, 189, 248, 115]);
        }
    }

    // Completed trail during active run.
    if completed_trail.len() >= 2 {
        let step = (completed_trail.len() / 2500).max(1);
        let sampled: Vec<[f32; 2]> = completed_trail
            .iter()
            .step_by(step)
            .copied()
            .map(to_px)
            .collect();
        for pair in sampled.windows(2) {
            canvas.draw_line(pair[0], pair[1], 1.0, [110, 231, 183, 210]);
        }
    }

    // Connecting roads.
    for road in &garden.connect_road.roads {
        let pts: Vec<[f32; 2]> = road.polyline().into_iter().map(to_px).collect();
        for pair in pts.windows(2) {
            canvas.draw_line(pair[0], pair[1], 1.8, [250, 204, 21, 225]);
        }
    }

    // Charger dock icon.
    let ch = &garden.charger_pose.charge_pos_0;
    let ch_px = to_px([ch.x, ch.y]);
    canvas.draw_circle(ch_px, 8.0, [250, 204, 21, 70]);
    canvas.draw_circle(ch_px, 4.8, [250, 204, 21, 255]);
    canvas.draw_circle(ch_px, 2.0, [11, 16, 23, 255]);

    // Live robot marker + heading cone.
    if let Some(r) = robot {
        let rp = to_px([r.x, r.y]);
        let cone_len = 22.0;
        let spread = 0.42;
        let p_left = [
            rp[0] + ((r.yaw_rad + spread).cos() * cone_len) as f32,
            rp[1] - ((r.yaw_rad + spread).sin() * cone_len) as f32,
        ];
        let p_right = [
            rp[0] + ((r.yaw_rad - spread).cos() * cone_len) as f32,
            rp[1] - ((r.yaw_rad - spread).sin() * cone_len) as f32,
        ];
        let cone_color = if r.blades_on {
            [52, 211, 153, 85]
        } else {
            [56, 189, 248, 80]
        };
        canvas.fill_polygon_even_odd(&[vec![rp, p_left, p_right]], cone_color);
        canvas.draw_circle(rp, 6.8, [15, 23, 42, 255]);
        let body_color = if r.blades_on {
            [16, 185, 129, 255]
        } else {
            [56, 189, 248, 255]
        };
        canvas.draw_circle(rp, 5.2, body_color);
        let tip = [
            rp[0] + (r.yaw_rad.cos() * 8.5) as f32,
            rp[1] - (r.yaw_rad.sin() * 8.5) as f32,
        ];
        canvas.draw_line(rp, tip, 1.3, [255, 255, 255, 255]);
    }

    // Scale bar (5 m).
    let bar_m = 5.0;
    let bar_px = (bar_m * scale) as f32;
    let bx = 18.0;
    let by = h as f32 - 18.0;
    canvas.draw_line([bx, by], [bx + bar_px, by], 1.4, [203, 213, 225, 220]);
    canvas.draw_line([bx, by - 4.0], [bx, by + 4.0], 1.0, [203, 213, 225, 220]);
    canvas.draw_line(
        [bx + bar_px, by - 4.0],
        [bx + bar_px, by + 4.0],
        1.0,
        [203, 213, 225, 220],
    );

    canvas.encode_png()
}

/// Encode a tightly packed RGBA8 buffer (`w * h * 4` bytes) to PNG.
pub fn encode_rgba_png(w: u32, h: u32, rgba: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity((w as usize) * (h as usize) / 2 + 256);
    {
        let bw = BufWriter::new(&mut out);
        let mut encoder = png::Encoder::new(bw, w, h);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        encoder.set_compression(png::Compression::Fast);
        let mut writer = encoder.write_header().expect("valid PNG header");
        writer
            .write_image_data(rgba)
            .expect("valid PNG pixel buffer");
    }
    out
}

#[inline]
pub fn blend_rgba_px(buf: &mut [u8], w: usize, h: usize, x: i32, y: i32, rgba: [u8; 4]) {
    if x < 0 || y < 0 || x >= w as i32 || y >= h as i32 {
        return;
    }
    let idx = ((y as usize) * w + (x as usize)) * 4;
    let sa = rgba[3] as u32;
    if sa == 0 {
        return;
    }
    if sa == 255 {
        buf[idx..idx + 4].copy_from_slice(&rgba);
        return;
    }
    let inv = 255 - sa;
    buf[idx] = ((rgba[0] as u32 * sa + buf[idx] as u32 * inv) / 255) as u8;
    buf[idx + 1] = ((rgba[1] as u32 * sa + buf[idx + 1] as u32 * inv) / 255) as u8;
    buf[idx + 2] = ((rgba[2] as u32 * sa + buf[idx + 2] as u32 * inv) / 255) as u8;
    buf[idx + 3] = 255;
}

pub fn draw_line_rgba(
    buf: &mut [u8],
    w: usize,
    h: usize,
    a: [f32; 2],
    b: [f32; 2],
    radius: f32,
    rgba: [u8; 4],
) {
    let x0 = ((a[0].min(b[0]) - radius - 1.0).floor() as i32).max(0);
    let x1 = ((a[0].max(b[0]) + radius + 1.0).ceil() as i32).min(w as i32 - 1);
    let y0 = ((a[1].min(b[1]) - radius - 1.0).floor() as i32).max(0);
    let y1 = ((a[1].max(b[1]) + radius + 1.0).ceil() as i32).min(h as i32 - 1);
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len_sq = dx * dx + dy * dy;
    let r_pad = radius + 0.5;
    for y in y0..=y1 {
        for x in x0..=x1 {
            let px = x as f32 + 0.5;
            let py = y as f32 + 0.5;
            let t = if len_sq < 1e-6 {
                0.0
            } else {
                (((px - a[0]) * dx + (py - a[1]) * dy) / len_sq).clamp(0.0, 1.0)
            };
            let cx = a[0] + t * dx;
            let cy = a[1] + t * dy;
            let d = (px - cx).hypot(py - cy);
            if d <= r_pad {
                let edge = ((r_pad - d) / 0.8).clamp(0.0, 1.0);
                let mut c = rgba;
                c[3] = ((c[3] as f32) * edge) as u8;
                blend_rgba_px(buf, w, h, x, y, c);
            }
        }
    }
}

pub fn draw_rect_outline_rgba(
    buf: &mut [u8],
    w: usize,
    h: usize,
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
    thickness: i32,
    rgba: [u8; 4],
) {
    let t = thickness.max(1);
    let lx = x0.min(x1);
    let rx = x0.max(x1);
    let ty = y0.min(y1);
    let by = y0.max(y1);
    for k in 0..t {
        for x in lx..=rx {
            blend_rgba_px(buf, w, h, x, ty + k, rgba);
            blend_rgba_px(buf, w, h, x, by - k, rgba);
        }
        for y in ty..=by {
            blend_rgba_px(buf, w, h, lx + k, y, rgba);
            blend_rgba_px(buf, w, h, rx - k, y, rgba);
        }
    }
}

pub fn fill_rect_rgba(
    buf: &mut [u8],
    w: usize,
    h: usize,
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
    rgba: [u8; 4],
) {
    let lx = x0.min(x1).max(0);
    let rx = x0.max(x1).min(w as i32 - 1);
    let ty = y0.min(y1).max(0);
    let by = y0.max(y1).min(h as i32 - 1);
    for y in ty..=by {
        for x in lx..=rx {
            blend_rgba_px(buf, w, h, x, y, rgba);
        }
    }
}

fn glyph_5x7(ch: char) -> [u8; 7] {
    match ch.to_ascii_uppercase() {
        'A' => [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F],
        '3' => [0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x0E, 0x10, 0x1E, 0x11, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '/' => [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        _ => [0x00; 7],
    }
}

/// Draw crisp 5x7 bitmap ASCII text with optional background pill.
pub fn draw_text_5x7(
    buf: &mut [u8],
    w: usize,
    h: usize,
    x: i32,
    y: i32,
    text: &str,
    scale: i32,
    fg: [u8; 4],
    bg: Option<[u8; 4]>,
) {
    let s = scale.max(1);
    let len = text.chars().count() as i32;
    if len == 0 {
        return;
    }
    let total_w = len * 6 * s - s;
    let total_h = 7 * s;
    if let Some(bg_col) = bg {
        fill_rect_rgba(buf, w, h, x - 2, y - 2, x + total_w + 1, y + total_h + 1, bg_col);
    }
    let mut cx = x;
    for ch in text.chars() {
        let rows = glyph_5x7(ch);
        for (ry, bits) in rows.iter().enumerate() {
            for rx in 0..5 {
                if ((bits >> (4 - rx)) & 1) != 0 {
                    for sy in 0..s {
                        for sx in 0..s {
                            blend_rgba_px(buf, w, h, cx + rx * s + sx, y + (ry as i32) * s + sy, fg);
                        }
                    }
                }
            }
        }
        cx += 6 * s;
    }
}
