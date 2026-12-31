use crate::garden::{ConnectRoad, ConnectRoadFile, ElementEntry, ElementsFile, GardenMap, MapError};
use crate::geometry::{
    bbox, normalize_ccw, point_in_polygon, points_to_flat, polygon_area, polygon_is_simple,
    segments_intersect, BBox, Point2,
};
use crate::render::{draw_line_rgba, draw_text_5x7, encode_rgba_png, fill_rect_rgba};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{HashMap, HashSet, VecDeque};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone)]
pub struct ProjectedGroundPatch {
    pub width: u32,
    pub height: u32,
    pub origin_x: f64,
    pub origin_y: f64,
    pub resolution_m: f64,
    pub gray_luma: Vec<u8>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BevEdgeCandidate {
    pub id: String,
    pub index: usize,
    pub start: Point2,
    pub end: Point2,
    pub midpoint: Point2,
    pub length_m: f64,
    pub default_margin_m: f64,
    #[serde(default)]
    pub polygon_edges: Vec<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ZoneOptimizationMetrics {
    pub zone_id: i64,
    pub vertices_before: usize,
    pub vertices_after: usize,
    pub area_before_m2: f64,
    pub area_after_m2: f64,
    pub perimeter_before_m: f64,
    pub perimeter_after_m: f64,
    pub total_abs_turn_before_deg: f64,
    pub total_abs_turn_after_deg: f64,
    pub zig_zag_reversals_before: usize,
    pub zig_zag_reversals_after: usize,
    pub median_deviation_m: f64,
    pub p95_deviation_m: f64,
    pub max_deviation_m: f64,
    pub simple_after: bool,
}

#[derive(Debug, Clone)]
pub struct BoundaryOptimizationResult {
    pub zones: ElementsFile,
    pub metrics: Vec<ZoneOptimizationMetrics>,
    pub solid_obstacle_cells: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BevObstacleCandidate {
    pub id: String,
    pub index: usize,
    pub polygon: Vec<Point2>,
    pub centroid: Point2,
    pub area_m2: f64,
    pub max_height_m: f64,
}

#[derive(Debug, Clone)]
pub struct BevAnalysis {
    pub bounds: BBox,
    pub resolution_m: f64,
    pub width: u32,
    pub height: u32,
    pub outer_polygon: Vec<Point2>,
    pub edges: Vec<BevEdgeCandidate>,
    pub obstacles: Vec<BevObstacleCandidate>,
    pub bev_png: Vec<u8>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct VlmEdgeDecision {
    pub id: String,
    #[serde(default)]
    pub edge_type: String,
    #[serde(default)]
    pub margin_m: Option<f64>,
    #[serde(default)]
    pub note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct VlmObstacleDecision {
    pub id: String,
    #[serde(default)]
    pub classification: String,
    #[serde(default)]
    pub keep_nogo: Option<bool>,
    #[serde(default)]
    pub margin_m: Option<f64>,
    #[serde(default)]
    pub note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct AutoMapVlmDecision {
    #[serde(default = "default_zone_name")]
    pub zone_name: String,
    #[serde(default)]
    pub summary: String,
    #[serde(default)]
    pub edges: Vec<VlmEdgeDecision>,
    #[serde(default)]
    pub obstacles: Vec<VlmObstacleDecision>,
    #[serde(default = "default_true")]
    pub preserve_existing_nogo: bool,
}

fn default_zone_name() -> String {
    "Main Lawn".to_string()
}

fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EdgeMarginSummary {
    pub id: String,
    pub edge_type: String,
    pub margin_m: f64,
    pub length_m: f64,
    pub note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProposedMapDiff {
    pub zone_name: String,
    pub summary: String,
    pub zones: ElementsFile,
    pub manual_no_go_zones: ElementsFile,
    pub connect_road: ConnectRoadFile,
    pub edge_summaries: Vec<EdgeMarginSummary>,
    pub kept_obstacles: usize,
    pub ignored_obstacles: usize,
    pub zone_area_m2: f64,
}

pub fn default_margin_for_edge_type(edge_type: &str) -> (&'static str, f64) {
    match edge_type.trim().to_ascii_lowercase().as_str() {
        "flush_pavers" | "pavers" | "patio" | "terrace" => ("flush_pavers", 0.00),
        "lawn_edge" | "grass" | "flush_lawn" => ("lawn_edge", 0.05),
        "mulch_bed" | "mulch" | "flowerbed" | "soil" => ("mulch_bed", 0.15),
        "wall_or_fence" | "wall" | "fence" | "hedge" => ("wall_or_fence", 0.18),
        "gravel" | "stone" | "pebbles" | "driveway_gravel" => ("gravel", 0.22),
        "dropoff_or_water" | "dropoff" | "pond" | "curb" | "stairs" | "water" => {
            ("dropoff_or_water", 0.28)
        }
        _ => ("lawn_edge", 0.08),
    }
}

pub fn build_bev_analysis(
    garden: &GardenMap,
    cam_patch: Option<&ProjectedGroundPatch>,
) -> Result<BevAnalysis, MapError> {
    let bounds = compute_analysis_bounds(garden)?;
    let raw_w = bounds.width().max(2.0);
    let raw_h = bounds.height().max(2.0);
    let mut res = 0.10f64;
    let max_dim = 768.0f64;
    if (raw_w / res).max(raw_h / res) > max_dim {
        res = (raw_w.max(raw_h) / max_dim).max(0.10);
    }
    let gw = ((raw_w / res).ceil() as usize).clamp(32, 768);
    let gh = ((raw_h / res).ceil() as usize).clamp(32, 768);
    let n = gw * gh;

    let mut z_min = vec![f32::INFINITY; n];
    let mut z_max = vec![f32::NEG_INFINITY; n];
    let mut z_sum = vec![0.0f64; n];
    let mut z_sq_sum = vec![0.0f64; n];
    let mut count = vec![0u32; n];
    let mut ground_hit = vec![false; n];

    let cell_of = |x: f64, y: f64| -> Option<(usize, usize, usize)> {
        let gx = ((x - bounds.min_x) / res).floor() as isize;
        let gy = ((y - bounds.min_y) / res).floor() as isize;
        if gx < 0 || gy < 0 || gx >= gw as isize || gy >= gh as isize {
            return None;
        }
        let ux = gx as usize;
        let uy = gy as usize;
        Some((ux, uy, uy * gw + ux))
    };

    if let Some(gc) = &garden.ground_cloud {
        for p in &gc.points {
            if let Some((_, _, idx)) = cell_of(p[0] as f64, p[1] as f64) {
                let z = p[2];
                if z.is_finite() {
                    ground_hit[idx] = true;
                    if z < z_min[idx] {
                        z_min[idx] = z;
                    }
                    z_sum[idx] += z as f64;
                    z_sq_sum[idx] += (z as f64) * (z as f64);
                    count[idx] = count[idx].saturating_add(1);
                }
            }
        }
    }

    if let Some(gm) = &garden.global_map {
        for p in &gm.points {
            if let Some((_, _, idx)) = cell_of(p[0] as f64, p[1] as f64) {
                let z = p[2];
                if z.is_finite() {
                    if z < z_min[idx] {
                        z_min[idx] = z;
                    }
                    if z > z_max[idx] {
                        z_max[idx] = z;
                    }
                    z_sum[idx] += z as f64;
                    z_sq_sum[idx] += (z as f64) * (z as f64);
                    count[idx] = count[idx].saturating_add(1);
                }
            }
        }
    }

    // Determine global median ground plane Z from observed minima.
    let mut z_samples: Vec<f32> = z_min.iter().copied().filter(|z| z.is_finite()).collect();
    let global_ground_z = if z_samples.is_empty() {
        0.0f32
    } else {
        z_samples.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        z_samples[z_samples.len() / 5]
    };

    let mut obs_height = vec![0.0f32; n];
    let mut roughness = vec![0.0f32; n];
    let mut traversable = vec![false; n];
    for idx in 0..n {
        if count[idx] > 0 {
            let zg = if z_min[idx].is_finite() {
                z_min[idx]
            } else {
                global_ground_z
            };
            let zm = if z_max[idx].is_finite() {
                z_max[idx]
            } else {
                zg
            };
            let h = (zm - zg).max(0.0);
            let mean = z_sum[idx] / (count[idx] as f64);
            let var = (z_sq_sum[idx] / (count[idx] as f64) - mean * mean).max(0.0);
            obs_height[idx] = h;
            roughness[idx] = var.sqrt() as f32;
            traversable[idx] = (ground_hit[idx] || (zg - global_ground_z).abs() < 0.28) && h < 0.16;
        }
    }

    let solid_obs = build_solid_obstacle_cells(garden, global_ground_z);
    let obstacle_polys = collect_obstacle_polygons(garden);

    // Fallback to existing zone polygon mask if LiDAR cloud yields too few ground cells.
    let outer_polygon = if let Some(existing) = garden.zones.elements.first() {
        let poly = existing.polygon();
        if poly.len() >= 3 {
            regularize_polygon_with_obstacles(&poly, &solid_obs, &obstacle_polys)
        } else {
            extract_outer_from_grid(&traversable, gw, gh, &bounds, res, garden)
        }
    } else {
        extract_outer_from_grid(&traversable, gw, gh, &bounds, res, garden)
    };

    if outer_polygon.len() < 3 {
        return Err(MapError("unable to extract outer lawn boundary".to_string()));
    }

    let edges = build_macro_edges(&outer_polygon, 28.0, 28);

    let obstacles = extract_obstacles_from_grid(
        &obs_height,
        &count,
        gw,
        gh,
        &bounds,
        res,
        &outer_polygon,
        garden,
    );

    let bev_png = render_bev_png(
        gw,
        gh,
        &bounds,
        res,
        &obs_height,
        &roughness,
        &count,
        cam_patch,
        &outer_polygon,
        &edges,
        &obstacles,
        garden,
    );

    Ok(BevAnalysis {
        bounds,
        resolution_m: res,
        width: gw as u32,
        height: gh as u32,
        outer_polygon,
        edges,
        obstacles,
        bev_png,
    })
}

pub fn compile_proposed_map_diff(
    garden: &GardenMap,
    analysis: &BevAnalysis,
    vlm: &AutoMapVlmDecision,
) -> ProposedMapDiff {
    let poly_edge_count = analysis.outer_polygon.len();
    let mut edge_types: Vec<Value> = vec![Value::String("lawn_edge".to_string()); poly_edge_count];
    let mut edge_margins_m: Vec<f64> = vec![0.08; poly_edge_count];
    let mut edge_summaries: Vec<EdgeMarginSummary> = Vec::with_capacity(analysis.edges.len());

    for edge in &analysis.edges {
        let matched = vlm
            .edges
            .iter()
            .find(|e| e.id.eq_ignore_ascii_case(&edge.id));
        let (etype, margin, note) = if let Some(m) = matched {
            let (norm_type, default_m) = default_margin_for_edge_type(&m.edge_type);
            let final_m = m.margin_m.unwrap_or(default_m).clamp(0.0, 0.40);
            (norm_type.to_string(), final_m, m.note.clone())
        } else {
            (
                "lawn_edge".to_string(),
                edge.default_margin_m.clamp(0.0, 0.40),
                String::new(),
            )
        };
        let rounded_m = (margin * 1000.0).round() / 1000.0;
        if edge.polygon_edges.is_empty() {
            if edge.index < poly_edge_count {
                edge_types[edge.index] = Value::String(etype.clone());
                edge_margins_m[edge.index] = rounded_m;
            }
        } else {
            for &pi in &edge.polygon_edges {
                if pi < poly_edge_count {
                    edge_types[pi] = Value::String(etype.clone());
                    edge_margins_m[pi] = rounded_m;
                }
            }
        }
        edge_summaries.push(EdgeMarginSummary {
            id: edge.id.clone(),
            edge_type: etype,
            margin_m: rounded_m,
            length_m: (edge.length_m * 100.0).round() / 100.0,
            note,
        });
    }

    let zone_name = if vlm.zone_name.trim().is_empty() {
        "Main Lawn".to_string()
    } else {
        vlm.zone_name.trim().to_string()
    };

    let had_existing_zone = !garden.zones.elements.is_empty();
    let mut base_zone = garden
        .zones
        .elements
        .first()
        .cloned()
        .unwrap_or(ElementEntry {
            belong_to: -1,
            element_id: 1,
            gen_method: 1,
            hash: now_hash(1),
            hash_id: 0,
            hash_visual: 0,
            id: 1,
            modified: true,
            points: Vec::new(),
            points_num: None,
            points_visual: None,
            extra: Default::default(),
        });
    base_zone.points = points_to_flat(&analysis.outer_polygon);
    base_zone.points_visual = Some(base_zone.points.clone());
    base_zone.modified = true;
    if base_zone.hash == 0 {
        base_zone.hash = now_hash(base_zone.id.max(1) as u64);
    }
    base_zone.hash_visual = base_zone.hash;
    // Do not double-shrink already taught user perimeters inward when applying semantic labels.
    let margin_key = if had_existing_zone {
        "recommended_edge_margins_m"
    } else {
        "edge_margins_m"
    };
    base_zone
        .extra
        .insert(margin_key.to_string(), serde_json::json!(edge_margins_m));
    base_zone
        .extra
        .insert("edge_types".to_string(), Value::Array(edge_types));
    base_zone
        .extra
        .insert("ai_zone_name".to_string(), Value::String(zone_name.clone()));
    base_zone.sync_counts();

    let mut zones = garden.zones.clone();
    if zones.version.is_none() {
        zones.version = Some("2.0".to_string());
    }
    if zones.elements.is_empty() {
        zones.elements.push(base_zone);
    } else {
        zones.elements[0] = base_zone;
    }
    zones.ensure_visual_hashes();

    let mut manual_no_go_zones = if vlm.preserve_existing_nogo {
        garden.manual_no_go_zones.clone()
    } else {
        ElementsFile {
            version: Some("2.0".to_string()),
            elements: Vec::new(),
            extra: Default::default(),
        }
    };
    if manual_no_go_zones.version.is_none() {
        manual_no_go_zones.version = Some("2.0".to_string());
    }

    let mut next_id = manual_no_go_zones
        .elements
        .iter()
        .map(|e| e.id)
        .max()
        .unwrap_or(0)
        + 1;
    let zone_id = zones.elements[0].id;
    let mut kept_obstacles = 0usize;
    let mut ignored_obstacles = 0usize;

    for obs in &analysis.obstacles {
        let matched = vlm
            .obstacles
            .iter()
            .find(|o| o.id.eq_ignore_ascii_case(&obs.id));
        let (keep, inflate_m, cls) = match matched {
            Some(m) => {
                let c = m.classification.trim().to_ascii_lowercase();
                let is_noise = c.contains("noise") || c.contains("ignore") || c.contains("grass");
                let keep = m.keep_nogo.unwrap_or(!is_noise);
                let inf = m.margin_m.unwrap_or(0.15).clamp(0.08, 0.35);
                (keep, inf, c)
            }
            None => (true, 0.15, "obstacle".to_string()),
        };
        if !keep {
            ignored_obstacles += 1;
            continue;
        }
        let inflated = inflate_polygon_outward(&obs.polygon, obs.centroid, inflate_m);
        if overlaps_existing(&inflated, obs.centroid, &manual_no_go_zones.elements)
            || overlaps_existing(&inflated, obs.centroid, &garden.inner_boundary.elements)
        {
            ignored_obstacles += 1;
            continue;
        }
        let mut entry = ElementEntry {
            belong_to: zone_id,
            element_id: next_id as u64,
            gen_method: 2,
            hash: now_hash(next_id as u64),
            hash_id: 0,
            hash_visual: 0,
            id: next_id,
            modified: true,
            points: points_to_flat(&inflated),
            points_num: None,
            points_visual: Some(points_to_flat(&inflated)),
            extra: Default::default(),
        };
        entry.hash_visual = entry.hash;
        entry
            .extra
            .insert("ai_class".to_string(), Value::String(cls));
        entry.sync_counts();
        manual_no_go_zones.elements.push(entry);
        next_id += 1;
        kept_obstacles += 1;
    }
    manual_no_go_zones.ensure_visual_hashes();

    let mut connect_road = garden.connect_road.clone();
    if connect_road.roads.is_empty() {
        let ch = &garden.charger_pose.charge_pos_0;
        let ch_pt = [ch.x, ch.y];
        if let Some(nearest) = analysis
            .outer_polygon
            .iter()
            .copied()
            .min_by(|a, b| {
                dist_sq(*a, ch_pt)
                    .partial_cmp(&dist_sq(*b, ch_pt))
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
        {
            let flat = points_to_flat(&[ch_pt, nearest]);
            connect_road.roads.push(ConnectRoad {
                id_pair1: 0,
                id_pair2: zone_id,
                is_iso_lawn: false,
                origin_points: flat.clone(),
                points: flat,
                road_hash: now_hash(999),
                extra: Default::default(),
            });
        }
    }

    let zone_area_m2 = polygon_area(&analysis.outer_polygon);

    ProposedMapDiff {
        zone_name,
        summary: vlm.summary.clone(),
        zones,
        manual_no_go_zones,
        connect_road,
        edge_summaries,
        kept_obstacles,
        ignored_obstacles,
        zone_area_m2,
    }
}

fn compute_analysis_bounds(garden: &GardenMap) -> Result<BBox, MapError> {
    let mut b: Option<BBox> = None;
    let mut expand = |p: Point2| {
        if !p[0].is_finite() || !p[1].is_finite() {
            return;
        }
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
    if let Some(gc) = &garden.ground_cloud {
        let step = (gc.points.len() / 8_000).max(1);
        for p in gc.points.iter().step_by(step) {
            expand([p[0] as f64, p[1] as f64]);
        }
    } else if let Some(gm) = &garden.global_map {
        let step = (gm.points.len() / 8_000).max(1);
        for p in gm.points.iter().step_by(step) {
            expand([p[0] as f64, p[1] as f64]);
        }
    }
    let ch = &garden.charger_pose.charge_pos_0;
    expand([ch.x, ch.y]);
    let bb = b.ok_or_else(|| MapError("no map or LiDAR data available".to_string()))?;
    Ok(bb.pad(1.2))
}

fn extract_outer_from_grid(
    traversable: &[bool],
    gw: usize,
    gh: usize,
    bounds: &BBox,
    res: f64,
    garden: &GardenMap,
) -> Vec<Point2> {
    // Flood-fill largest connected traversable component (or seed near dock).
    let mut visited = vec![false; gw * gh];
    let ch = &garden.charger_pose.charge_pos_0;
    let seed_x = ((ch.x - bounds.min_x) / res).round().clamp(0.0, (gw - 1) as f64) as usize;
    let seed_y = ((ch.y - bounds.min_y) / res).round().clamp(0.0, (gh - 1) as f64) as usize;

    let mut best_comp: Vec<(usize, usize)> = Vec::new();
    let mut queue = VecDeque::new();
    for y in 0..gh {
        for x in 0..gw {
            let idx = y * gw + x;
            if !traversable[idx] || visited[idx] {
                continue;
            }
            visited[idx] = true;
            queue.clear();
            queue.push_back((x, y));
            let mut comp = Vec::new();
            let mut has_seed = false;
            while let Some((cx, cy)) = queue.pop_front() {
                if cx.abs_diff(seed_x) <= 5 && cy.abs_diff(seed_y) <= 5 {
                    has_seed = true;
                }
                comp.push((cx, cy));
                for dy in -2isize..=2 {
                    for dx in -2isize..=2 {
                        if (dx == 0 && dy == 0) || dx * dx + dy * dy > 4 {
                            continue;
                        }
                        let nx_i = cx as isize + dx;
                        let ny_i = cy as isize + dy;
                        if nx_i >= 0
                            && ny_i >= 0
                            && (nx_i as usize) < gw
                            && (ny_i as usize) < gh
                        {
                            let (nx, ny) = (nx_i as usize, ny_i as usize);
                            let ni = ny * gw + nx;
                            if traversable[ni] && !visited[ni] {
                                visited[ni] = true;
                                queue.push_back((nx, ny));
                            }
                        }
                    }
                }
            }
            if has_seed && comp.len() > 25 {
                best_comp = comp;
                break;
            }
            if comp.len() > best_comp.len() {
                best_comp = comp;
            }
        }
        if !best_comp.is_empty()
            && best_comp
                .iter()
                .any(|&(cx, cy)| cx.abs_diff(seed_x) <= 5 && cy.abs_diff(seed_y) <= 5)
        {
            break;
        }
    }

    if best_comp.len() < 12 {
        return vec![
            [bounds.min_x + 1.2, bounds.min_y + 1.2],
            [bounds.max_x - 1.2, bounds.min_y + 1.2],
            [bounds.max_x - 1.2, bounds.max_y - 1.2],
            [bounds.min_x + 1.2, bounds.max_y - 1.2],
        ];
    }

    // Approximate outer boundary via angular radial hull around component centroid.
    let mut sx = 0.0f64;
    let mut sy = 0.0f64;
    for &(x, y) in &best_comp {
        sx += bounds.min_x + (x as f64 + 0.5) * res;
        sy += bounds.min_y + (y as f64 + 0.5) * res;
    }
    let cx = sx / (best_comp.len() as f64);
    let cy = sy / (best_comp.len() as f64);
    const BINS: usize = 36;
    let mut max_r = [0.0f64; BINS];
    let mut bin_pt: [Option<Point2>; BINS] = [None; BINS];
    for &(x, y) in &best_comp {
        let wx = bounds.min_x + (x as f64 + 0.5) * res;
        let wy = bounds.min_y + (y as f64 + 0.5) * res;
        let ang = (wy - cy).atan2(wx - cx) + std::f64::consts::PI;
        let bin = (((ang / (2.0 * std::f64::consts::PI)) * BINS as f64).floor() as usize)
            .min(BINS - 1);
        let r = (wx - cx).hypot(wy - cy);
        if r > max_r[bin] {
            max_r[bin] = r;
            bin_pt[bin] = Some([wx, wy]);
        }
    }
    let ring: Vec<Point2> = bin_pt.into_iter().flatten().collect();
    simplify_rdp_closed(&normalize_ccw(&ring), 0.20, 24)
}

#[allow(clippy::too_many_arguments)]
fn extract_obstacles_from_grid(
    obs_height: &[f32],
    count: &[u32],
    gw: usize,
    gh: usize,
    bounds: &BBox,
    res: f64,
    outer_polygon: &[Point2],
    garden: &GardenMap,
) -> Vec<BevObstacleCandidate> {
    let mut out = Vec::new();
    let mut visited = vec![false; gw * gh];
    let mut queue = VecDeque::new();
    let cell_area = res * res;

    // Seed with existing inner boundaries if present (so the VLM labels real known islands too).
    for ib in &garden.inner_boundary.elements {
        let poly = ib.polygon();
        if poly.len() >= 3 {
            let area = polygon_area(&poly);
            if area >= 0.12 {
                let c = centroid_of(&poly);
                let idx = out.len();
                out.push(BevObstacleCandidate {
                    id: format!("O{}", idx),
                    index: idx,
                    polygon: simplify_rdp_closed(&normalize_ccw(&poly), 0.12, 12),
                    centroid: c,
                    area_m2: (area * 100.0).round() / 100.0,
                    max_height_m: 0.45,
                });
            }
        }
    }

    for y in 0..gh {
        for x in 0..gw {
            let idx = y * gw + x;
            if visited[idx] || count[idx] == 0 || obs_height[idx] < 0.16 {
                continue;
            }
            let wx = bounds.min_x + (x as f64 + 0.5) * res;
            let wy = bounds.min_y + (y as f64 + 0.5) * res;
            if !point_in_polygon([wx, wy], outer_polygon) {
                continue;
            }
            visited[idx] = true;
            queue.clear();
            queue.push_back((x, y));
            let mut min_x = x;
            let mut max_x = x;
            let mut min_y = y;
            let mut max_y = y;
            let mut max_h = obs_height[idx];
            let mut cells = 0usize;
            while let Some((cx, cy)) = queue.pop_front() {
                cells += 1;
                min_x = min_x.min(cx);
                max_x = max_x.max(cx);
                min_y = min_y.min(cy);
                max_y = max_y.max(cy);
                if obs_height[cy * gw + cx] > max_h {
                    max_h = obs_height[cy * gw + cx];
                }
                for dy in -2isize..=2 {
                    for dx in -2isize..=2 {
                        if (dx == 0 && dy == 0) || dx * dx + dy * dy > 4 {
                            continue;
                        }
                        let nx_i = cx as isize + dx;
                        let ny_i = cy as isize + dy;
                        if nx_i >= 0
                            && ny_i >= 0
                            && (nx_i as usize) < gw
                            && (ny_i as usize) < gh
                        {
                            let (nx, ny) = (nx_i as usize, ny_i as usize);
                            let ni = ny * gw + nx;
                            if !visited[ni] && count[ni] > 0 && obs_height[ni] >= 0.16 {
                                let nwx = bounds.min_x + (nx as f64 + 0.5) * res;
                                let nwy = bounds.min_y + (ny as f64 + 0.5) * res;
                                if point_in_polygon([nwx, nwy], outer_polygon) {
                                    visited[ni] = true;
                                    queue.push_back((nx, ny));
                                }
                            }
                        }
                    }
                }
            }
            let area = (cells as f64) * cell_area;
            if area < 0.18 || out.len() >= 12 {
                continue;
            }
            let x0 = bounds.min_x + (min_x as f64) * res;
            let x1 = bounds.min_x + ((max_x + 1) as f64) * res;
            let y0 = bounds.min_y + (min_y as f64) * res;
            let y1 = bounds.min_y + ((max_y + 1) as f64) * res;
            let c = [(x0 + x1) * 0.5, (y0 + y1) * 0.5];
            let dup = out
                .iter()
                .any(|o| (o.centroid[0] - c[0]).hypot(o.centroid[1] - c[1]) < 0.65);
            if dup {
                continue;
            }
            let poly = vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
            let oi = out.len();
            out.push(BevObstacleCandidate {
                id: format!("O{}", oi),
                index: oi,
                polygon: poly,
                centroid: c,
                area_m2: (area * 100.0).round() / 100.0,
                max_height_m: (max_h as f64 * 100.0).round() / 100.0,
            });
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn render_bev_png(
    gw: usize,
    gh: usize,
    bounds: &BBox,
    res: f64,
    obs_height: &[f32],
    roughness: &[f32],
    count: &[u32],
    cam_patch: Option<&ProjectedGroundPatch>,
    outer_polygon: &[Point2],
    edges: &[BevEdgeCandidate],
    obstacles: &[BevObstacleCandidate],
    garden: &GardenMap,
) -> Vec<u8> {
    // Render at least 512 px wide for VLM legibility.
    let scale_px = if gw < 384 && gh < 384 { 2usize } else { 1usize };
    let w = (gw * scale_px).max(320);
    let h = (gh * scale_px).max(320);
    let mut buf = vec![0u8; w * h * 4];
    for p in buf.chunks_exact_mut(4) {
        p.copy_from_slice(&[11, 16, 23, 255]);
    }

    let to_px = |wx: f64, wy: f64| -> [f32; 2] {
        let px = ((wx - bounds.min_x) / bounds.width().max(1e-6)) * (w as f64 - 1.0);
        let py = (1.0 - (wy - bounds.min_y) / bounds.height().max(1e-6)) * (h as f64 - 1.0);
        [px as f32, py as f32]
    };

    for gy in 0..gh {
        let wy = bounds.min_y + (gy as f64 + 0.5) * res;
        for gx in 0..gw {
            let idx = gy * gw + gx;
            if count[idx] == 0 && cam_patch.is_none() {
                continue;
            }
            let wx = bounds.min_x + (gx as f64 + 0.5) * res;
            let mut rgb = [20u8, 30u8, 42u8];
            if count[idx] > 0 {
                let oh = obs_height[idx];
                let rg = (roughness[idx] * 8.0).clamp(0.0, 1.0);
                if oh < 0.14 {
                    // Low flat ground: green-tinted flat vs slate rough.
                    rgb = [
                        (38.0 + rg * 75.0) as u8,
                        (96.0 + (1.0 - rg) * 45.0) as u8,
                        (56.0 + rg * 70.0) as u8,
                    ];
                } else {
                    let t = ((oh - 0.14) / 1.4).clamp(0.0, 1.0);
                    rgb = [
                        (180.0 + t * 65.0) as u8,
                        (130.0 - t * 85.0) as u8,
                        (48.0 - t * 20.0) as u8,
                    ];
                }
            }
            if let Some(cp) = cam_patch {
                let cx = ((wx - cp.origin_x) / cp.resolution_m).floor() as isize;
                let cy = ((wy - cp.origin_y) / cp.resolution_m).floor() as isize;
                if cx >= 0 && cy >= 0 && cx < cp.width as isize && cy < cp.height as isize {
                    let luma = cp.gray_luma[cy as usize * cp.width as usize + cx as usize];
                    if luma > 0 {
                        rgb[0] = ((rgb[0] as u16 + luma as u16) / 2) as u8;
                        rgb[1] = ((rgb[1] as u16 + luma as u16) / 2) as u8;
                        rgb[2] = ((rgb[2] as u16 + luma as u16) / 2) as u8;
                    }
                }
            }
            let x0 = (gx * scale_px).min(w - 1);
            let y0 = ((gh - 1 - gy) * scale_px).min(h - 1);
            for sy in 0..scale_px {
                for sx in 0..scale_px {
                    let tx = x0 + sx;
                    let ty = y0 + sy;
                    if tx < w && ty < h {
                        let o = (ty * w + tx) * 4;
                        buf[o] = rgb[0];
                        buf[o + 1] = rgb[1];
                        buf[o + 2] = rgb[2];
                        buf[o + 3] = 255;
                    }
                }
            }
        }
    }

    // 2 m metric grid overlay.
    let gx_start = (bounds.min_x / 2.0).floor() as i32;
    let gx_end = (bounds.max_x / 2.0).ceil() as i32;
    for gx in gx_start..=gx_end {
        let wx = gx as f64 * 2.0;
        let a = to_px(wx, bounds.min_y);
        let b = to_px(wx, bounds.max_y);
        draw_line_rgba(&mut buf, w, h, a, b, 0.5, [148, 163, 184, 55]);
    }
    let gy_start = (bounds.min_y / 2.0).floor() as i32;
    let gy_end = (bounds.max_y / 2.0).ceil() as i32;
    for gy in gy_start..=gy_end {
        let wy = gy as f64 * 2.0;
        let a = to_px(bounds.min_x, wy);
        let b = to_px(bounds.max_x, wy);
        draw_line_rgba(&mut buf, w, h, a, b, 0.5, [148, 163, 184, 55]);
    }

    // Draw outer polygon and edge ID labels E0..Ek.
    for edge in edges {
        let a = to_px(edge.start[0], edge.start[1]);
        let b = to_px(edge.end[0], edge.end[1]);
        draw_line_rgba(&mut buf, w, h, a, b, 1.6, [52, 211, 153, 240]);
        let m = to_px(edge.midpoint[0], edge.midpoint[1]);
        draw_text_5x7(
            &mut buf,
            w,
            h,
            m[0] as i32 - 8,
            m[1] as i32 - 6,
            &edge.id,
            1,
            [255, 255, 255, 255],
            Some([16, 80, 56, 220]),
        );
    }

    // Draw interior obstacle candidates O0..Om.
    for obs in obstacles {
        for i in 0..obs.polygon.len() {
            let a = obs.polygon[i];
            let b = obs.polygon[(i + 1) % obs.polygon.len()];
            draw_line_rgba(
                &mut buf,
                w,
                h,
                to_px(a[0], a[1]),
                to_px(b[0], b[1]),
                1.4,
                [245, 158, 11, 240],
            );
        }
        let cp = to_px(obs.centroid[0], obs.centroid[1]);
        draw_text_5x7(
            &mut buf,
            w,
            h,
            cp[0] as i32 - 8,
            cp[1] as i32 - 5,
            &obs.id,
            1,
            [255, 255, 255, 255],
            Some([140, 72, 12, 230]),
        );
    }

    // Mark charger dock D.
    let ch = &garden.charger_pose.charge_pos_0;
    let dp = to_px(ch.x, ch.y);
    fill_rect_rgba(
        &mut buf,
        w,
        h,
        dp[0] as i32 - 6,
        dp[1] as i32 - 6,
        dp[0] as i32 + 6,
        dp[1] as i32 + 6,
        [250, 204, 21, 255],
    );
    draw_text_5x7(
        &mut buf,
        w,
        h,
        dp[0] as i32 - 2,
        dp[1] as i32 - 3,
        "D",
        1,
        [15, 23, 42, 255],
        None,
    );

    // Header legend strip.
    let title = format!(
        "BEV {:.1}MX{:.1}M EDGES:{} OBS:{}",
        bounds.width(),
        bounds.height(),
        edges.len(),
        obstacles.len()
    );
    draw_text_5x7(
        &mut buf,
        w,
        h,
        8,
        8,
        &title,
        1,
        [226, 232, 240, 255],
        Some([11, 16, 23, 215]),
    );
    let _ = outer_polygon;

    encode_rgba_png(w as u32, h as u32, &buf)
}

pub fn optimize_garden_boundaries(
    garden: &GardenMap,
) -> Result<BoundaryOptimizationResult, MapError> {
    if garden.zones.elements.is_empty() {
        return Err(MapError("no zones available to optimize".to_string()));
    }

    let global_ground_z = estimate_global_ground_z(garden);
    let solid_obs = build_solid_obstacle_cells(garden, global_ground_z);
    let obstacle_polys = collect_obstacle_polygons(garden);

    let mut zones = garden.zones.clone();
    let mut metrics = Vec::with_capacity(zones.elements.len());
    const STALE_RECORDING_KEYS: &[&str] = &[
        "pose_semantics",
        "pose_semantics_num",
        "points_time",
        "points_yaw",
        "points_vehicle_vertices",
        "vehicle_vertices_num",
        "visual_points_time",
    ];

    for zone in &mut zones.elements {
        let raw_poly = zone.polygon();
        if raw_poly.len() < 3 {
            continue;
        }
        let area_before = polygon_area(&raw_poly);
        let perim_before = closed_perimeter(&raw_poly);
        let (turn_before, rev_before) = turn_jitter_stats(&raw_poly);

        let opt_poly = regularize_polygon_with_obstacles(&raw_poly, &solid_obs, &obstacle_polys);
        let area_after = polygon_area(&opt_poly);
        let perim_after = closed_perimeter(&opt_poly);
        let (turn_after, rev_after) = turn_jitter_stats(&opt_poly);
        let (med_d, p95_d, max_d) = deviation_stats(&raw_poly, &opt_poly);
        let simple_after = polygon_is_simple(&opt_poly);

        let flat = points_to_flat(&opt_poly);
        zone.points = flat.clone();
        zone.points_visual = Some(flat);
        zone.modified = true;
        zone.hash = now_hash(zone.id.max(1) as u64);
        zone.hash_visual = zone.hash;
        for key in STALE_RECORDING_KEYS {
            zone.extra.remove(*key);
        }
        zone.sync_counts();

        metrics.push(ZoneOptimizationMetrics {
            zone_id: zone.id,
            vertices_before: raw_poly.len(),
            vertices_after: opt_poly.len(),
            area_before_m2: (area_before * 100.0).round() / 100.0,
            area_after_m2: (area_after * 100.0).round() / 100.0,
            perimeter_before_m: (perim_before * 100.0).round() / 100.0,
            perimeter_after_m: (perim_after * 100.0).round() / 100.0,
            total_abs_turn_before_deg: (turn_before * 10.0).round() / 10.0,
            total_abs_turn_after_deg: (turn_after * 10.0).round() / 10.0,
            zig_zag_reversals_before: rev_before,
            zig_zag_reversals_after: rev_after,
            median_deviation_m: (med_d * 1000.0).round() / 1000.0,
            p95_deviation_m: (p95_d * 1000.0).round() / 1000.0,
            max_deviation_m: (max_d * 1000.0).round() / 1000.0,
            simple_after,
        });
    }
    zones.ensure_visual_hashes();

    Ok(BoundaryOptimizationResult {
        zones,
        metrics,
        solid_obstacle_cells: solid_obs.len(),
    })
}

fn estimate_global_ground_z(garden: &GardenMap) -> f32 {
    let mut zs: Vec<f32> = Vec::new();
    if let Some(gc) = &garden.ground_cloud {
        let step = (gc.points.len() / 2_000).max(1);
        for p in gc.points.iter().step_by(step) {
            if p[2].is_finite() {
                zs.push(p[2]);
            }
        }
        if !zs.is_empty() {
            zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            return zs[zs.len() / 2];
        }
    }
    if let Some(gm) = &garden.global_map {
        let step = (gm.points.len() / 4_000).max(1);
        for p in gm.points.iter().step_by(step) {
            if p[2].is_finite() {
                zs.push(p[2]);
            }
        }
        if !zs.is_empty() {
            zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            return zs[zs.len() / 5];
        }
    }
    0.0
}

fn build_solid_obstacle_cells(garden: &GardenMap, global_ground_z: f32) -> HashSet<(i32, i32)> {
    let mut counts: HashMap<(i32, i32), u16> = HashMap::new();
    if let Some(gm) = &garden.global_map {
        for p in &gm.points {
            let x = p[0];
            let y = p[1];
            let z = p[2] - global_ground_z;
            if x.is_finite() && y.is_finite() && z.is_finite() && (0.22..=1.85).contains(&z) {
                let key = ((x as f64 / 0.10).floor() as i32, (y as f64 / 0.10).floor() as i32);
                let c = counts.entry(key).or_insert(0);
                *c = c.saturating_add(1);
            }
        }
    }
    counts
        .into_iter()
        .filter_map(|(k, c)| if c >= 2 { Some(k) } else { None })
        .collect()
}

fn collect_obstacle_polygons(garden: &GardenMap) -> Vec<Vec<Point2>> {
    garden
        .inner_boundary
        .elements
        .iter()
        .chain(garden.manual_no_go_zones.elements.iter())
        .chain(garden.no_go_zones.elements.iter())
        .map(|e| e.polygon())
        .filter(|p| p.len() >= 3)
        .collect()
}

fn seg_clear_of_obstacles(a: Point2, b: Point2, solid_obs: &HashSet<(i32, i32)>, clearance_m: f64) -> bool {
    if solid_obs.is_empty() {
        return true;
    }
    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
    let steps = (len / 0.05).ceil().max(2.0) as usize;
    let rc = (clearance_m / 0.10).ceil() as i32;
    let c2 = clearance_m * clearance_m;
    for s in 0..=steps {
        let t = s as f64 / steps as f64;
        let x = a[0] + (b[0] - a[0]) * t;
        let y = a[1] + (b[1] - a[1]) * t;
        let cx = (x / 0.10).floor() as i32;
        let cy = (y / 0.10).floor() as i32;
        for dx in -rc..=rc {
            for dy in -rc..=rc {
                if solid_obs.contains(&(cx + dx, cy + dy)) {
                    let ox = ((cx + dx) as f64 + 0.5) * 0.10;
                    let oy = ((cy + dy) as f64 + 0.5) * 0.10;
                    if (ox - x) * (ox - x) + (oy - y) * (oy - y) < c2 {
                        return false;
                    }
                }
            }
        }
    }
    true
}

fn point_clear_of_obstacles(pt: Point2, solid_obs: &HashSet<(i32, i32)>, clearance_m: f64) -> bool {
    seg_clear_of_obstacles(pt, pt, solid_obs, clearance_m)
}

fn seg_hits_any_polygon(a: Point2, b: Point2, polys: &[Vec<Point2>]) -> bool {
    for poly in polys {
        let m = poly.len();
        for k in 0..m {
            if segments_intersect(a, b, poly[k], poly[(k + 1) % m]) {
                return true;
            }
        }
    }
    false
}

fn dedup_closed(poly: &[Point2], min_dist_m: f64) -> Vec<Point2> {
    let mut out: Vec<Point2> = Vec::with_capacity(poly.len());
    for &p in poly {
        if out.last().map_or(true, |last| (p[0] - last[0]).hypot(p[1] - last[1]) >= min_dist_m) {
            out.push(p);
        }
    }
    while out.len() > 3 {
        let first = out[0];
        let last = out[out.len() - 1];
        if (first[0] - last[0]).hypot(first[1] - last[1]) < min_dist_m {
            out.pop();
        } else {
            break;
        }
    }
    out
}

fn regularize_polygon_with_obstacles(
    raw: &[Point2],
    solid_obs: &HashSet<(i32, i32)>,
    obstacle_polys: &[Vec<Point2>],
) -> Vec<Point2> {
    let mut p = dedup_closed(&normalize_ccw(raw), 0.03);
    if p.len() < 4 {
        return p;
    }
    let orig_area = polygon_area(&p);

    // Phase 1: Twig-dent and zig-zag chord bridging guarded by 3D LiDAR + hole intersections.
    for _pass in 0..6 {
        let n = p.len();
        if n < 6 {
            break;
        }
        let mut i = 0usize;
        let mut nxt: Vec<Point2> = Vec::with_capacity(n);
        let mut changed = false;
        while i < n {
            let mut best_j: Option<usize> = None;
            let max_span = 9usize.min(n.saturating_sub(3));
            for span in (2..=max_span).rev() {
                let j = i + span;
                if j >= n {
                    continue;
                }
                let a = p[i];
                let b = p[j];
                let chord = (b[0] - a[0]).hypot(b[1] - a[1]);
                if !(1e-4..=1.25).contains(&chord) {
                    continue;
                }
                let ux = (b[0] - a[0]) / chord;
                let uy = (b[1] - a[1]) / chord;
                let mut arc = 0.0;
                for m in i..j {
                    arc += (p[m + 1][0] - p[m][0]).hypot(p[m + 1][1] - p[m][1]);
                }
                if arc > chord * 1.55 {
                    continue;
                }
                let mut ok = true;
                let mut max_inward = 0.0_f64;
                for m in (i + 1)..j {
                    let px = p[m][0] - a[0];
                    let py = p[m][1] - a[1];
                    let proj = px * ux + py * uy;
                    if proj < -0.04 || proj > chord + 0.04 {
                        ok = false;
                        break;
                    }
                    // Left normal (-uy, ux) points inward for CCW polygon.
                    let inward = px * (-uy) + py * ux;
                    if inward > 0.18 || (-inward) > 0.12 {
                        ok = false;
                        break;
                    }
                    if inward > max_inward {
                        max_inward = inward;
                    }
                }
                if !ok {
                    continue;
                }
                if max_inward > 0.02 && !seg_clear_of_obstacles(a, b, solid_obs, 0.15) {
                    continue;
                }
                if seg_hits_any_polygon(a, b, obstacle_polys) {
                    continue;
                }
                best_j = Some(j);
                break;
            }
            nxt.push(p[i]);
            if let Some(j) = best_j {
                i = j;
                changed = true;
            } else {
                i += 1;
            }
        }
        if changed && nxt.len() >= 4 && polygon_is_simple(&nxt) {
            let shift = 4usize.min(nxt.len() - 1);
            nxt.rotate_left(shift);
            p = nxt;
        } else {
            break;
        }
    }

    // Phase 2: Corner-preserving Taubin zero-shrinkage fairing.
    let anchor = p.clone();
    let n = p.len();
    for _ in 0..5 {
        for &w in &[0.33_f64, -0.34_f64] {
            let mut upd = Vec::with_capacity(n);
            for i in 0..n {
                let p0 = p[(i + n - 1) % n];
                let p1 = p[i];
                let p2 = p[(i + 1) % n];
                let v1 = [p1[0] - p0[0], p1[1] - p0[1]];
                let v2 = [p2[0] - p1[0], p2[1] - p1[1]];
                let l1 = v1[0].hypot(v1[1]);
                let l2 = v2[0].hypot(v2[1]);
                if l1 > 0.35 && l2 > 0.35 {
                    let dot = ((v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)).clamp(-1.0, 1.0);
                    if dot.acos().to_degrees() > 55.0 {
                        upd.push(p1);
                        continue;
                    }
                }
                let mid = [(p0[0] + p2[0]) * 0.5, (p0[1] + p2[1]) * 0.5];
                let mut cand = [p1[0] + w * (mid[0] - p1[0]), p1[1] + w * (mid[1] - p1[1])];
                let dx = cand[0] - anchor[i][0];
                let dy = cand[1] - anchor[i][1];
                let d = dx.hypot(dy);
                if d > 0.06 {
                    cand = [anchor[i][0] + dx / d * 0.06, anchor[i][1] + dy / d * 0.06];
                }
                // Guard against pushing outward closer to solid obstacles.
                let edge_dx = p2[0] - p0[0];
                let edge_dy = p2[1] - p0[1];
                let edge_len = edge_dx.hypot(edge_dy).max(1e-9);
                let out_nx = edge_dy / edge_len;
                let out_ny = -edge_dx / edge_len;
                let outward_move = (cand[0] - p1[0]) * out_nx + (cand[1] - p1[1]) * out_ny;
                if outward_move > 0.005 && !point_clear_of_obstacles(cand, solid_obs, 0.15) {
                    cand = p1;
                }
                upd.push(cand);
            }
            if polygon_is_simple(&upd) {
                p = upd;
            }
        }
    }

    // Phase 3: Seam-unbiased closed RDP (epsilon = 0.04 m, no vertex cap).
    if p.len() >= 4 {
        let i0 = p
            .iter()
            .enumerate()
            .min_by(|a, b| a.1[1].partial_cmp(&b.1[1]).unwrap_or(std::cmp::Ordering::Equal))
            .map(|(i, _)| i)
            .unwrap_or(0);
        let mut q = p.clone();
        q.rotate_left(i0);
        let i1 = q
            .iter()
            .enumerate()
            .skip(1)
            .max_by(|a, b| {
                let da = (a.1[0] - q[0][0]).hypot(a.1[1] - q[0][1]);
                let db = (b.1[0] - q[0][0]).hypot(b.1[1] - q[0][1]);
                da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|(i, _)| i)
            .unwrap_or(q.len() / 2);
        let mut c1 = rdp(&q[..=i1], 0.04);
        let mut chain2 = q[i1..].to_vec();
        chain2.push(q[0]);
        let mut c2 = rdp(&chain2, 0.04);
        if !c1.is_empty() {
            c1.pop();
        }
        if !c2.is_empty() {
            c2.pop();
        }
        c1.extend(c2);
        let cand = normalize_ccw(&c1);
        let new_area = polygon_area(&cand);
        let area_ok = orig_area <= 1e-6 || ((new_area - orig_area).abs() / orig_area) <= 0.04;
        if cand.len() >= 3 && polygon_is_simple(&cand) && area_ok {
            return cand;
        }
    }

    p
}

fn build_macro_edges(
    outer: &[Point2],
    max_normal_change_deg: f64,
    max_groups: usize,
) -> Vec<BevEdgeCandidate> {
    let n = outer.len();
    if n < 3 {
        return Vec::new();
    }
    let edge_dir = |i: usize| -> (f64, f64, f64) {
        let a = outer[i];
        let b = outer[(i + 1) % n];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let l = dx.hypot(dy).max(1e-9);
        (dx / l, dy / l, l)
    };
    let ang_diff_deg = |d1: (f64, f64), d2: (f64, f64)| -> f64 {
        (d1.0 * d2.0 + d1.1 * d2.1).clamp(-1.0, 1.0).acos().to_degrees()
    };

    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut cur = vec![0usize];
    let (mut ref_x, mut ref_y, _) = edge_dir(0);
    for i in 1..n {
        let (dx, dy, _) = edge_dir(i);
        if ang_diff_deg((ref_x, ref_y), (dx, dy)) <= max_normal_change_deg {
            cur.push(i);
        } else {
            groups.push(cur);
            cur = vec![i];
            ref_x = dx;
            ref_y = dy;
        }
    }
    if !cur.is_empty() {
        groups.push(cur);
    }

    let group_len = |g: &[usize]| -> f64 { g.iter().map(|&i| edge_dir(i).2).sum() };
    while groups.len() > max_groups.max(3) {
        let mut best_idx = 0usize;
        let mut best_len = f64::INFINITY;
        for (i, g) in groups.iter().enumerate() {
            let l = group_len(g);
            if l < best_len {
                best_len = l;
                best_idx = i;
            }
        }
        let g = groups.remove(best_idx);
        let target = if best_idx == 0 { 0 } else { best_idx - 1 };
        let prev_idx = target.min(groups.len() - 1);
        if best_idx == 0 {
            let mut merged = g;
            merged.extend(groups[0].iter().copied());
            groups[0] = merged;
        } else {
            groups[prev_idx].extend(g);
        }
    }

    groups
        .into_iter()
        .enumerate()
        .map(|(gi, idxs)| {
            let first_e = idxs[0];
            let last_e = idxs[idxs.len() - 1];
            let start = outer[first_e];
            let end = outer[(last_e + 1) % n];
            let len: f64 = idxs.iter().map(|&i| edge_dir(i).2).sum();
            let half = len * 0.5;
            let mut acc = 0.0;
            let mut mid = [(start[0] + end[0]) * 0.5, (start[1] + end[1]) * 0.5];
            for &ei in &idxs {
                let a = outer[ei];
                let b = outer[(ei + 1) % n];
                let sl = (b[0] - a[0]).hypot(b[1] - a[1]);
                if acc + sl >= half && sl > 1e-9 {
                    let t = ((half - acc) / sl).clamp(0.0, 1.0);
                    mid = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
                    break;
                }
                acc += sl;
            }
            BevEdgeCandidate {
                id: format!("E{}", gi),
                index: gi,
                start,
                end,
                midpoint: mid,
                length_m: len,
                default_margin_m: 0.08,
                polygon_edges: idxs,
            }
        })
        .collect()
}

fn closed_perimeter(poly: &[Point2]) -> f64 {
    let n = poly.len();
    if n < 2 {
        return 0.0;
    }
    (0..n)
        .map(|i| {
            let a = poly[i];
            let b = poly[(i + 1) % n];
            (b[0] - a[0]).hypot(b[1] - a[1])
        })
        .sum()
}

fn turn_jitter_stats(poly: &[Point2]) -> (f64, usize) {
    let n = poly.len();
    if n < 3 {
        return (0.0, 0);
    }
    let mut turns = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = poly[(i + n - 1) % n];
        let p1 = poly[i];
        let p2 = poly[(i + 1) % n];
        let v1 = [p1[0] - p0[0], p1[1] - p0[1]];
        let v2 = [p2[0] - p1[0], p2[1] - p1[1]];
        let l1 = v1[0].hypot(v1[1]);
        let l2 = v2[0].hypot(v2[1]);
        if l1 > 1e-6 && l2 > 1e-6 {
            let cross = (v1[0] * v2[1] - v1[1] * v2[0]) / (l1 * l2);
            let dot = ((v1[0] * v2[0] + v1[1] * v2[1]) / (l1 * l2)).clamp(-1.0, 1.0);
            turns.push(cross.atan2(dot).to_degrees());
        }
    }
    let total_abs: f64 = turns.iter().map(|a| a.abs()).sum();
    let reversals = turns
        .windows(2)
        .filter(|w| w[0].abs() > 8.0 && w[1].abs() > 8.0 && w[0] * w[1] < 0.0)
        .count();
    (total_abs, reversals)
}

fn deviation_stats(src: &[Point2], dst: &[Point2]) -> (f64, f64, f64) {
    if src.is_empty() || dst.is_empty() {
        return (0.0, 0.0, 0.0);
    }
    let m = dst.len();
    let mut ds: Vec<f64> = src
        .iter()
        .map(|&p| {
            (0..m)
                .map(|j| point_to_seg_dist(p, dst[j], dst[(j + 1) % m]))
                .fold(f64::INFINITY, f64::min)
        })
        .collect();
    ds.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let med = ds[ds.len() / 2];
    let p95 = ds[((ds.len() as f64 * 0.95) as usize).min(ds.len() - 1)];
    let max_d = *ds.last().unwrap_or(&0.0);
    (med, p95, max_d)
}

fn simplify_rdp_closed(poly: &[Point2], base_epsilon: f64, max_verts: usize) -> Vec<Point2> {
    if poly.len() <= 4 {
        return poly.to_vec();
    }
    let mut eps = base_epsilon;
    for _ in 0..8 {
        let mut open = poly.to_vec();
        open.push(poly[0]);
        let mut simp = rdp(&open, eps);
        if simp.len() > 1 {
            simp.pop();
        }
        if simp.len() <= max_verts && simp.len() >= 3 {
            return simp;
        }
        if simp.len() < 3 {
            break;
        }
        eps *= 1.45;
    }
    let step = (poly.len() / max_verts.max(4)).max(1);
    poly.iter().step_by(step).copied().take(max_verts).collect()
}

fn rdp(pts: &[Point2], epsilon: f64) -> Vec<Point2> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let a = pts[0];
    let b = pts[pts.len() - 1];
    let mut max_d = 0.0f64;
    let mut max_i = 0usize;
    for (i, &p) in pts.iter().enumerate().take(pts.len() - 1).skip(1) {
        let d = point_to_seg_dist(p, a, b);
        if d > max_d {
            max_d = d;
            max_i = i;
        }
    }
    if max_d > epsilon {
        let mut left = rdp(&pts[..=max_i], epsilon);
        let right = rdp(&pts[max_i..], epsilon);
        left.pop();
        left.extend(right);
        left
    } else {
        vec![a, b]
    }
}

fn point_to_seg_dist(p: Point2, a: Point2, b: Point2) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-12 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len_sq).clamp(0.0, 1.0);
    let proj = [a[0] + t * dx, a[1] + t * dy];
    (p[0] - proj[0]).hypot(p[1] - proj[1])
}

fn centroid_of(poly: &[Point2]) -> Point2 {
    if poly.is_empty() {
        return [0.0, 0.0];
    }
    let mut sx = 0.0;
    let mut sy = 0.0;
    for p in poly {
        sx += p[0];
        sy += p[1];
    }
    [sx / poly.len() as f64, sy / poly.len() as f64]
}

fn inflate_polygon_outward(poly: &[Point2], centroid: Point2, margin_m: f64) -> Vec<Point2> {
    poly.iter()
        .map(|&p| {
            let dx = p[0] - centroid[0];
            let dy = p[1] - centroid[1];
            let d = dx.hypot(dy);
            if d < 1e-6 {
                p
            } else {
                [p[0] + dx / d * margin_m, p[1] + dy / d * margin_m]
            }
        })
        .collect()
}

fn overlaps_existing(poly: &[Point2], c: Point2, existing: &[ElementEntry]) -> bool {
    let Some(b1) = bbox(poly) else {
        return false;
    };
    for e in existing {
        let ep = e.polygon();
        if ep.len() < 3 {
            continue;
        }
        let ec = centroid_of(&ep);
        if (ec[0] - c[0]).hypot(ec[1] - c[1]) < 0.45 {
            return true;
        }
        if let Some(b2) = bbox(&ep) {
            let ix = (b1.max_x.min(b2.max_x) - b1.min_x.max(b2.min_x)).max(0.0);
            let iy = (b1.max_y.min(b2.max_y) - b1.min_y.max(b2.min_y)).max(0.0);
            let inter = ix * iy;
            let a1 = (b1.width() * b1.height()).max(1e-6);
            let a2 = (b2.width() * b2.height()).max(1e-6);
            let union = a1 + a2 - inter;
            if union > 1e-6 && inter / union > 0.35 {
                return true;
            }
        }
    }
    false
}

fn dist_sq(a: Point2, b: Point2) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    dx * dx + dy * dy
}

fn now_hash(salt: u64) -> u64 {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(1);
    nanos ^ salt.wrapping_mul(0x9e37_79b9_7f4a_7c15)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pcd::{PcdDataMode, PcdHeader, PointCloud};
    use std::path::PathBuf;

    #[test]
    fn bev_analysis_and_map_diff_compile() {
        let dir = PathBuf::from("/tmp/lm-automap-unit");
        let mut garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        let mut pts = Vec::new();
        for xi in 0..160 {
            for yi in 0..120 {
                let x = xi as f32 * 0.05;
                let y = yi as f32 * 0.05;
                pts.push([x, y, 0.0]);
            }
        }
        // Obstacle cluster inside lawn around (4.0, 3.0).
        for xi in 72..88 {
            for yi in 52..68 {
                pts.push([xi as f32 * 0.05, yi as f32 * 0.05, 0.55]);
            }
        }
        let header = PcdHeader {
            version: "0.7".to_string(),
            fields: vec!["x".into(), "y".into(), "z".into()],
            sizes: vec![4, 4, 4],
            types: vec!['F', 'F', 'F'],
            counts: vec![1, 1, 1],
            width: pts.len(),
            height: 1,
            viewpoint: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            points: pts.len(),
            data_mode: PcdDataMode::Binary,
        };
        garden.global_map = Some(PointCloud {
            header: header.clone(),
            points: pts,
        });

        let analysis = build_bev_analysis(&garden, None).expect("build bev");
        assert!(analysis.outer_polygon.len() >= 3);
        assert!(!analysis.obstacles.is_empty());
        assert!(analysis.bev_png.starts_with(b"\x89PNG\r\n\x1a\n"));

        let vlm = AutoMapVlmDecision {
            zone_name: "Front Garden".to_string(),
            summary: "Flush terrace on E0, gravel border on E1".to_string(),
            edges: vec![
                VlmEdgeDecision {
                    id: "E0".to_string(),
                    edge_type: "flush_pavers".to_string(),
                    margin_m: None,
                    note: "cut flush".to_string(),
                },
                VlmEdgeDecision {
                    id: "E1".to_string(),
                    edge_type: "gravel".to_string(),
                    margin_m: None,
                    note: "avoid stone throw".to_string(),
                },
            ],
            obstacles: vec![VlmObstacleDecision {
                id: "O0".to_string(),
                classification: "flowerbed".to_string(),
                keep_nogo: Some(true),
                margin_m: Some(0.18),
                note: "keep clear".to_string(),
            }],
            preserve_existing_nogo: true,
        };

        let diff = compile_proposed_map_diff(&garden, &analysis, &vlm);
        assert_eq!(diff.zone_name, "Front Garden");
        assert_eq!(diff.kept_obstacles, 1);
        assert_eq!(diff.edge_summaries[0].margin_m, 0.0);
        assert_eq!(diff.edge_summaries[1].margin_m, 0.22);
        assert!(diff.zones.elements[0].hash_visual != 0);
        assert!(diff.zones.elements[0].extra.contains_key("edge_margins_m"));
        assert!(!diff.connect_road.roads.is_empty());
    }
}
