use libremotion_map::{
    atomic_write_json, build_bev_analysis, compile_proposed_map_diff, is_subtask_schedule_enabled,
    optimize_garden_boundaries, plan_coverage, point_in_polygon, polygon_is_simple, render_map_png,
    AutoMapVlmDecision, ElementsFile, GardenMap, PlanOptions, PointCloud, RenderOptions,
    RobotMarker,
};
use std::fs;
use std::path::PathBuf;

fn backup_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../firmware/stock/2.3.30.39/garden-backup")
}

#[test]
fn parses_real_garden_backup_and_roundtrips_zones() {
    let dir = backup_dir();
    let garden = GardenMap::load_from_data_dir(&dir).expect("load real garden backup");

    let cloud = garden.global_map.as_ref().expect("global_map.pcd loaded");
    assert_eq!(cloud.points.len(), 54_922, "expected 54,922 LiDAR points");
    assert!(garden.ground_cloud.as_ref().unwrap().points.len() > 2_000);

    let md = garden.map_data.as_ref().expect("map_data.json loaded");
    assert_eq!(md.map_num, 2);
    assert_eq!(md.trajectories.len(), 2);
    assert!(md.trajectories.iter().any(|t| t.boundary_type == "Channel"));
    assert!(md.trajectories.iter().any(|t| t.boundary_type == "AutoArea"));

    assert_eq!(garden.zones.elements.len(), 1);
    assert_eq!(garden.inner_boundary.elements.len(), 5);
    assert_eq!(garden.connect_road.roads.len(), 1);
    assert!(garden.total_lawn_area_m2() > 50.0);
    assert!(garden.charger_pose.charge_pos_0.qw > 0.9);
    assert!(garden.task_schedule.total_schedule_num >= 1);
    let sub0 = garden
        .task_schedule
        .subtasks
        .get("subtask0")
        .expect("subtask0 present in garden backup");
    // Real Nov 2 backup has validFlag=true and planSwitch=1 (deactivated in stock Mammotion).
    assert!(!is_subtask_schedule_enabled(sub0));
    let mut enabled_sub0 = sub0.clone();
    enabled_sub0["requestCoverageParam"]["planSwitch"] = serde_json::json!(0);
    assert!(is_subtask_schedule_enabled(&enabled_sub0));
    assert!(garden
        .user_system_param
        .params
        .contains_key("animal_friendly_mode"));
    assert!(garden.latest_work_report.is_some());
    assert!(!garden.latest_work_report.as_ref().unwrap().paths.is_empty());

    // Round-trip zones.json preserving all metadata fields.
    let z0 = &garden.zones.elements[0];
    let serialized = serde_json::to_string(&garden.zones).expect("serialize zones");
    let reparsed: ElementsFile = serde_json::from_str(&serialized).expect("reparse zones");
    let r0 = &reparsed.elements[0];
    assert_eq!(r0.belong_to, z0.belong_to);
    assert_eq!(r0.element_id, z0.element_id);
    assert_eq!(r0.gen_method, z0.gen_method);
    assert_eq!(r0.hash, z0.hash);
    assert_eq!(r0.hash_id, z0.hash_id);
    assert_eq!(r0.hash_visual, z0.hash_visual);
    assert_eq!(r0.id, z0.id);
    assert_eq!(r0.modified, z0.modified);
    assert_eq!(r0.points.len(), z0.points.len());
    assert_eq!(r0.points_visual.as_ref().unwrap().len(), z0.points_visual.as_ref().unwrap().len());
    assert!(r0.extra.contains_key("pose_semantics"));
}

#[test]
fn pcd_ascii_and_binary_roundtrip() {
    let cloud = PointCloud::from_file(&backup_dir().join("usr/colmap_data/host/map/ground_cloud.pcd"))
        .expect("read ground_cloud.pcd");
    let bin = cloud.to_binary_bytes();
    let parsed_bin = PointCloud::parse(&bin).expect("parse roundtrip binary pcd");
    assert_eq!(parsed_bin.points.len(), cloud.points.len());

    let mut small = cloud;
    small.points.truncate(50);
    let ascii = small.to_ascii_string();
    let parsed_ascii = PointCloud::parse(ascii.as_bytes()).expect("parse ascii pcd");
    assert_eq!(parsed_ascii.points.len(), 50);
    assert!((parsed_ascii.points[0][0] - small.points[0][0]).abs() < 1e-4);
}

#[test]
fn coverage_planner_clips_against_inner_boundaries_and_walls() {
    let garden = GardenMap::load_from_data_dir(backup_dir()).expect("load garden");
    let zone = &garden.zones.elements[0];
    let outer = zone.polygon();
    let holes = garden.zone_holes(zone.id);
    let walls = vec![vec![[-6.0, -10.0], [2.0, -10.0]]];

    let plan = plan_coverage(
        Some(zone.id),
        &outer,
        &holes,
        &walls,
        &PlanOptions {
            angle_deg: 0.0,
            spacing_m: 0.20,
            border_laps: 2,
            speed_mps: 0.4,
        },
    );

    assert!(plan.stripes.len() > 20, "expected many stripes, got {}", plan.stripes.len());
    // 2 outer perimeter laps + 2 surround laps per inner obstacle island (5 islands = 12 rings).
    assert_eq!(plan.border_paths.len(), 2 + holes.len() * 2);
    assert!(plan.total_length_m > 100.0);
    assert!(plan.estimated_minutes > 4.0);

    // No stripe midpoint should fall inside any inner obstacle polygon.
    for s in &plan.stripes {
        let mid = [(s[0][0] + s[1][0]) * 0.5, (s[0][1] + s[1][1]) * 0.5];
        for h in &holes {
            assert!(
                !point_in_polygon(mid, h),
                "stripe midpoint {:?} fell inside inner boundary hole",
                mid
            );
        }
    }
}

#[test]
fn renders_valid_png_map() {
    let garden = GardenMap::load_from_data_dir(backup_dir()).expect("load garden");
    let zone = &garden.zones.elements[0];
    let plan = plan_coverage(
        Some(zone.id),
        &zone.polygon(),
        &garden.zone_holes(zone.id),
        &[],
        &PlanOptions {
            angle_deg: 90.0,
            spacing_m: 0.25,
            border_laps: 1,
            speed_mps: 0.4,
        },
    );
    let png = render_map_png(
        &garden,
        Some(&plan),
        &[[0.0, 0.0], [1.0, 1.0], [2.0, 0.5]],
        Some(RobotMarker {
            x: 1.0,
            y: 1.0,
            yaw_rad: 0.5,
            blades_on: true,
        }),
        &RenderOptions {
            width: 800,
            height: 800,
            show_lidar: true,
            show_history: true,
            padding_m: 1.5,
        },
    );

    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"), "PNG signature missing");
    assert!(png.len() > 15_000, "rendered PNG unexpectedly small: {} bytes", png.len());
}

#[test]
fn atomic_write_creates_backup_and_bundle_roundtrips() {
    let tmp = std::env::temp_dir().join(format!("libremotion_map_test_{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp);
    let nav = tmp.join("usr/config/nav");
    let target = nav.join("elements/test.json");
    let backups = tmp.join(".libremotion-backups");

    atomic_write_json(&backups, &nav, &target, &serde_json::json!({"v": 1})).unwrap();
    atomic_write_json(&backups, &nav, &target, &serde_json::json!({"v": 2})).unwrap();

    let backup_entries: Vec<_> = fs::read_dir(&backups).unwrap().collect();
    assert!(!backup_entries.is_empty(), "expected backup snapshot directory");

    let garden = GardenMap::load_from_data_dir(backup_dir()).expect("load garden");
    let bundle = garden.export_bundle().expect("export bundle");
    assert!(bundle.files.contains_key("elements/zones.json"));
    assert!(bundle.files.contains_key("task_schedule.json"));

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn global_map_pcd_aligns_with_zones_in_w_body() {
    use std::collections::HashSet;

    let garden = GardenMap::load_from_data_dir(backup_dir()).expect("load garden");
    let cloud = garden.global_map.as_ref().expect("global_map.pcd loaded");
    let zone_poly = garden.zones.elements[0].polygon();
    assert!(!zone_poly.is_empty());

    let cells: HashSet<(i32, i32)> = cloud
        .points
        .iter()
        .filter(|p| p[2] >= -1.0 && p[2] <= 2.0)
        .map(|p| ((p[0] * 2.0).round() as i32, (p[1] * 2.0).round() as i32))
        .collect();

    let hits = zone_poly
        .iter()
        .filter(|v| {
            let cx = (v[0] * 2.0).round() as i32;
            let cy = (v[1] * 2.0).round() as i32;
            (-1..=1).any(|dx| (-1..=1).any(|dy| cells.contains(&(cx + dx, cy + dy))))
        })
        .count();
    let ratio = (hits as f64) / (zone_poly.len() as f64);
    assert!(
        ratio >= 0.99,
        "expected >= 99% zone boundary overlap with W_body global_map.pcd, got {:.1}% ({hits}/{})",
        ratio * 100.0,
        zone_poly.len()
    );
}

#[test]
fn optimizes_real_garden_boundaries_and_plans_zero_violation_coverage() {
    let garden = GardenMap::load_from_data_dir(backup_dir()).expect("load garden");
    let opt = optimize_garden_boundaries(&garden).expect("optimize garden boundaries");
    assert_eq!(opt.metrics.len(), 1);
    let m = &opt.metrics[0];
    eprintln!("OPT METRICS: {:?}", m);
    assert_eq!(m.vertices_before, 832);
    assert!(
        m.vertices_after < 140,
        "expected < 140 vertices, got {}",
        m.vertices_after
    );
    assert!(
        m.total_abs_turn_after_deg < m.total_abs_turn_before_deg * 0.30,
        "expected >70% turn reduction: before={} after={}",
        m.total_abs_turn_before_deg,
        m.total_abs_turn_after_deg
    );
    assert!(m.simple_after, "optimized polygon must remain simple");

    let z_opt = &opt.zones.elements[0];
    assert!(polygon_is_simple(&z_opt.polygon()));
    assert!(!z_opt.extra.contains_key("pose_semantics"));

    let holes = garden.zone_holes(z_opt.id);
    let outer = z_opt.polygon();
    let plan = plan_coverage(
        Some(z_opt.id),
        &outer,
        &holes,
        &[],
        &PlanOptions {
            angle_deg: 90.0,
            spacing_m: 0.12,
            border_laps: 2,
            speed_mps: 0.4,
        },
    );
    eprintln!(
        "PLAN AFTER OPT: stripes={} exec_pts={} total_m={:.1} est_min={:.1}",
        plan.stripes.len(),
        plan.execution_path.len(),
        plan.total_length_m,
        plan.estimated_minutes
    );
    assert!(
        plan.total_length_m < 2800.0,
        "expected < 2800 m total path, got {:.1} m",
        plan.total_length_m
    );

    // Every consecutive execution_path segment must stay inside outer and outside every hole.
    let mut hole_violations = 0usize;
    let mut out_violations = 0usize;
    for pair in plan.execution_path.windows(2) {
        let a = pair[0];
        let b = pair[1];
        let l = (b[0] - a[0]).hypot(b[1] - a[1]);
        if l <= 0.05 {
            continue;
        }
        let steps = (l / 0.08).ceil().max(3.0) as usize;
        let mut hit_h = false;
        let mut hit_o = false;
        for s in 1..steps {
            let t = s as f64 / steps as f64;
            let pt = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            if !point_in_polygon(pt, &outer) {
                hit_o = true;
            }
            if holes.iter().any(|h| point_in_polygon(pt, h)) {
                hit_h = true;
            }
        }
        if hit_h {
            hole_violations += 1;
            eprintln!("HOLE VIOLATION: a={:?} b={:?} l={:.3}", a, b, l);
        }
        if hit_o {
            out_violations += 1;
            eprintln!("OUT VIOLATION: a={:?} b={:?} l={:.3}", a, b, l);
        }
    }
    assert_eq!(hole_violations, 0, "found {} hole crossings", hole_violations);
    assert_eq!(out_violations, 0, "found {} out-of-bounds crossings", out_violations);

    // Verify BEV analysis uses macro-edges without 24-vertex truncation and preserves user perimeter.
    let bev = build_bev_analysis(&garden, None).expect("build bev");
    assert!(bev.outer_polygon.len() > 24, "expected full concave contour > 24 verts, got {}", bev.outer_polygon.len());
    assert!(bev.edges.len() <= 28, "expected <= 28 macro-edges, got {}", bev.edges.len());
    let diff = compile_proposed_map_diff(&garden, &bev, &AutoMapVlmDecision::default());
    assert!(!diff.zones.elements[0].extra.contains_key("edge_margins_m"));
    assert!(diff.zones.elements[0].extra.contains_key("recommended_edge_margins_m"));
}
