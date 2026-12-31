use std::fmt;
use std::fs;
use std::io::Write;
use std::path::Path;

#[derive(Debug, Clone)]
pub struct PcdHeader {
    pub version: String,
    pub fields: Vec<String>,
    pub sizes: Vec<usize>,
    pub types: Vec<char>,
    pub counts: Vec<usize>,
    pub width: usize,
    pub height: usize,
    pub viewpoint: [f64; 7],
    pub points: usize,
    pub data_mode: PcdDataMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PcdDataMode {
    Ascii,
    Binary,
}

#[derive(Debug, Clone)]
pub struct PointCloud {
    pub header: PcdHeader,
    pub points: Vec<[f32; 3]>,
}

#[derive(Debug)]
pub struct PcdError(pub String);

impl fmt::Display for PcdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for PcdError {}

impl PointCloud {
    pub fn from_file(path: &Path) -> Result<Self, PcdError> {
        let bytes = fs::read(path)
            .map_err(|e| PcdError(format!("failed to read {}: {}", path.display(), e)))?;
        Self::parse(&bytes)
    }

    pub fn parse(bytes: &[u8]) -> Result<Self, PcdError> {
        let mut offset = 0usize;
        let mut version = String::from("0.7");
        let mut fields: Vec<String> = Vec::new();
        let mut sizes: Vec<usize> = Vec::new();
        let mut types: Vec<char> = Vec::new();
        let mut counts: Vec<usize> = Vec::new();
        let mut width: usize = 0;
        let mut height: usize = 1;
        let mut viewpoint = [0.0f64, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
        let mut num_points: Option<usize> = None;
        let mut data_mode = None;

        while offset < bytes.len() {
            let line_end = bytes[offset..]
                .iter()
                .position(|&b| b == b'\n')
                .map(|p| offset + p)
                .unwrap_or(bytes.len());
            let line_bytes = &bytes[offset..line_end];
            offset = (line_end + 1).min(bytes.len());

            let line = std::str::from_utf8(line_bytes)
                .map_err(|e| PcdError(format!("invalid utf8 in PCD header: {}", e)))?
                .trim_end_matches('\r')
                .trim();

            if line.is_empty() || line.starts_with('#') {
                continue;
            }

            let mut parts = line.split_whitespace();
            let key = match parts.next() {
                Some(k) => k,
                None => continue,
            };

            match key {
                "VERSION" => {
                    if let Some(v) = parts.next() {
                        version = v.to_string();
                    }
                }
                "FIELDS" => {
                    fields = parts.map(|s| s.to_string()).collect();
                }
                "SIZE" => {
                    sizes = parts
                        .map(|s| {
                            s.parse::<usize>()
                                .map_err(|e| PcdError(format!("bad SIZE {}: {}", s, e)))
                        })
                        .collect::<Result<_, _>>()?;
                }
                "TYPE" => {
                    types = parts
                        .map(|s| {
                            s.chars()
                                .next()
                                .ok_or_else(|| PcdError("empty TYPE token".to_string()))
                        })
                        .collect::<Result<_, _>>()?;
                }
                "COUNT" => {
                    counts = parts
                        .map(|s| {
                            s.parse::<usize>()
                                .map_err(|e| PcdError(format!("bad COUNT {}: {}", s, e)))
                        })
                        .collect::<Result<_, _>>()?;
                }
                "WIDTH" => {
                    if let Some(v) = parts.next() {
                        width = v
                            .parse::<usize>()
                            .map_err(|e| PcdError(format!("bad WIDTH {}: {}", v, e)))?;
                    }
                }
                "HEIGHT" => {
                    if let Some(v) = parts.next() {
                        height = v
                            .parse::<usize>()
                            .map_err(|e| PcdError(format!("bad HEIGHT {}: {}", v, e)))?;
                    }
                }
                "VIEWPOINT" => {
                    for (idx, val) in parts.take(7).enumerate() {
                        viewpoint[idx] = val
                            .parse::<f64>()
                            .map_err(|e| PcdError(format!("bad VIEWPOINT {}: {}", val, e)))?;
                    }
                }
                "POINTS" => {
                    if let Some(v) = parts.next() {
                        num_points = Some(
                            v.parse::<usize>()
                                .map_err(|e| PcdError(format!("bad POINTS {}: {}", v, e)))?,
                        );
                    }
                }
                "DATA" => {
                    let mode = parts.next().unwrap_or("");
                    data_mode = Some(match mode {
                        "ascii" => PcdDataMode::Ascii,
                        "binary" => PcdDataMode::Binary,
                        other => {
                            return Err(PcdError(format!("unsupported PCD DATA mode: {}", other)));
                        }
                    });
                    break;
                }
                _ => {}
            }
        }

        let data_mode =
            data_mode.ok_or_else(|| PcdError("missing DATA header line in PCD".to_string()))?;
        if fields.is_empty() {
            return Err(PcdError("missing FIELDS header in PCD".to_string()));
        }
        if counts.is_empty() {
            counts = vec![1; fields.len()];
        }
        if sizes.len() != fields.len() || types.len() != fields.len() || counts.len() != fields.len()
        {
            return Err(PcdError(
                "FIELDS, SIZE, TYPE, and COUNT length mismatch in PCD".to_string(),
            ));
        }

        let total_points = num_points.unwrap_or_else(|| width.saturating_mul(height));

        let x_idx = fields
            .iter()
            .position(|f| f == "x")
            .ok_or_else(|| PcdError("PCD missing 'x' field".to_string()))?;
        let y_idx = fields
            .iter()
            .position(|f| f == "y")
            .ok_or_else(|| PcdError("PCD missing 'y' field".to_string()))?;
        let z_idx = fields.iter().position(|f| f == "z");

        let mut field_offsets = Vec::with_capacity(fields.len());
        let mut stride = 0usize;
        for i in 0..fields.len() {
            field_offsets.push(stride);
            stride = stride
                .checked_add(sizes[i].saturating_mul(counts[i]))
                .ok_or_else(|| PcdError("PCD stride overflow".to_string()))?;
        }

        let mut points = Vec::with_capacity(total_points.min(200_000));
        let data = &bytes[offset..];

        match data_mode {
            PcdDataMode::Binary => {
                let needed = stride
                    .checked_mul(total_points)
                    .ok_or_else(|| PcdError("PCD binary size overflow".to_string()))?;
                if data.len() < needed {
                    return Err(PcdError(format!(
                        "truncated binary PCD: need {} bytes, got {}",
                        needed,
                        data.len()
                    )));
                }
                for i in 0..total_points {
                    let row = &data[i * stride..(i + 1) * stride];
                    let x = read_scalar_f32(row, field_offsets[x_idx], sizes[x_idx], types[x_idx])?;
                    let y = read_scalar_f32(row, field_offsets[y_idx], sizes[y_idx], types[y_idx])?;
                    let z = if let Some(zi) = z_idx {
                        read_scalar_f32(row, field_offsets[zi], sizes[zi], types[zi])?
                    } else {
                        0.0
                    };
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        points.push([x, y, z]);
                    }
                }
            }
            PcdDataMode::Ascii => {
                let text = std::str::from_utf8(data)
                    .map_err(|e| PcdError(format!("invalid utf8 in ASCII PCD body: {}", e)))?;
                let mut col_offsets = Vec::with_capacity(fields.len());
                let mut col = 0usize;
                for &c in &counts {
                    col_offsets.push(col);
                    col += c;
                }
                for line in text.lines() {
                    let line = line.trim();
                    if line.is_empty() || line.starts_with('#') {
                        continue;
                    }
                    let cols: Vec<&str> = line.split_whitespace().collect();
                    if cols.len() <= col_offsets[x_idx].max(col_offsets[y_idx]) {
                        continue;
                    }
                    let x = cols[col_offsets[x_idx]]
                        .parse::<f32>()
                        .map_err(|e| PcdError(format!("bad ascii x value: {}", e)))?;
                    let y = cols[col_offsets[y_idx]]
                        .parse::<f32>()
                        .map_err(|e| PcdError(format!("bad ascii y value: {}", e)))?;
                    let z = if let Some(zi) = z_idx {
                        if let Some(s) = cols.get(col_offsets[zi]) {
                            s.parse::<f32>()
                                .map_err(|e| PcdError(format!("bad ascii z value: {}", e)))?
                        } else {
                            0.0
                        }
                    } else {
                        0.0
                    };
                    if x.is_finite() && y.is_finite() && z.is_finite() {
                        points.push([x, y, z]);
                    }
                }
            }
        }

        Ok(Self {
            header: PcdHeader {
                version,
                fields,
                sizes,
                types,
                counts,
                width,
                height,
                viewpoint,
                points: total_points,
                data_mode,
            },
            points,
        })
    }

    pub fn to_binary_bytes(&self) -> Vec<u8> {
        let n = self.points.len();
        let header = format!(
            "# .PCD v0.7 - Point Cloud Data file format\n\
             VERSION 0.7\n\
             FIELDS x y z\n\
             SIZE 4 4 4\n\
             TYPE F F F\n\
             COUNT 1 1 1\n\
             WIDTH {}\n\
             HEIGHT 1\n\
             VIEWPOINT 0 0 0 1 0 0 0\n\
             POINTS {}\n\
             DATA binary\n",
            n, n
        );
        let mut out = Vec::with_capacity(header.len() + n * 12);
        out.extend_from_slice(header.as_bytes());
        for p in &self.points {
            out.extend_from_slice(&p[0].to_le_bytes());
            out.extend_from_slice(&p[1].to_le_bytes());
            out.extend_from_slice(&p[2].to_le_bytes());
        }
        out
    }

    pub fn to_ascii_string(&self) -> String {
        let n = self.points.len();
        let mut out = format!(
            "# .PCD v0.7 - Point Cloud Data file format\n\
             VERSION 0.7\n\
             FIELDS x y z\n\
             SIZE 4 4 4\n\
             TYPE F F F\n\
             COUNT 1 1 1\n\
             WIDTH {}\n\
             HEIGHT 1\n\
             VIEWPOINT 0 0 0 1 0 0 0\n\
             POINTS {}\n\
             DATA ascii\n",
            n, n
        );
        for p in &self.points {
            out.push_str(&format!("{:.6} {:.6} {:.6}\n", p[0], p[1], p[2]));
        }
        out
    }

    pub fn write_binary(&self, path: &Path) -> Result<(), PcdError> {
        let mut f = fs::File::create(path)
            .map_err(|e| PcdError(format!("failed to create {}: {}", path.display(), e)))?;
        f.write_all(&self.to_binary_bytes())
            .map_err(|e| PcdError(format!("failed to write {}: {}", path.display(), e)))
    }

    /// Downsample uniformly up to `max_points`, returning flat `[x0, y0, z0, ...]`.
    pub fn decimated_flat(&self, max_points: usize) -> Vec<f32> {
        let n = self.points.len();
        if n == 0 || max_points == 0 {
            return Vec::new();
        }
        if n <= max_points {
            let mut out = Vec::with_capacity(n * 3);
            for p in &self.points {
                out.extend_from_slice(p);
            }
            return out;
        }
        let mut out = Vec::with_capacity(max_points * 3);
        let step = (n as f64) / (max_points as f64);
        for i in 0..max_points {
            let idx = ((i as f64) * step).floor() as usize;
            let p = self.points[idx.min(n - 1)];
            out.extend_from_slice(&p);
        }
        out
    }

    pub fn bounds(&self) -> ([f32; 3], [f32; 3]) {
        if self.points.is_empty() {
            return ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]);
        }
        let mut min_p = self.points[0];
        let mut max_p = self.points[0];
        for p in &self.points[1..] {
            for k in 0..3 {
                if p[k] < min_p[k] {
                    min_p[k] = p[k];
                }
                if p[k] > max_p[k] {
                    max_p[k] = p[k];
                }
            }
        }
        (min_p, max_p)
    }

    /// Transform a stock Mammotion `mower_lidar_mapping` PCD from initial-IMU RFU world frame
    /// (`W_imu`) into rear-axle ROS FLU navigation world frame (`W_body`) using the verified
    /// `MN260` (YUKA mini 2) `Options::T_imu_to_body` extrinsic.
    pub fn transform_mn260_w_imu_to_w_body(&mut self) {
        for p in &mut self.points {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let z = p[2] as f64;
            p[0] = (y + 0.39251) as f32;
            p[1] = (-x + 0.01203) as f32;
            p[2] = (z + 0.13445) as f32;
        }
    }
}

fn read_scalar_f32(row: &[u8], offset: usize, size: usize, ty: char) -> Result<f32, PcdError> {
    let slice = row
        .get(offset..offset + size)
        .ok_or_else(|| PcdError("field offset out of bounds in binary PCD".to_string()))?;
    match (ty, size) {
        ('F', 4) => Ok(f32::from_le_bytes(slice.try_into().unwrap())),
        ('F', 8) => Ok(f64::from_le_bytes(slice.try_into().unwrap()) as f32),
        ('I', 1) => Ok(slice[0] as i8 as f32),
        ('I', 2) => Ok(i16::from_le_bytes(slice.try_into().unwrap()) as f32),
        ('I', 4) => Ok(i32::from_le_bytes(slice.try_into().unwrap()) as f32),
        ('U', 1) => Ok(slice[0] as f32),
        ('U', 2) => Ok(u16::from_le_bytes(slice.try_into().unwrap()) as f32),
        ('U', 4) => Ok(u32::from_le_bytes(slice.try_into().unwrap()) as f32),
        _ => Err(PcdError(format!(
            "unsupported PCD field type={} size={}",
            ty, size
        ))),
    }
}
