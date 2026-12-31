use super::*;

#[derive(Copy, Clone, PartialEq, Debug, Serialize, Deserialize)]
pub struct CubicBezier {
    pub points: [P2; 4],
}

impl CubicBezier {
    pub fn new_sample() -> Self {
        CubicBezier {
            points: [
                P2::new(0., -1.),
                P2::new(0., 0.),
                P2::new(1., 0.),
                P2::new(1., 1.),
            ],
        }
    }

    pub fn new_sample2() -> Self {
        CubicBezier {
            points: [
                P2::new(0., 0.5),
                P2::new(0.7, 0.),
                P2::new(0.3, 1.),
                P2::new(1., 0.3),
            ],
        }
    }

    // Measure signed distances in world units along the supporting line.
    fn line_hits(
        &self,
        origin: P2,
        direction: U2,
        min: Float,
        max: Float,
    ) -> impl Iterator<Item = (Float, Float, P2)> + '_ {
        let normal = V2::new(-direction.y, direction.x);
        let heights = self.points.map(|p| (p - origin).dot(&normal));
        // A large coordinate along the line should not inflate the tolerance
        // perpendicular to it (e.g. a distant origin on a horizontal line).
        let tolerance = |axis: &V2| {
            let weights = axis.abs();
            let scale = self
                .points
                .iter()
                .chain([&origin])
                .map(|p| p.coords.abs().dot(&weights))
                .fold(0., Float::max);
            64. * Float::EPSILON * scale
        };
        let clip_tol = tolerance(&direction);

        line_parameters(heights, tolerance(&normal))
            .into_iter()
            .filter_map(move |t| {
                // Reconstructing the point as origin + r * direction can lose
                // precision when the line starts far away from the curve.
                let point = self.eval_at_t(t);
                let r = (point - origin).dot(&direction);
                (min - clip_tol <= r && r <= max + clip_tol).then_some((r, t, point))
            })
    }

    pub fn normal_at_t(&self, t: Float) -> Normal {
        let t2 = t.powi(2);
        let tt2 = t - t2;
        let ot2 = (1. - t).powi(2);
        let p012: P2 =
            t2 * self.points[2] + 2. * tt2 * self.points[1].coords + ot2 * self.points[0].coords;
        let p123: P2 =
            t2 * self.points[3] + 2. * tt2 * self.points[2].coords + ot2 * self.points[1].coords;
        let tangent = p123 - p012;
        U2::new_normalize(V2::new(-tangent.y, tangent.x))
    }

    pub fn eval_at_t(&self, t: Float) -> P2 {
        (1. - t).powi(3) * self.points[0]
            + 3. * (1. - t).powi(2) * t * self.points[1].coords
            + 3. * (1. - t) * t.powi(2) * self.points[2].coords
            + t.powi(3) * self.points[3].coords
    }
}

// Find the isolated zeros of the signed distance to the line on [0, 1].
// Split at extrema so each interval is monotone. Normalizing to a monic
// cubic is unstable when the direction makes the leading coefficient tiny.
fn line_parameters([y0, y1, y2, y3]: [Float; 4], tol: Float) -> Vec<Float> {
    let a = y3 - y0 + 3. * (y1 - y2);
    let b = 3. * (y0 - 2. * y1 + y2);
    let c = 3. * (y1 - y0);
    let height = |t: Float| ((a * t + b) * t + c) * t + y0;

    let mut cuts = vec![0., 1.];
    if a.abs() > tol {
        // Solve 3at² + 2bt + c = 0 without cancellation for either root.
        let discriminant = b * b - 3. * a * c;
        if discriminant > 0. {
            let q = -b - discriminant.sqrt().copysign(b);
            cuts.extend([q / (3. * a), c / q]);
        }
    } else if b.abs() > tol {
        cuts.push(-c / (2. * b));
    } else if c.abs() <= tol {
        return vec![]; // Parallel or coincident.
    }
    cuts.retain(|t| (0.0..=1.0).contains(t));
    cuts.sort_by(Float::total_cmp);
    cuts.dedup();

    let mut roots = Vec::new();
    for pair in cuts.windows(2) {
        let (mut lo, mut hi) = (pair[0], pair[1]);
        let (left, right) = (height(lo), height(hi));
        if left.abs() <= tol {
            roots.push(lo); // Include a tangent only once.
        } else if right.abs() > tol && left.signum() != right.signum() {
            for _ in 0..Float::MANTISSA_DIGITS {
                let mid = (lo + hi) * 0.5;
                if height(mid).is_sign_negative() == left.is_sign_negative() {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            roots.push((lo + hi) * 0.5);
        }
    }
    if y3.abs() <= tol {
        roots.push(1.);
    }
    roots
}

impl HasOrigin for CubicBezier {
    fn get_origin(&self) -> P2 {
        (self.points[1] + self.points[2].coords) * 0.5
    }
    fn set_origin(&mut self, origin: P2) {
        let diff: V2 = (origin - self.get_origin().coords).coords;
        for p in self.points.iter_mut() {
            *p += diff;
        }
    }
}

impl HasDirection for CubicBezier {
    fn get_direction(&self) -> U2 {
        Unit::new_normalize(self.points[2] - self.points[1])
    }
    fn set_direction(&mut self, direction: U2) {
        let o = self.get_origin();
        let rotation = Rot2::rotation_between(&self.get_direction(), &direction);
        for i in 0..4 {
            self.points[i] = o + rotation * (self.points[i] - o);
        }
    }
}

impl HasAabb for CubicBezier {
    fn get_aabb(&self) -> Aabb {
        Aabb::from_points(&self.points)
    }
}

impl Scale for CubicBezier {
    fn scale(&mut self, scale_x: Float, scale_y: Float) {
        let o = self.get_origin();
        for p in self.points.iter_mut() {
            p.scale(scale_x, scale_y);
        }
        self.set_origin(o);
    }

    fn scale_position(&mut self, scale_x: Float, scale_y: Float) {
        let mut o = self.get_origin();
        o.scale(scale_x, scale_y);
        self.set_origin(o);
    }
}

impl Mirror for CubicBezier {
    fn mirror_x(&self) -> Self {
        let mut points = self.points;
        // As in LineSegment we just exchange the x coordinate for points[1] and points[2]
        points[1].x = self.points[2].x;
        points[2].x = self.points[1].x;
        let origin = self.get_origin();
        points[0].x = 2. * origin.x - points[0].x;
        points[3].x = 2. * origin.x - points[3].x;
        CubicBezier { points }
    }

    fn mirror_y(&self) -> Self {
        let mut points = self.points;
        // As in LineSegment we just exchange the y coordinate for points[1] and points[2]
        points[1].y = self.points[2].y;
        points[2].y = self.points[1].y;
        let origin = self.get_origin();
        points[0].y = 2. * origin.y - points[0].y;
        points[3].y = 2. * origin.y - points[3].y;
        CubicBezier { points }
    }
}

impl Intersect<Ray> for CubicBezier {
    type Intersection = Reflection;
    fn intersect(&self, ray: &Ray) -> Option<Self::Intersection> {
        self.line_hits(ray.get_origin(), ray.get_direction(), 0., Float::INFINITY)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, t, point)| (point, self.normal_at_t(t)))
    }
}

impl Intersect<LineSegment> for CubicBezier {
    type Intersection = Vec<Reflection>;
    fn intersect(&self, ls: &LineSegment) -> Option<Self::Intersection> {
        let length = ls.length();
        let intersections: Vec<_> = self
            .line_hits(ls.get_a(), ls.get_direction(), 0., length)
            .map(|(_, t, point)| (point, self.normal_at_t(t)))
            .collect();
        if intersections.is_empty() {
            return None;
        }
        Some(intersections)
    }
}

impl Intersect<Line> for CubicBezier {
    type Intersection = Reflection;
    fn intersect(&self, line: &Line) -> Option<Self::Intersection> {
        self.line_hits(
            line.get_origin(),
            line.get_direction(),
            Float::NEG_INFINITY,
            Float::INFINITY,
        )
        .min_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
        .map(|(_, t, point)| (point, self.normal_at_t(t)))
    }
}

impl Intersect<Rect> for CubicBezier {
    type Intersection = Vec<P2>;
    fn intersect(&self, other: &Rect) -> Option<Self::Intersection> {
        let mut res = Vec::new();
        for ls in other.line_segments() {
            if let Some(intersections) = self.intersect(&ls) {
                for (point, _normal) in intersections {
                    res.push(point);
                }
            }
        }
        if res.is_empty() {
            return None;
        }
        Some(res)
    }
}

impl Intersect<Aabb> for CubicBezier {
    type Intersection = Vec<P2>;
    fn intersect(&self, other: &Aabb) -> Option<Self::Intersection> {
        self.intersect(&other.to_rect())
    }
}
