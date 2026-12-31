use collision2d::geo::{distance, CubicBezier, Intersect, Line, LineSegment, Ray, P2, V2};

// x(t) = 6t - 3, y(t) = 2 - x(t)^2 / 3
fn arch() -> CubicBezier {
    CubicBezier {
        points: [
            P2::new(-3., -1.),
            P2::new(-1., 3.),
            P2::new(1., 3.),
            P2::new(3., -1.),
        ],
    }
}

fn check(point: P2, x: f64, y: f64) {
    assert!(distance(&point, &P2::new(x, y)) < 1e-9, "{:?}", point);
}

#[test]
fn line_hits_on_either_side_of_its_origin() {
    for dy in [-1., 1.] {
        let line = Line::new(P2::new(1.5, 5.), V2::new(0., dy));
        check(arch().intersect(&line).unwrap().0, 1.5, 1.25);
    }
}

#[test]
fn moving_the_origin_along_the_line_does_not_change_the_crossings() {
    let dir = V2::new(-1., 0.);
    for x in [5., 1e8, 1e15] {
        let origin = P2::new(x, 1.);
        let crossing = Line::new(origin, dir);
        let ray = Ray::from_origin(origin, dir);
        check(arch().intersect(&crossing).unwrap().0, 3_f64.sqrt(), 1.);
        check(arch().intersect(&ray).unwrap().0, 3_f64.sqrt(), 1.);
        let above = Line::new(P2::new(x, 2.000001), dir);
        assert!(arch().intersect(&above).is_none());
    }
}

#[test]
fn ray_returns_only_the_nearest_forward_hit() {
    let origin = P2::new(5., 1.25);
    let left = Ray::from_origin(origin, V2::new(-1., 0.));
    let right = Ray::from_origin(origin, V2::new(1., 0.));
    check(left.intersect(&arch()).unwrap().0, 1.5, 1.25);
    assert!(right.intersect(&arch()).is_none());
}

#[test]
fn segment_clips_to_both_endpoints_in_either_direction() {
    let a = P2::new(-5., 1.25);
    let b = P2::new(5., 1.25);
    for segment in [LineSegment::from_ab(a, b), LineSegment::from_ab(b, a)] {
        let mut hits = arch().intersect(&segment).unwrap();
        hits.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
        assert_eq!(hits.len(), 2);
        check(hits[0].0, -1.5, 1.25);
        check(hits[1].0, 1.5, 1.25);
    }
    let short = LineSegment::from_ab(P2::new(-0.2, 1.25), P2::new(0.2, 1.25));
    assert!(arch().intersect(&short).is_none());
}

#[test]
fn tangent_at_segment_endpoint_is_returned_once() {
    let segment = LineSegment::from_ab(P2::new(-2., 2.), P2::new(0., 2.));
    let hits = arch().intersect(&segment).unwrap();
    assert_eq!(hits.len(), 1);
    check(hits[0].0, 0., 2.);
}

#[test]
fn nearly_quadratic_projection_keeps_the_intersection() {
    let mut curve = arch();
    curve.points[3].x += 1.;
    let expected = P2::new(0.125, 2.);
    let direction = V2::new(1., 1e-10);
    let segment = LineSegment::from_ab(expected - direction, expected + direction);
    let hits = curve.intersect(&segment).unwrap();
    assert!(hits.iter().any(|(p, _)| distance(p, &expected) < 1e-8));
}

#[test]
fn cubic_crossing_keeps_all_three_hits() {
    let curve = CubicBezier {
        points: [
            P2::new(0., -3.),
            P2::new(1., 13. / 3.),
            P2::new(2., -13. / 3.),
            P2::new(3., 3.),
        ],
    };
    let segment = LineSegment::from_ab(P2::new(0., 0.), P2::new(3., 0.));
    let mut hits = curve.intersect(&segment).unwrap();
    hits.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
    assert_eq!(hits.len(), 3);
    check(hits[0].0, 0.75, 0.);
    check(hits[1].0, 1.5, 0.);
    check(hits[2].0, 2.25, 0.);
}
