// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright © 2022 Adrian <adrian.eddy at gmail>

fn undistort_point(pos: vec2<f32>) -> vec2<f32> {
    // No calibration: a pinhole, so the image radius is `tan θ`
    if (params.k1.x == 0.0 && params.k1.y == 0.0 && params.k1.z == 0.0 && params.k1.w == 0.0) {
        let r = length(pos);
        if (r < 1e-12) { return pos; }
        return pos * (atan(r) / r);
    }
    let theta_d = min(max(length(pos), -3.141592653589793), 3.141592653589793); // PI

    var converged = false;
    var theta = theta_d;

    var scale = 0.0;

    if (abs(theta_d) > 1e-6) {
        theta = 0.0;
        // Where the root can be: up to the end of the lens's field when it's known
        var lo = 0.0;
        var hi = 3.14159265;
        if (params.field_limit > 0.0) { hi = min(params.field_limit, hi); }
        for (var i: i32 = 0; i < 40; i = i + 1) {
            let theta2 = theta*theta;
            let theta4 = theta2*theta2;
            let theta6 = theta4*theta2;
            let theta8 = theta6*theta2;
            let k0_theta2 = params.k1.x * theta2;
            let k1_theta4 = params.k1.y * theta4;
            let k2_theta6 = params.k1.z * theta6;
            let k3_theta8 = params.k1.w * theta8;
            // new_theta = theta - theta_fix, theta_fix = f0(theta) / f0'(theta)
            let residual = theta * (1.0 + k0_theta2 + k1_theta4 + k2_theta6 + k3_theta8) - theta_d;
            let slope = 1.0 + 3.0 * k0_theta2 + 5.0 * k1_theta4 + 7.0 * k2_theta6 + 9.0 * k3_theta8;
            let theta_fix = clamp(residual / slope, -0.9, 0.9);
            // The root is on the curve's first rise: below an angle that overshoots, or that's on a fold already
            if (residual > 0.0 || !(slope > 0.0)) { hi = min(hi, theta); } else { lo = max(lo, theta); }
            let next = theta - theta_fix;
            if (slope > 0.0 && abs(theta_fix) < 1e-6) {
                theta = next;
                converged = true;
                break;
            }
            // Next to a fold the step leaves the bracket, for another root or none: halve it instead
            theta = select(0.5 * (lo + hi), next, slope > 0.0 && next > lo && next < hi);
            if (hi - lo < 1e-6) {
                converged = abs(residual) < 1e-5;
                break;
            }
        }

        scale = theta / theta_d;
    } else {
        converged = true;
    }
    let theta_flipped = (theta_d < 0.0 && theta > 0.0) || (theta_d > 0.0 && theta < 0.0);

    // Nothing past 180 degrees is a ray the pipeline can carry: the direction is built out of sin(theta),
    // which turns over there, so an angle the Newton wandered past it comes back from behind the camera.
    // See opencv_fisheye.rs
    if (abs(theta) >= 3.14159265) { return vec2<f32>(-99999.0, -99999.0); }

    if (converged && !theta_flipped) {
        return pos * scale;
    }
    return vec2<f32>(-99999.0, -99999.0);
}

fn distort_point(x: f32, y: f32, z: f32) -> vec2<f32> {
    // No calibration: a pinhole, which has no image of a ray at or past 90°
    if (params.k1.x == 0.0 && params.k1.y == 0.0 && params.k1.z == 0.0 && params.k1.w == 0.0) {
        if (z > 1e-9) { return vec2<f32>(x, y) / z; }
        return vec2<f32>(x, y) * 1e9;
    }
    let pos = vec2<f32>(x, y);
    let r = length(pos);

    // atan2 against the ray's own z, so the angle is right past 90° too
    let theta = atan2(r, z);
    let theta2 = theta*theta;
    let theta4 = theta2*theta2;
    let theta6 = theta4*theta2;
    let theta8 = theta4*theta4;

    let theta_d = theta * (1.0 + dot(params.k1, vec4<f32>(theta2, theta4, theta6, theta8)));

    var scale: f32 = 1.0;
    if (r > 1e-12) {
        scale = theta_d / r;
    }
    return pos * scale;
}
