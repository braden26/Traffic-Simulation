use traffic_sim::car_following::{acc, ballistic, Idm};
fn main() {
    for &(t, a, c, s0) in &[(1.2, 1.2, 0.99, 2.0), (1.2, 1.2, 0.0, 2.0), (1.0, 1.5, 0.99, 2.0), (1.0, 2.0, 0.99, 1.5)] {
        let p = Idm { t_gap: t, s0, a, b: 2.0, delta: 4.0, coolness: c, b_max: 9.0 };
        let n = 20;
        let l = 4.5;
        let v0 = 13.9;
        let mut x: Vec<f64> = (0..n).map(|i| -(i as f64) * (l + s0)).collect();
        let mut v = vec![0.0; n];
        let mut acc_prev = vec![0.0; n];
        let mut cross = vec![f64::NAN; n];
        let dt = 0.25;
        let mut time = 0.0;
        for _ in 0..800 {
            let mut aa = vec![0.0; n];
            for i in 0..n {
                aa[i] = if i == 0 {
                    acc(&p, v[i], v0, f64::INFINITY, 0.0, 0.0)
                } else {
                    acc(&p, v[i], v0, x[i - 1] - l - x[i], v[i - 1], acc_prev[i - 1])
                };
            }
            for i in 0..n {
                let st = ballistic(v[i], aa[i], dt);
                let old = x[i];
                x[i] += st.ds;
                v[i] = st.v;
                if old < 0.5 && x[i] >= 0.5 && cross[i].is_nan() {
                    cross[i] = time + dt;
                }
            }
            acc_prev = aa;
            time += dt;
        }
        let h: Vec<f64> = cross.windows(2).skip(3).map(|w| w[1] - w[0]).collect();
        let m = h.iter().sum::<f64>() / h.len() as f64;
        println!("T {t} a {a} c {c} s0 {s0}: mean headway veh 5-20: {m:.2} s -> {:.0} veh/h", 3600.0 / m);
    }
}
