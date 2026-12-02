use nalgebra::{Matrix2, Matrix2x4, Matrix4, Vector2, Vector4};

#[derive(Debug, Clone)]
pub struct KalmanConfig {
    pub measurement_std: f64,
    pub accel_std: f64,
    pub initial_speed_std: f64,
}

impl Default for KalmanConfig {
    fn default() -> Self {
        Self {
            measurement_std: 0.05,
            accel_std: 1.0,
            initial_speed_std: 3.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Kalman {
    pub x: Vector4<f64>,
    pub p: Matrix4<f64>,
    config: KalmanConfig,
}

fn h() -> Matrix2x4<f64> {
    Matrix2x4::new(
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
    )
}

impl Kalman {
    // Start a track from the first radar reading of a person.
    pub fn new(config: KalmanConfig, zx: f64, zy: f64) -> Self {

        assert!(config.measurement_std > 0.0, "measurement_std must be > 0");
        
        let position_variance = config.measurement_std.powi(2);
        let velocity_variance = config.initial_speed_std.powi(2);

        Self {
            x: Vector4::new(zx, zy, 0.0, 0.0),
            p: Matrix4::from_diagonal(&Vector4::new(position_variance, position_variance, velocity_variance, velocity_variance)),
            config, 
        }
    }

    pub fn predict(&mut self, dt: f64) {
        let f = Matrix4::new(
            1.0, 0.0, dt, 0.0, 
            0.0, 1.0, 0.0, dt,
            0.0, 0.0, 1.0, 0.0, 
            0.0, 0.0, 0.0, 1.0,
        );

        let a_var = self.config.accel_std.powi(2);
        let q_pos = dt.powi(4) / 4.0 * a_var;
        let q_vel = dt.powi(2) * a_var;
        let q_link = dt.powi(3) / 2.0 * a_var;
        let q = Matrix4::new(
            q_pos, 0.0, q_link, 0.0, 
            0.0, q_pos, 0.0, q_link, 
            q_link, 0.0, q_vel, 0.0, 
            0.0, q_link, 0.0, q_vel,
        );

        self.x = f * self.x;
        self.p = f * self.p * f.transpose() + q;
    }

    // correct the estimates with a radar reading
    pub fn update(&mut self, zx: f64, zy: f64) {
        let h = h();
        let z = Vector2::new(zx, zy);
        let r = Matrix2::identity() * self.config.measurement_std.powi(2);
        let innovation = z - h * self.x;
        let s = h * self.p * h.transpose() + r;
        let s_inv = s
            .try_inverse()
            .expect("S is invertible because measurement_std > 0");
        let k = self.p * h.transpose() * s_inv; //Kalman gain

        self.x += k * innovation;
        self.p = (Matrix4::identity() - k * h) * self.p;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predict_moves_position_by_velocity_times_time() {
        let mut kf = Kalman::new(KalmanConfig::default(), 1.0, 4.0);
        kf.x = Vector4::new(1.0, 4.0, 0.5, -1.0);
        kf.predict(2.0);
        assert_eq!(kf.x, Vector4::new(2.0, 2.0, 0.5, -1.0));
    }

    #[test]
    fn predicting_without_readings_grows_uncertainty() {
        let mut kf = Kalman::new(KalmanConfig::default(), 0.0, 3.0);
        let mut last = kf.p[(0, 0)];
        for _ in 0..10 {
            kf.predict(0.1);
            assert!(kf.p[(0, 0)] > last);
            last = kf.p[(0, 0)];
        }
    }

    #[test]
    fn update_moves_toward_the_reading_and_shrinks_uncertainty() {
        let mut kf = Kalman::new(KalmanConfig::default(), 0.0, 3.0);
        kf.predict(0.1);
        let var_before = kf.p[(0, 0)];
        kf.update(0.2, 3.0);
        assert!(kf.x[0] > 0.0 && kf.x[0] < 0.2);
        assert!(kf.p[(0, 0)] < var_before);
    }

    #[test]
    fn learns_velocity_from_position_readings_alone() {
        let (vx, vy) = (0.5, -1.0);
        let mut kf = Kalman::new(KalmanConfig::default(), 0.0, 5.0);
        for step in 1..=30 {
            let t = step as f64 * 0.1;
            kf.predict(0.1);
            kf.update(vx * t, 5.0 + vy * t);
        }
        assert!((kf.x[2] - vx).abs() < 0.01, "vx was {}", kf.x[2]);
        assert!((kf.x[3] - vy).abs() < 0.01, "vy was {}", kf.x[3]);
    }

    #[test]
    fn covariance_stays_symmetric() {
        let mut kf = Kalman::new(KalmanConfig::default(), 0.0, 5.0);
        for step in 1..=500 {
            kf.predict(0.1);
            kf.update(0.01 * step as f64, 5.0);
        }
        assert!((kf.p - kf.p.transpose()).abs().max() < 1e-12);
    }
}
