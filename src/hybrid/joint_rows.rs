//! What a step's joints ask of the velocity: loop closures and welds held, range
//! limits not passed, and dry friction.

use itertools::izip;
use na::{DMatrix, Matrix1xX};

use super::{articulated::Articulated, velocity::VelocityLayout, Hybrid};
use crate::types::Float;

/// The rows the joints of a scene put to the velocity solve, over the stacked
/// velocity.
pub(super) struct JointRows {
    /// Velocities held at zero: loop closures, and bodies welded to the world
    pub held: Vec<DMatrix<Float>>,
    /// Range limits reached, each a velocity `-J v` that may not go negative
    pub limits: Vec<Matrix1xX<Float>>,
    /// Joints that resist motion with dry friction: the column of the joint's
    /// velocity, and its friction torque
    pub friction: Vec<(usize, Float)>,
}

impl JointRows {
    /// The jacobians have to be up to date with the poses.
    pub fn of(scene: &Hybrid, layout: &VelocityLayout) -> Self {
        let mut rows = Self {
            held: vec![],
            limits: vec![],
            friction: vec![],
        };
        for (articulated, columns) in izip!(&scene.articulated, &layout.articulated) {
            rows.add_closures(articulated, columns.start, layout.total);
            rows.add_welds(articulated, columns.start, layout.total);
            rows.add_limits(articulated, columns.start, layout.total);
            rows.add_friction(articulated, columns.start);
        }
        rows
    }

    fn add_closures(&mut self, articulated: &Articulated, start: usize, total: usize) {
        for constraint in articulated.constraints.iter() {
            let (rows, _) = articulated.closure_rows(constraint);
            if rows.nrows() == 0 {
                continue;
            }
            let mut J = DMatrix::zeros(rows.nrows(), total);
            J.view_mut((0, start), rows.shape()).copy_from(&rows);
            self.held.push(J);
        }
    }

    /// Bodies welded to the world. Holding the body's own spatial velocity at
    /// zero is the whole of the weld: it cannot move, so it stays in the pose
    /// it was fixed in, and there is no position error to stabilise and nothing
    /// to drift.
    fn add_welds(&mut self, articulated: &Articulated, start: usize, total: usize) {
        for &body in articulated.fixed_to_world.iter() {
            let H = articulated.total_jacobian_to_body(body);
            // A row of H that is identically zero says 0 = 0 -- a direction
            // the body could not move in anyway, its path to the world being
            // fixed joints. Keeping it would only leave A rank deficient for
            // no statement. What is left may still be redundant -- six rows
            // on a two-joint path, or a second body of the same robot welded
            // as well -- and that is fine: the rows agree, and the solve
            // answers with the zero they all ask for.
            let moving: Vec<usize> = (0..6)
                .filter(|&row| H.row(row).iter().any(|&entry| entry != 0.))
                .collect();
            if moving.is_empty() {
                continue;
            }
            let mut J = DMatrix::zeros(moving.len(), total);
            for (i, &row) in moving.iter().enumerate() {
                J.view_mut((i, start), (1, H.ncols()))
                    .copy_from(&H.row(row));
            }
            self.held.push(J);
        }
    }

    /// Joint range limits, each a one-sided limit on velocity once it is
    /// reached.
    fn add_limits(&mut self, articulated: &Articulated, start: usize, total: usize) {
        if articulated.relative_range_constraints.is_empty()
            && articulated.range_constraints.is_empty()
        {
            return;
        }
        let offsets = articulated.offsets();
        // The joint above the body named `frame`: its position, and the column
        // of its velocity
        let joint = |frame: &str| {
            let body = articulated
                .bodies
                .iter()
                .position(|b| b.inertia.frame == frame)
                .unwrap();
            let q = articulated.joint_q(body);
            assert_eq!(q.len(), 1);
            (q[0], start + offsets[body])
        };
        let mut limit = |entries: &[(usize, Float)]| {
            let mut row = Matrix1xX::zeros(total);
            for &(column, value) in entries {
                row[column] = value;
            }
            self.limits.push(-row);
        };

        // Between two joints
        for range in articulated.relative_range_constraints.iter() {
            let (q1, column1) = joint(&range.body1_frame);
            let (q2, column2) = joint(&range.body2_frame);
            if q1 <= q2 + range.min {
                limit(&[(column1, 1.), (column2, -1.)]);
            }
            if q1 >= q2 + range.max {
                limit(&[(column1, -1.), (column2, 1.)]);
            }
        }
        // On a single joint
        for range in articulated.range_constraints.iter() {
            let (q, column) = joint(&range.body_frame);
            if q <= range.min {
                limit(&[(column, 1.)]);
            }
            if q >= range.max {
                limit(&[(column, -1.)]);
            }
        }
    }

    fn add_friction(&mut self, articulated: &Articulated, start: usize) {
        for (joint, offset) in izip!(&articulated.joints, articulated.offsets()) {
            let friction = joint.dry_friction();
            if friction > 0. {
                // only single-dof joints carry friction, so one column each
                self.friction.push((start + offset, friction));
            }
        }
    }
}
