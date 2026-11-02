//! Folding the bodies that cannot move relative to their parent into it.
//!
//! A URDF exported from CAD describes every screw, header pin and PCB part as a
//! link of its own, bolted to the next by a fixed joint. Built one body per link,
//! a four-wheel robot is hundreds of bodies with a dozen degrees of freedom
//! between them, and everything [`Articulated`] does per body -- the jacobians,
//! the composite inertias, the bias forces, the integration, the collision scan
//! -- is paid hundreds of times over for parts that only ever move as one. On
//! such a robot that was most of the step.
//!
//! A body held to its parent by a fixed joint *is* part of its parent as far as
//! the dynamics can tell: the two share one twist, so their spatial inertias add,
//! and what each carries to collide with simply moves with the pair. Lumping is
//! that sum done once, ahead of time, and nothing about the motion changes -- see
//! `a_lumped_robot_moves_as_the_one_it_was_lumped_from` below.
//!
//! [`Articulated`]: super::Articulated

use std::collections::HashMap;

use na::Isometry3;

use crate::{
    hybrid::Rigid, joint::Joint, spatial::transform::Transform3D, types::Float, WORLD_FRAME,
};

/// Bodies and joints with the fixed ones lumped into their parents, ready for
/// [`Articulated::new`](super::Articulated::new), and where each body passed in
/// ended up.
pub struct Lumped {
    pub bodies: Vec<Rigid>,
    pub joints: Vec<Joint>,
    /// For each body passed in, the index in `bodies` of the body it is part
    /// of now: its own if it was kept, its nearest kept ancestor's if it was
    /// lumped. Anything that addressed a body by its old index -- a joint, a
    /// camera -- is renumbered through this.
    pub body_of: Vec<usize>,
}

/// Lump every body `keep` does not hold into its parent.
///
/// `bodies` and `joints` are as [`Articulated::new`](super::Articulated::new)
/// takes them -- `joints[i]` attaches `bodies[i]` to its parent, parents before
/// children -- and `keep[i]` says whether body `i` stays a body of its own.
/// Which bodies those are is the caller's to say, because the caller is
/// usually holding indices into the list that the answer renumbers, and has to
/// work out the same answer beforehand. A body the caller has some other use
/// for -- one a camera looks out of, say -- can be kept although it is fixed.
///
/// A body that is not kept has to be one the dynamics cannot tell from its
/// parent: held by a [`Joint::FixedJoint`] to another body. Anything else panics,
/// since lumping it would change the motion rather than merely the bookkeeping.
///
/// A lumped body's inertia is carried into the frame of the body it joins and
/// added to it, and its visuals are appended to that body's with their
/// isometries carried the same way, so they draw and collide exactly where they
/// did. A kept body whose parent was lumped is re-attached to the kept ancestor,
/// with the fixed joints between the two composed into its joint's transform.
///
/// Anything that names a lumped body's *frame* -- a constraint, a range
/// constraint -- has to name the body it joined instead; a fixed body has no
/// joint to constrain, so in practice nothing does.
pub fn lump_fixed_bodies(mut bodies: Vec<Rigid>, mut joints: Vec<Joint>, keep: &[bool]) -> Lumped {
    let n = bodies.len();
    assert_eq!(joints.len(), n, "one joint per body");
    assert_eq!(keep.len(), n, "one answer per body");

    // Each body's parent, found the way `Articulated::new` finds it: by the
    // frame its joint attaches to. `None` is the world.
    let parent: Vec<Option<usize>> = {
        let index_of: HashMap<&str, usize> = bodies
            .iter()
            .enumerate()
            .map(|(i, body)| (body.inertia.frame.as_str(), i))
            .collect();
        joints
            .iter()
            .map(|joint| {
                let to = joint.transform().to.as_str();
                (to != WORLD_FRAME).then(|| index_of[to])
            })
            .collect()
    };

    // Where each body ends up: the kept body it becomes part of, its own frame
    // as seen from that body's, and its index among the bodies kept.
    let mut into = vec![0; n];
    let mut to_kept = vec![Isometry3::<Float>::identity(); n];
    let mut body_of = vec![0; n];
    let mut kept = 0;
    for i in 0..n {
        if keep[i] {
            into[i] = i;
            body_of[i] = kept;
            kept += 1;
            continue;
        }

        let frame = &bodies[i].inertia.frame;
        let Joint::FixedJoint(joint) = &joints[i] else {
            panic!("`{frame}` moves on its joint, so it cannot be lumped into its parent");
        };
        let Some(p) = parent[i] else {
            panic!("`{frame}` is fixed to the world, so it has no parent to be lumped into");
        };
        assert!(p < i, "`{frame}` comes before its parent");

        into[i] = into[p];
        // The fixed joint takes this body's frame to its parent's, and the
        // parent's has already been taken all the way to the kept body.
        to_kept[i] = to_kept[p] * joint.transform.iso;
        body_of[i] = body_of[p];
    }

    // A kept body hanging off a lumped one now hangs off what that joined.
    // Composing the fixed chain onto the joint's own transform from the parent
    // side leaves its axis alone, since that is expressed in the child's frame.
    for i in 0..n {
        let Some(p) = parent[i] else { continue };
        if !keep[i] || keep[p] {
            continue;
        }
        let frame = bodies[into[p]].inertia.frame.clone();
        let offset = to_kept[p];
        match &mut joints[i] {
            Joint::FixedJoint(joint) => {
                joint.transform.iso = offset * joint.transform.iso;
                joint.transform.to = frame;
            }
            Joint::RevoluteJoint(joint) => {
                joint.init_iso = offset * joint.init_iso;
                joint.transform.iso = offset * joint.transform.iso;
                joint.transform.to = frame;
            }
            Joint::PrismaticJoint(joint) => {
                joint.init_iso = offset * joint.init_iso;
                joint.transform.iso = offset * joint.transform.iso;
                joint.transform.to = frame;
            }
            Joint::FloatingJoint(joint) => {
                joint.init_iso = offset * joint.init_iso;
                joint.transform.iso = offset * joint.transform.iso;
                joint.transform.to = frame;
            }
        }
    }

    // Each lumped body's mass and geometry, carried into the body it joined.
    // Straight there rather than up through its parent, since `to_kept` already
    // spans the whole chain -- so the order these are visited in only decides
    // the order the visuals come out in, which is the order they went in.
    for i in 0..n {
        if keep[i] {
            continue;
        }
        let target = into[i];
        let frame = bodies[target].inertia.frame.clone();
        let mut inertia = bodies[i].inertia.transform(&Transform3D::new(
            &bodies[i].inertia.frame,
            &frame,
            &to_kept[i],
        ));
        // `transform` labels what it returns as the world's, whatever it was
        // carried into.
        inertia.frame = frame;
        let visuals = std::mem::take(&mut bodies[i].visual);

        let body = &mut bodies[target];
        body.inertia += &inertia;
        body.visual.extend(
            visuals
                .into_iter()
                .map(|(visual, iso, color, mu, collidable)| {
                    (visual, to_kept[i] * iso, color, mu, collidable)
                }),
        );
    }

    let mut kept_bodies = Vec::with_capacity(kept);
    let mut kept_joints = Vec::with_capacity(kept);
    for ((body, joint), &stays) in bodies.into_iter().zip(joints).zip(keep) {
        if stays {
            kept_bodies.push(body);
            kept_joints.push(joint);
        }
    }
    Lumped {
        bodies: kept_bodies,
        joints: kept_joints,
        body_of,
    }
}

#[cfg(test)]
mod tests {
    use na::{vector, Isometry3, Translation3, UnitQuaternion, Vector3};

    use super::lump_fixed_bodies;
    use crate::{
        assert_close, assert_vec_close,
        collision::halfspace::HalfSpace,
        hybrid::{
            articulated::Articulated,
            visual::{rigid_mesh::RigidMesh, Visual},
            Hybrid, Rigid,
        },
        inertia::SpatialInertia,
        joint::{Joint, JointPosition, JointVelocity},
        na::Matrix3,
        spatial::{pose::Pose, spatial_vector::SpatialVector, transform::Transform3D},
        types::Float,
        WORLD_FRAME,
    };

    /// A body of mass `m` whose centre of mass is off its own origin and whose
    /// inertia is not diagonal, so that carrying it into another frame is
    /// something a mistake in the transform would show up in.
    fn lopsided(frame: &str, m: Float, com: Vector3<Float>) -> Rigid {
        #[rustfmt::skip]
        let moment_com = Matrix3::new(
            2e-3, 3e-4, -1e-4,
            3e-4, 1e-3, 2e-4,
            -1e-4, 2e-4, 3e-3,
        ) * m;
        let moment = moment_com + m * (com.norm_squared() * Matrix3::identity() - com * com.transpose());
        Rigid::new(SpatialInertia::new(moment, m * com, m, frame))
    }

    fn box_mesh(half: Vector3<Float>) -> RigidMesh {
        let (x, y, z) = (half.x, half.y, half.z);
        RigidMesh::new_from_obj(&format!(
            "v {} {} {}\nv {x} {} {}\nv {x} {y} {}\nv {} {y} {}\n\
             v {} {} {z}\nv {x} {} {z}\nv {x} {y} {z}\nv {} {y} {z}\n\
             f 1 3 2\nf 1 4 3\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\n\
             f 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8\n",
            -x, -y, -z, -y, -z, -z, -x, -z, -x, -y, -y, -x
        ))
    }

    /// A floating chassis carrying a bracket on a fixed joint, an arm on a
    /// revolute joint off that bracket -- so the joint has to be re-attached to
    /// the chassis -- and a weight bolted to the arm. Every fixed joint is
    /// offset and turned, and every body carries a box to land on.
    fn robot() -> (Vec<Rigid>, Vec<Joint>) {
        let turn = |r: Float, p: Float, y: Float| UnitQuaternion::from_euler_angles(r, p, y);
        let at = |from: &str, to: &str, xyz: [Float; 3], rot: UnitQuaternion<Float>| {
            Transform3D::new(
                from,
                to,
                &Isometry3::from_parts(Translation3::new(xyz[0], xyz[1], xyz[2]), rot),
            )
        };
        let with_box = |mut body: Rigid, half: Vector3<Float>, iso: Isometry3<Float>| {
            body.visual
                .push((Visual::RigidMesh(box_mesh(half)), iso, None, Some(0.6), true));
            body
        };

        let chassis = with_box(
            lopsided("chassis", 0.5, vector![0.01, -0.02, 0.005]),
            vector![0.08, 0.05, 0.02],
            Isometry3::identity(),
        );
        let bracket = with_box(
            lopsided("bracket", 0.05, vector![0.003, 0.004, -0.002]),
            vector![0.01, 0.01, 0.03],
            Isometry3::translation(0., 0., -0.01),
        );
        let arm = with_box(
            lopsided("arm", 0.08, vector![0.04, 0., 0.]),
            vector![0.05, 0.01, 0.01],
            Isometry3::translation(0.04, 0., 0.),
        );
        let weight = with_box(
            lopsided("weight", 0.03, vector![0., 0.002, 0.]),
            vector![0.01, 0.01, 0.01],
            Isometry3::identity(),
        );

        let joints = vec![
            Joint::new_floating(Transform3D::identity("chassis", WORLD_FRAME)),
            Joint::new_fixed(at("bracket", "chassis", [0.05, 0.02, 0.03], turn(0.3, -0.2, 0.9))),
            Joint::new_revolute(
                at("arm", "bracket", [0., 0.01, 0.04], turn(0., 0.4, 0.)),
                Vector3::y_axis(),
            ),
            Joint::new_fixed(at("weight", "arm", [0.09, 0., 0.], turn(-0.5, 0.1, 0.2))),
        ];
        (vec![chassis, bracket, arm, weight], joints)
    }

    /// The chassis and the arm stay; the bracket joins the chassis and the
    /// weight joins the arm.
    const KEEP: [bool; 4] = [true, false, true, false];

    fn lumped() -> Articulated {
        let (bodies, joints) = robot();
        let lumped = lump_fixed_bodies(bodies, joints, &KEEP);
        assert_eq!(lumped.body_of, vec![0, 0, 1, 1]);
        Articulated::new(lumped.bodies, lumped.joints)
    }

    fn whole() -> Articulated {
        let (bodies, joints) = robot();
        Articulated::new(bodies, joints)
    }

    /// Mass and centre of mass are a sum, so they survive lumping exactly, and
    /// the mass matrix -- what the joints have to accelerate -- is the same
    /// matrix, in every pose.
    #[test]
    fn lumping_keeps_the_mass_matrix() {
        let (mut whole, mut lumped) = (whole(), lumped());
        assert_close!(lumped.mass(), whole.mass(), 1e-15);

        for (q, angle) in [(0.1, 0.4), (-0.7, 1.9)] {
            for articulated in [&mut whole, &mut lumped] {
                articulated.set_joint_q(
                    0,
                    JointPosition::Pose(Pose {
                        rotation: UnitQuaternion::from_euler_angles(q, 2. * q, -q),
                        translation: vector![q, 0.3, 1.],
                    }),
                );
                let arm = articulated
                    .joints
                    .iter()
                    .position(|joint| matches!(joint, Joint::RevoluteJoint(_)))
                    .unwrap();
                articulated.set_joint_q(arm, JointPosition::Float(angle));
                articulated.update_jacobians();
                articulated.update_mass_matrix();
            }
            assert_eq!(lumped.mass_matrix.shape(), whole.mass_matrix.shape());
            assert_vec_close!(&lumped.mass_matrix, &whole.mass_matrix, 1e-12);
        }
    }

    /// Thrown and spun with gravity on, the lumped robot follows the same path
    /// as the robot it was lumped from: the chassis and the arm, which both
    /// keep a body of their own, end up in the same place at the same speed.
    #[test]
    fn a_lumped_robot_moves_as_the_one_it_was_lumped_from() {
        let (mut whole, mut lumped) = (whole(), lumped());
        let throw = || {
            JointVelocity::Spatial(SpatialVector::new(
                vector![0.5, -1.0, 2.0],
                vector![0.3, 0.2, 0.1],
            ))
        };
        whole.set_joint_v(0, throw());
        lumped.set_joint_v(0, throw());
        whole.set_joint_v(2, JointVelocity::Float(3.));
        lumped.set_joint_v(1, JointVelocity::Float(3.));

        let dt = 1e-3;
        for _ in 0..1000 {
            whole.step(dt);
            lumped.step(dt);
        }

        for (kept, was) in [(0, 0), (1, 2)] {
            let (a, b) = (&lumped.bodies[kept], &whole.bodies[was]);
            assert_vec_close!(a.pose.translation, b.pose.translation, 1e-9);
            let (ra, rb) = (a.pose.rotation.to_rotation_matrix(), b.pose.rotation.to_rotation_matrix());
            assert_vec_close!(ra.matrix(), rb.matrix(), 1e-9);
            assert_vec_close!(a.twist.angular, b.twist.angular, 1e-9);
            assert_vec_close!(a.twist.linear, b.twist.linear, 1e-9);
        }
    }

    /// Every visual is where it was in the world: a lumped body's are carried
    /// through the fixed joints into the frame of the body that took them.
    #[test]
    fn lumped_visuals_stay_where_they_were() {
        let (whole, lumped) = (whole(), lumped());
        let placed = |articulated: &Articulated| {
            let mut placed: Vec<Isometry3<Float>> = vec![];
            for body in articulated.bodies.iter() {
                for (_, iso, ..) in body.visual.iter() {
                    placed.push(body.pose.to_isometry() * iso);
                }
            }
            placed
        };
        let (before, after) = (placed(&whole), placed(&lumped));
        assert_eq!(after.len(), before.len());
        // The kept body's own visual first, then the ones it took on, so the
        // order is chassis, bracket, arm, weight in both.
        for (a, b) in after.iter().zip(before.iter()) {
            assert_vec_close!(a.to_homogeneous(), b.to_homogeneous(), 1e-12);
        }
    }

    /// Dropped onto the ground, the two land and settle the same way: the
    /// boxes collide from where the lumped visuals put them.
    #[test]
    fn a_lumped_robot_lands_as_the_one_it_was_lumped_from() {
        let land = |articulated: Articulated| {
            let mut state = Hybrid::empty();
            state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));
            state.add_articulated(articulated);
            state.articulated[0].set_joint_q(
                0,
                JointPosition::Pose(Pose::translation(vector![0., 0., 0.3])),
            );
            for _ in 0..600 {
                state.step(1. / 600., &vec![]);
            }
            state.articulated[0].bodies[0].pose
        };
        let (whole, lumped) = (land(whole()), land(lumped()));
        // It has to have come down on the ground, or the two only agree on
        // how they fell through it
        assert!(
            whole.translation.z > 0. && whole.translation.z < 0.3,
            "did not land: {}",
            whole.translation.z
        );
        assert_vec_close!(lumped.translation, whole.translation, 1e-6);
        let (ra, rb) = (lumped.rotation.to_rotation_matrix(), whole.rotation.to_rotation_matrix());
        assert_vec_close!(ra.matrix(), rb.matrix(), 1e-6);
    }

    #[test]
    #[should_panic(expected = "moves on its joint")]
    fn a_moving_body_is_not_lumped() {
        let (bodies, joints) = robot();
        lump_fixed_bodies(bodies, joints, &[true, true, false, true]);
    }
}
