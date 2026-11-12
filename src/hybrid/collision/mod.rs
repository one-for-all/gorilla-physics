//! Collision detection between the colliders a hybrid scene carries.
//!
//! Every routine here reports a list of [`Contact`]s, whose normals run from the
//! first of the two shapes named towards the second. The geometry they share --
//! tolerances, welding, support-polygon reduction, and the segment, triangle and
//! mesh-face primitives -- lives in [`shared`].

mod cuboid_cuboid;
mod mesh_cuboid;
mod mesh_halfspace;
mod mesh_mesh;
mod mesh_sphere;
mod oriented_box;
mod shared;
mod sphere_cuboid;

pub use cuboid_cuboid::cuboid_cuboid_collide;
pub use mesh_cuboid::mesh_cuboid_collide;
pub use mesh_halfspace::mesh_halfspace_collide;
pub(crate) use mesh_mesh::lens;
pub use mesh_mesh::{
    mesh_mesh_collide, mesh_mesh_collide_cached, mesh_mesh_collide_within, MeshPairCache,
};
pub use mesh_sphere::{mesh_point_collide, mesh_sphere_collide};
pub use shared::{
    Aabb, Contact, MeshFeatures, CONTACT_TOLERANCE, HALFSPACE_CONTACT_TOLERANCE, MESH_CONTACT_SLOP,
};
pub use sphere_cuboid::{cuboid_point_collide, sphere_cuboid_collide, sphere_cuboid_collide_local};

#[cfg(test)]
mod collision_tests {
    use na::{vector, UnitQuaternion, UnitVector3, Vector3};

    use crate::{
        assert_vec_close,
        collision::halfspace::HalfSpace,
        hybrid::{articulated::Articulated, Hybrid, Rigid},
        inertia::SpatialInertia,
        joint::{Joint, JointVelocity},
        spatial::{pose::Pose, spatial_vector::SpatialVector, transform::Transform3D},
        types::Float,
        WORLD_FRAME,
    };

    /// collision between a halfspace and an articulated with point contacts
    #[test]
    fn halfspace_articulated_points() {
        // Arrange
        let mut state = Hybrid::empty();

        let halfspace = HalfSpace::new(Vector3::z_axis(), 0.0);
        state.add_halfspace(halfspace);

        let frame = "body";
        let m = 1.;
        let w = 1.;
        let inertia = SpatialInertia::cuboid_at(&Vector3::zeros(), m, w, w, w, frame);
        let mut cube = Rigid::new(inertia);
        // add four point contacts at the bottom
        cube.add_point_at(&vector![w / 2., w / 2., -w / 2.]);
        cube.add_point_at(&vector![w / 2., -w / 2., -w / 2.]);
        cube.add_point_at(&vector![-w / 2., w / 2., -w / 2.]);
        cube.add_point_at(&vector![-w / 2., -w / 2., -w / 2.]);
        let joint = Joint::new_floating(Transform3D::move_z(frame, WORLD_FRAME, w));
        let articulated = Articulated::new(vec![cube], vec![joint]);

        state.add_articulated(articulated);

        // Act
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        let pose = state.articulated[0].bodies[0].pose;
        let v = state.articulated[0].v();
        assert_vec_close!(
            pose.as_dvec(),
            Pose::translation(vector![0., 0., w / 2.]).as_dvec(),
            1e-3
        );
        assert_vec_close!(v, SpatialVector::zero().as_dvector(), 1e-3);
    }

    /// collision between a halfspace and an articulated sphere
    #[test]
    fn halfspace_articulated_sphere() {
        // Arrange
        let mut state = Hybrid::empty();

        let halfspace = HalfSpace::new(Vector3::z_axis(), 0.0);
        state.add_halfspace(halfspace);

        let frame = "body";
        let m = 1.;
        let r = 1.;
        let sphere = Rigid::new_sphere(m, r, frame);
        let sphere_joint = Joint::new_floating(Transform3D::move_z(frame, WORLD_FRAME, 2. * r));
        let articulated = Articulated::new(vec![sphere], vec![sphere_joint]);

        state.add_articulated(articulated);

        // Act
        let final_time = 2.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        let pose = state.articulated[0].bodies[0].pose;
        let v = state.articulated[0].v();
        assert_vec_close!(
            pose.as_dvec(),
            Pose::translation(vector![0., 0., r]).as_dvec(),
            1e-2
        );
        assert_vec_close!(v, SpatialVector::zero().as_dvector(), 1e-3);
    }

    /// Collision between spheres of two articulated bodies
    #[test]
    fn articulated_spheres() {
        // Arrange
        let mut state = Hybrid::empty();
        state.disable_gravity();

        let m = 1.0;
        let r = 1.0;
        let sphere = Articulated::new_sphere("sphere", m, r);

        let v = -5.0;
        let mut sphere2 = Articulated::new_sphere_at("sphere2", m, r, &vector![3. * r, 0., 0.]);
        sphere2.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v, 0., 0.])),
        );

        state.add_articulated(sphere);
        state.add_articulated(sphere2);

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        // Perfectly inelastic collision
        let sphere_pose = state.articulated[0].bodies[0].pose;
        assert!(sphere_pose.translation.x < 0.);
        assert_eq!(sphere_pose.translation.y, 0.);
        assert_eq!(sphere_pose.translation.z, 0.);
        assert_eq!(sphere_pose.rotation, UnitQuaternion::identity());
        let sphere_v = state.articulated[0].v();
        assert!(sphere_v[3] < 0.);

        let sphere2_pose = state.articulated[1].bodies[0].pose;
        assert!(sphere2_pose.translation.x > sphere_pose.translation.x);
        assert_eq!(sphere2_pose.translation.y, 0.);
        assert_eq!(sphere2_pose.translation.z, 0.);
        let sphere2_v = state.articulated[1].v();
        assert_vec_close!(sphere_v, sphere2_v, 1e-3);
    }

    /// Contact handling between a sphere and a cuboid's vertex
    #[test]
    fn articulated_sphere_cuboid_vertex() {
        // Arrange
        let mut state = Hybrid::empty();
        state.disable_gravity();

        let m = 1.0;
        let r = 1.0;
        let sphere = Articulated::new_sphere("sphere", m, r);

        let v = -5.0;
        let w = 1.0;
        let x_init = r + w;
        let mut cuboid = Articulated::new_cube_at("cuboid", m, w, &vector![x_init, x_init, x_init]);
        cuboid.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v, v, v])),
        );

        state.add_articulated(sphere);
        state.add_articulated(cuboid);

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        // Perfectly inelastic collision
        let sphere_pose = state.articulated[0].bodies[0].pose;
        assert_vec_close!(
            UnitVector3::new_normalize(sphere_pose.translation),
            UnitVector3::new_normalize(vector![-1., -1., -1.]),
            1e-3
        );
        assert!(sphere_pose.rotation.angle() < 1e-6);
        let sphere_v = state.articulated[0].body_twists()[0];
        assert_vec_close!(
            UnitVector3::new_normalize(sphere_v.linear),
            UnitVector3::new_normalize(vector![-1., -1., -1.]),
            1e-3
        );
        assert_vec_close!(sphere_v.angular, Vector3::<Float>::zeros(), 1e-6);

        let cuboid_pose = state.articulated[1].bodies[0].pose;
        assert!(cuboid_pose.translation.x > sphere_pose.translation.x);
        assert!(cuboid_pose.translation.y > sphere_pose.translation.y);
        assert!(cuboid_pose.translation.z > sphere_pose.translation.z);
        let cuboid_v = state.articulated[1].body_twists()[0];
        assert_vec_close!(cuboid_v.linear, sphere_v.linear, 1e-2);
        assert_vec_close!(cuboid_v.angular, Vector3::<Float>::zeros(), 1e-6);
    }

    /// Contact handling between a sphere and a cuboid's edge
    #[test]
    fn articulated_sphere_cuboid_edge() {
        // Arrange
        let mut state = Hybrid::empty();
        state.disable_gravity();

        let m = 1.0;
        let r = 1.0;
        let sphere = Articulated::new_sphere("sphere", m, r);

        let v = -2.0;
        let w = 2. * r + 0.1;
        let x_init = r + w;
        let mut cuboid = Articulated::new_cube_at("cuboid", m, w, &vector![x_init, 0., x_init]);
        cuboid.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v, 0., v])),
        );

        state.add_articulated(sphere);
        state.add_articulated(cuboid);

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        // Perfectly inelastic collision
        let sphere_pose = state.articulated[0].bodies[0].pose;
        assert_vec_close!(
            UnitVector3::new_normalize(sphere_pose.translation),
            UnitVector3::new_normalize(vector![-1., 0., -1.]),
            1e-3
        );
        assert!(sphere_pose.rotation.angle() < 1e-6);
        let sphere_v = state.articulated[0].body_twists()[0];
        assert_vec_close!(
            UnitVector3::new_normalize(sphere_v.linear),
            UnitVector3::new_normalize(vector![-1., 0., -1.]),
            1e-3
        );
        assert_vec_close!(sphere_v.angular, Vector3::<Float>::zeros(), 1e-6);

        let cuboid_pose = state.articulated[1].bodies[0].pose;
        assert!(cuboid_pose.translation.x > sphere_pose.translation.x);
        assert_eq!(cuboid_pose.translation.y, sphere_pose.translation.y);
        assert!(cuboid_pose.translation.z > sphere_pose.translation.z);
        let cuboid_v = state.articulated[1].body_twists()[0];
        assert_vec_close!(cuboid_v.linear, sphere_v.linear, 1e-2);
        assert_vec_close!(cuboid_v.angular, Vector3::<Float>::zeros(), 1e-6);
    }

    /// Contact handling between a sphere and a cuboid's face
    #[test]
    fn articulated_sphere_cuboid_face() {
        // Arrange
        let mut state = Hybrid::empty();
        state.disable_gravity();

        let m = 1.0;
        let r = 1.0;
        let sphere = Articulated::new_sphere("sphere", m, r);

        let v = -2.0;
        let w = 2. * r + 0.1;
        let x_init = r + w;
        let mut cuboid = Articulated::new_cube_at("cuboid", m, w, &vector![x_init, 0., 0.]);
        cuboid.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v, 0., 0.])),
        );

        state.add_articulated(sphere);
        state.add_articulated(cuboid);

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        // Perfectly inelastic collision
        let sphere_pose = state.articulated[0].bodies[0].pose;
        assert_vec_close!(
            UnitVector3::new_normalize(sphere_pose.translation),
            UnitVector3::new_normalize(vector![-1., 0., 0.]),
            1e-3
        );
        assert!(sphere_pose.rotation.angle() < 1e-6);
        let sphere_v = state.articulated[0].body_twists()[0];
        assert_vec_close!(
            UnitVector3::new_normalize(sphere_v.linear),
            UnitVector3::new_normalize(vector![-1., 0., 0.]),
            1e-3
        );
        assert_vec_close!(sphere_v.angular, Vector3::<Float>::zeros(), 1e-6);

        let cuboid_pose = state.articulated[1].bodies[0].pose;
        assert!(cuboid_pose.translation.x > sphere_pose.translation.x);
        assert_eq!(cuboid_pose.translation.y, sphere_pose.translation.y);
        assert_eq!(cuboid_pose.translation.z, sphere_pose.translation.z);
        let cuboid_v = state.articulated[1].body_twists()[0];
        assert_vec_close!(cuboid_v.linear, sphere_v.linear, 1e-2);
        assert_vec_close!(cuboid_v.angular, Vector3::<Float>::zeros(), 1e-6);
    }

    /// A cuboid run into a point on another articulated stops at it and
    /// carries it along, rather than passing over it
    #[test]
    fn articulated_point_cuboid_face() {
        // Arrange
        let mut state = Hybrid::empty();
        state.disable_gravity();

        let m = 1.0;
        let point = Articulated::new_point_at("point", m, &Vector3::zeros());

        let v = -2.0;
        let w = 1.0;
        let x_init = w;
        let mut cuboid = Articulated::new_cube_at("cuboid", m, w, &vector![x_init, 0., 0.]);
        cuboid.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v, 0., 0.])),
        );

        state.add_articulated(point);
        state.add_articulated(cuboid);

        // Act
        let final_time = 1.0;
        let dt = 1e-3;
        let num_steps = (final_time / dt) as usize;
        for _s in 0..num_steps {
            state.step(dt, &vec![]);
        }

        // Assert
        // Perfectly inelastic: the two share the momentum, with the point at
        // the cuboid's face, a step's travel inside it at most
        let point_x = state.articulated[0].bodies[0].pose.translation.x;
        let cuboid_x = state.articulated[1].bodies[0].pose.translation.x;
        let face_x = cuboid_x - w / 2.;
        assert!(point_x < -0.5, "point left behind at {point_x}");
        assert!(
            (point_x - face_x).abs() < -v * dt,
            "point at {point_x}, face at {face_x}"
        );
        let point_v = state.articulated[0].body_twists()[0];
        let cuboid_v = state.articulated[1].body_twists()[0];
        assert_vec_close!(point_v.linear, vector![v / 2., 0., 0.], 1e-2);
        assert_vec_close!(cuboid_v.linear, point_v.linear, 1e-2);
    }

    /// One articulated: a base welded to the world and carrying nothing, and
    /// bodies on prismatic joints along x, each a sphere of radius `r` -- given
    /// as (name, parent, x along the parent, velocity). The base is body 0 and
    /// the rest follow in the order given.
    fn sliders(r: Float, sliders: &[(&str, &str, Float, Float)], self_collision: bool) -> Hybrid {
        let mut state = Hybrid::empty();
        state.disable_gravity();

        let base_inertia = SpatialInertia::cuboid_at(&Vector3::zeros(), 1., 1., 1., 1., "base");
        let mut bodies = vec![Rigid::new(base_inertia)];
        let mut joints = vec![Joint::new_fixed(Transform3D::move_x("base", WORLD_FRAME, 0.))];
        for &(name, parent, x, _) in sliders.iter() {
            bodies.push(Rigid::new_sphere(1., r, name));
            joints.push(Joint::new_prismatic(
                Transform3D::move_x(name, parent, x),
                Vector3::x_axis(),
            ));
        }
        let mut articulated = Articulated::new(bodies, joints);
        articulated.self_collision = self_collision;
        for (i, &(_, _, _, v)) in sliders.iter().enumerate() {
            articulated.set_joint_v(i + 1, JointVelocity::Float(v));
        }
        state.add_articulated(articulated);
        state
    }

    /// Every pair but a body and its parent, and none at all unless asked for
    #[test]
    fn self_collision_pairs_skip_a_body_and_its_parent() {
        // base(0) <- a(1) <- c(2), and b(3) off the base
        let tree = [
            ("a", "base", 0., 0.),
            ("c", "a", 0., 0.),
            ("b", "base", 0., 0.),
        ];

        let state = sliders(1., &tree, true);
        let pairs: Vec<_> = state.articulated[0].self_collision_pairs().collect();
        assert_eq!(pairs, vec![(0, 2), (1, 3), (2, 3)]);

        let state = sliders(1., &tree, false);
        assert_eq!(state.articulated[0].self_collision_pairs().count(), 0);
    }

    /// A loop closure is a joint like any other, and so is a pivot exported as
    /// two joints with a link of no shape between them, so neither pair of parts
    /// is tested: both are drawn nested into each other at the pin
    #[test]
    fn self_collision_pairs_skip_a_closure_and_a_pivot_of_two_joints() {
        // base(0) <- shapeless(1) <- arm(2), and far(3) off the base
        let shapeless = SpatialInertia::cuboid_at(&Vector3::zeros(), 1., 1., 1., 1., "shapeless");
        let bodies = vec![
            Rigid::new_sphere(1., 1., "base"),
            Rigid::new(shapeless),
            Rigid::new_sphere(1., 1., "arm"),
            Rigid::new_sphere(1., 1., "far"),
        ];
        let joints = vec![
            Joint::new_fixed(Transform3D::move_x("base", WORLD_FRAME, 0.)),
            Joint::new_prismatic(Transform3D::move_x("shapeless", "base", 0.), Vector3::x_axis()),
            Joint::new_prismatic(Transform3D::move_x("arm", "shapeless", 0.), Vector3::x_axis()),
            Joint::new_prismatic(Transform3D::move_x("far", "base", 0.), Vector3::x_axis()),
        ];
        let mut articulated = Articulated::new(bodies, joints);
        articulated.self_collision = true;
        let pairs: Vec<_> = articulated.self_collision_pairs().collect();
        assert_eq!(pairs, vec![(1, 3), (2, 3)]);

        articulated.add_constraints(vec![crate::joint::constraint::Constraint::Revolute(
            crate::joint::constraint::constraint_revolute::RevoluteConstraintJoint::new(
                "arm",
                na::Isometry3::identity(),
                "far",
                na::Isometry3::identity(),
                Vector3::x_axis(),
            ),
        )]);
        let pairs: Vec<_> = articulated.self_collision_pairs().collect();
        assert_eq!(pairs, vec![(1, 3)]);
    }

    /// Two siblings driven into each other stop against each other once the
    /// articulated collides with itself, and pass through each other when it
    /// does not
    #[test]
    fn self_collision_stops_two_siblings() {
        let r = 1.;
        let v = -5.;
        let siblings = [("a", "base", 0., 0.), ("b", "base", 3. * r, v)];

        let dt = 1e-3;
        let steps = 1000;

        // Arrange
        let mut colliding = sliders(r, &siblings, true);
        let mut passing = sliders(r, &siblings, false);

        // Act
        for _ in 0..steps {
            colliding.step(dt, &vec![]);
            passing.step(dt, &vec![]);
        }

        // Assert
        // Perfectly inelastic, so the two end up moving together, with the
        // momentum b came in with
        let x_a = colliding.articulated[0].bodies[1].pose.translation.x;
        let x_b = colliding.articulated[0].bodies[2].pose.translation.x;
        assert!(x_b - x_a > 2. * r - 1e-2, "b went into a: {x_a} {x_b}");
        let speeds = colliding.articulated[0].v();
        assert!((speeds[0] - speeds[1]).abs() < 1e-3, "{speeds}");
        assert!((speeds[0] - v / 2.).abs() < 1e-2, "{speeds}");

        // Without it, b sails through a, which never moves
        let x_a = passing.articulated[0].bodies[1].pose.translation.x;
        let x_b = passing.articulated[0].bodies[2].pose.translation.x;
        assert!(x_a.abs() < 1e-9);
        assert!(x_b < x_a, "b should be through a: {x_a} {x_b}");
    }

    /// A body and its parent are left to overlap: they meet at the joint
    /// between them, so their colliding is the joint, not a contact
    #[test]
    fn self_collision_leaves_a_body_and_its_parent_alone() {
        let r = 1.;
        let v = -1.;
        // c starts overlapping its parent a and slides on through it
        let chain = [("a", "base", 0., 0.), ("c", "a", 1.5 * r, v)];

        let mut state = sliders(r, &chain, true);
        for _ in 0..1000 {
            state.step(1e-3, &vec![]);
        }

        let speeds = state.articulated[0].v();
        assert!(speeds[0].abs() < 1e-6, "{speeds}");
        assert!((speeds[1] - v).abs() < 1e-6, "{speeds}");
    }
}
