//! Whole scenes stepped through [`Hybrid::step`], and what they should do.

use na::{vector, DVector, Vector3};

use crate::{
    assert_close, assert_vec_close,
    collision::halfspace::HalfSpace,
    hybrid::{
        articulated::Articulated,
        builders::{
            build_cube_cloth, build_cube_frenzy, build_gripper_cube, build_parallel_bar,
            build_range_constrained_joint, build_teddy,
        },
        control::ArticulatedController,
        ContactModel, Deformable, Hybrid, Rigid,
    },
    joint::{Joint, JointPosition, JointVelocity},
    spatial::{pose::Pose, spatial_vector::SpatialVector, transform::Transform3D},
    types::Float,
    util::{read_file, spatial_to_linear_velocity},
    GRAVITY, PI, WORLD_FRAME,
};

#[test]
fn no_collision() {
    // Arrange
    let mut state = Hybrid::empty();

    let mut sphere = Articulated::new_sphere("sphere", 1., 1.);
    sphere.set_joint_q(
        0,
        JointPosition::Pose(Pose::translation(vector![2.1, 0., 0.])),
    );
    let v_sphere = vector![1., 0., 0.];
    sphere.set_joint_v(0, JointVelocity::Spatial(SpatialVector::linear(v_sphere)));

    state.add_articulated(sphere);
    state.add_deformable(Deformable::new_tetrahedron());

    let v = vector![-1., 0., 0.];
    let v = vec![v, v, v, v];
    let qdot0 = DVector::from_iterator(
        state.deformables[0].q.len(),
        v.iter().flat_map(|x| x.iter().copied()),
    ); // TODO: add a util fn that flattens a Vec<Vector3>
    state.set_deformable_velocities(vec![v]);

    state.disable_gravity();

    // Act
    let final_time = 1.0;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![]);
    }

    // Assert
    let sphere = &state.articulated[0].bodies[0];
    assert_vec_close!(sphere.twist.linear, v_sphere, 1e-3);
    assert_vec_close!(sphere.twist.angular, vector![0., 0., 0.], 1e-3);

    let deformable = &state.deformables[0];
    assert_vec_close!(&deformable.qdot, qdot0, 1e-3);
}

#[test]
fn collision() {
    // Arrange
    let mut state = Hybrid::empty();

    // add rigid sphere
    let mut sphere = Articulated::new_sphere("sphere", 1., 1.);
    sphere.set_joint_q(
        0,
        JointPosition::Pose(Pose::translation(vector![2.5, 0., 0.])),
    );
    let v_sphere = vector![-1., 0., 0.];
    sphere.set_joint_v(0, JointVelocity::Spatial(SpatialVector::linear(v_sphere)));
    state.add_articulated(sphere);

    state.add_deformable(Deformable::new_octahedron());
    let v_deformable = vector![1. / 7., 0., 0.];
    let v = vec![v_deformable; 7];
    state.set_deformable_velocities(vec![v]);

    state.disable_gravity();

    let linear_momentum = state.linear_momentum();

    // Act
    let final_time = 1.0;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![]);
    }

    // Assert
    let sphere = &state.articulated[0].bodies[0];
    assert!((sphere.twist.linear - v_sphere).x > 0.);

    let deformable = &state.deformables[0];
    for vel in deformable.get_velocities() {
        assert!((vel - v_deformable).x < 0.);
    }

    assert_vec_close!(state.linear_momentum(), linear_momentum, 1e-3);
}

#[test]
fn two_carts_squashing_cube() {
    // Arrange
    let mut state = Hybrid::empty();

    let l_cube = 1.0;
    let cart_offset = 0.0; // Note: this is useful for making sure contact point is not on mesh edge. Collision-handling is not exactly penetration free because satisfying the contact constraint for contact point and normal at current step, does not ensure no penetration after velocity integration, because nearest point and normal could change.
                           // TODO(contact): make the test work without offset

    let m = 1.0;
    let w = 1.0;
    let d = 0.1;
    let cart_frame = "cart";
    let cart = Rigid::new_cuboid_at(&vector![0., 0., 0.], m, w, d, d, cart_frame);
    let cart_to_world = Transform3D::move_xyz(
        cart_frame,
        WORLD_FRAME,
        l_cube + 0.5 + w / 2.,
        cart_offset,
        0.,
    );

    let bodies = vec![cart];
    let joints = vec![Joint::new_prismatic(cart_to_world, Vector3::x_axis())];
    let mut articulated = Articulated::new(bodies, joints);
    articulated.set_joint_v(0, JointVelocity::Float(-1.0));
    state.add_articulated(articulated);

    let cart2_frame = "cart2";
    let cart2 = Rigid::new_cuboid_at(&vector![0., 0., 0.], m, w, d, d, cart2_frame);
    let cart2_to_world =
        Transform3D::move_xyz(cart2_frame, WORLD_FRAME, -0.5 - w / 2., cart_offset, 0.);
    let bodies = vec![cart2];
    let joints = vec![Joint::new_prismatic(cart2_to_world, Vector3::x_axis())];
    let mut articulated = Articulated::new(bodies, joints);
    articulated.set_joint_v(0, JointVelocity::Float(1.0));
    state.add_articulated(articulated);

    state.add_deformable(Deformable::new_cube(1e2)); // k = 1e2
    state.disable_gravity();

    // Act
    let final_time = 2.0;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![]);
    }

    // Assert
    let v_cart = state.articulated[0].v()[0];
    let v_cart2 = state.articulated[1].v()[0];
    // assert_close!(v_cart, -v_cart2, 1e-2); // TODO: test under no friction
    assert!(v_cart > 0.);
    assert!(v_cart2 < 0.);
    let vs = state.deformables[0].get_velocities();
    for v in vs.iter() {
        assert_vec_close!(v, [0.; 3], 2e-2); // set tol to 1e-2, under no friction
    }
}

#[test]
fn cube_cloth() {
    // Arrange
    let mut state = build_cube_cloth();

    // Act
    let final_time = 0.11;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![0., 0., 0.]);
    }
}

#[ignore] // brittle, depends on dt
#[test]
fn gripper() {
    // Arrange
    let mut state = build_gripper_cube();

    // Act
    let final_time = 0.5;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![0., 0., 0.]);
    }
}

#[test]
fn teddy() {
    // Arrange
    let buf = read_file("data/teddy.vtk");
    let mut state = build_teddy(&buf);

    // Act - a smoke test that the mesh loads and steps. It starts 0.66 m up
    // and would not reach the ground for 0.37 s anyway, so more steps of
    // free fall only cost time.
    let final_time = 0.01;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![0., 0., 0.]);
    }
}

#[test]
fn cube_frenzy() {
    // Arrange
    let mut state = build_cube_frenzy();

    // Act
    let final_time = 1.0;
    let dt = 1. / 120.;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![0., 0., 0.]);
    }
}

#[ignore] // TODO: complete this test
#[test]
fn double_pendulum_and_cube() {
    // Arrange
    let mut state = Hybrid::empty();
    let l = 1.0;
    let r = 0.1;
    let pendulum_frame = "pendulum";
    let pendulum2_frame = "pendulum2";
    let bodies = vec![
        Rigid::new_sphere_at(&vector![-l, 0., 0.], 1., r, pendulum_frame),
        Rigid::new_sphere_at(&vector![0., 0., l], 1., r, pendulum2_frame),
    ];
    let pendulum_to_world = Transform3D::move_x(pendulum_frame, WORLD_FRAME, -l);
    let pendulum2_to_pendulum = Transform3D::move_x(pendulum2_frame, pendulum_frame, -l);

    let joints = vec![
        Joint::new_revolute(pendulum_to_world, Vector3::y_axis()),
        Joint::new_revolute(pendulum2_to_pendulum, Vector3::y_axis()),
    ];
    state.add_articulated(Articulated::new(bodies, joints));

    state.add_deformable(Deformable::new_cube(1e2));

    // Act
    let final_time = 1.4;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![]);
    }

    // Assert
}

#[test]
fn parallel_bar() {
    // Arrange
    let mut state = build_parallel_bar();

    // Act
    let final_time = 1.0;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![]);
    }

    // Assert
    let bar4 = &state.articulated[0].bodies[3];
    let v = bar4.twist;
    let origin = vector![0., 0., 0.];
    assert_vec_close!(spatial_to_linear_velocity(&v, &origin), [0., 0., 0.], 1e-4);
}

/// Held at zero relative velocity alone, a pin carried round an arc by
/// straight steps walks off it, and at this large a step it would have come
/// visibly apart within the two seconds.
#[test]
fn parallel_bar_stays_closed() {
    // Arrange
    let mut state = build_parallel_bar();

    // Act
    let dt = 1e-2;
    for _s in 0..200 {
        state.step(dt, &vec![]);

        // Assert - bar 4's end is pinned to bar 1's, a bar's length from
        // bar 4's frame
        let bars = &state.articulated[0].bodies;
        let pin = bars[3].pose.to_isometry() * na::Point3::new(0., 0., 1.);
        let gap = (pin.coords - bars[0].pose.translation).norm();
        assert!(gap < 0.02, "the pin has come {gap} apart");
    }
}

/// An axis a CAD export wrote to a few decimals leaves the rows that forbid
/// tilting a few times 1e-6 rather than zero. Those have nothing to forbid
/// on a planar loop, and counted as held they lock it solid.
#[test]
fn a_closure_tilted_by_rounding_does_not_lock() {
    // Arrange
    let mut state = build_parallel_bar();
    state.set_contact_model(ContactModel::TwoPass);
    match &mut state.articulated[0].constraints[0] {
        crate::joint::constraint::Constraint::Revolute(closure) => {
            closure.axis = na::UnitVector3::new_normalize(vector![3e-6, 1., 0.]);
        }
        _ => unreachable!(),
    }

    // Act
    let dt = 1e-3;
    for _s in 0..500 {
        state.step(dt, &vec![]);
    }

    // Assert - it fell, as the planar loop it is
    assert!(state.articulated[0].q().norm() > 0.1);
}

/// Dry friction should slow a joint down at exactly γ/I, then hold it at rest
/// instead of letting it run backwards.
#[test]
fn joint_friction_decelerates_and_stops() {
    // Arrange
    let mut state = Hybrid::empty();

    let m = 1.0;
    let r = 0.5;
    let inertia = 2. / 5. * m * r * r; // sphere spinning about its own center
    let friction = 0.2;
    let v0 = 2.0;

    let frame = "flywheel";
    let body = Rigid::new_sphere(m, r, frame);
    let joint =
        Joint::new_revolute(Transform3D::identity(frame, WORLD_FRAME), Vector3::z_axis())
            .with_dry_friction(friction);
    let mut articulated = Articulated::new(vec![body], vec![joint]);
    articulated.set_joint_v(0, JointVelocity::Float(v0));
    state.add_articulated(articulated);
    state.disable_gravity();

    let decel = friction / inertia;
    let t_stop = v0 / decel;

    // Act
    let dt = 1e-3;
    let num_steps = (2. * t_stop / dt) as usize;
    for s in 0..num_steps {
        state.step(dt, &vec![]);

        // Assert - friction is a torque, so the impulse it removes each step
        // scales with dt, making the deceleration independent of the timestep.
        // The tolerance is for the one step that lands on the kink of |v|, where
        // both half-spaces go active at once and the interior point solver is at
        // its least accurate; every other step is exact to ~1e-9.
        let t = (s + 1) as Float * dt;
        let v_expected = (v0 - decel * t).max(0.);
        assert_close!(state.articulated[0].v()[0], v_expected, 2e-4);
    }

    // Assert - it settles to a true stop rather than creeping or reversing
    assert_close!(state.articulated[0].v()[0], 0., 1e-9);
    // Assert - it swept the angle it takes to stop
    assert_close!(
        state.articulated[0].q()[0],
        v0 * v0 / (2. * decel),
        v0 * dt // discretization drift of the ramp down to zero
    );
}

/// A joint stays put while the torque driving it stays under the friction limit,
/// and moves once it does not.
#[test]
fn joint_friction_holds_against_gravity() {
    // Arrange
    let m = 1.0;
    let r = 0.05;
    let l = 0.5;
    let frame = "arm";
    let gravity_torque = m * GRAVITY * l; // arm sticking straight out from the joint

    let build = |friction: Float| {
        let mut state = Hybrid::empty();
        let body = Rigid::new_sphere_at(&vector![l, 0., 0.], m, r, frame);
        let joint =
            Joint::new_revolute(Transform3D::identity(frame, WORLD_FRAME), Vector3::y_axis())
                .with_dry_friction(friction);
        state.add_articulated(Articulated::new(vec![body], vec![joint]));
        state
    };
    let mut stuck = build(1.5 * gravity_torque);
    let mut slipping = build(0.5 * gravity_torque);

    // Act
    let final_time = 0.2;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        stuck.step(dt, &vec![]);
        slipping.step(dt, &vec![]);
    }

    // Assert
    assert_close!(stuck.articulated[0].v()[0], 0., 1e-6);
    assert_close!(stuck.articulated[0].q()[0], 0., 1e-6);
    assert!(slipping.articulated[0].q()[0].abs() > 0.1);
}

/// A prismatic joint's armature is mass along its axis with no weight: a
/// slider falling on one accelerates at g m / (m + armature), and its dry
/// friction, in newtons, holds it once it is more than the weight.
#[test]
fn prismatic_armature_slows_a_fall_and_friction_stops_it() {
    // Arrange
    let m = 0.5;
    let armature = 1.5;
    let frame = "slider";
    let build = |friction: Float| {
        let mut state = Hybrid::empty();
        let body = Rigid::new_sphere(m, 0.02, frame);
        let joint =
            Joint::new_prismatic(Transform3D::identity(frame, WORLD_FRAME), Vector3::z_axis())
                .with_armature(armature)
                .with_dry_friction(friction);
        state.add_articulated(Articulated::new(vec![body], vec![joint]));
        state
    };
    let mut falling = build(0.);
    let mut held = build(1.5 * m * GRAVITY);

    // Act
    let final_time = 0.2;
    let dt = 1e-3;
    for _s in 0..(final_time / dt) as usize {
        falling.step(dt, &vec![]);
        held.step(dt, &vec![]);
    }

    // Assert
    let a = GRAVITY * m / (m + armature);
    assert_close!(falling.articulated[0].v()[0], -a * final_time, 1e-6);
    assert_close!(held.articulated[0].q()[0], 0., 1e-6);
}

/// A body whose visual asks for no friction at all slides along the ground
/// instead of being pinned to the spot.
///
/// Zero is what the simulator's placement panel writes for an object the user
/// wants frictionless (roadmap#13). The dual cone's normal row used to be
/// `n / mu`, so such a contact reached the solve as a row of infinities and it
/// answered with a velocity of exactly zero -- a body glued down, which is the
/// opposite of what was asked for, and with nothing anywhere to say so.
///
/// Run under both contact models, since each reads the coefficient its own way.
#[test]
fn a_frictionless_body_slides_along_the_ground() {
    for model in [ContactModel::Cone, ContactModel::TwoPass] {
        a_frictionless_body_slides_along_the_ground_under(model);
    }
}

fn a_frictionless_body_slides_along_the_ground_under(model: ContactModel) {
    // Arrange
    const T: Float = 0.25;
    const DT: Float = 1. / 3600.;
    let v0 = 0.2;
    let w = 0.05;
    let slide = |mu: Float| {
        let mut state = Hybrid::empty();
        state.set_contact_model(model);
        state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));
        let mut cube = Articulated::new_cube_at("block", 0.02, w, &vector![0., 0., w / 2.]);
        cube.bodies[0].visual[0].3 = Some(mu);
        cube.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v0, 0., 0.])),
        );
        state.add_articulated(cube);

        // Act - a quarter of a second, at the rate the page steps the scene
        // at: long enough for the gripped block to have stopped (~0.06 s)
        for _s in 0..(T / DT).round() as usize {
            state.step(DT, &vec![]);
        }
        state.articulated[0].bodies[0].pose.to_isometry().translation
    };

    // Assert - it has gone the run's travel at the speed it was pushed off
    // at, having neither slowed down nor sunk into the floor
    let free = slide(0.);
    assert_close!(free.x, v0 * T, 1e-3);
    assert_close!(free.z, w / 2., 1e-3);
    // Assert - and it is the coefficient doing that, not the contact having
    // stopped working: the same block on ABS's own 0.35 stops within a
    // centimetre of where it started.
    assert!(slide(0.35).x < 0.01);
}

/// Two bodies slide on each other at the coefficient the pair of them makes,
/// rather than at the scene's own.
///
/// A visual has always carried its own coefficient and the halfspace pass has
/// always read it; the articulated-articulated pass took `friction_mu`
/// instead, so *whatever* two bodies were made of they met at the scene-wide
/// 1.0 -- rubber on rubber. That is not merely too grippy. The dual cone
/// constrains a contact's relative velocity into a cone of half-angle
/// `atan(1/mu)` about its normal, so two contacts whose normals are further
/// apart than twice that leave only zero: at 1.0 that is 90 degrees, which
/// any two faces meeting at a sharper edge than a right angle exceed. A
/// dropped part landing on the corner of another was welded to it in mid-air,
/// with nothing in the scene to say why.
///
/// Run under both contact models, since each reads the coefficient its own way.
#[test]
fn two_bodies_slide_on_each_other_at_their_own_friction() {
    for model in [ContactModel::Cone, ContactModel::TwoPass] {
        two_bodies_slide_on_each_other_at_their_own_friction_under(model);
    }
}

fn two_bodies_slide_on_each_other_at_their_own_friction_under(model: ContactModel) {
    // Arrange
    const T: Float = 0.25;
    const DT: Float = 1. / 3600.;
    let v0 = 0.2;
    let w = 0.05;
    let slide = |mu: Float| {
        let mut state = Hybrid::empty();
        state.set_contact_model(model);
        state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));

        // A heavy slab resting on the ground, and the block on top of it, so
        // that the only contact under the moving body is body-on-body -- and
        // far wider than a second's travel, so the block stays on it
        let slab = 1.0;
        let mut below = Articulated::new_cube_at("slab", 100., slab, &vector![0., 0., slab / 2.]);
        below.bodies[0].visual[0].3 = Some(mu);
        state.add_articulated(below);

        let mut block =
            Articulated::new_cube_at("block", 0.02, w, &vector![0., 0., slab + w / 2.]);
        block.bodies[0].visual[0].3 = Some(mu);
        block.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v0, 0., 0.])),
        );
        state.add_articulated(block);

        // Act - a quarter of a second, at the rate the page steps the scene
        // at: long enough for the gripped block to have stopped (~0.06 s)
        for _s in 0..(T / DT).round() as usize {
            state.step(DT, &vec![]);
        }
        state.articulated[1].bodies[0].pose.to_isometry().translation
    };

    // Assert - frictionless, it keeps the speed it was pushed off at rather
    // than being held by a coefficient belonging to the scene and not to it
    let free = slide(0.);
    assert_close!(free.x, v0 * T, 1e-2);
    // Assert - and the contact is still working: on ABS's own 0.35 the same
    // block stops within a centimetre, and stays up on the one below it
    let gripped = slide(0.35);
    assert!(gripped.x < 0.01);
    assert_close!(gripped.z, 1. + w / 2., 1e-3);
}

/// A block pushed along the ground under `TwoPass` stays on the ground and
/// stops where Coulomb friction says it should, `v0^2 / (2 mu g)` along.
///
/// Under the cone a sliding contact has to leave the surface at `mu` times
/// its slip, so the same block skips along the floor in a run of little
/// hops instead -- which is the contrast asserted at the end, so this test
/// fails if the two models ever stop being different.
#[test]
fn a_sliding_block_stays_down_and_stops_at_the_coulomb_distance() {
    // Arrange
    let v0 = 0.2;
    let w = 0.05;
    let mu = 0.35;
    let dt = 1. / 3600.;
    let slide = |model: ContactModel| {
        let mut state = Hybrid::empty();
        state.set_contact_model(model);
        // The page's own tolerance. At the default, the solver's residual
        // is enough to set a block on four corners rocking by microradians
        // under either model, and the impacts as each corner lands back
        // add a few percent to the friction.
        state.set_solver_tolerance(1e-10);
        state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));
        let mut cube = Articulated::new_cube_at("block", 0.02, w, &vector![0., 0., w / 2.]);
        cube.bodies[0].visual[0].3 = Some(mu);
        cube.set_joint_v(
            0,
            JointVelocity::Spatial(SpatialVector::linear(vector![v0, 0., 0.])),
        );
        state.add_articulated(cube);

        // Act - a quarter second, at the rate the page steps the scene at:
        // longer than the slide takes to stop
        let mut lifted: Float = 0.;
        for _s in 0..900 {
            state.step(dt, &vec![]);
            let z = state.articulated[0].bodies[0].pose.to_isometry().translation.z;
            lifted = lifted.max(z - w / 2.);
        }
        let x = state.articulated[0].bodies[0].pose.to_isometry().translation.x;
        (x, lifted)
    };

    // Assert - it slid as far as kinetic friction lets it, to within the
    // half a step's travel that integrating the slow-down in steps costs,
    // and never left the ground on the way
    let (x, lifted) = slide(ContactModel::TwoPass);
    assert_close!(x, v0 * v0 / (2. * mu * GRAVITY), v0 * dt);
    assert!(lifted < 1e-6, "lifted {lifted} m");
    // Assert - while the cone, with the same block, hops a fifth of a
    // millimetre off the floor: `(mu * v0)^2 / 2g`, near enough
    let (_, lifted) = slide(ContactModel::Cone);
    assert!(lifted > 1e-4, "lifted {lifted} m");
}

/// Holds each wheel of a four-wheeled robot at a speed, left side forward
/// and right side back, with a torque proportional to how far off it is --
/// a robot told to turn right on the spot.
struct TurnOnTheSpot {
    wheel_speed: Float,
    gain: Float,
}

impl ArticulatedController for TurnOnTheSpot {
    fn control(&mut self, articulated: &Articulated, _input: &Vec<Float>) -> DVector<Float> {
        let v = articulated.v();
        let mut tau = DVector::zeros(articulated.dof());
        // the chassis' floating joint is the first six; the wheels follow
        // in the order front-left, rear-left, front-right, rear-right
        for (i, side) in [(6, 1.), (7, 1.), (8, -1.), (9, -1.)] {
            tau[i] = self.gain * (side * self.wheel_speed - v[i]);
        }
        tau
    }
}

/// A skid-steer robot turning on the spot keeps all four wheels on the
/// ground under `TwoPass`.
///
/// The mobile manipulator in how-to-build-a-robot, which this is sized
/// after: fixed wheels, so it turns by dragging every tyre sideways. Under
/// the cone each of those sliding contacts is thrown up at `mu` times its
/// sideways speed, and the robot bumps on its wheels all the way round --
/// which is the contrast asserted at the end.
#[test]
fn a_skid_steer_turning_on_the_spot_keeps_its_wheels_on_the_ground() {
    // Arrange
    let wheelbase = 0.152;
    let track = 0.128;
    let r = 0.0215;
    let turn = |model: ContactModel, direct: bool| {
        let mut state = Hybrid::empty();
        state.set_contact_model(model);
        state.set_direct_solve(direct);
        state.set_solver_tolerance(1e-10); // the page's own
        state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));

        // A chassis carried at axle height, clear of the ground, on four
        // wheels standing on it
        let chassis = Rigid::new_cuboid(0.3, wheelbase, track, 0.02, "chassis");
        let mut bodies = vec![chassis];
        let mut joints = vec![Joint::new_floating(Transform3D::move_xyz(
            "chassis",
            WORLD_FRAME,
            0.,
            0.,
            r,
        ))];
        for (name, x, y) in [
            ("front_left", wheelbase / 2., track / 2.),
            ("rear_left", -wheelbase / 2., track / 2.),
            ("front_right", wheelbase / 2., -track / 2.),
            ("rear_right", -wheelbase / 2., -track / 2.),
        ] {
            bodies.push(Rigid::new_sphere(0.02, r, name));
            joints.push(Joint::new_revolute(
                Transform3D::move_xyz(name, "chassis", x, y, 0.),
                Vector3::y_axis(),
            ));
        }
        state.add_articulated(Articulated::new(bodies, joints));
        // About 100 rpm at the wheel. The gain is kept under what one
        // explicit step can take of a wheel spinning free, I/dt.
        state.set_controller(
            0,
            TurnOnTheSpot {
                wheel_speed: 10.,
                gain: 0.005,
            },
        );

        // Act - half a second, at the rate the page steps the scene at
        let dt = 1. / 3600.;
        let mut lifted: Float = 0.;
        let mut yaw: Float = 0.;
        let mut last_yaw: Float = 0.;
        for _s in 0..1800 {
            state.step(dt, &vec![]);
            let robot = &state.articulated[0];
            for wheel in robot.bodies[1..].iter() {
                let z = wheel.pose.to_isometry().translation.z;
                lifted = lifted.max(z - r);
            }
            let now = robot.bodies[0].pose.to_isometry().rotation.euler_angles().2;
            let mut turned = now - last_yaw;
            if turned > PI {
                turned -= 2. * PI;
            } else if turned < -PI {
                turned += 2. * PI;
            }
            yaw += turned;
            last_yaw = now;
        }
        (yaw, lifted)
    };

    // Assert - it turned right, the way the wheels drive it -- left side
    // forward is clockwise seen from above -- with no wheel ever leaving
    // the ground
    let (yaw, lifted) = turn(ContactModel::TwoPass, false);
    assert!(yaw < -0.25, "turned {yaw} rad");
    assert!(lifted < 1e-6, "lifted {lifted} m");
    // Assert - the same when it is solved outright
    let (yaw_direct, lifted) = turn(ContactModel::TwoPass, true);
    assert_close!(yaw_direct, yaw, 1e-5);
    assert!(lifted < 1e-6, "lifted {lifted} m");
    // Assert - while under the cone the same robot comes off the ground.
    // It also barely turns -- a tenth of the angle -- since every
    // sideways scrub has to be paid for by lifting the whole robot, which
    // in the mass matrix's terms costs more than braking the wheels does.
    let (yaw_cone, lifted) = turn(ContactModel::Cone, false);
    assert!(lifted > 1e-6, "lifted {lifted} m");
    assert!(yaw_cone.abs() < yaw.abs() / 5., "turned {yaw_cone} rad");
}

/// A body welded to the world stays exactly where it was fixed, and what
/// hangs off it still answers to gravity.
///
/// This is a robot arm bolted to the bench: without it a free-rooted URDF is
/// pushed around the floor by its own servos' reaction torques, and the only
/// way in from outside was `applied_spring`, which is a force and so holds a
/// body approximately at best.
#[test]
fn a_body_fixed_to_the_world_does_not_move() {
    // Arrange - a base free to move, carrying an arm that gravity swings
    let l = 0.2;
    let w = 0.05;
    let m = 0.5;
    let run = |fixed: bool| {
        let mut state = Hybrid::empty();
        let base = Rigid::new_cuboid(m, w, w, w, "base");
        let base_joint = Joint::new_floating(Transform3D::identity("base", WORLD_FRAME));
        let arm = Rigid::new_cuboid_at(&vector![l / 2., 0., 0.], m, l, w, w, "arm");
        let arm_joint =
            Joint::new_revolute(Transform3D::identity("arm", "base"), Vector3::y_axis());
        let mut robot = Articulated::new(vec![base, arm], vec![base_joint, arm_joint]);
        if fixed {
            robot.fix_to_world(0);
        }
        state.add_articulated(robot);

        // Act - one second, at the rate the page steps the scene at. The arm
        // is a pendulum with a period well inside that, so how far it got is
        // the furthest it reached rather than where it ended up.
        let dt = 1. / 3600.;
        let mut swung: Float = 0.;
        for _s in 0..3600 {
            state.step(dt, &vec![]);
            swung = swung.max(state.articulated[0].q()[7].abs());
        }
        let base = state.articulated[0].bodies[0].pose.to_isometry().translation;
        (vector![base.x, base.y, base.z], swung)
    };

    // Assert - fixed, the base has not moved at all, while the arm on it
    // swung a quarter turn or better under its own weight
    let (held, swung) = run(true);
    assert_vec_close!(held, vector![0., 0., 0.], 1e-5);
    assert!(swung > PI / 4.);
    // Assert - and it is the weld doing that, not the scene: released, the
    // same base is a second's free fall lower
    let (dropped, _) = run(false);
    assert_close!(dropped.z, -0.5 * GRAVITY, 1e-2);
}

#[test]
fn range_constrained_joint() {
    // Arrange
    let mut state = build_range_constrained_joint();
    let tol = 1e-2;

    // Act
    let final_time = 2.0;
    let dt = 1e-3;
    let num_steps = (final_time / dt) as usize;
    for _s in 0..num_steps {
        state.step(dt, &vec![]);

        // Assert
        let q = state.articulated[0].q();
        assert!(q[1] >= q[0] - PI / 4. - tol);
        assert!(q[1] <= q[0] + PI / 4. + tol);
    }
}
