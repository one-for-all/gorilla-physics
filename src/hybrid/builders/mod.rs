use na::{vector, Isometry3, UnitQuaternion, Vector3};
use rand::Rng;

#[cfg(any(target_arch = "wasm32", rust_analyzer))]
use crate::interface::util::read_web_file;
#[cfg(not(target_arch = "wasm32"))]
use crate::util::read_file;
use crate::{
    collision::halfspace::HalfSpace,
    hybrid::{
        articulated::Articulated, cloth::Cloth, control::GripperController,
        static_body::StaticBody, visual::rigid_mesh::RigidMesh, Deformable, Hybrid, Rigid,
    },
    joint::{
        constraint::{
            constraint_revolute::RevoluteConstraintJoint, Constraint, RelativeRangeConstraint,
        },
        Joint, JointVelocity,
    },
    spatial::transform::Transform3D,
    types::Float,
    PI, WORLD_FRAME,
};

pub fn build_claw() -> Hybrid {
    let mut state = Hybrid::empty();

    let m = 1.0;

    let l_palm = 1.0; // half-size of palm
    let h_palm = 0.1;
    let palm_frame = "palm";
    let palm = Rigid::new_cuboid(m, l_palm, l_palm, h_palm, palm_frame);
    // let palm_joint = Joint::new_prismatic(
    //     Transform3D::move_xyz(palm_frame, WORLD_FRAME, 0.5, 0.5, 1.1),
    //     Vector3::z_axis(),
    // );
    let palm_joint = Joint::new_fixed(Transform3D::move_xyz(
        palm_frame,
        WORLD_FRAME,
        0.5,
        0.5,
        1.1,
    ));

    let l_finger = 1.0;
    let w_finger = 0.1;
    let left_frame = "left finger";
    let mut left = Rigid::new_cuboid_at(
        &vector![-l_finger / 2., 0., 0.],
        m,
        l_finger,
        w_finger,
        w_finger,
        left_frame,
    );
    left.add_cuboid_at(
        &vector![-l_finger, 0., -l_finger / 2.],
        m,
        w_finger,
        w_finger,
        l_finger,
    );
    let left_joint = Joint::new_revolute(
        Transform3D::move_x(left_frame, palm_frame, -l_palm / 2.),
        Vector3::y_axis(),
    );

    let right_frame = "right finger";
    let mut right = Rigid::new_cuboid_at(
        &vector![l_finger / 2., 0., 0.],
        m,
        l_finger,
        w_finger,
        w_finger,
        right_frame,
    );
    right.add_cuboid_at(
        &vector![l_finger, 0., -l_finger / 2.],
        m,
        w_finger,
        w_finger,
        l_finger,
    );
    let right_joint = Joint::new_revolute(
        Transform3D::move_x(right_frame, palm_frame, l_palm / 2.),
        Vector3::y_axis(),
    );

    let articulated = Articulated::new(
        vec![palm, left, right],
        vec![palm_joint, left_joint, right_joint],
    );

    state.add_articulated(articulated);

    // state.add_deformable(Deformable::new_cube());
    state.add_deformable(Deformable::new_dense_cube(1., 2, 1e3, 10.));
    // let n_nodes = state.deformables[0].nodes.len();
    // let v = vector![3., 0., 0.];
    // let v = vec![v; n_nodes];
    // state.set_deformable_velocities(vec![v]);

    state.add_halfspace(HalfSpace::new(Vector3::z_axis(), -0.5));

    state
}

pub fn build_gripper() -> Articulated {
    let m = 10.0;

    let w_base = 0.5;
    let h_base = 0.1;
    let base_frame = "base";
    let base = Rigid::new_cuboid(m, w_base, w_base, h_base, base_frame);
    let base_joint = Joint::new_prismatic(
        Transform3D::move_xyz(base_frame, WORLD_FRAME, 0.5, 0.5, 1.2),
        Vector3::z_axis(),
    );

    let l_palm = 1.5; // half-size of palm
    let h_palm = 0.1;
    let palm_frame = "palm";
    let palm = Rigid::new_cuboid(m, l_palm, l_palm, h_palm, palm_frame);
    let palm_joint = Joint::new_prismatic(
        Transform3D::move_z(palm_frame, base_frame, -h_base),
        Vector3::x_axis(),
    );

    let l_finger = 1.0;
    let w_finger = 0.1;
    let d_finger = 0.5;
    let left_frame = "left finger";
    let left = Rigid::new_cuboid(m, w_finger, d_finger, l_finger, left_frame);
    let left_joint = Joint::new_prismatic(
        Transform3D::move_xyz(left_frame, palm_frame, -l_palm / 2., 0., -l_finger / 2.),
        Vector3::x_axis(),
    );

    let right_frame = "right finger";
    let right = Rigid::new_cuboid(m, w_finger, d_finger, l_finger, right_frame);
    let right_joint = Joint::new_prismatic(
        Transform3D::move_xyz(right_frame, palm_frame, l_palm / 2., 0., -l_finger / 2.),
        Vector3::x_axis(),
    );

    let articulated = Articulated::new(
        vec![base, palm, left, right],
        vec![base_joint, palm_joint, left_joint, right_joint],
    );
    articulated
}

pub fn build_gripper_cube() -> Hybrid {
    let mut state = Hybrid::empty();
    let gripper = build_gripper();
    state.add_articulated(gripper);
    state.set_controller(0, GripperController::new(1. / 120.));

    state.add_deformable(Deformable::new_dense_cube(1., 2, 1e3, 27.));

    let mut cube = Deformable::new_dense_cube(1., 1, 1e3, 10.);
    cube.translate(&vector![-2., 0., 0.]);
    state.add_deformable(cube);

    state.add_halfspace(HalfSpace::new(Vector3::z_axis(), -0.5));

    state
}

pub fn build_gripper_cloth() -> Hybrid {
    let mut state = Hybrid::empty();
    let gripper = build_gripper();
    state.add_articulated(gripper);
    state.set_controller(0, GripperController::new(1. / 120.));

    state.add_cloth(Cloth::new_square(
        UnitQuaternion::from_axis_angle(&Vector3::y_axis(), -PI / 2.),
        vector![0.5, 0., 0.1],
        1e3,
    ));
    state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));
    state
}

pub fn build_cube_cloth() -> Hybrid {
    let mut state = Hybrid::empty();
    let m = 1.0;
    let w = 0.5;
    let cube_frame = "cube";
    let cube = Rigid::new_cuboid(m, w, w, w, cube_frame);
    let cube_to_world = Transform3D::move_xyz(cube_frame, WORLD_FRAME, -0.6, 0.5, 0.);
    let mut articulated = Articulated::new(
        vec![cube],
        vec![Joint::new_prismatic(cube_to_world, Vector3::x_axis())],
    );
    articulated.set_joint_v(0, JointVelocity::Float(1.0));
    state.add_articulated(articulated);

    state.add_cloth(Cloth::new_square(
        UnitQuaternion::identity(),
        vector![0., 0., 0.],
        1e4,
    ));

    state.disable_gravity();

    state
}

pub fn build_teddy(buf: &str) -> Hybrid {
    let mut state = Hybrid::empty();

    let mut deformable = Deformable::new_from_vtk(buf, 1e3, 1000.0);
    deformable.translate(&vector![0., 0., 1.0]);
    state.add_deformable(deformable);

    // state.disable_gravity();

    state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));

    state
}

pub fn build_cube_frenzy() -> Hybrid {
    let mut state = Hybrid::empty();

    let mut rng = rand::rng();

    let w = 1.0;

    let arena_size = w * 0.5;

    let n = 2;
    for i in 0..n {
        let mut deformable = Deformable::new_dense_cube(w, 1, 1e3, 10.);
        let x = rng.random_range(-arena_size..arena_size);
        let y = rng.random_range(-arena_size..arena_size);
        deformable.translate(&vector![x, y, 1. + (w + 0.01) * i as Float]);
        state.add_deformable(deformable);
    }

    state.add_halfspace(HalfSpace::new(Vector3::z_axis(), 0.));

    state
}

pub async fn import_static_body(filepath: &str) -> StaticBody {
    #[cfg(not(any(target_arch = "wasm32", rust_analyzer)))]
    let buffer = read_file(&format!("data/{}", filepath));

    #[cfg(any(target_arch = "wasm32", rust_analyzer))]
    let buffer = read_web_file(filepath).await;

    let mesh = RigidMesh::new_from_obj(&buffer);
    let body = StaticBody::new(mesh, Isometry3::rotation(Vector3::x_axis().scale(PI / 2.)));

    body
}

pub async fn build_soundbox() -> StaticBody {
    // Add table
    #[cfg(not(any(target_arch = "wasm32", rust_analyzer)))]
    let buffer = read_file("data/table/table.obj");

    #[cfg(any(target_arch = "wasm32", rust_analyzer))]
    let buffer = read_web_file("table/table.obj").await;

    let mesh = RigidMesh::new_from_obj(&buffer);
    let table = StaticBody::new(mesh, Isometry3::rotation(Vector3::x_axis().scale(PI / 2.)));

    table
}

pub fn build_parallel_bar() -> Hybrid {
    let mut state = Hybrid::empty();

    let l = 1.;
    let w = 0.1;
    let m = 1.0;

    let bar1_frame = "bar1";
    let bar1 = Rigid::new_cuboid_at(&vector![l / 2., 0., 0.], m, l, w, w, bar1_frame);
    let bar1_joint = Joint::new_revolute(
        Transform3D::identity(bar1_frame, WORLD_FRAME),
        Vector3::y_axis(),
    );

    let bar2_frame = "bar2";
    let bar2 = Rigid::new_cuboid_at(&vector![0., 0., -l / 2.], m, w, w, l, bar2_frame);
    let bar2_joint = Joint::new_revolute(
        Transform3D::move_x(bar2_frame, bar1_frame, l),
        Vector3::y_axis(),
    );

    let bar3_frame = "bar3";
    let bar3 = Rigid::new_cuboid_at(&vector![-l / 2., 0., 0.], m, l, w, w, bar3_frame);
    let bar3_joint = Joint::new_revolute(
        Transform3D::move_z(bar3_frame, bar2_frame, -l),
        Vector3::y_axis(),
    );

    let bar4_frame = "bar4";
    let bar4 = Rigid::new_cuboid_at(&vector![0., 0., l / 2.], m, w, w, l, bar4_frame);
    let bar4_joint = Joint::new_revolute(
        Transform3D::move_x(bar4_frame, bar3_frame, -l),
        Vector3::y_axis(),
    );

    let mut articulated = Articulated::new(
        vec![bar1, bar2, bar3, bar4],
        vec![bar1_joint, bar2_joint, bar3_joint, bar4_joint],
    );

    articulated.add_constraints(vec![Constraint::Revolute(RevoluteConstraintJoint::new(
        bar4_frame,
        Isometry3::translation(0., 0., l),
        bar1_frame,
        Isometry3::identity(),
        Vector3::y_axis(),
    ))]);

    state.add_articulated(articulated);

    state
}

pub fn build_range_constrained_joint() -> Hybrid {
    let mut state = Hybrid::empty();

    let l = 1.;
    let w = 0.1;
    let m = 1.0;

    // downward bar
    let bar1_frame = "bar1";
    let bar1 = Rigid::new_cuboid_at(&vector![0., 0., -l / 2.], m, w, w, l, bar1_frame);
    let bar1_joint = Joint::new_revolute(
        Transform3D::identity(bar1_frame, WORLD_FRAME),
        Vector3::y_axis(),
    );

    // rightward bar
    let bar2_frame = "bar2";
    let bar2 = Rigid::new_cuboid_at(&vector![l / 2., 0., 0.], m, l, w, w, bar2_frame);
    let bar2_joint = Joint::new_revolute(
        Transform3D::identity(bar2_frame, WORLD_FRAME),
        Vector3::y_axis(),
    );

    let mut articulated = Articulated::new(vec![bar1, bar2], vec![bar1_joint, bar2_joint]);
    articulated.add_relative_range_constraints(vec![RelativeRangeConstraint::new(
        bar2_frame,
        bar1_frame,
        -PI / 4.,
        PI / 4.,
    )]);

    articulated.set_joint_v(1, JointVelocity::Float(-5.));

    state.add_articulated(articulated);

    state
}

pub fn build_parallel_bar_with_range_constraint() -> Hybrid {
    let mut state = Hybrid::empty();

    let l = 1.;
    let w = 0.1;
    let m = 1.0;

    // downward bar
    let bar1_frame = "bar1";
    let bar1 = Rigid::new_cuboid_at(&vector![0., 0., -l / 2.], m, w, w, l, bar1_frame);
    let bar1_joint = Joint::new_revolute(
        Transform3D::identity(bar1_frame, WORLD_FRAME),
        Vector3::y_axis(),
    );

    // rightward bar
    let bar2_frame = "bar2";
    let bar2 = Rigid::new_cuboid_at(&vector![l / 2., 0., 0.], m, l, w, w, bar2_frame);
    let bar2_joint = Joint::new_revolute(
        Transform3D::identity(bar2_frame, WORLD_FRAME),
        Vector3::y_axis(),
    );

    let bar3_frame = "bar3";
    let bar3 = Rigid::new_cuboid_at(&vector![0., 0., -l / 2.], m, w, w, l, bar3_frame);
    let bar3_joint = Joint::new_revolute(
        Transform3D::move_x(bar3_frame, bar2_frame, l),
        Vector3::y_axis(),
    );

    let bar4_frame = "bar4";
    let bar4 = Rigid::new_cuboid_at(&vector![-l / 2., 0., 0.], m, l, w, w, bar4_frame);
    let bar4_joint = Joint::new_revolute(
        Transform3D::move_z(bar4_frame, bar3_frame, -l),
        Vector3::y_axis(),
    );

    let mut articulated = Articulated::new(
        vec![bar1, bar2, bar3, bar4],
        vec![bar1_joint, bar2_joint, bar3_joint, bar4_joint],
    );

    articulated.add_constraints(vec![Constraint::Revolute(RevoluteConstraintJoint::new(
        bar1_frame,
        Isometry3::translation(0., 0., -l),
        bar4_frame,
        Isometry3::translation(-l, 0., 0.),
        Vector3::y_axis(),
    ))]);

    articulated.add_relative_range_constraints(vec![RelativeRangeConstraint::new(
        bar2_frame,
        bar1_frame,
        -PI / 4.,
        PI / 4.,
    )]);

    state.add_articulated(articulated);

    state
}
