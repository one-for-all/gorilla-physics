use std::ops::{Add, Div, Mul};

use fixed::FixedJoint;
use floating::FloatingJoint;
use na::{dvector, vector, DVector, UnitVector3, Vector3};
use prismatic::PrismaticJoint;
use revolute::RevoluteJoint;

use crate::spatial::{
    geometric_jacobian::GeometricJacobian, pose::Pose, spatial_vector::SpatialVector,
    transform::Transform3D,
};
use crate::types::Float;

pub mod constraint;
pub mod fixed;
pub mod floating;
pub mod prismatic;
pub mod revolute;

#[derive(Clone)]
pub enum Joint {
    FixedJoint(FixedJoint),
    RevoluteJoint(RevoluteJoint),
    PrismaticJoint(PrismaticJoint),
    FloatingJoint(FloatingJoint),
}

impl Joint {
    /// twist of each joint expressed in each joint (successor) frame
    pub fn twist(&self) -> SpatialVector {
        match self {
            Joint::FixedJoint(_) => SpatialVector::zero(),
            Joint::RevoluteJoint(joint) => SpatialVector::angular(joint.axis.scale(joint.v)),
            Joint::PrismaticJoint(joint) => SpatialVector::linear(joint.axis.scale(joint.v)),
            Joint::FloatingJoint(joint) => joint.v,
        }
    }

    pub fn v(&self) -> DVector<Float> {
        match self {
            Joint::FixedJoint(_) => dvector![],
            Joint::RevoluteJoint(j) => dvector![j.v],
            Joint::PrismaticJoint(j) => dvector![j.v],
            Joint::FloatingJoint(j) => j.v.as_dvector(),
        }
    }

    pub fn q(&self) -> DVector<Float> {
        match self {
            Joint::FixedJoint(_) => dvector![],
            Joint::RevoluteJoint(j) => dvector![j.get_q()],
            Joint::PrismaticJoint(j) => dvector![j.get_q()],
            Joint::FloatingJoint(j) => j.get_q().as_dvec(),
        }
    }

    pub fn transform(&self) -> &Transform3D {
        match self {
            Joint::FixedJoint(joint) => &joint.transform,
            Joint::RevoluteJoint(joint) => &joint.transform,
            Joint::PrismaticJoint(joint) => &joint.transform,
            Joint::FloatingJoint(joint) => &joint.transform,
        }
    }

    pub fn axis(&self) -> &Vector3<Float> {
        match self {
            Joint::FixedJoint(_) => panic!("Fixed joint has no axis"),
            Joint::RevoluteJoint(joint) => &joint.axis,
            Joint::PrismaticJoint(joint) => &joint.axis,
            Joint::FloatingJoint(_) => panic!("Floating joint has no axis"),
        }
    }

    pub fn motion_subspace(&self) -> GeometricJacobian {
        match self {
            Joint::FixedJoint(joint) => joint.motion_subspace(),
            Joint::RevoluteJoint(joint) => joint.motion_subspace(),
            Joint::PrismaticJoint(joint) => joint.motion_subspace(),
            Joint::FloatingJoint(joint) => joint.motion_subspace(),
        }
    }

    pub fn dof(&self) -> usize {
        match self {
            Joint::FixedJoint(_) => 0,
            Joint::RevoluteJoint(_) => 1,
            Joint::PrismaticJoint(_) => 1,
            Joint::FloatingJoint(_) => 6,
        }
    }

    /// Reflected drivetrain inertia seen at this joint. Only single-dof joints
    /// carry one, so it lands on a single diagonal entry of the mass matrix.
    pub fn armature(&self) -> Float {
        match self {
            Joint::RevoluteJoint(joint) => joint.armature,
            Joint::PrismaticJoint(joint) => joint.armature,
            _ => 0.,
        }
    }

    /// Attach a reflected drivetrain inertia to this joint, e.g. a servo's
    /// motor rotor seen through its gearbox. Composes with any constructor.
    pub fn with_armature(mut self, armature: Float) -> Self {
        match &mut self {
            Joint::RevoluteJoint(joint) => joint.armature = armature,
            Joint::PrismaticJoint(joint) => joint.armature = armature,
            _ => panic!("armature is only supported on single-dof joints"),
        }
        self
    }

    /// Dry friction limit resisting motion of this joint, i.e. the largest
    /// torque it can absorb before it starts to move.
    pub fn dry_friction(&self) -> Float {
        match self {
            Joint::RevoluteJoint(joint) => joint.dry_friction,
            Joint::PrismaticJoint(joint) => joint.dry_friction,
            _ => 0.,
        }
    }

    /// Set the dry friction on this joint: N*m on a revolute joint, N on a
    /// prismatic one
    pub fn with_dry_friction(mut self, friction: Float) -> Self {
        assert!(
            friction >= 0.,
            "dry friction: {} must be non-negative",
            friction
        );
        match &mut self {
            Joint::RevoluteJoint(joint) => joint.dry_friction = friction,
            Joint::PrismaticJoint(joint) => joint.dry_friction = friction,
            _ => panic!("dry friction is only supported on single-dof joints"),
        }
        self
    }

    pub fn new_revolute(transform: Transform3D, axis: UnitVector3<Float>) -> Self {
        Self::RevoluteJoint(RevoluteJoint::new(transform, axis))
    }

    /// New revolute joint whose initial q is set
    pub fn new_revolute_with_q(q: Float, transform: Transform3D, axis: UnitVector3<Float>) -> Self {
        Self::RevoluteJoint(RevoluteJoint::new_with_q(q, transform, axis))
    }

    pub fn new_floating(transform: Transform3D) -> Self {
        Self::FloatingJoint(FloatingJoint::new(transform))
    }

    pub fn new_fixed(transform: Transform3D) -> Self {
        Self::FixedJoint(FixedJoint::new(transform))
    }

    pub fn new_prismatic(transform: Transform3D, axis: UnitVector3<Float>) -> Self {
        Self::PrismaticJoint(PrismaticJoint::new(transform, axis))
    }

    pub fn reset(&mut self) {
        match self {
            Joint::FixedJoint(_) => {}
            Joint::RevoluteJoint(j) => {
                j.set_q(0.);
                j.v = 0.
            }
            Joint::PrismaticJoint(j) => {
                j.set_q(0.);
                j.v = 0.
            }
            Joint::FloatingJoint(j) => {
                j.set_q(Pose::identity());
                j.v = SpatialVector::zero();
            }
        }
    }
}

pub trait ToFloatDVec {
    fn to_float_dvec(&self) -> DVector<Float>;
}

pub trait FromFloatDVec {
    /// Create a Vec<enum> from float DVector, where v_ref is used to infer each specific enum type
    fn from_float_dvec(v_new: &DVector<Float>, v_ref: &Self) -> Self;
}

#[derive(Clone, Debug)]
pub enum JointPosition {
    Float(Float), // Single float-valued joint position value
    Pose(Pose),   // 3D pose that represents the position of floating joint
    None,         // for fixed joint
}

impl JointPosition {
    pub fn float(&self) -> Float {
        match self {
            JointPosition::Float(v) => *v,
            _ => panic!("JointPosition is not a float"),
        }
    }

    pub fn pose(&self) -> &Pose {
        match self {
            JointPosition::Pose(pose) => pose,
            _ => panic!("JointPosition is not a pose"),
        }
    }
}

impl ToFloatDVec for Vec<JointPosition> {
    fn to_float_dvec(&self) -> DVector<Float> {
        let mut result: DVector<Float> = dvector![];
        for v in self.iter() {
            match v {
                JointPosition::Float(v) => {
                    result.extend([*v]);
                }
                JointPosition::Pose(v) => {
                    result.extend(v.rotation.coords.iter().cloned()); // [x, y, z, w]
                    result.extend(v.translation.iter().cloned());
                }
                JointPosition::None => {}
            }
        }
        result
    }
}

pub trait ToJointPositionVec {
    fn to_joint_pos_vec(&self) -> Vec<JointPosition>;
}

impl ToJointPositionVec for Vec<Float> {
    fn to_joint_pos_vec(&self) -> Vec<JointPosition> {
        self.iter()
            .map(|f| JointPosition::Float(f.clone()))
            .collect()
    }
}

#[derive(Clone, Debug)]
pub enum JointVelocity {
    Float(Float),           // Single float-valued joint speed value
    Spatial(SpatialVector), // 3D spatial velocity of floating joint
    None,                   // for fixed joint
}

impl JointVelocity {
    pub fn float(&self) -> Float {
        match self {
            JointVelocity::Float(v) => *v,
            _ => panic!("JointVelocity is not a Float"),
        }
    }

    pub fn spatial(&self) -> &SpatialVector {
        match self {
            JointVelocity::Spatial(v) => v,
            _ => panic!("JointVelocity is not a Twist"),
        }
    }
}

impl FromFloatDVec for Vec<JointVelocity> {
    /// Convert from raw floats to joint velocity types
    fn from_float_dvec(v_new: &DVector<Float>, v_ref: &Vec<JointVelocity>) -> Self {
        let mut i = 0;
        v_ref
            .iter()
            .map(|v| match v {
                JointVelocity::Float(_) => {
                    let v_new = v_new[i];
                    i += 1;
                    JointVelocity::Float(v_new)
                }
                JointVelocity::Spatial(_) => {
                    let angular = vector![v_new[i], v_new[i + 1], v_new[i + 2]];
                    let linear = vector![v_new[i + 3], v_new[i + 4], v_new[i + 5]];
                    i += 6;
                    JointVelocity::Spatial(SpatialVector { angular, linear })
                }
                JointVelocity::None => JointVelocity::None,
            })
            .collect()
    }
}

impl ToFloatDVec for Vec<JointVelocity> {
    fn to_float_dvec(&self) -> DVector<Float> {
        let mut result: DVector<Float> = dvector![];
        for v in self.iter() {
            match v {
                JointVelocity::Float(v) => {
                    result.extend([*v]);
                }
                JointVelocity::Spatial(v) => {
                    result.extend(v.angular.iter().cloned());
                    result.extend(v.linear.iter().cloned());
                }
                JointVelocity::None => {}
            }
        }
        result
    }
}

pub trait ToJointVelocityVec {
    fn to_joint_vel_vec(&self) -> Vec<JointVelocity>;
}

impl ToJointVelocityVec for Vec<Float> {
    fn to_joint_vel_vec(&self) -> Vec<JointVelocity> {
        self.iter()
            .map(|f| JointVelocity::Float(f.clone()))
            .collect()
    }
}

#[derive(Clone, Debug)]
pub enum JointTorque {
    Float(Float),           // Single float-valued joint torque
    Spatial(SpatialVector), // 3D spatial wrench applied to floating joint
    None,                   // for fixed joint
}

impl JointTorque {
    pub fn float(&self) -> Float {
        match self {
            JointTorque::Float(v) => *v,
            _ => panic!("JointTorque is not a Float"),
        }
    }

    pub fn spatial(&self) -> &SpatialVector {
        match self {
            JointTorque::Spatial(v) => v,
            _ => panic!("JointTorque is not a Twist"),
        }
    }
}

pub trait ToJointTorqueVec {
    fn to_joint_torque_vec(&self) -> Vec<JointTorque>;
}

impl ToJointTorqueVec for Vec<Float> {
    fn to_joint_torque_vec(&self) -> Vec<JointTorque> {
        self.iter().map(|f| JointTorque::Float(f.clone())).collect()
    }
}

impl ToFloatDVec for Vec<JointTorque> {
    fn to_float_dvec(&self) -> DVector<Float> {
        let mut result: DVector<Float> = dvector![];
        for v in self.iter() {
            match v {
                JointTorque::Float(v) => {
                    result.extend([*v]);
                }
                JointTorque::Spatial(v) => {
                    result.extend(v.angular.iter().cloned());
                    result.extend(v.linear.iter().cloned());
                }
                JointTorque::None => {}
            }
        }
        result
    }
}

#[derive(Clone, Debug, Copy)]
pub enum JointAcceleration {
    Float(Float),           // Single float-valued joint acceleration value
    Spatial(SpatialVector), // 3D spatial acceleration of floating joint
    None,                   // for fixed joint
}

impl JointAcceleration {
    pub fn float(&self) -> Float {
        match self {
            JointAcceleration::Float(v) => *v,
            _ => panic!("JointAcceleration is not a Float"),
        }
    }

    pub fn spatial(&self) -> &SpatialVector {
        match self {
            JointAcceleration::Spatial(v) => v,
            _ => panic!("JointAcceleration is not a Spatial Vector"),
        }
    }
}

impl ToFloatDVec for Vec<JointAcceleration> {
    fn to_float_dvec(&self) -> DVector<Float> {
        let mut result: DVector<Float> = dvector![];
        for v in self.iter() {
            match v {
                JointAcceleration::Float(v) => {
                    result.extend([*v]);
                }
                JointAcceleration::Spatial(v) => {
                    result.extend(v.angular.iter().cloned());
                    result.extend(v.linear.iter().cloned());
                }
                JointAcceleration::None => {}
            }
        }
        result
    }
}

impl Mul<Float> for &JointAcceleration {
    type Output = JointAcceleration;

    fn mul(self, rhs: Float) -> Self::Output {
        match self {
            JointAcceleration::Float(ja) => JointAcceleration::Float(ja * rhs),
            JointAcceleration::Spatial(ja) => JointAcceleration::Spatial(ja * rhs),
            JointAcceleration::None => panic!("Fixed joint acceleration None cannot be multiplied"),
        }
    }
}

impl Add for JointAcceleration {
    type Output = JointAcceleration;

    fn add(self, rhs: Self) -> Self::Output {
        match self {
            JointAcceleration::Float(ja) => JointAcceleration::Float(ja + rhs.float()),
            JointAcceleration::Spatial(ja) => JointAcceleration::Spatial(&ja + rhs.spatial()),
            JointAcceleration::None => panic!("Fixed joint acceleration None cannot be added"),
        }
    }
}

impl Div<Float> for JointAcceleration {
    type Output = JointAcceleration;

    fn div(self, rhs: Float) -> Self::Output {
        match self {
            JointAcceleration::Float(ja) => JointAcceleration::Float(ja / rhs),
            JointAcceleration::Spatial(ja) => JointAcceleration::Spatial(&ja / rhs),
            JointAcceleration::None => panic!("Fixed joint acceleration None cannot be divided"),
        }
    }
}
