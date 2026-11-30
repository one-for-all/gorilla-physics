use na::{zero, Isometry3, Matrix3xX, Translation3, UnitVector3};

use crate::{
    spatial::{
        geometric_jacobian::GeometricJacobian, spatial_acceleration::SpatialAcceleration,
        transform::Transform3D,
    },
    types::Float,
};

#[derive(Clone)]
/// Give springiness to a joint
pub struct JointSpring {
    pub k: Float, // spring constant
    pub l: Float, // rest length
}

/// Represents a prismatic joint connecting a predecessor and a successor body.
///
/// Note: joint frame is defined as the successor body frame
#[derive(Clone)]
pub struct PrismaticJoint {
    pub init_iso: Isometry3<Float>,
    pub transform: Transform3D,
    pub axis: UnitVector3<Float>, // axis expressed in successor body frame

    pub v: Float, // velocity of this joint
    q: Float,     // position of this joint

    pub spring: Option<JointSpring>,

    /// Reflected inertia of the drivetrain driving this joint, as a mass along
    /// the axis: a motor's rotor seen through a lead screw (J (2 pi / lead)^2).
    /// As on a revolute joint it accelerates with the joint but exerts no
    /// wrench on any body, so it adds to the joint's own diagonal of the mass
    /// matrix -- and, being no body, it has no weight.
    pub armature: Float,

    /// Max dry friction force that resists the motion of this joint, in N.
    pub dry_friction: Float,
}

impl PrismaticJoint {
    pub fn new(transform: Transform3D, axis: UnitVector3<Float>) -> Self {
        Self {
            init_iso: transform.iso,
            transform,
            axis,
            v: 0.,
            q: 0.,
            spring: None,
            armature: 0.,
            dry_friction: 0.,
        }
    }

    pub fn new_with_spring(
        transform: Transform3D,
        axis: UnitVector3<Float>,
        spring: JointSpring,
    ) -> Self {
        Self {
            init_iso: transform.iso,
            transform,
            axis,
            v: 0.,
            q: 0.,
            spring: Some(spring),
            armature: 0.,
            dry_friction: 0.,
        }
    }

    /// Return the spatial acceleration of the successor with respect
    /// to its predecessor, expressed in the successor frame.
    pub fn spatial_acceleration(&self, vdot: Float) -> SpatialAcceleration {
        SpatialAcceleration {
            body: self.transform.from.clone(),
            base: self.transform.to.clone(),
            frame: self.transform.from.clone(),
            angular: zero(),
            linear: self.axis.scale(vdot),
        }
    }

    pub fn motion_subspace(&self) -> GeometricJacobian {
        GeometricJacobian {
            body: self.transform.from.clone(),
            base: self.transform.to.clone(),
            frame: self.transform.from.clone(),
            angular: Matrix3xX::zeros(1),
            linear: Matrix3xX::from_column_slice(self.axis.as_slice()),
        }
    }

    pub fn set_q(&mut self, q: Float) {
        self.q = q;

        // Update the transform to be intial transform moved along axis by q
        self.transform.iso = self.init_iso * Translation3::from(self.axis.scale(q));
    }

    pub fn get_q(&self) -> Float {
        self.q
    }
}
