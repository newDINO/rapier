use rapier_testbed3d::Testbed;
use rapier3d::prelude::*;

pub fn init_world(testbed: &mut Testbed) {
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let impulse_joints = ImpulseJointSet::new();
    let multibody_joints = MultibodyJointSet::new();

    /*
     * Ground
     */
    let ground_size = 50.0;
    let ground_height = 0.1;

    let rigid_body = RigidBodyBuilder::fixed().translation(vector![0.0, -ground_height, 0.0]);
    let handle = bodies.insert(rigid_body);
    let collider = ColliderBuilder::cuboid(ground_size, ground_height, ground_size);
    colliders.insert_with_parent(collider, handle, &mut bodies);

    // A body with user force applied
    {
        let mut body = RigidBodyBuilder::dynamic().build();
        body.add_force(Vector::new(100.0, 0.0, 0.0), true);
        let handle = bodies.insert(body);
        let collider = ColliderBuilder::cuboid(1.0, 1.0, 1.0);
        colliders.insert_with_parent(collider, handle, &mut bodies);
    }

    testbed.set_world(bodies, colliders, impulse_joints, multibody_joints);
    testbed.look_at(point![-30.0, 4.0, -30.0], point![0.0, 1.0, 0.0]);
}
