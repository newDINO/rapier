use std::sync::{Arc, Mutex};

use rapier_testbed3d::Testbed;
use rapier3d::prelude::*;

struct CustomState {
    last_body_handle: RigidBodyHandle,
    num_bodies: usize,
}

pub fn init_world(testbed: &mut Testbed) {
    let mut bodies = RigidBodySet::new();
    let mut colliders = ColliderSet::new();
    let impulse_joints = ImpulseJointSet::new();
    let mut multibody_joints = MultibodyJointSet::new();

    const MAX_CUSTOM_BODY_NUM: usize = 16;
    const COLLIDER_RADIUS: f32 = 0.5;
    const SHIFT: f32 = COLLIDER_RADIUS * 2.3;

    // Root
    let root_body = RigidBodyBuilder::fixed();
    let root_handle = bodies.insert(root_body);

    let root_collider = ColliderBuilder::cuboid(COLLIDER_RADIUS, COLLIDER_RADIUS, COLLIDER_RADIUS);
    colliders.insert_with_parent(root_collider, root_handle, &mut bodies);

    let mut state = CustomState {
        last_body_handle: root_handle,
        num_bodies: 1,
    };

    // Add statically
    for _ in 0..3 {
        let new_body = RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, -SHIFT * state.num_bodies as f32, 0.0))
            .angvel(Vector::new(0.0, 1.0, 0.0));
        let new_body_handle = bodies.insert(new_body);

        let collider = ColliderBuilder::cuboid(COLLIDER_RADIUS, COLLIDER_RADIUS, COLLIDER_RADIUS);
        colliders.insert_with_parent(collider, new_body_handle, &mut bodies);

        multibody_joints.insert(
            state.last_body_handle,
            new_body_handle,
            RevoluteJointBuilder::new(UnitVector::new_unchecked(Vector::new(0.0, 1.0, 0.0)))
                .local_anchor1(Point::new(0.0, -SHIFT, 0.0)),
            true,
        );
        state.last_body_handle = new_body_handle;
        state.num_bodies += 1;
    }

    // Add dynamically
    let state = Arc::new(Mutex::new(state));

    testbed.add_callback(move |mut graphics, physics, _, run_state| {
        let mut last_state = state.lock().unwrap();
        if run_state.timestep_id % 64 != 63 || last_state.num_bodies >= MAX_CUSTOM_BODY_NUM {
            return;
        }

        let new_body = RigidBodyBuilder::dynamic()
            .translation(Vector::new(0.0, -SHIFT * last_state.num_bodies as f32, 0.0))
            .angvel(Vector::new(0.0, 1.0, 0.0));
        let new_body_handle = physics.bodies.insert(new_body);

        let collider = ColliderBuilder::cuboid(COLLIDER_RADIUS, COLLIDER_RADIUS, COLLIDER_RADIUS);
        physics
            .colliders
            .insert_with_parent(collider, new_body_handle, &mut physics.bodies);

        if let Some(graphics) = &mut graphics {
            graphics.add_body(new_body_handle, &physics.bodies, &physics.colliders);
        }

        physics.multibody_joints.insert(
            last_state.last_body_handle,
            new_body_handle,
            RevoluteJointBuilder::new(UnitVector::new_unchecked(Vector::new(0.0, 1.0, 0.0)))
                .local_anchor1(Point::new(0.0, -SHIFT, 0.0)),
            true,
        );
        last_state.last_body_handle = new_body_handle;
        last_state.num_bodies += 1;
    });

    /*
     * Set up the testbed.
     */
    testbed.set_world(bodies, colliders, impulse_joints, multibody_joints);
    testbed.look_at(point![-30.0, 4.0, -30.0], point![0.0, 1.0, 0.0]);
}
