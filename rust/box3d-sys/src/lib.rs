//! Box3D, the 3D physics engine, compiled from this fork's C sources, behind the flat C interface in
//! `shim/metallic_box3d.h`.
//!
//! The shim fills Box3D's own definitions from their defaults in C, so these bindings never mirror Box3D's large
//! structs: every function takes scalars, ids stored as integers (0 is none), and the small `#[repr(C)]` structs below.
//! Everything is `unsafe` to call; a safe wrapper (Metallic's `metallic_physics`) keeps ids valid and calls from one
//! thread at a time per world.

#![no_std]
#![allow(non_camel_case_types)]

use core::ffi::{c_int, c_void};

/// A position and rotation: `q` is a unit quaternion (x, y, z, w).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_transform {
    /// The position.
    pub p: [f32; 3],
    /// The rotation (x, y, z, w).
    pub q: [f32; 4],
}

/// What a shape is made of.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_material {
    /// Mass per unit volume.
    pub density: f32,
    /// Coulomb friction, usually 0 to 1.
    pub friction: f32,
    /// Bounciness, 0 to 1.
    pub restitution: f32,
}

/// A body that moved in the last step.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_move {
    /// The body's user data.
    pub user: u64,
    /// Where it is now.
    pub transform: mb3_transform,
    /// 1 when it fell asleep this step.
    pub fell_asleep: u8,
}

/// Where a ray hit a shape.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct mb3_ray_hit {
    /// The user data of the body hit.
    pub user: u64,
    /// The point hit.
    pub point: [f32; 3],
    /// The surface's normal there.
    pub normal: [f32; 3],
    /// How far along the ray, 0 to 1.
    pub fraction: f32,
}

/// Whether a ray may hit the body with user data `user`.
pub type mb3_accept_fn = unsafe extern "C" fn(context: *mut c_void, user: u64) -> bool;

/// A body that never moves.
pub const MB3_STATIC: c_int = 0;
/// A body moved by setting its velocity, unmoved by forces.
pub const MB3_KINEMATIC: c_int = 1;
/// A body moved by forces and collisions.
pub const MB3_DYNAMIC: c_int = 2;

unsafe extern "C" {
    /// A world with `gravity`, stepped on `workers` threads (1: the caller's alone). 0 when it could not be made.
    pub fn mb3_world_create(gravity: *const f32, workers: u32) -> u32;
    /// Destroys `world` and everything in it.
    pub fn mb3_world_destroy(world: u32);
    /// Sets `world`'s gravity.
    pub fn mb3_world_set_gravity(world: u32, gravity: *const f32);
    /// Advances `world` by `dt` seconds in `sub_steps` sub-steps.
    pub fn mb3_world_step(world: u32, dt: f32, sub_steps: c_int);
    /// The bodies that moved in the last step: copies up to `capacity` into `out`, returns how many there are.
    pub fn mb3_world_moves(world: u32, out: *mut mb3_move, capacity: c_int) -> c_int;
    /// How many bodies are awake.
    pub fn mb3_world_awake_count(world: u32) -> c_int;
    /// The nearest shape along `translation` from `origin` whose body `accept` takes (every one when it is `None`),
    /// into `hit`. Returns whether there is one.
    pub fn mb3_world_cast_ray(
        world: u32,
        origin: *const f32,
        translation: *const f32,
        accept: Option<mb3_accept_fn>,
        context: *mut c_void,
        hit: *mut mb3_ray_hit,
    ) -> bool;

    /// A body of `kind` ([`MB3_STATIC`], ...) at `at`, carrying `user`. 0 when it could not be made.
    pub fn mb3_body_create(world: u32, kind: c_int, at: *const mb3_transform, user: u64) -> u64;
    /// Destroys `body` and its shapes.
    pub fn mb3_body_destroy(body: u64);
    /// Makes `body` static, kinematic or dynamic.
    pub fn mb3_body_set_type(body: u64, kind: c_int);
    /// Moves `body` to `at` at once (a teleport).
    pub fn mb3_body_set_transform(body: u64, at: *const mb3_transform);
    /// Where `body` is.
    pub fn mb3_body_transform(body: u64, out: *mut mb3_transform);
    /// Sets `body`'s velocities.
    pub fn mb3_body_set_velocity(body: u64, linear: *const f32, angular: *const f32);
    /// `body`'s velocities.
    pub fn mb3_body_velocity(body: u64, linear: *mut f32, angular: *mut f32);
    /// Whether `body` is awake.
    pub fn mb3_body_is_awake(body: u64) -> bool;
    /// Wakes `body` or puts it to sleep.
    pub fn mb3_body_set_awake(body: u64, awake: bool);

    /// A box of half-extents `half` on `body`. One that does not `collide` touches nothing, but rays hit it.
    pub fn mb3_shape_box(body: u64, half: *const f32, material: *const mb3_material, collide: bool) -> u64;
    /// A sphere about `body`'s origin.
    pub fn mb3_shape_sphere(body: u64, radius: f32, material: *const mb3_material, collide: bool) -> u64;
    /// The convex hull of `count` points (x, y, z each, 4 to 128 of them).
    pub fn mb3_shape_hull(
        body: u64,
        points: *const f32,
        count: c_int,
        material: *const mb3_material,
        collide: bool,
    ) -> u64;
    /// Destroys `shape`, updating its body's mass.
    pub fn mb3_shape_destroy(shape: u64);
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    /// A box dropped onto a static floor comes to rest on it, and a ray from above finds it.
    #[test]
    fn a_box_falls_onto_the_floor_and_a_ray_finds_it() {
        let material = mb3_material {
            density: 1000.0,
            friction: 0.6,
            restitution: 0.0,
        };
        unsafe {
            let world = mb3_world_create([0.0, -9.81, 0.0].as_ptr(), 1);
            assert_ne!(world, 0);
            let at = |y: f32| mb3_transform {
                p: [0.0, y, 0.0],
                q: [0.0, 0.0, 0.0, 1.0],
            };
            let floor = mb3_body_create(world, MB3_STATIC, &at(0.0), 1);
            assert_ne!(mb3_shape_box(floor, [10.0, 0.5, 10.0].as_ptr(), &material, true), 0);
            let falling = mb3_body_create(world, MB3_DYNAMIC, &at(5.0), 2);
            assert_ne!(mb3_shape_box(falling, [0.5; 3].as_ptr(), &material, true), 0);
            for _ in 0..240 {
                mb3_world_step(world, 1.0 / 60.0, 4);
            }
            let mut out = mb3_transform::default();
            mb3_body_transform(falling, &mut out);
            assert!((out.p[1] - 1.0).abs() < 0.05, "resting on the floor: {:?}", out.p);
            let mut hit = mb3_ray_hit::default();
            assert!(mb3_world_cast_ray(
                world,
                [0.0, 10.0, 0.0].as_ptr(),
                [0.0, -20.0, 0.0].as_ptr(),
                None,
                core::ptr::null_mut(),
                &mut hit,
            ));
            assert_eq!(hit.user, 2);
            assert!((hit.point[1] - 1.5).abs() < 0.05, "{:?}", hit.point);
            mb3_world_destroy(world);
        }
    }
}
