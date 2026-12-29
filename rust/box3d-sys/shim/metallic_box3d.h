// SPDX-License-Identifier: MIT
//
// A flat C interface to the parts of Box3D that Metallic uses, for Rust bindings that never mirror Box3D's own
// structs: every argument is a scalar, an id stored as an integer, or one of the small structs below. Box3D's
// definitions (b3WorldDef, b3BodyDef, b3ShapeDef) are filled from their defaults here, in C, so a Box3D update that
// adds a field to one cannot break the Rust side's layout.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// A position and rotation (x, y, z, w).
typedef struct mb3_transform
{
	float p[3];
	float q[4];
} mb3_transform;

/// What a shape is made of. Where two shapes touch, their friction is the average of theirs weighted by their
/// friction weights, and so is their restitution by their restitution weights (both weights 0: the plain average).
typedef struct mb3_material
{
	float density;
	float friction;
	float restitution;
	float friction_weight;
	float restitution_weight;
} mb3_material;

/// Which shapes a shape meets. Two shapes collide when each one's category has a bit of the other's mask. Rays
/// have the category MB3_QUERY_BIT and meet every other: a shape rays find has that bit in its mask, and no shape has
/// it in its category.
typedef struct mb3_filter
{
	uint64_t category;
	uint64_t mask;
} mb3_filter;

#define MB3_QUERY_BIT 0x8000000000000000ull

/// A body that moved in the last step.
typedef struct mb3_move
{
	uint64_t user;
	mb3_transform transform;
	uint8_t fell_asleep;
} mb3_move;

/// Where a ray hit a shape.
typedef struct mb3_ray_hit
{
	uint64_t user;
	float point[3];
	float normal[3];
	float fraction;
} mb3_ray_hit;

/// Whether a ray may hit the body with user data `user`.
typedef bool mb3_accept_fn( void* context, uint64_t user );

enum
{
	MB3_STATIC = 0,
	MB3_KINEMATIC = 1,
	MB3_DYNAMIC = 2,
};

/// Told of a failed check just before the program stops: what was checked, and where. Returns nonzero to stop.
typedef int mb3_assert_fcn( const char* condition, const char* file, int line );
/// Told of what Box3D has to say: invalid input, a body that had to be stopped.
typedef void mb3_log_fcn( const char* message );
/// Sends Box3D's failed checks and messages, of every world, to these, called on whichever thread they come from.
void mb3_set_handlers( mb3_assert_fcn* assert_fcn, mb3_log_fcn* log_fcn );

/// A world with `gravity`, stepped on `workers` threads (1: on the caller's alone). 0 when it could not be made.
uint32_t mb3_world_create( const float gravity[3], uint32_t workers );
void mb3_world_destroy( uint32_t world );
void mb3_world_set_gravity( uint32_t world, const float gravity[3] );
/// How hard and how fast overlapping shapes are pushed apart: the contact stiffness in cycles per second, its damping
/// ratio, and the most speed the push-out gives them (Box3D's defaults are 30, 10 and 3 m/s).
void mb3_world_set_contact_tuning( uint32_t world, float hertz, float damping_ratio, float push_speed );
void mb3_world_step( uint32_t world, float dt, int sub_steps );
/// The bodies that moved in the last step: copies up to `capacity` into `out` and returns how many there are.
int mb3_world_moves( uint32_t world, mb3_move* out, int capacity );
int mb3_world_awake_count( uint32_t world );
/// The nearest shape along `translation` from `origin` that `accept` takes (every one when it is NULL), by its user data
/// (see mb3_shape_set_user).
bool mb3_world_cast_ray( uint32_t world, const float origin[3], const float translation[3], mb3_accept_fn* accept,
						 void* context, mb3_ray_hit* hit );

/// A capsule for the character mover queries: the centres of its two hemispheres, relative to the query's origin, and
/// its radius.
typedef struct mb3_capsule
{
	float center1[3];
	float center2[3];
	float radius;
} mb3_capsule;

/// A plane between a capsule mover and a shape it touches or overlaps (b3PlaneResult), relative to the query's
/// origin: its outward normal (pointing at the mover) and offset, so the capsule's core point `p` is clear of it when
/// dot(normal, p) >= offset; the shape's closest point; and the shape's user data (as rays report it).
typedef struct mb3_mover_plane
{
	uint64_t user;
	float normal[3];
	float offset;
	float point[3];
} mb3_mover_plane;

/// The planes between `capsule` at `origin` and every shape it touches that `accept` takes (every one when it is
/// NULL), for a plane solver. Writes up to `capacity` into `out` and returns how many there are. Uses the ray filter:
/// the shapes rays may hit.
int mb3_world_collide_mover( uint32_t world, const float origin[3], const mb3_capsule* capsule, mb3_accept_fn* accept,
							 void* context, mb3_mover_plane* out, int capacity );
/// How far `capsule` at `origin` moves along `translation` (a fraction, 0 to 1) before it would meet a shape that
/// `accept` takes, sliding past what it only grazes (b3World_CastMover).
float mb3_world_cast_mover( uint32_t world, const float origin[3], const mb3_capsule* capsule,
							const float translation[3], mb3_accept_fn* accept, void* context );
/// Whether `capsule` at `origin` overlaps a shape that `accept` takes: room to stand up, for one.
bool mb3_world_overlap_capsule( uint32_t world, const float origin[3], const mb3_capsule* capsule,
								mb3_accept_fn* accept, void* context );

/// The nearest shape a convex shape meets moving along `translation`, the shape being the hull of `count` points (x,
/// y, z each, relative to `origin`; 1 to 128) grown by `radius`: one point and a radius is a sphere, a box's eight
/// corners a box. Only shapes `filter` lets the query meet (its category against their masks, their categories
/// against its mask) and `accept` takes (every one when it is NULL) count, and the shapes it starts in are passed
/// over, as Roblox's shape casts pass them. `hit` gets the point and normal where it meets, and the fraction of
/// `translation` it moves first.
bool mb3_world_cast_shape( uint32_t world, const float origin[3], const float* points, int count, float radius,
						   const float translation[3], mb3_filter filter, mb3_accept_fn* accept, void* context,
						   mb3_ray_hit* hit );
/// The shapes a convex shape (as for mb3_world_cast_shape) overlaps that `filter` lets the query meet and `accept`
/// takes, by their user data (as rays report it; a body with several shapes may come more than once): writes up to
/// `capacity` into `out` and returns how many there are.
int mb3_world_overlap_shape( uint32_t world, const float origin[3], const float* points, int count, float radius,
							 mb3_filter filter, mb3_accept_fn* accept, void* context, uint64_t* out, int capacity );
/// The shapes whose bounds may overlap the box from `lower` to `upper` (in the world's axes) that `filter` lets the
/// query meet and `accept` takes, by their user data, as mb3_world_overlap_shape gives them. A shape's bounds are a
/// little larger than it: test what comes back.
int mb3_world_overlap_aabb( uint32_t world, const float lower[3], const float upper[3], mb3_filter filter,
							mb3_accept_fn* accept, void* context, uint64_t* out, int capacity );

/// A body of `type` (MB3_STATIC, ...) at `at`, carrying `user`. 0 when it could not be made.
uint64_t mb3_body_create( uint32_t world, int type, const mb3_transform* at, uint64_t user );
void mb3_body_destroy( uint64_t body );
void mb3_body_set_type( uint64_t body, int type );
void mb3_body_set_transform( uint64_t body, const mb3_transform* at );
void mb3_body_transform( uint64_t body, mb3_transform* out );
void mb3_body_set_velocity( uint64_t body, const float linear[3], const float angular[3] );
void mb3_body_velocity( uint64_t body, float linear[3], float angular[3] );
bool mb3_body_is_awake( uint64_t body );
void mb3_body_set_awake( uint64_t body, bool awake );

/// Shapes on `body`, placed at `local` in the body (NULL: at its origin, unturned): a box of half-extents `half`, a
/// sphere, or the convex hull of `count` points (x, y, z each). 0 when it could not be made.
uint64_t mb3_shape_box( uint64_t body, const mb3_transform* local, const float half[3], const mb3_material* material,
						mb3_filter filter );
uint64_t mb3_shape_sphere( uint64_t body, const mb3_transform* local, float radius, const mb3_material* material,
						   mb3_filter filter );
uint64_t mb3_shape_hull( uint64_t body, const mb3_transform* local, const float* points, int count,
						 const mb3_material* material, mb3_filter filter );
/// Says the hull `shape` stands for a cylinder along the X of `local`, `half_length` to each side: it rolls on its curved
/// side as a true one does, whatever its number of facets.
void mb3_shape_set_round( uint64_t shape, const mb3_transform* local, float half_length, float radius );
/// A triangle mesh for mb3_shape_mesh: `point_count` points (x, y, z each) and `triangle_count` triangles, three
/// indices into the points each, wound counter-clockwise seen from outside (a mesh collides on its front only). Points
/// within `weld` of one another are made one (0: none). NULL when it could not be made. Shapes keep using it, so it is
/// destroyed only once no shape has it.
void* mb3_mesh_create( const float* points, int point_count, const int32_t* indices, int triangle_count, float weld );
void mb3_mesh_destroy( void* mesh );
/// A shape on `body` that is `mesh` stretched by `scale` along the body's axes. Box3D collides a mesh only with spheres,
/// capsules and hulls, and only on static bodies. 0 when it could not be made.
uint64_t mb3_shape_mesh( uint64_t body, const void* mesh, const float scale[3], const mb3_material* material,
						 mb3_filter filter );
/// The mass of `body`, from its shapes' densities.
float mb3_body_mass( uint64_t body );
/// Gives `shape` user data of its own (not 0), which rays report in place of its body's: one of several shapes on a body.
void mb3_shape_set_user( uint64_t shape, uint64_t user );
void mb3_shape_destroy( uint64_t shape );

/// The kinds of joint (mb3_joint.kind).
enum
{
	/// Holds the two frames together.
	MB3_JOINT_WELD = 0,
	/// Holds the frames' origins together; B turns freely, within a cone about A's z axis and a twist about B's.
	MB3_JOINT_SPHERICAL = 1,
	/// Holds the frames' origins together; B turns about A's z axis only.
	MB3_JOINT_REVOLUTE = 2,
	/// B slides along A's x axis and does not turn.
	MB3_JOINT_PRISMATIC = 3,
	/// Keeps the frames' origins `length` apart, or between `lower` and `upper` apart, as a spring or rigidly.
	MB3_JOINT_DISTANCE = 4,
	/// Locks B's motion along each of A's axes asked for (lock[0..3]), and its turning about all but A's z (lock[3]):
	/// a plane, a line (a cylindrical joint along z), a point.
	MB3_JOINT_LOCK = 5,
	/// Only stops the two bodies colliding.
	MB3_JOINT_FILTER = 6,
};

/// A joint between two bodies, at a frame on each (in the body). Fields a kind does not use are ignored.
typedef struct mb3_joint
{
	int kind;
	uint64_t body_a;
	uint64_t body_b;
	mb3_transform frame_a;
	mb3_transform frame_b;
	/// Whether the two bodies still collide.
	bool collide;
	/// A limit: the angle (radians) of a revolute or a spherical's cone (`upper`), the translation of a prismatic or
	/// the length of a distance joint.
	bool limit;
	float lower;
	float upper;
	/// A spherical's twist limit (radians).
	bool twist_limit;
	float twist_lower;
	float twist_upper;
	/// A spring towards `target` (an angle, a translation; a distance joint's `length`).
	bool spring;
	float hertz;
	float damping;
	float target;
	/// A distance joint's rest length.
	float length;
	/// A motor along or about the joint's axis, at `motor_speed` with at most `motor_max` force or torque.
	bool motor;
	float motor_speed;
	float motor_max;
	/// MB3_JOINT_LOCK's axes.
	bool lock[4];
} mb3_joint;

/// A joint as `def` says, in `world`. 0 when it could not be made.
uint64_t mb3_joint_create( uint32_t world, const mb3_joint* def );
void mb3_joint_destroy( uint64_t joint );
/// Changes a joint's motor: its speed and most force or torque.
void mb3_joint_set_motor( uint64_t joint, float speed, float max );
/// What a joint measures: a revolute's angle, a prismatic's translation, a distance joint's length.
float mb3_joint_measure( uint64_t joint );

/// Pushes `body` with `force` at world point `point` (NULL: its centre of mass), and turns it with `torque` (NULL:
/// none), both in the world's axes, waking it.
void mb3_body_apply( uint64_t body, const float force[3], const float point[3], const float torque[3] );
/// Changes the velocity of `body` at once by `impulse` (momentum, kg m/s, in the world's axes) at its centre of mass,
/// waking it.
void mb3_body_apply_impulse( uint64_t body, const float impulse[3] );
/// Gives `body` its shapes' mass, and a rotational inertia of at least `inertia` about each axis (0: its shapes'): a light
/// body jointed between heavy ones is too much for the solver otherwise, and shakes. A body that is gone is passed over.
void mb3_body_steady( uint64_t body, float inertia );
/// The world centre of mass of `body`, and its rotational inertia about it in its own axes (diagonal x, y, z).
void mb3_body_mass_data( uint64_t body, float center[3], float inertia[3] );
/// The inverse of `body`'s inertia about its centre of mass, in the world's axes, by columns: the change of its turning
/// speed a torque makes in a second. All zero for a body no torque turns.
void mb3_body_inverse_inertia( uint64_t body, float out[9] );

#ifdef __cplusplus
}
#endif
