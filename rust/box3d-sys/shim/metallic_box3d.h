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

/// A world with `gravity`, stepped on `workers` threads (1: on the caller's alone). 0 when it could not be made.
uint32_t mb3_world_create( const float gravity[3], uint32_t workers );
void mb3_world_destroy( uint32_t world );
void mb3_world_set_gravity( uint32_t world, const float gravity[3] );
void mb3_world_step( uint32_t world, float dt, int sub_steps );
/// The bodies that moved in the last step: copies up to `capacity` into `out` and returns how many there are.
int mb3_world_moves( uint32_t world, mb3_move* out, int capacity );
int mb3_world_awake_count( uint32_t world );
/// The nearest shape along `translation` from `origin` that `accept` takes (every one when it is NULL), by its user data
/// (see mb3_shape_set_user).
bool mb3_world_cast_ray( uint32_t world, const float origin[3], const float translation[3], mb3_accept_fn* accept,
						 void* context, mb3_ray_hit* hit );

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
/// The mass of `body`, from its shapes' densities.
float mb3_body_mass( uint64_t body );
/// Gives `shape` user data of its own (not 0), which rays report in place of its body's: one of several shapes on a body.
void mb3_shape_set_user( uint64_t shape, uint64_t user );
void mb3_shape_destroy( uint64_t shape );

#ifdef __cplusplus
}
#endif
