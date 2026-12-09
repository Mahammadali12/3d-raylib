// test_physics.c -- headless checks for physics.c / collision.c / world.c
//
// No window, no keyboard, no raylib library: only raymath's inline functions.
// Put this file in tests/ (NOT in src/, or your Makefile's wildcard will try to
// build it into bin/main and you will get two main() functions).
//
// Build + run (from the project root):
//   gcc -DRAYMATH_STATIC_INLINE -Wall -Wextra -Isrc tests/test_physics.c \
//       src/physics.c src/collision.c src/world.c -lm -o bin/test_physics && ./bin/test_physics
//
// Add -DTEST_BODY_RESTITUTION=1 once collisions use min(a.restitution, b.restitution)
// instead of the global RESTITUTION_COEFFICIENT.
//
// Exit code is 0 only if every check passes.

#include <stdio.h>
#include <math.h>
#include <string.h>
#include <raymath.h>
#include "physics.h"
#include "collision.h"

// ---------------------------------------------------------------- tiny framework
static int g_checks = 0, g_fails = 0;

#define CHECK(name, cond) do { \
    g_checks++; \
    if (cond) printf("  PASS  %s\n", name); \
    else { g_fails++; printf("  FAIL  %s\n", name); } \
} while (0)

#define NEAR(name, got, want, tol) do { \
    float _g = (float)(got), _w = (float)(want); \
    g_checks++; \
    if (fabsf(_g - _w) <= (tol) && !isnan(_g)) printf("  PASS  %-52s got %9.4f  want %9.4f\n", name, _g, _w); \
    else { g_fails++; printf("  FAIL  %-52s got %9.4f  want %9.4f  (tol %.4f)\n", name, _g, _w, (float)(tol)); } \
} while (0)

// ---------------------------------------------------------------- helpers
// The e used by the "approaching" tests. 0.8 matches the global
// RESTITUTION_COEFFICIENT in collision.h today.
#define E 0.8f
#define STACK_TEST_STEPS 1200
#define STACK_MAX_POSITION_DRIFT 0.05f
#define STACK_MAX_HORIZONTAL_DRIFT 0.01f
#define STACK_MAX_FINAL_SPEED 0.05f
#define STACK_PENETRATION_TOLERANCE 0.01f

static Body make_body(float x, float y, float z, float vx, float mass, float restitution)
{
    Body b;
    memset(&b, 0, sizeof b);
    b.position    = (Vector3){ x, y, z };
    b.velocity    = (Vector3){ vx, 0.0f, 0.0f };
    b.halfExtents = (Vector3){ 1.0f, 1.0f, 1.0f };
    b.mass        = mass;
    b.invMass     = mass > 0.0f ? 1.0f / mass : 0.0f;
    b.restitution = restitution;
    b.quaternion  = (Quaternion){ 0.0f, 0.0f, 0.0f, 1.0f };
    return b;
}

static World W; // big struct, keep it off the stack
static void world_reset(void) { memset(&W, 0, sizeof W); }

static void settle(int steps)
{
    for (int i = 0; i < steps; i++) Physics_Step(&W, PHYSICS_STEP);
}

// Expected 1D collision result (a moves +x into b, normal a->b).
static void expected_1d(float m1, float v1, float m2, float v2, float e, float *r1, float *r2)
{
    *r1 = (m1 * v1 + m2 * v2 + m2 * e * (v2 - v1)) / (m1 + m2);
    *r2 = (m1 * v1 + m2 * v2 + m1 * e * (v1 - v2)) / (m1 + m2);
}

// ---------------------------------------------------------------- tests
static void test_detection(void)
{
    printf("\n[detection]\n");
    Body a = make_body(0.0f, 10.0f, 0.0f, 0, 1, 0.5f);

    Body b = make_body(1.5f, 10.0f, 0.0f, 0, 1, 0.5f);
    CollisionManifold m = Collision_Overlap(&a, &b);
    CHECK("x overlap is detected", m.contactCount == 1);
    NEAR("x overlap: normal.x (a->b)", m.contacts[0].normal.x, 1.0f, 1e-5f);
    NEAR("x overlap: depth", m.contacts[0].penetration, 0.5f, 1e-5f);

    m = Collision_Overlap(&b, &a);
    NEAR("swapped order: normal.x flips", m.contacts[0].normal.x, -1.0f, 1e-5f);

    Body c = make_body(0.0f, 11.5f, 0.0f, 0, 1, 0.5f);
    m = Collision_Overlap(&a, &c);
    NEAR("stacked: normal.y", m.contacts[0].normal.y, 1.0f, 1e-5f);
    NEAR("stacked: depth", m.contacts[0].penetration, 0.5f, 1e-5f);

    Body d = make_body(2.1f, 10.0f, 0.0f, 0, 1, 0.5f);
    m = Collision_Overlap(&a, &d);
    CHECK("0.1 m gap: no contact", m.contactCount == 0);

    Body e1 = make_body(1.9f, 10.0f, 0.0f, 0, 1, 0.5f); // same height and z, small x overlap
    m = Collision_Overlap(&a, &e1);
    NEAR("side by side: picks x axis (smallest), not y/z", fabsf(m.contacts[0].normal.x), 1.0f, 1e-5f);
    NEAR("side by side: depth", m.contacts[0].penetration, 0.1f, 1e-4f);

    Body cube = make_body(-1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    Body ground = make_body(0.0f, -0.5f, 0.0f, 0.0f, 0.0f, 0.0f);
    ground.halfExtents = (Vector3){ 100.0f, 0.5f, 100.0f };
    m = Collision_Overlap(&cube, &ground);
    NEAR("large ground contact point stays near the touching cube",
         m.contacts[0].contactPoint.x, -0.5f, 1e-5f);
    NEAR("large ground contact point lies on its top face",
         m.contacts[0].contactPoint.y, 0.0f, 1e-5f);

    Body baseBox = make_body(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    Body rotatedBox = make_body(0.0f, 2.5f, 0.0f, 0.0f, 1.0f, 0.0f);
    rotatedBox.halfExtents = (Vector3){ 2.0f, 0.2f, 0.2f };
    rotatedBox.quaternion = (Quaternion){ 0.0f, 0.0f, 0.70710678f, 0.70710678f };
    m = Collision_Overlap(&baseBox, &rotatedBox);
    CHECK("SAT uses the second box's rotated axes", m.contactCount == 1);
    NEAR("rotated second box is detected on the vertical axis",
         fabsf(m.contacts[0].normal.y), 1.0f, 1e-5f);
}

static void test_resolve_approaching(void)
{
    printf("\n[resolve: approaching, m1=1 v1=+4  m2=3 v2=0, e=%.1f]\n", E);
    Body a = make_body(0.0f,  10.0f, 0.0f, 4.0f, 1.0f, E);
    Body b = make_body(1.5f,  10.0f, 0.0f, 0.0f, 3.0f, E);
    CollisionManifold m = Collision_Overlap(&a, &b);
    Collision_Resolve(&m);

    float w1, w2;
    expected_1d(1, 4, 3, 0, E, &w1, &w2);
    NEAR("v1 after", a.velocity.x, w1, 1e-3f);
    NEAR("v2 after", b.velocity.x, w2, 1e-3f);
    NEAR("momentum conserved (4.0)", a.mass * a.velocity.x + b.mass * b.velocity.x, 4.0f, 1e-3f);
    // positional correction: 0.8 * (0.5 - 0.01) split by inverse mass 1 : 1/3
    NEAR("positional correction moves a back", a.position.x, -0.2940f, 2e-3f);
    NEAR("positional correction moves b forward", b.position.x, 1.5980f, 2e-3f);
}

static void test_resolve_separating(void)
{
    printf("\n[resolve: already separating, velocities must not change]\n");
    Body a = make_body(0.0f,  10.0f, 0.0f, -2.0f, 1.0f, E);
    Body b = make_body(1.5f,  10.0f, 0.0f,  2.0f, 1.0f, E);
    CollisionManifold m = Collision_Overlap(&a, &b);
    Collision_Resolve(&m);
    NEAR("v1 unchanged", a.velocity.x, -2.0f, 1e-4f);
    NEAR("v2 unchanged", b.velocity.x,  2.0f, 1e-4f);
}

static void test_tangent_friction(void)
{
    printf("\n[resolve: tangent friction impulse]\n");
    Body a = make_body(0.0f, 10.0f, 0.0f, 4.0f, 1.0f, E);
    Body b = make_body(1.5f, 10.0f, 0.0f, 0.0f, 1.0f, E);
    a.velocity.y = 2.0f;
    CollisionManifold m = Collision_Overlap(&a, &b);
    Collision_Resolve(&m);

    NEAR("normal response remains active with tangential velocity", a.velocity.x, 0.4f, 1e-3f);
    NEAR("friction reduces relative tangent speed", a.velocity.y, 1.0f, 1e-3f);
    NEAR("friction impulse is accumulated", m.contacts[0].accumulatedTangentImpulse, -1.0f, 1e-3f);
}

static void test_effective_mass_normal_impulse(void)
{
    printf("\n[normal impulse: rotational effective mass]\n");
    Body a = make_body(-0.75f, 0.0f, 0.0f, 4.0f, 1.0f, 0.0f);
    Body b = make_body(0.75f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    a.invInertia = (Vector3){ 1.0f, 1.0f, 1.0f };
    b.invInertia = (Vector3){ 1.0f, 1.0f, 1.0f };

    CollisionManifold m = { 0 };
    m.a = &a;
    m.b = &b;
    m.contactCount = 1;
    m.contacts[0].normal = (Vector3){ 1.0f, 0.0f, 0.0f };
    m.contacts[0].contactPoint = (Vector3){ 0.0f, 1.0f, 0.0f };

    Collision_Solve(&m);

    NEAR("normal impulse uses translational plus rotational K",
         m.contacts[0].accumulatedNormalImpulse, 1.0f, 1e-4f);
    NEAR("off-center impact creates angular velocity on A", a.angularVelocity.z, 1.0f, 1e-4f);
    NEAR("off-center impact creates angular velocity on B", b.angularVelocity.z, -1.0f, 1e-4f);
    const Vector3 relative_contact_velocity = Vector3Subtract(
        Vector3Add(
            b.velocity,
            Vector3CrossProduct(
                b.angularVelocity,
                Vector3Subtract(m.contacts[0].contactPoint, b.position))),
        Vector3Add(
            a.velocity,
            Vector3CrossProduct(
                a.angularVelocity,
                Vector3Subtract(m.contacts[0].contactPoint, a.position))));
    NEAR("normal response leaves equal contact-point velocities",
         relative_contact_velocity.x, 0.0f, 1e-4f);
}

static void test_effective_mass_friction_impulse(void)
{
    printf("\n[friction impulse: rotational effective mass]\n");
    Body a = make_body(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    Body b = make_body(0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    a.velocity.y = 2.0f;
    a.invInertia = (Vector3){ 1.0f, 1.0f, 1.0f };
    b.invInertia = (Vector3){ 1.0f, 1.0f, 1.0f };

    CollisionManifold m = { 0 };
    m.a = &a;
    m.b = &b;
    m.contactCount = 1;
    m.contacts[0].normal = (Vector3){ 1.0f, 0.0f, 0.0f };
    m.contacts[0].contactPoint = (Vector3){ 0.0f, 0.0f, 1.0f };
    m.contacts[0].accumulatedNormalImpulse = 10.0f;

    Collision_Solve(&m);

    NEAR("friction impulse uses tangent effective mass",
         m.contacts[0].accumulatedTangentImpulse, -0.5f, 1e-4f);
    NEAR("friction updates A linear velocity", a.velocity.y, 1.5f, 1e-4f);
    NEAR("friction updates B linear velocity", b.velocity.y, 0.5f, 1e-4f);
}

static void test_effective_mass_rotated_inertia(void)
{
    printf("\n[normal impulse: world-space inverse inertia]\n");
    Body a = make_body(0.0f, 0.0f, 0.0f, 2.0f, 1.0f, 0.0f);
    Body b = make_body(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    a.quaternion = (Quaternion){ 0.0f, 0.0f, 0.70710678f, 0.70710678f };
    a.invInertia = (Vector3){ 1.0f, 2.0f, 3.0f };

    CollisionManifold m = { 0 };
    m.a = &a;
    m.b = &b;
    m.contactCount = 1;
    m.contacts[0].normal = (Vector3){ 1.0f, 0.0f, 0.0f };
    m.contacts[0].contactPoint = (Vector3){ 0.0f, 0.0f, 1.0f };

    Collision_Solve(&m);

    NEAR("rotated inertia contributes in world coordinates",
         m.contacts[0].accumulatedNormalImpulse, 1.0f, 1e-4f);
    NEAR("rotated inertia updates the expected angular axis", a.angularVelocity.y, -1.0f, 1e-4f);
}

static void test_global_iterative_solver(void)
{
    printf("\n[world: global iterative solve across three bodies]\n");
    world_reset();
    W.bodies[0] = make_body(0.0f, 10.0f, 0.0f, 4.0f, 1.0f, 0.0f);
    W.bodies[1] = make_body(1.5f, 10.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    W.bodies[2] = make_body(3.0f, 10.0f, 0.0f, 0.0f, 1.0f, 0.0f);
    W.count = 3;

    Physics_Step(&W, 0.0f);

    NEAR("total momentum is conserved", W.bodies[0].velocity.x + W.bodies[1].velocity.x +
         W.bodies[2].velocity.x, 4.0f, 1e-4f);
    NEAR("first body converges to shared speed", W.bodies[0].velocity.x, 4.0f / 3.0f, 0.01f);
    NEAR("middle body converges to shared speed", W.bodies[1].velocity.x, 4.0f / 3.0f, 0.01f);
    NEAR("last body converges to shared speed", W.bodies[2].velocity.x, 4.0f / 3.0f, 0.01f);
}

static void test_three_cube_stack_stability(void)
{
    printf("\n[stability: three-cube stack over 10 seconds]\n");
    world_reset();

    W.bodies[0] = make_body(0.0f, -0.5f, 0.0f, 0.0f, 0.0f, 0.0f);
    W.bodies[0].halfExtents = (Vector3){ 100.0f, 0.5f, 100.0f };
    const float initial_heights[] = { 1.0f, 3.0f, 5.0f };
    for (int i = 0; i < 3; i++)
        W.bodies[i + 1] = make_body(0.0f, initial_heights[i], 0.0f, 0.0f, 10.0f, 0.0f);
    W.count = 4;

    const float ground_top = W.bodies[0].position.y + W.bodies[0].halfExtents.y;
    float maximum_position_drift = 0.0f;
    float maximum_horizontal_drift = 0.0f;
    float maximum_ground_penetration = 0.0f;
    float maximum_stack_penetration = 0.0f;

    for (int step = 0; step < STACK_TEST_STEPS; step++)
    {
        Physics_Step(&W, PHYSICS_STEP);

        for (int i = 0; i < 3; i++)
        {
            const Body *cube = &W.bodies[i + 1];
            const float dx = cube->position.x;
            const float dy = cube->position.y - initial_heights[i];
            const float dz = cube->position.z;
            const float drift = sqrtf(dx * dx + dy * dy + dz * dz);
            const float horizontal_drift = sqrtf(dx * dx + dz * dz);

            if (drift > maximum_position_drift)
                maximum_position_drift = drift;
            if (horizontal_drift > maximum_horizontal_drift)
                maximum_horizontal_drift = horizontal_drift;

            const float ground_clearance =
                cube->position.y - cube->halfExtents.y - ground_top;
            if (ground_clearance < 0.0f &&
                -ground_clearance > maximum_ground_penetration)
            {
                maximum_ground_penetration = -ground_clearance;
            }
        }

        for (int lower = 1; lower < 3; lower++)
        {
            const Body *bottom = &W.bodies[lower];
            const Body *top = &W.bodies[lower + 1];
            const float vertical_clearance =
                top->position.y - top->halfExtents.y -
                (bottom->position.y + bottom->halfExtents.y);
            if (vertical_clearance < 0.0f &&
                -vertical_clearance > maximum_stack_penetration)
            {
                maximum_stack_penetration = -vertical_clearance;
            }
        }
    }

    float maximum_final_speed = 0.0f;
    for (int i = 1; i < 4; i++)
    {
        const float final_speed = Vector3Length(W.bodies[i].velocity);
        if (final_speed > maximum_final_speed)
            maximum_final_speed = final_speed;
    }

    NEAR("maximum ground penetration stays within limit (m)",
         maximum_ground_penetration, 0.0f, STACK_PENETRATION_TOLERANCE);
    NEAR("maximum stack penetration stays within limit (m)",
         maximum_stack_penetration, 0.0f, STACK_PENETRATION_TOLERANCE);
    NEAR("maximum position drift stays within limit (m)",
         maximum_position_drift, 0.0f, STACK_MAX_POSITION_DRIFT);
    NEAR("maximum horizontal drift stays within limit (m)",
         maximum_horizontal_drift, 0.0f, STACK_MAX_HORIZONTAL_DRIFT);
    NEAR("maximum final cube speed stays within limit (m/s)",
         maximum_final_speed, 0.0f, STACK_MAX_FINAL_SPEED);
}

static void test_static_cases(void)
{
    printf("\n[static bodies]\n");
    Body s1 = make_body(0.0f,  10.0f, 0.0f, 0, 0.0f, E);
    Body s2 = make_body(1.5f,  10.0f, 0.0f, 0, 0.0f, E);
    CollisionManifold m = Collision_Overlap(&s1, &s2);
    Collision_Resolve(&m);
    CHECK("static vs static: no NaN", !isnan(s1.position.x) && !isnan(s2.position.x));
    NEAR("static vs static: a unchanged", s1.position.x, 0.0f, 1e-6f);
    NEAR("static vs static: b unchanged", s2.position.x, 1.5f, 1e-6f);

    Body d  = make_body(0.0f,  10.0f, 0.0f, 4.0f, 1.0f, E);
    Body wall = make_body(1.5f, 10.0f, 0.0f, 0.0f, 0.0f, E);
    m = Collision_Overlap(&d, &wall);
    Collision_Resolve(&m);
    NEAR("dynamic hits static: bounces back (-e*4)", d.velocity.x, -E * 4.0f, 1e-3f);
    NEAR("static body velocity stays 0", wall.velocity.x, 0.0f, 1e-6f);
    NEAR("static body position unchanged", wall.position.x, 1.5f, 1e-6f);
    NEAR("dynamic pushed out by full correction", d.position.x, -0.392f, 2e-3f);

    world_reset();
    W.bodies[0] = make_body(0.0f, 10.0f, 0.0f, 0, 0.0f, E);
    W.count = 1;
    settle(240);
    NEAR("static body does not fall under Physics_Step", W.bodies[0].position.y, 10.0f, 1e-6f);
}

static void test_restitution_table(void)
{
#ifdef TEST_BODY_RESTITUTION
    printf("\n[restitution from bodies: m1=1 v1=+4  m2=3 v2=0]\n");
    struct { float ea, eb, e; } cases[] = { {1.0f,1.0f,1.0f}, {0.6f,0.6f,0.6f}, {0.0f,0.0f,0.0f}, {1.0f,0.5f,0.5f} };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        Body a = make_body(0.0f, 10.0f, 0.0f, 4.0f, 1.0f, cases[i].ea);
        Body b = make_body(1.5f, 10.0f, 0.0f, 0.0f, 3.0f, cases[i].eb);
        CollisionManifold m = Collision_Overlap(&a, &b);
        Collision_Resolve(&m);
        float w1, w2;
        expected_1d(1, 4, 3, 0, cases[i].e, &w1, &w2);
        char name[64];
        snprintf(name, sizeof name, "e=%.1f/%.1f -> v1", cases[i].ea, cases[i].eb);
        NEAR(name, a.velocity.x, w1, 1e-3f);
        snprintf(name, sizeof name, "e=%.1f/%.1f -> v2", cases[i].ea, cases[i].eb);
        NEAR(name, b.velocity.x, w2, 1e-3f);
    }
#else
    printf("\n[restitution from bodies] skipped (compile with -DTEST_BODY_RESTITUTION=1)\n");
#endif
}

static void test_ground_friction(void)
{
    printf("\n[ground friction, 100 kg cube, mu=%.2f]\n", FRICTION_COEFFICIENT);
    float mu_m_g = FRICTION_COEFFICIENT * 100.0f * PHYSICS_GRAVITY; // 490.5 N

    // static friction: a push below mu*m*g must not move the cube at all
    world_reset();
    W.bodies[0] = make_body(0.0f, 1.0f, 0.0f, 0, 100.0f, 0.0f);
    W.count = 1;
    settle(20);
    W.bodies[0].force = (Vector3){ 0.8f * mu_m_g, 0, 0 };
    settle(360);
    NEAR("push at 0.8*mu*m*g for 3 s: x stays 0", W.bodies[0].position.x, 0.0f, 1e-3f);

    // above the threshold: a = F/m - mu*g (drag is ~1% here)
    world_reset();
    W.bodies[0] = make_body(0.0f, 1.0f, 0.0f, 0, 100.0f, 0.0f);
    W.count = 1;
    settle(20);
    W.bodies[0].force = (Vector3){ 600.0f, 0, 0 };
    settle(120);
    float a = 600.0f / 100.0f - FRICTION_COEFFICIENT * PHYSICS_GRAVITY;
    NEAR("600 N for 1 s: v = a*t", W.bodies[0].velocity.x, a * 1.0f, 0.05f * a);
    NEAR("600 N for 1 s: x = a*t^2/2", W.bodies[0].position.x, 0.5f * a, 0.05f * 0.5f * a);

    // sliding to a stop: t = v/(mu g), d = v^2/(2 mu g). v=2 keeps drag under 1%.
    world_reset();
    W.bodies[0] = make_body(0.0f, 1.0f, 0.0f, 0, 100.0f, 0.0f);
    W.count = 1;
    settle(20);
    Physics_ApplyImpulse(&W.bodies[0], (Vector3){ 200.0f, 0, 0 }); // 200 N*s / 100 kg = 2 m/s
    float x0 = W.bodies[0].position.x;
    int n = 0;
    while (fabsf(W.bodies[0].velocity.x) > 1e-4f && n < 1200) { Physics_Step(&W, PHYSICS_STEP); n++; }
    float v = 2.0f, g = FRICTION_COEFFICIENT * PHYSICS_GRAVITY;
    NEAR("slide stop time (s)", n * PHYSICS_STEP, v / g, 0.03f);
    NEAR("slide distance (m)", W.bodies[0].position.x - x0, v * v / (2.0f * g), 0.05f * v * v / (2.0f * g));
}

static void test_heavy_hits_light(void)
{
    printf("\n[world: 100 kg cube at ~5 m/s hits a 1 kg cube, e=%.1f]\n", E);
    world_reset();
    W.bodies[0] = make_body(-1.0f, 1.0f, 0.0f, 0, 100.0f, E);
    W.bodies[1] = make_body( 2.0f, 1.0f, 0.0f, 0,   1.0f, E);
    W.count = 2;
    settle(20);
    Physics_ApplyImpulse(&W.bodies[0], (Vector3){ 500.0f, 0, 0 }); // 5 m/s

    float v0_before = 0.0f;
    int hit = 0;
    for (int i = 0; i < 240; i++) {
        v0_before = W.bodies[0].velocity.x;
        Physics_Step(&W, PHYSICS_STEP);
        if (W.bodies[1].velocity.x > 0.5f) { hit = 1; break; }
    }
    CHECK("light cube receives velocity from the collision", hit);
    if (hit) {
        float v1 = W.bodies[1].velocity.x, v0 = W.bodies[0].velocity.x;
        float want1 = (1.0f + E) * 100.0f / 101.0f * v0_before;
        float want0 = v0_before * (1.0f - (1.0f + E) / 101.0f);
        NEAR("light cube speed ~ 1.78 * heavy cube's speed", v1, want1, 0.10f * want1);
        NEAR("heavy cube barely slows (~0.982x)", v0, want0, 0.03f * want0);
        CHECK("light cube leaves faster than the heavy one", v1 > v0);
    }
}

// ---------------------------------------------------------------- main
int main(void)
{
    test_detection();
    test_resolve_approaching();
    test_resolve_separating();
    test_tangent_friction();
    test_effective_mass_normal_impulse();
    test_effective_mass_friction_impulse();
    test_effective_mass_rotated_inertia();
    test_global_iterative_solver();
    test_three_cube_stack_stability();
    test_static_cases();
    test_restitution_table();
    test_ground_friction();
    test_heavy_hits_light();

    printf("\n%d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}