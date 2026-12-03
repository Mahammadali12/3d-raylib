#include "collision.h"
#include "physics.h"

#include <math.h>
#include <stddef.h>
#include <raymath.h>

CollisionManifold Collision_Overlap(Body *a, Body *b)
{
    CollisionManifold manifold = {0};
    manifold.a = a;
    manifold.b = b;

    if (a == NULL || b == NULL)
        return manifold;

    const float dx = b->position.x - a->position.x;
    const float dy = b->position.y - a->position.y;
    const float dz = b->position.z - a->position.z;

    const float px = a->halfExtents.x + b->halfExtents.x - fabsf(dx);
    const float py = a->halfExtents.y + b->halfExtents.y - fabsf(dy);
    const float pz = a->halfExtents.z + b->halfExtents.z - fabsf(dz);

    // A separating axis means the boxes do not overlap.
    if (px < 0.0f || py < 0.0f || pz < 0.0f)
        return manifold;

    // Select the minimum-penetration axis and its normal together.
    // Strict comparisons make ties deterministic: X, then Y, then Z.
    float penetration = px;
    Vector3 normal = { dx >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f };

    if (py < penetration)
    {
        penetration = py;
        normal = (Vector3){ 0.0f, dy >= 0.0f ? 1.0f : -1.0f, 0.0f };
    }

    if (pz < penetration)
    {
        penetration = pz;
        normal = (Vector3){ 0.0f, 0.0f, dz >= 0.0f ? 1.0f : -1.0f };
    }

    // Compute the center of the overlapping AABB region.
    // This is a representative contact point for the current linear solver.
    const Vector3 a_min = Vector3Subtract(a->position, a->halfExtents);
    const Vector3 a_max = Vector3Add(a->position, a->halfExtents);
    const Vector3 b_min = Vector3Subtract(b->position, b->halfExtents);
    const Vector3 b_max = Vector3Add(b->position, b->halfExtents);

    const Vector3 intersection_min = {
        fmaxf(a_min.x, b_min.x),
        fmaxf(a_min.y, b_min.y),
        fmaxf(a_min.z, b_min.z)
    };

    const Vector3 intersection_max = {
        fminf(a_max.x, b_max.x),
        fminf(a_max.y, b_max.y),
        fminf(a_max.z, b_max.z)
    };

    manifold.contacts[0].normal = normal;
    manifold.contacts[0].penetration = penetration;
    manifold.contacts[0].contactPoint = (Vector3){
        (intersection_min.x + intersection_max.x) * 0.5f,
        (intersection_min.y + intersection_max.y) * 0.5f,
        (intersection_min.z + intersection_max.z) * 0.5f
    };
    manifold.contactCount = 1;

    return manifold;
}

void Collision_Resolve( CollisionManifold *manifold)
{
    if (manifold == NULL ||
        manifold->a == NULL ||
        manifold->b == NULL ||
        manifold->contactCount <= 0)
    {
        return;
    }

    Body *a = manifold->a;
    Body *b = manifold->b;
    const Contact *contact = &manifold->contacts[0];

    const float inverse_mass_sum = a->invMass + b->invMass;

    // Two static bodies cannot be moved or receive an impulse.
    if (inverse_mass_sum <= 0.0f)
        return;

    // Positional correction prevents bodies remaining interpenetrated.
    const float correction_magnitude =
        fmaxf(contact->penetration - POSITIONAL_SLOP, 0.0f) *
        CORRECTION_PERCENTAGE / inverse_mass_sum;

    a->position = Vector3Subtract(
        a->position,
        Vector3Scale(contact->normal, correction_magnitude * a->invMass));

    b->position = Vector3Add(
        b->position,
        Vector3Scale(contact->normal, correction_magnitude * b->invMass));

    // Relative velocity is B minus A because the normal points A -> B.
    const Vector3 relative_velocity = Vector3Subtract(b->velocity, a->velocity);
    const float velocity_along_normal =
        Vector3DotProduct(relative_velocity, contact->normal);

    // No impulse is needed when the bodies are already separating.
    if (velocity_along_normal >= 0.0f)
        return;

    const Vector3 normal_relative_velocity = Vector3Scale(contact->normal,velocity_along_normal);

    const Vector3 tangentinal_relative_velocity = Vector3Subtract(
        relative_velocity,
        normal_relative_velocity
    );

    if(Vector3Length(tangentinal_relative_velocity) < 0.0000001)
        return;

    const Vector3 tangent_direction = Vector3Normalize(tangentinal_relative_velocity);

    


    // Use the less-bouncy material property of the two bodies.
    float restitution = fminf(a->restitution, b->restitution);
    restitution = fminf(fmaxf(restitution, 0.0f), 1.0f);


    // Suppress tiny bounces to reduce jitter near resting contact.
    if (fabsf(velocity_along_normal) < RESTITUTION_VELOCITY_THRESHOLD)
        restitution = 0.0f;

    const float normal_impulse_magnitude =
        -(1.0f + restitution) * velocity_along_normal / inverse_mass_sum;

    float tangentinal_impulse_magnitude =
        -Vector3DotProduct(relative_velocity,tangent_direction) / inverse_mass_sum;

    if(fabsf(tangentinal_impulse_magnitude) > FRICTION_COEFFICIENT*normal_impulse_magnitude)
        tangentinal_impulse_magnitude = FRICTION_COEFFICIENT*normal_impulse_magnitude;

    manifold->contacts[0].accumulatedNormalImpulse += normal_impulse_magnitude; 
    manifold->contacts[0].accumulatedTangentImpulse += tangentinal_impulse_magnitude;

    // const float impulse_magnitude =
    //     -(1.0f + restitution) * velocity_along_normal / inverse_mass_sum;

    // const Vector3 impulse =
    //     Vector3Scale(contact->normal, impulse_magnitude);

    // a->velocity = Vector3Subtract(
    //     a->velocity,
    //     Vector3Scale(impulse, a->invMass));

    // b->velocity = Vector3Add(
    //     b->velocity,
    //     Vector3Scale(impulse, b->invMass));
}
