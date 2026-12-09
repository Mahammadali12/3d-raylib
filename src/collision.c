#include "collision.h"
#include "physics.h"
#include "debug_print.h"
#include <math.h>
#include <stddef.h>
#include <raymath.h>
#include <float.h>
#include <stdio.h>

// int i;
// static void Debug_CheckProjectionAxes(Body *a, Body *b, Vector3 t)
// {
//     const Matrix rotatedA = QuaternionToMatrix(a->quaternion);
//     const Matrix rotatedB = QuaternionToMatrix(b->quaternion);
//     const Vector3 aAxes[3] = {
//         { rotatedA.m0, rotatedA.m4, rotatedA.m8 },
//         { rotatedA.m1, rotatedA.m5, rotatedA.m9 },
//         { rotatedA.m2, rotatedA.m6, rotatedA.m10 }
//     };
//     const Vector3 bAxes[3] = {
//         { rotatedB.m0, rotatedB.m4, rotatedB.m8 },
//         { rotatedB.m1, rotatedB.m5, rotatedB.m9 },
//         { rotatedB.m2, rotatedB.m6, rotatedB.m10 }
//     };
//     Vector3 axes[15] = {
//         aAxes[0], aAxes[1], aAxes[2],
//         bAxes[0], bAxes[1], bAxes[2]
//     };
//     int axisCount = 6;

//     for (int aIndex = 0; aIndex < 3; aIndex++)
//     {
//         for (int bIndex = 0; bIndex < 3; bIndex++)
//         {
//             const Vector3 crossAxis = Vector3Normalize(Vector3CrossProduct(aAxes[aIndex], bAxes[bIndex]));
//             if (Vector3LengthSqr(crossAxis) > 1e-6f)
//                 axes[axisCount++] = crossAxis;
//         }
        
//     }

//     float minPenetration = __INT_MAX__;
//     Vector3 bestAxis = {0};

//     int overlapsOnAllAxes = 1;
//     for (int axisIndex = 0; axisIndex < axisCount; axisIndex++)
//     {
//         const Vector3 L = axes[axisIndex];
//         const float radiusA =
//             a->halfExtents.x * fabsf(Vector3DotProduct(aAxes[0], L)) +
//             a->halfExtents.y * fabsf(Vector3DotProduct(aAxes[1], L)) +
//             a->halfExtents.z * fabsf(Vector3DotProduct(aAxes[2], L));

//         const float radiusB =
//             b->halfExtents.x * fabsf(Vector3DotProduct(bAxes[0], L)) +
//             b->halfExtents.y * fabsf(Vector3DotProduct(bAxes[1], L)) +
//             b->halfExtents.z * fabsf(Vector3DotProduct(bAxes[2], L));

//         const float projectedDistance = fabsf(Vector3DotProduct(t, L));
//         const float overlap = (radiusA + radiusB) - projectedDistance;

//         if (projectedDistance > radiusA + radiusB) // No collision
//             overlapsOnAllAxes = 0;
        

//         if (overlap < minPenetration)
//         {
//             minPenetration = overlap;
//             bestAxis = L;
//         }
        
//         // Orient direction consistently from Body A -> Body B
//         if (Vector3DotProduct(t, bestAxis) < 0.0f)
//         {
//             bestAxis = Vector3Negate(bestAxis);
//         }
//     }

//     // if (overlapsOnAllAxes && a->invMass != 0 && b->invMass != 0)
//     // {
//     //     // Vector3 v_contact_A =  
//     //     Debug_PrintVector3("A", a->position);
//     //     Debug_PrintVector3("B", b->position);
//     //     Debug_PrintVector3("T", t);
//     //     printf("The boxes overlap on all %d SAT axes %d\n", axisCount,i++);
//     // }
// }



static Vector3 ApplyWorldInverseInertia(const Body *body, Vector3 vector)
{
    const Matrix rotation = QuaternionToMatrix(body->quaternion);
    const Matrix inverse_rotation = MatrixTranspose(rotation);
    const Matrix inverse_inertia_local = {
        body->invInertia.x, 0, 0, 0,
        0, body->invInertia.y, 0, 0,
        0, 0, body->invInertia.z, 0,
        0, 0, 0, 1
    };
    const Matrix inverse_inertia_world =
        MatrixMultiply(MatrixMultiply(rotation, inverse_inertia_local), inverse_rotation);

    return Vector3Transform(vector, inverse_inertia_world);
}

static float EffectiveMassDenominator(
    const Body *a,
    const Body *b,
    const Contact *contact,
    Vector3 direction)
{
    const Vector3 r_a = Vector3Subtract(contact->contactPoint, a->position);
    const Vector3 r_b = Vector3Subtract(contact->contactPoint, b->position);
    const Vector3 angular_a = ApplyWorldInverseInertia(
        a,
        Vector3CrossProduct(r_a, direction));
    const Vector3 angular_b = ApplyWorldInverseInertia(
        b,
        Vector3CrossProduct(r_b, direction));

    return a->invMass + b->invMass +
        Vector3DotProduct(direction, Vector3CrossProduct(angular_a, r_a)) +
        Vector3DotProduct(direction, Vector3CrossProduct(angular_b, r_b));
}

static Vector3 RelativeVelocityAtContact(
    const Body *a,
    const Body *b,
    const Contact *contact)
{
    const Vector3 r_a = Vector3Subtract(contact->contactPoint, a->position);
    const Vector3 r_b = Vector3Subtract(contact->contactPoint, b->position);
    const Vector3 velocity_a = Vector3Add(
        a->velocity,
        Vector3CrossProduct(a->angularVelocity, r_a));
    const Vector3 velocity_b = Vector3Add(
        b->velocity,
        Vector3CrossProduct(b->angularVelocity, r_b));

    return Vector3Subtract(velocity_b, velocity_a);
}


CollisionManifold Collision_Overlap(Body *a, Body *b)
{
    CollisionManifold manifold = {0};
    manifold.a = a;
    manifold.b = b;

    if (a == NULL || b == NULL)
        return manifold;

    const Vector3 t = Vector3Subtract(b->position, a->position); 
    // Debug_CheckProjectionAxes(a, b, t);
    const Matrix rotatedA = QuaternionToMatrix(a->quaternion);
    const Matrix rotatedB = QuaternionToMatrix(b->quaternion);

    // const Vector3 aAxes[3] = {
    //     { rotatedA.m0, rotatedA.m4, rotatedA.m8 },
    //     { rotatedA.m1, rotatedA.m5, rotatedA.m9 },
    //     { rotatedA.m2, rotatedA.m6, rotatedA.m10 }
    // };
    // const Vector3 bAxes[3] = {
    //     { rotatedB.m0, rotatedB.m4, rotatedB.m8 },
    //     { rotatedB.m1, rotatedB.m5, rotatedB.m9 },
    //     { rotatedB.m2, rotatedB.m6, rotatedB.m10 }
    // };

    const Vector3 aAxes[3] = {
        { rotatedA.m0, rotatedA.m1, rotatedA.m2 },
        { rotatedA.m4, rotatedA.m5, rotatedA.m6 },
        { rotatedA.m8, rotatedA.m9, rotatedA.m10 }
    };
    const Vector3 bAxes[3] = {
        { rotatedB.m0, rotatedB.m1, rotatedB.m2 },
        { rotatedB.m4, rotatedB.m5, rotatedB.m6 },
        { rotatedB.m8, rotatedB.m9, rotatedB.m10 }
    };
    Vector3 axes[15] = {
        aAxes[0], aAxes[1], aAxes[2],
        bAxes[0], bAxes[1], bAxes[2]
    };
    int axisCount = 6;

    for (int aIndex = 0; aIndex < 3; aIndex++)
    {
        for (int bIndex = 0; bIndex < 3; bIndex++)
        {
            Vector3 crossAxis = Vector3CrossProduct(aAxes[aIndex], bAxes[bIndex]);
            if (Vector3LengthSqr(crossAxis) > 1e-6f){
                crossAxis =  Vector3Normalize(crossAxis); 
                axes[axisCount++] = crossAxis;
            }
        }
        
    }

    float minPenetration = 99999999.9f;
    Vector3 bestAxis = {0};

    // int overlapsOnAllAxes = 1;
    for (int axisIndex = 0; axisIndex < axisCount; axisIndex++)
    {
        const Vector3 L = axes[axisIndex];
        const float radiusA =
            a->halfExtents.x * fabsf(Vector3DotProduct(aAxes[0], L)) +
            a->halfExtents.y * fabsf(Vector3DotProduct(aAxes[1], L)) +
            a->halfExtents.z * fabsf(Vector3DotProduct(aAxes[2], L));

        const float radiusB =
            b->halfExtents.x * fabsf(Vector3DotProduct(bAxes[0], L)) +
            b->halfExtents.y * fabsf(Vector3DotProduct(bAxes[1], L)) +
            b->halfExtents.z * fabsf(Vector3DotProduct(bAxes[2], L));

        const float projectedDistance = fabsf(Vector3DotProduct(t, L));
        const float overlap = (radiusA + radiusB) - projectedDistance;

        if (projectedDistance > radiusA + radiusB) // No collision
            return manifold;
        // overlapsOnAllAxes = 0;
        

        if (overlap < minPenetration)
        {
            minPenetration = overlap;
            bestAxis = L;
        }
        
        // Orient direction consistently from Body A -> Body B
        if (Vector3DotProduct(t, bestAxis) < 0.0f)
        {
            bestAxis = Vector3Negate(bestAxis);
        }
    }

    const float radiusA =
        a->halfExtents.x * fabsf(Vector3DotProduct(aAxes[0], bestAxis)) +
        a->halfExtents.y * fabsf(Vector3DotProduct(aAxes[1], bestAxis)) +
        a->halfExtents.z * fabsf(Vector3DotProduct(aAxes[2], bestAxis));
    const float radiusB =
        b->halfExtents.x * fabsf(Vector3DotProduct(bAxes[0], bestAxis)) +
        b->halfExtents.y * fabsf(Vector3DotProduct(bAxes[1], bestAxis)) +
        b->halfExtents.z * fabsf(Vector3DotProduct(bAxes[2], bestAxis));
    Contact *contact = &manifold.contacts[0];
    const Vector3 surfaceA = Vector3Add(a->position, Vector3Scale(bestAxis, radiusA));
    const Vector3 surfaceB = Vector3Subtract(b->position, Vector3Scale(bestAxis, radiusB));

    contact->normal = bestAxis;
    contact->penetration = minPenetration;
    contact->contactPoint = Vector3Scale(Vector3Add(surfaceA, surfaceB), 0.5f);

    const float velocityAlongNormal =
        Vector3DotProduct(RelativeVelocityAtContact(a, b, contact), bestAxis);
    if (velocityAlongNormal < -RESTITUTION_VELOCITY_THRESHOLD)
    {
        const float restitution = fminf(fmaxf(fminf(a->restitution, b->restitution), 0.0f), 1.0f);
        contact->restitutionVelocity = -restitution * velocityAlongNormal;
    }

    manifold.contactCount = 1;
    return manifold;

    // manifold.hasCollision = true;
    // manifold.normal = bestAxis;
    // manifold.penetration = minPenetration;



    // if (overlapsOnAllAxes && a->invMass != 0 && b->invMass != 0)
    // {
    //     // Vector3 v_contact_A =  
    //     Debug_PrintVector3("A", a->position);
    //     Debug_PrintVector3("B", b->position);
    //     Debug_PrintVector3("T", t);
    //     printf("The boxes overlap on all %d SAT axes %d\n", axisCount,i++);
    // }

    //End of OBB
    //Start of AABB

    // const float dx = b->position.x - a->position.x;
    // const float dy = b->position.y - a->position.y;
    // const float dz = b->position.z - a->position.z;

    // const float px = a->halfExtents.x + b->halfExtents.x - fabsf(dx);
    // const float py = a->halfExtents.y + b->halfExtents.y - fabsf(dy);
    // const float pz = a->halfExtents.z + b->halfExtents.z - fabsf(dz);

    // // A separating axis means the boxes do not overlap.
    // if (px < 0.0f || py < 0.0f || pz < 0.0f)
    //     return manifold;

    // // Select the minimum-penetration axis and its normal together.
    // // Strict comparisons make ties deterministic: X, then Y, then Z.
    // float penetration = px;
    // Vector3 normal = { dx >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f };

    // if (py < penetration)
    // {
    //     penetration = py;
    //     normal = (Vector3){ 0.0f, dy >= 0.0f ? 1.0f : -1.0f, 0.0f };
    // }

    // if (pz < penetration)
    // {
    //     penetration = pz;
    //     normal = (Vector3){ 0.0f, 0.0f, dz >= 0.0f ? 1.0f : -1.0f };
    // }

    // // Compute the center of the overlapping AABB region.
    // // This is a representative contact point for the current linear solver.
    // const Vector3 a_min = Vector3Subtract(a->position, a->halfExtents);
    // const Vector3 a_max = Vector3Add(a->position, a->halfExtents);
    // const Vector3 b_min = Vector3Subtract(b->position, b->halfExtents);
    // const Vector3 b_max = Vector3Add(b->position, b->halfExtents);

    // const Vector3 intersection_min = {
    //     fmaxf(a_min.x, b_min.x),
    //     fmaxf(a_min.y, b_min.y),
    //     fmaxf(a_min.z, b_min.z)
    // };

    // const Vector3 intersection_max = {
    //     fminf(a_max.x, b_max.x),
    //     fminf(a_max.y, b_max.y),
    //     fminf(a_max.z, b_max.z)
    // };

    // manifold.contacts[0].normal = normal;
    // manifold.contacts[0].penetration = penetration;
    // manifold.contacts[0].contactPoint = (Vector3){
    //     (intersection_min.x + intersection_max.x) * 0.5f,
    //     (intersection_min.y + intersection_max.y) * 0.5f,
    //     (intersection_min.z + intersection_max.z) * 0.5f
    // };

    // const Vector3 relative_velocity = Vector3Subtract(b->velocity, a->velocity);
    // const float velocity_along_normal = Vector3DotProduct(relative_velocity, normal);
    // float restitution = fminf(a->restitution, b->restitution);
    // restitution = fminf(fmaxf(restitution, 0.0f), 1.0f);
    // if (velocity_along_normal < -RESTITUTION_VELOCITY_THRESHOLD)
    //     manifold.contacts[0].restitutionVelocity = -restitution * velocity_along_normal;

    // manifold.contactCount = 1;

    // return manifold;
}

void Collision_CorrectPosition(CollisionManifold *manifold)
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
    if (inverse_mass_sum <= 0.0f)
        return;

    const float correction_magnitude =
        fmaxf(contact->penetration - POSITIONAL_SLOP, 0.0f) *
        CORRECTION_PERCENTAGE / inverse_mass_sum;

    a->position = Vector3Subtract(
        a->position,
        Vector3Scale(contact->normal, correction_magnitude * a->invMass));

    b->position = Vector3Add(
        b->position,
        Vector3Scale(contact->normal, correction_magnitude * b->invMass));
}

static void ApplyImpulse(Body *a, Body *b, Vector3 direction, float magnitude, Vector3 contact)
{
    const Vector3 impulse = Vector3Scale(direction, magnitude);
    a->velocity = Vector3Subtract(a->velocity, Vector3Scale(impulse, a->invMass));
    b->velocity = Vector3Add(b->velocity, Vector3Scale(impulse, b->invMass));

    const Vector3 r_a = Vector3Subtract(contact, a->position);
    const Vector3 r_b = Vector3Subtract(contact, b->position);

    a->angularVelocity = Vector3Subtract(
        a->angularVelocity,
        ApplyWorldInverseInertia(a, Vector3CrossProduct(r_a, impulse))
    );

    b->angularVelocity = Vector3Add(
        b->angularVelocity,
        ApplyWorldInverseInertia(b, Vector3CrossProduct(r_b, impulse))
    );
}

void Collision_Solve(CollisionManifold *manifold)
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
    const float inverse_mass_sum = a->invMass + b->invMass;
    if (inverse_mass_sum <= 0.0f)
        return;

    for (int i = 0; i < manifold->contactCount; i++)
    {
        Contact *contact = &manifold->contacts[i];
        Vector3 relative_velocity = RelativeVelocityAtContact(a, b, contact);
        float velocity_along_normal =
            Vector3DotProduct(relative_velocity, contact->normal);

        const float normal_effective_mass =
            EffectiveMassDenominator(a, b, contact, contact->normal);
        if (!(normal_effective_mass > 0.0f))
            continue;

        const float normal_impulse_delta =
            (contact->restitutionVelocity - velocity_along_normal) / normal_effective_mass;

        const float previous_normal_impulse = contact->accumulatedNormalImpulse;

        contact->accumulatedNormalImpulse =
            fmaxf(previous_normal_impulse + normal_impulse_delta, 0.0f);

        ApplyImpulse(
            a,
            b,
            contact->normal,
            contact->accumulatedNormalImpulse - previous_normal_impulse,
            contact->contactPoint
        );

        relative_velocity = RelativeVelocityAtContact(a, b, contact);
        velocity_along_normal = Vector3DotProduct(relative_velocity, contact->normal);
        const Vector3 tangent_velocity = Vector3Subtract(
            relative_velocity,
            Vector3Scale(contact->normal, velocity_along_normal));
        const float tangent_speed = Vector3Length(tangent_velocity);

        const float previous_tangent_impulse = contact->accumulatedTangentImpulse;
        float tangent_impulse = previous_tangent_impulse;
        if (tangent_speed > 1e-6f)
        {
            const Vector3 tangent_direction = Vector3Scale(tangent_velocity, 1.0f / tangent_speed);
            const float tangent_effective_mass =
                EffectiveMassDenominator(a, b, contact, tangent_direction);
            if (tangent_effective_mass > 0.0f)
            {
                const float tangent_impulse_delta =
                    -Vector3DotProduct(relative_velocity, tangent_direction) / tangent_effective_mass;
                const float maximum_friction =
                    FRICTION_COEFFICIENT * contact->accumulatedNormalImpulse;
                tangent_impulse = fminf(
                    fmaxf(previous_tangent_impulse + tangent_impulse_delta, -maximum_friction),
                    maximum_friction);
            }
        }

        contact->accumulatedTangentImpulse = tangent_impulse;
        const Vector3 tangent_direction = tangent_speed > 1e-6f
            ? Vector3Scale(tangent_velocity, 1.0f / tangent_speed)
            : (Vector3){ 0.0f, 0.0f, 0.0f };
        ApplyImpulse(
            a,
            b,
            tangent_direction,
            contact->accumulatedTangentImpulse - previous_tangent_impulse,
            contact->contactPoint
        );
    }
}

void Collision_Resolve(CollisionManifold *manifold)
{
    Collision_CorrectPosition(manifold);
    Collision_Solve(manifold);
}
