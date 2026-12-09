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



static Vector3 GetSupportCorner(Vector3 center, const Vector3 axes[3], Vector3 halfExtents, Vector3 dir)
{
    const float sx = (Vector3DotProduct(dir, axes[0]) >= 0.0f) ? 1.0f : -1.0f;
    const float sy = (Vector3DotProduct(dir, axes[1]) >= 0.0f) ? 1.0f : -1.0f;
    const float sz = (Vector3DotProduct(dir, axes[2]) >= 0.0f) ? 1.0f : -1.0f;

    Vector3 corner = center;
    corner = Vector3Add(corner, Vector3Scale(axes[0], sx * halfExtents.x));
    corner = Vector3Add(corner, Vector3Scale(axes[1], sy * halfExtents.y));
    corner = Vector3Add(corner, Vector3Scale(axes[2], sz * halfExtents.z));
    return corner;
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
    const Vector3 aAxes[3] = {
        { rotatedA.m0, rotatedA.m4, rotatedA.m8 },
        { rotatedA.m1, rotatedA.m5, rotatedA.m9 },
        { rotatedA.m2, rotatedA.m6, rotatedA.m10 }
    };
    const Vector3 bAxes[3] = {
        { rotatedB.m0, rotatedB.m4, rotatedB.m8 },
        { rotatedB.m1, rotatedB.m5, rotatedB.m9 },
        { rotatedB.m2, rotatedB.m6, rotatedB.m10 }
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
    int bestAxisIndex = -1;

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
            bestAxisIndex = axisIndex;
        }
        
        // Orient direction consistently from Body A -> Body B
        if (Vector3DotProduct(t, bestAxis) < 0.0f)
        {
            bestAxis = Vector3Negate(bestAxis);
        }
    }

    // const float sx = (Vector3DotProduct(bestAxis, aAxes[0]) >= 0.0f) ? 1.0f : -1.0f;
    // const float sy = (Vector3DotProduct(bestAxis, aAxes[1]) >= 0.0f) ? 1.0f : -1.0f;
    // const float sz = (Vector3DotProduct(bestAxis, aAxes[2]) >= 0.0f) ? 1.0f : -1.0f;

    // Vector3 corner = manifold.a->position;
    // corner = Vector3Add(corner, Vector3Scale(axes[0], sx * manifold.a->halfExtents.x));
    // corner = Vector3Add(corner, Vector3Scale(axes[1], sy * manifold.a->halfExtents.y));
    // corner = Vector3Add(corner, Vector3Scale(axes[2], sz * manifold.a->halfExtents.z));

    Vector3 corner;

    if (bestAxisIndex < 3) {
        // Face on A won -> deepest corner on B in direction -normal
        corner = GetSupportCorner(b->position, bAxes, b->halfExtents, Vector3Negate(bestAxis));
        manifold.contacts[0].contactPoint = corner;
    } else if (bestAxisIndex < 6) {
        // Face on B won -> deepest corner on A in direction +normal
        corner = GetSupportCorner(a->position, aAxes, a->halfExtents, bestAxis);
        manifold.contacts[0].contactPoint = corner;
    }

    // if(manifold.a->invMass != 0 && manifold.b->invMass != 0)
    // Debug_PrintVector3("TOUCHING",corner);





    manifold.contacts[0].normal = bestAxis;
    manifold.contacts[0].penetration = minPenetration;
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

    Vector3 r_a = Vector3Subtract(contact,a->position);
    Vector3 r_b = Vector3Subtract(contact,b->position);

    a->angularVelocity = Vector3Subtract(
        a->angularVelocity,
        Vector3Multiply(a->invInertia,Vector3CrossProduct(r_a,impulse))
    );

    b->angularVelocity = Vector3Add(
        b->angularVelocity,
        Vector3Multiply(b->invInertia,Vector3CrossProduct(r_b,impulse))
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
        Vector3 velocity_contact_A = Vector3Add(a->velocity,Vector3CrossProduct(a->angularVelocity,contact->contactPoint));
        Vector3 velocity_contact_B = Vector3Add(b->velocity,Vector3CrossProduct(b->angularVelocity,contact->contactPoint));

        // Vector3 relative_velocity = Vector3Subtract(b->velocity, a->velocity);
        Vector3 relative_velocity = Vector3Subtract(velocity_contact_B, velocity_contact_A);
        float velocity_along_normal =
            Vector3DotProduct(relative_velocity, contact->normal);

        const float normal_impulse_delta =
            (contact->restitutionVelocity - velocity_along_normal) / inverse_mass_sum;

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

        // relative_velocity = Vector3Subtract(b->velocity, a->velocity);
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
            const float tangent_impulse_delta =
                -Vector3DotProduct(relative_velocity, tangent_direction) / inverse_mass_sum;
            const float maximum_friction =
                FRICTION_COEFFICIENT * contact->accumulatedNormalImpulse;
            tangent_impulse = fminf(
                fmaxf(previous_tangent_impulse + tangent_impulse_delta, -maximum_friction),
                maximum_friction);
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
