#include "collision.h"
#include "physics.h"
#include "debug_print.h"
#include <math.h>
#include <stddef.h>
#include <raymath.h>
#include <stdio.h>

int i;
CollisionManifold Collision_Overlap(Body *a, Body *b)
{
    // float theta = PI/4;

    // Matrix rotationMatrix = MatrixRotateXYZ((Vector3){0.0f,theta,0.0f});
    // Matrix noRotationMatrix = MatrixRotateXYZ((Vector3){0.0f,0.0f,0.0f});

    // Matrix rotationMatrix = QuaternionToMatrix(a->quaternion);
    
    // Matrix qA_Matrix = QuaternionToMatrix(a->quaternion);
    // Matrix qB_Matrix = QuaternionToMatrix(b->quaternion);
    Matrix rotatedA = QuaternionToMatrix(a->quaternion);
    Matrix rotatedB = QuaternionToMatrix(b->quaternion);

    // Matrix rotatedB = MatrixMultiply(rotationMatrix,qB_Matrix);
    // Matrix rotatedA = MatrixMultiply(noRotationMatrix,qA_Matrix);


    // Debug_PrintMatrix("Matrix_B",rotatedB);
    // Debug_PrintMatrix("Matrix_A",rotatedA);
    // Debug_PrintMatrix("Matrix_B",rotatedB);

    //center-to-center vector
    Vector3 t = Vector3Subtract(b->position,a->position);

    Vector3 A_x = (Vector3){rotatedA.m0,rotatedA.m4,rotatedA.m8};
    Vector3 A_y = (Vector3){rotatedA.m1,rotatedA.m5,rotatedA.m9};
    Vector3 A_z = (Vector3){rotatedA.m2,rotatedA.m6,rotatedA.m10};


    Vector3 B_x = (Vector3){rotatedB.m0,rotatedB.m4,rotatedB.m8};
    Vector3 B_y = (Vector3){rotatedB.m1,rotatedB.m5,rotatedB.m9};
    Vector3 B_z = (Vector3){rotatedB.m2,rotatedB.m6,rotatedB.m10};


    //Test 1: L = A_x = (1,0,0)
    Vector3 L = (Vector3){1.0f,0.0f,0.0f};

    float radius_A_X = a->halfExtents.x*fabsf(Vector3DotProduct(A_x,L));
    float radius_A_Y = a->halfExtents.y*fabsf(Vector3DotProduct(A_y,L));
    float radius_A_Z = a->halfExtents.z*fabsf(Vector3DotProduct(A_z,L));
    
    float radius_A = radius_A_X + radius_A_Y + radius_A_Z;

    float radius_B_X = b->halfExtents.x*fabsf(Vector3DotProduct(B_x,L));
    float radius_B_Y = b->halfExtents.y*fabsf(Vector3DotProduct(B_y,L));
    float radius_B_Z = b->halfExtents.z*fabsf(Vector3DotProduct(B_z,L));
    
    float radius_B = radius_B_X + radius_B_Y + radius_B_Z;

    

    if (t.x < radius_A + radius_B && a->invMass != 0 && b->invMass != 0)
    {
        printf("r_A %f\n",radius_A);
        printf("r_B %f\n",radius_B);

        Debug_PrintVector3("A",a->position);
        Debug_PrintVector3("B",b->position);
        Debug_PrintVector3("T",t);
        // printf("%f\n",t.x);
        printf("Sen esseksen %d\n",i++);   
    }
    
    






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

    const Vector3 relative_velocity = Vector3Subtract(b->velocity, a->velocity);
    const float velocity_along_normal = Vector3DotProduct(relative_velocity, normal);
    float restitution = fminf(a->restitution, b->restitution);
    restitution = fminf(fmaxf(restitution, 0.0f), 1.0f);
    if (velocity_along_normal < -RESTITUTION_VELOCITY_THRESHOLD)
        manifold.contacts[0].restitutionVelocity = -restitution * velocity_along_normal;

    manifold.contactCount = 1;

    return manifold;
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

static void ApplyImpulse(Body *a, Body *b, Vector3 direction, float magnitude)
{
    const Vector3 impulse = Vector3Scale(direction, magnitude);
    a->velocity = Vector3Subtract(a->velocity, Vector3Scale(impulse, a->invMass));
    b->velocity = Vector3Add(b->velocity, Vector3Scale(impulse, b->invMass));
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
        Vector3 relative_velocity = Vector3Subtract(b->velocity, a->velocity);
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
            contact->accumulatedNormalImpulse - previous_normal_impulse);

        relative_velocity = Vector3Subtract(b->velocity, a->velocity);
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
            contact->accumulatedTangentImpulse - previous_tangent_impulse);
    }
}

void Collision_Resolve(CollisionManifold *manifold)
{
    Collision_CorrectPosition(manifold);
    Collision_Solve(manifold);
}
