#include "debug_print.h"

#include <stdio.h>

void Debug_PrintVector3(const char *label, Vector3 value)
{
    printf("%s: (%.6f, %.6f, %.6f)\n",
           label != NULL ? label : "Vector3",
           value.x, value.y, value.z);
}

void Debug_PrintQuaternion(const char *label, Quaternion value)
{
    printf("%s: (x=%.6f, y=%.6f, z=%.6f, w=%.6f)\n",
           label != NULL ? label : "Quaternion",
           value.x, value.y, value.z, value.w);
}

void Debug_PrintMatrix(const char *label, Matrix value)
{
    printf("%s:\n"
           "  [%.6f %.6f %.6f %.6f]\n"
           "  [%.6f %.6f %.6f %.6f]\n"
           "  [%.6f %.6f %.6f %.6f]\n"
           "  [%.6f %.6f %.6f %.6f]\n",
           label != NULL ? label : "Matrix",
           value.m0, value.m4, value.m8, value.m12,
           value.m1, value.m5, value.m9, value.m13,
           value.m2, value.m6, value.m10, value.m14,
           value.m3, value.m7, value.m11, value.m15);
}

void Debug_PrintBody(const char *label, const Body *body)
{
    const char *bodyLabel = label != NULL ? label : "Body";
    if (body == NULL)
    {
        printf("%s: (null)\n", bodyLabel);
        return;
    }

    printf("%s:\n", bodyLabel);
    Debug_PrintVector3("  position", body->position);
    Debug_PrintVector3("  velocity", body->velocity);
    Debug_PrintVector3("  halfExtents", body->halfExtents);
    printf("  restitution: %.6f\n", body->restitution);
    printf("  mass: %.6f\n", body->mass);
    printf("  grounded: %s\n", body->grounded ? "true" : "false");
    Debug_PrintVector3("  force", body->force);
    printf("  invMass: %.6f\n", body->invMass);
    Debug_PrintQuaternion("  quaternion", body->quaternion);
    Debug_PrintVector3("  angularVelocity", body->angularVelocity);
    Debug_PrintVector3("  torque", body->torque);
    Debug_PrintVector3("  invInertia", body->invInertia);
}
