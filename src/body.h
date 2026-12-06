#ifndef BODY_H
#define BODY_H

#include <raylib.h>

// A physical cube. Defined here and nowhere else.
typedef struct Body {
    Vector3 position;    // center of the cube, meters
    Vector3 velocity;    // meters per second
    Vector3 halfExtents;  // Distance from center to the each axis
    float   restitution; // 0 = no bounce, 1 = perfectly elastic
    float   mass;
    bool    grounded;
    Vector3 force;
    float     invMass; // 0 means immoveable (static) object

    Quaternion quaternion;
    Vector3 angularVelocity;
    Vector3 torque;
    Vector3 invInertia;
    
} Body;



#endif
