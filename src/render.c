#include "render.h"
#include "rlgl.h"
#include <raymath.h>
#include <stdio.h>

int k;
void Render_Frame(const FlyCamera *cam, const World *world)
{

    BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(cam->camera);
            // DrawCube(c->position, size, size, size, RED);
            // DrawCubeWires(c->position, size, size, size, MAROON);
            Render_DrawObjects(world);
            DrawGrid(5, 1.0f);
        EndMode3D();

        DrawFPS(10, 10);
    EndDrawing();
}

void Render_DrawObjects(const World *world)
{

    for (int i = 0; i < world->count; i++)
    {
        const Body *body = &world->bodies[i];
        float x = body->halfExtents.x * 2.0f;
        float y = body->halfExtents.y * 2.0f;
        float z = body->halfExtents.z * 2.0f;

        if(i==2) //Render plane(floor) white
        DrawCube(body->position, x, y, z, WHITE);
        else
        {
            rlPushMatrix();
            
                rlTranslatef(body->position.x, body->position.y, body->position.z);
                // printf("quarterion: %d %d %d %d\n",body->quaternion.w,body->quaternion.x,body->quaternion.y,body->quaternion.z);
                Matrix rotationMatrix = QuaternionToMatrix(body->quaternion);
                rlMultMatrixf(MatrixToFloat(rotationMatrix));
                DrawCube((Vector3){0}, x, y, z, RED);
                DrawCubeWires((Vector3){0}, x, y, z, BLACK);
            rlPopMatrix();
        }

        
    }
}
