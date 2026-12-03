#include "render.h"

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
        DrawCube(body->position, x, y, z, RED);
        DrawCubeWires(body->position, x, y, z, BLACK);
    }
}
