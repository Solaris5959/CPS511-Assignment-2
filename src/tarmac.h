#pragma once
#include <raylib.h>

// Builds a flat subdivided grid mesh for the tarmac by hand, setting up every
// vertex position, upward normal, triangle index, and texture coordinate (u, v).
inline Mesh CreateTarmacMesh(float width, float depth, int cols, int rows, float tileU, float tileV)
{
    if (cols < 2) cols = 2;
    if (rows < 2) rows = 2;

    Mesh mesh = { 0 };

    const int vertsX = cols + 1;
    const int vertsZ = rows + 1;

    mesh.vertexCount   = vertsX * vertsZ;
    mesh.triangleCount = cols * rows * 2; // Two triangles make up each grid square

    // Use MemAlloc so Raylib can free these arrays safely when unloading the model
    mesh.vertices  = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.normals   = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.texcoords = (float *)MemAlloc(mesh.vertexCount * 2 * sizeof(float));
    mesh.indices   = (unsigned short *)MemAlloc(mesh.triangleCount * 3 * sizeof(unsigned short));

    const float halfW = width * 0.5f;
    const float halfD = depth * 0.5f;

    // Step across every row and column to place vertices and assign UVs
    for (int row = 0; row <= rows; ++row)
    {
        float vNorm = (float)row / (float)rows; // 0 at back edge, 1 at front edge
        float z = -halfD + vNorm * depth;

        for (int col = 0; col <= cols; ++col)
        {
            float uNorm = (float)col / (float)cols; // 0 at left edge, 1 at right edge
            float x = -halfW + uNorm * width;

            int vIdx = row * vertsX + col;

            // Place vertex flat on the y = 0 plane, centered at the origin
            mesh.vertices[vIdx * 3 + 0] = x;
            mesh.vertices[vIdx * 3 + 1] = 0.0f;
            mesh.vertices[vIdx * 3 + 2] = z;

            // Every vertex normal points straight up (+Y) for lighting
            mesh.normals[vIdx * 3 + 0] = 0.0f;
            mesh.normals[vIdx * 3 + 1] = 1.0f;
            mesh.normals[vIdx * 3 + 2] = 0.0f;

            // Map grid column/row directly to texture coordinates (u, v):
            // u grows smoothly across columns from 0 to tileU;
            // v grows smoothly across rows from 0 to tileV.
            // Neighbouring squares share the same vertex index, keeping UVs continuous.
            mesh.texcoords[vIdx * 2 + 0] = uNorm * tileU;
            mesh.texcoords[vIdx * 2 + 1] = vNorm * tileV;
        }
    }

    // Connect each grid cell into two counter-clockwise triangles facing upward
    int idx = 0;
    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < cols; ++col)
        {
            unsigned short topLeft     = (unsigned short)(row * vertsX + col);
            unsigned short topRight    = (unsigned short)(row * vertsX + (col + 1));
            unsigned short bottomLeft  = (unsigned short)((row + 1) * vertsX + col);
            unsigned short bottomRight = (unsigned short)((row + 1) * vertsX + (col + 1));

            mesh.indices[idx++] = topLeft;
            mesh.indices[idx++] = bottomLeft;
            mesh.indices[idx++] = bottomRight;

            mesh.indices[idx++] = topLeft;
            mesh.indices[idx++] = bottomRight;
            mesh.indices[idx++] = topRight;
        }
    }

    UploadMesh(&mesh, false);
    return mesh;
}