#pragma once
#include <raylib.h>

// Builds a subdivided ground mesh with explicit vertices, upward normals, indices, and continuous UVs
inline Mesh CreateTarmacMesh(float width, float depth, int cols, int rows, float tileU, float tileV)
{
    if (cols < 2) cols = 2;
    if (rows < 2) rows = 2;

    Mesh mesh = { 0 };

    const int vertsX = cols + 1;
    const int vertsZ = rows + 1;

    mesh.vertexCount   = vertsX * vertsZ;
    mesh.triangleCount = cols * rows * 2; // 2 triangles per quad

    // Allocate with MemAlloc so UnloadModel/UnloadMesh can free buffers safely
    mesh.vertices  = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.normals   = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.texcoords = (float *)MemAlloc(mesh.vertexCount * 2 * sizeof(float));
    mesh.indices   = (unsigned short *)MemAlloc(mesh.triangleCount * 3 * sizeof(unsigned short));

    const float halfW = width * 0.5f;
    const float halfD = depth * 0.5f;

    // Populate shared grid vertices, upward normals, and continuous UVs
    for (int row = 0; row <= rows; ++row)
    {
        float vNorm = (float)row / (float)rows;
        float z = -halfD + vNorm * depth;

        for (int col = 0; col <= cols; ++col)
        {
            float uNorm = (float)col / (float)cols;
            float x = -halfW + uNorm * width;

            int vIdx = row * vertsX + col;

            // Local position on y = 0 plane, centered at origin
            mesh.vertices[vIdx * 3 + 0] = x;
            mesh.vertices[vIdx * 3 + 1] = 0.0f;
            mesh.vertices[vIdx * 3 + 2] = z;

            // Upward-facing normal (+Y)
            mesh.normals[vIdx * 3 + 0] = 0.0f;
            mesh.normals[vIdx * 3 + 1] = 1.0f;
            mesh.normals[vIdx * 3 + 2] = 0.0f;

            // Continuous UVs from grid position: u maps col/cols to [0, tileU], v maps row/rows to [0, tileV]
            // Adjacent quads share vertex index vIdx so UV values match across shared edges
            mesh.texcoords[vIdx * 2 + 0] = uNorm * tileU;
            mesh.texcoords[vIdx * 2 + 1] = vNorm * tileV;
        }
    }

    // Build triangle index array (2 CCW triangles per quad when viewed from +Y)
    int idx = 0;
    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < cols; ++col)
        {
            unsigned short topLeft     = (unsigned short)(row * vertsX + col);
            unsigned short topRight    = (unsigned short)(row * vertsX + (col + 1));
            unsigned short bottomLeft  = (unsigned short)((row + 1) * vertsX + col);
            unsigned short bottomRight = (unsigned short)((row + 1) * vertsX + (col + 1));

            // Triangle 1: topLeft -> bottomLeft -> bottomRight
            mesh.indices[idx++] = topLeft;
            mesh.indices[idx++] = bottomLeft;
            mesh.indices[idx++] = bottomRight;

            // Triangle 2: topLeft -> bottomRight -> topRight
            mesh.indices[idx++] = topLeft;
            mesh.indices[idx++] = bottomRight;
            mesh.indices[idx++] = topRight;
        }
    }

    UploadMesh(&mesh, false);
    return mesh;
}