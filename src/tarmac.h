#include <raylib.h>

Mesh CreateTarmacMesh(float width, float depth, int cols, int rows, float tileU, float tileV)
{
    // Safety clamp to guarantee at least 2 subdivisions per axis (Section 3.1)
    if (cols < 2) cols = 2;
    if (rows < 2) rows = 2;

    Mesh mesh = { 0 }; // Zero-init all pointers and OpenGL IDs

    const int vertsX = cols + 1;
    const int vertsZ = rows + 1;

    mesh.vertexCount   = vertsX * vertsZ;
    mesh.triangleCount = cols * rows * 2; // 2 triangles per quad

    // Allocate with MemAlloc (not new[]) so Raylib's UnloadModel/UnloadMesh can RL_FREE safely
    mesh.vertices  = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.normals   = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.texcoords = (float *)MemAlloc(mesh.vertexCount * 2 * sizeof(float));
    mesh.indices   = (unsigned short *)MemAlloc(mesh.triangleCount * 3 * sizeof(unsigned short));

    const float halfW = width * 0.5f;
    const float halfD = depth * 0.5f;

    // 1. Populate shared grid vertices, upward normals, and continuous UVs
    for (int row = 0; row <= rows; ++row)
    {
        // Normalized grid coordinate along Z in [0, 1]
        float vNorm = (float)row / (float)rows;
        float z = -halfD + vNorm * depth;

        for (int col = 0; col <= cols; ++col)
        {
            // Normalized grid coordinate along X in [0, 1]
            float uNorm = (float)col / (float)cols;
            float x = -halfW + uNorm * width;

            int vIdx = row * vertsX + col;

            // Vertex position in local space (y = 0 plane, centered at origin)
            mesh.vertices[vIdx * 3 + 0] = x;
            mesh.vertices[vIdx * 3 + 1] = 0.0f;
            mesh.vertices[vIdx * 3 + 2] = z;

            // Upward-facing normal (+Y) for point light and drone spotlight shading
            mesh.normals[vIdx * 3 + 0] = 0.0f;
            mesh.normals[vIdx * 3 + 1] = 1.0f;
            mesh.normals[vIdx * 3 + 2] = 0.0f;

            // Continuous UV mapping derived directly from (col, row):
            // u increases linearly across columns [0, tileU];
            // v increases linearly across rows [0, tileV].
            // Shared vertices between adjacent quads reuse the same vIdx, guaranteeing continuity.
            mesh.texcoords[vIdx * 2 + 0] = uNorm * tileU;
            mesh.texcoords[vIdx * 2 + 1] = vNorm * tileV;
        }
    }

    // 2. Build triangle index array (2 CCW triangles per quad cell)
    int idx = 0;
    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < cols; ++col)
        {
            unsigned short topLeft     = (unsigned short)(row * vertsX + col);
            unsigned short topRight    = (unsigned short)(row * vertsX + (col + 1));
            unsigned short bottomLeft  = (unsigned short)((row + 1) * vertsX + col);
            unsigned short bottomRight = (unsigned short)((row + 1) * vertsX + (col + 1));

            // Triangle 1: topLeft -> bottomLeft -> bottomRight (CCW from +Y)
            mesh.indices[idx++] = topLeft;
            mesh.indices[idx++] = bottomLeft;
            mesh.indices[idx++] = bottomRight;

            // Triangle 2: topLeft -> bottomRight -> topRight (CCW from +Y)
            mesh.indices[idx++] = topLeft;
            mesh.indices[idx++] = bottomRight;
            mesh.indices[idx++] = topRight;
        }
    }

    UploadMesh(&mesh, false); // Upload static vertex/index buffers to GPU VAO
    return mesh;
}