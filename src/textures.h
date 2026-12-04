#pragma once
#include <raylib.h>
#include <vector>
#include "config.h"

struct ManualQuadFace
{
    Vector3 v[4];  // CCW order viewed from normal side: TL, BL, BR, TR
    Vector3 normal;
    Vector2 uv[4]; // Explicit UVs matching TL, BL, BR, TR
};

inline Mesh BuildMeshFromQuads(const std::vector<ManualQuadFace> &faces)
{
    Mesh mesh = {0};
    int quadCount = (int)faces.size();
    mesh.vertexCount   = quadCount * 4;
    mesh.triangleCount = quadCount * 2;

    mesh.vertices  = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.normals   = (float *)MemAlloc(mesh.vertexCount * 3 * sizeof(float));
    mesh.texcoords = (float *)MemAlloc(mesh.vertexCount * 2 * sizeof(float));
    mesh.indices   = (unsigned short *)MemAlloc(mesh.triangleCount * 3 * sizeof(unsigned short));

    for (int f = 0; f < quadCount; ++f)
    {
        int baseV = f * 4;
        for (int i = 0; i < 4; ++i)
        {
            int vIdx = baseV + i;
            mesh.vertices[vIdx * 3 + 0]  = faces[f].v[i].x;
            mesh.vertices[vIdx * 3 + 1]  = faces[f].v[i].y;
            mesh.vertices[vIdx * 3 + 2]  = faces[f].v[i].z;

            mesh.normals[vIdx * 3 + 0]   = faces[f].normal.x;
            mesh.normals[vIdx * 3 + 1]   = faces[f].normal.y;
            mesh.normals[vIdx * 3 + 2]   = faces[f].normal.z;

            mesh.texcoords[vIdx * 2 + 0] = faces[f].uv[i].x;
            mesh.texcoords[vIdx * 2 + 1] = faces[f].uv[i].y;
        }

        int baseI = f * 6;
        mesh.indices[baseI + 0] = (unsigned short)(baseV + 0);
        mesh.indices[baseI + 1] = (unsigned short)(baseV + 1);
        mesh.indices[baseI + 2] = (unsigned short)(baseV + 2);

        mesh.indices[baseI + 3] = (unsigned short)(baseV + 0);
        mesh.indices[baseI + 4] = (unsigned short)(baseV + 2);
        mesh.indices[baseI + 5] = (unsigned short)(baseV + 3);
    }

    UploadMesh(&mesh, false);
    return mesh;
}

// Splits the drone chassis so the top (+Y) and rear (-Z) faces have explicit UVs and textures
inline void CreateDroneChassisMeshes(Model &outBase, Model &outTopFace, Model &outRearFace)
{
    ManualQuadFace topFace = {
        {{+0.5f, +0.5f, +0.5f}, {+0.5f, +0.5f, -0.5f}, {-0.5f, +0.5f, -0.5f}, {-0.5f, +0.5f, +0.5f}},
        {0.0f, 1.0f, 0.0f},
        {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
    };

    ManualQuadFace rearFace = {
        {{+0.5f, +0.5f, -0.5f}, {+0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, -0.5f}, {-0.5f, +0.5f, -0.5f}},
        {0.0f, 0.0f, -1.0f},
        {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
    };

    std::vector<ManualQuadFace> baseFaces = {
        { // Front (+Z)
            {{-0.5f, +0.5f, +0.5f}, {-0.5f, -0.5f, +0.5f}, {+0.5f, -0.5f, +0.5f}, {+0.5f, +0.5f, +0.5f}},
            {0.0f, 0.0f, 1.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Bottom (-Y)
            {{-0.5f, -0.5f, +0.5f}, {-0.5f, -0.5f, -0.5f}, {+0.5f, -0.5f, -0.5f}, {+0.5f, -0.5f, +0.5f}},
            {0.0f, -1.0f, 0.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Left (+X)
            {{+0.5f, +0.5f, +0.5f}, {+0.5f, -0.5f, +0.5f}, {+0.5f, -0.5f, -0.5f}, {+0.5f, +0.5f, -0.5f}},
            {1.0f, 0.0f, 0.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Right (-X)
            {{-0.5f, +0.5f, -0.5f}, {-0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, +0.5f}, {-0.5f, +0.5f, +0.5f}},
            {-1.0f, 0.0f, 0.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        }
    };

    outBase     = LoadModelFromMesh(BuildMeshFromQuads(baseFaces));
    outTopFace  = LoadModelFromMesh(BuildMeshFromQuads({topFace}));
    outRearFace = LoadModelFromMesh(BuildMeshFromQuads({rearFace}));
}

// Unit box with upright top-face UVs so labels aren't mirrored in the ortho pickup view
inline Mesh CreatePackageBoxMesh()
{
    std::vector<ManualQuadFace> faces = {
        { // Top (+Y)
            {{+0.5f, +0.5f, +0.5f}, {+0.5f, +0.5f, -0.5f}, {-0.5f, +0.5f, -0.5f}, {-0.5f, +0.5f, +0.5f}},
            {0.0f, 1.0f, 0.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Bottom (-Y)
            {{-0.5f, -0.5f, +0.5f}, {-0.5f, -0.5f, -0.5f}, {+0.5f, -0.5f, -0.5f}, {+0.5f, -0.5f, +0.5f}},
            {0.0f, -1.0f, 0.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Rear (-Z)
            {{+0.5f, +0.5f, -0.5f}, {+0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, -0.5f}, {-0.5f, +0.5f, -0.5f}},
            {0.0f, 0.0f, -1.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Front (+Z)
            {{-0.5f, +0.5f, +0.5f}, {-0.5f, -0.5f, +0.5f}, {+0.5f, -0.5f, +0.5f}, {+0.5f, +0.5f, +0.5f}},
            {0.0f, 0.0f, 1.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Left (+X)
            {{+0.5f, +0.5f, +0.5f}, {+0.5f, -0.5f, +0.5f}, {+0.5f, -0.5f, -0.5f}, {+0.5f, +0.5f, -0.5f}},
            {1.0f, 0.0f, 0.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        },
        { // Right (-X)
            {{-0.5f, +0.5f, -0.5f}, {-0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, +0.5f}, {-0.5f, +0.5f, +0.5f}},
            {-1.0f, 0.0f, 0.0f},
            {{0.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}}
        }
    };
    return BuildMeshFromQuads(faces);
}

// Simple repeating asphalt tile for the tarmac
inline Texture2D CreateTarmacTexture()
{
    const int S = 128;
    Image img = GenImageColor(S, S, (Color){72, 74, 78, 255});

    for (int y = 0; y < S; ++y)
    {
        for (int x = 0; x < S; ++x)
        {
            int v = 72 + GetRandomValue(-14, 14);
            ImageDrawPixel(&img, x, y, (Color){(unsigned char)v, (unsigned char)v, (unsigned char)(v + 3), 255});
        }
    }

    // Tile edge seams so repeating UVs are easy to see
    ImageDrawRectangle(&img, 0, 0, S, 2, (Color){48, 50, 54, 255});
    ImageDrawRectangle(&img, 0, 0, 2, S, (Color){48, 50, 54, 255});

    Texture2D tex = LoadTextureFromImage(img);
    UnloadImage(img);
    SetTextureWrap(tex, TEXTURE_WRAP_REPEAT);
    return tex;
}

// Basic cardboard box texture with packing tape and an address label
inline Texture2D CreatePackageTexture(const char *addressLine, Color baseCardboard, Color tapeAccent)
{
    const int S = 128;
    Image img = GenImageColor(S, S, baseCardboard);

    ImageDrawRectangleLines(&img, (Rectangle){0, 0, (float)S, (float)S}, 5, DARKBROWN);
    ImageDrawRectangle(&img, 0, S / 2 - 8, S, 16, tapeAccent);

    // Simple white address sticker
    ImageDrawRectangle(&img, 18, 14, 92, 36, RAYWHITE);
    ImageDrawRectangleLines(&img, (Rectangle){18, 14, 92, 36}, 2, DARKGRAY);
    ImageDrawText(&img, addressLine, 48, 22, 22, BLACK);

    Texture2D tex = LoadTextureFromImage(img);
    UnloadImage(img);
    return tex;
}

// Drone top (+Y) face texture: chassis color + forward accent stripe + unit ID
inline Texture2D CreateDroneTopDecalTexture()
{
    const int S = 128;
    Image img = GenImageColor(S, S, Config::COLOUR_CHASSIS);

    ImageDrawRectangleLines(&img, (Rectangle){4, 4, S - 8, S - 8}, 4, Config::COLOUR_FRAME);
    ImageDrawRectangle(&img, 16, 16, S - 32, 14, Config::COLOUR_ACCENT);
    ImageDrawText(&img, "D-01", 32, 54, 28, Config::COLOUR_FRAME);

    Texture2D tex = LoadTextureFromImage(img);
    UnloadImage(img);
    return tex;
}

// Drone rear (-Z) face texture: chassis color + simple caution plate
inline Texture2D CreateDroneRearDecalTexture()
{
    const int S = 128;
    Image img = GenImageColor(S, S, Config::COLOUR_CHASSIS);

    ImageDrawRectangle(&img, 12, 42, S - 24, 44, (Color){230, 185, 30, 255});
    ImageDrawRectangleLines(&img, (Rectangle){12, 42, S - 24, 44}, 3, BLACK);
    ImageDrawText(&img, "CAUTION", 22, 55, 18, BLACK);

    Texture2D tex = LoadTextureFromImage(img);
    UnloadImage(img);
    return tex;
}