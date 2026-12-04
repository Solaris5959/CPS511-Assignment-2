#pragma once
#include <raylib.h>
#include "shaders/lighting.h"
#include "shaders/shadow.h"

extern Shader lighting;
extern Shader shadows;

extern Model cubeModel;
extern Model cylModel;
extern Model coneModel;
extern Model planeModel;
extern Model tarmacModel;
extern Model packageModel;

extern Model droneBodyBaseModel;
extern Model droneTopFaceModel;
extern Model droneRearFaceModel;
extern Texture2D droneTopDecalTex;
extern Texture2D droneRearDecalTex;

extern Model monitorScreenModel;

inline const Color DAY_SHADOW = (Color){0, 50, 20, 255};
inline const Color NIGHT_SHADOW = (Color){2, 5, 10, 255};
inline Color activeShadowColour = DAY_SHADOW;

inline bool SHADOW_RENDER = false;

inline Matrix TRS(const Vector3 &t, const Vector3 &axis, float angleRad, const Vector3 &s)
{
    Matrix T = MatrixTranslate(t.x, t.y, t.z);
    Matrix R = MatrixRotate(axis, angleRad);
    Matrix S = MatrixScale(s.x, s.y, s.z);
    return MatrixMultiply(MatrixMultiply(S, R), T);
}

// Child World = Child Transformation * Parent World
inline static Matrix ParentChild(const Matrix &parentWorld, const Matrix &childLocal)
{
    return MatrixMultiply(childLocal, parentWorld);
}

// Draw model in world space with an optional diffuse texture
static void DrawModelWithWorldMatrix(Model &model,
                                     const Matrix &world,
                                     Shader shader,
                                     Color tint = WHITE,
                                     const Texture2D *texture = nullptr)
{
    Matrix prevTransform = model.transform;
    Shader prevShader = model.materials[0].shader;
    Texture2D prevTex = model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture;

    model.transform = world;

    Shader activeShader = SHADOW_RENDER ? shadows : shader;
    model.materials[0].shader = activeShader;
    tint = SHADOW_RENDER ? activeShadowColour : tint;

    float color[4] = {
        tint.r / 255.0f,
        tint.g / 255.0f,
        tint.b / 255.0f,
        tint.a / 255.0f};

    int baseColorLoc = GetShaderLocation(activeShader, "baseColor");
    if (baseColorLoc != -1)
    {
        SetShaderValue(activeShader, baseColorLoc, color, SHADER_UNIFORM_VEC4);
    }

    if (!SHADOW_RENDER && texture != nullptr)
    {
        model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = *texture;
    }

    DrawModel(model, Vector3{0.0f, 0.0f, 0.0f}, 1.0f, tint);

    model.transform = prevTransform;
    model.materials[0].shader = prevShader;
    model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = prevTex;
}