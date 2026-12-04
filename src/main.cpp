#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <vector>
#include <algorithm>
#include <cmath>

#include "drone.h"
#include "tarmac.h"
#include "collision.h"
#include "camera_manager.h"
#include "config.h"
#include "renderer.h"
#include "package.h"
#include "shaders/laser.h"
#include "textures.h"

using namespace Config;

// Shared globals referenced by renderer.h, drone.cpp, and package.cpp
Shader lighting;
Shader shadows;
Model cubeModel;
Model cylModel;
Model coneModel;
Model planeModel;
Model tarmacModel;
Model packageModel;
Model droneBodyBaseModel;
Model droneTopFaceModel;
Model droneRearFaceModel;
Texture2D droneTopDecalTex;
Texture2D droneRearDecalTex;
Model monitorScreenModel;

// Position, color, and front-facing direction for one neighborhood house
struct Building
{
    Vector3 position;
    Color color;
    float faceDirZ; // 1.0f faces +Z, -1.0f faces -Z
};

// Tracks whether a laser scan is active, which package it is on, and how far along it is
struct LaserScanState
{
    bool active = false;
    int packageId = -1;
    double startTime = 0.0;
    float progress = 0.0f;
};

// Cached uniform locations for the lighting and shadow shaders
struct LightingUniforms
{
    int lightPosLoc = -1;
    int viewPosLoc = -1;
    int ambientLoc = -1;
    int specularLoc = -1;
    int shininessLoc = -1;
    int lightColourLoc = -1;

    int spotPosLoc = -1;
    int spotDirLoc = -1;
    int spotColorLoc = -1;
    int spotInnerLoc = -1;
    int spotOuterLoc = -1;

    int lightPosShadowLoc = -1;
};

// Cached uniform locations for the laser scanner shader
struct LaserUniforms
{
    int pkgCenterLoc = -1;
    int pkgHalfSizeLoc = -1;
    int pkgAxisXLoc = -1;
    int pkgAxisZLoc = -1;
    int scanProgressLoc = -1;
    int bandHalfWidthLoc = -1;
};

// Bundles scene-owned shaders, textures, and render targets for clean init and teardown
struct SceneAssets
{
    Shader laserShader;
    Texture2D tarmacTex;
    std::vector<Texture2D> packageTextures;
    RenderTexture2D orthoTarget;
};

// Loads all shaders, models, procedural textures, and the offscreen pickup-camera texture
SceneAssets InitSceneAssets()
{
    SceneAssets assets = {};

    lighting = LoadShaderFromMemory(lightingVs, lightingFs);
    shadows  = LoadShaderFromMemory(shadowVs, shadowFs);
    assets.laserShader = LoadShaderFromMemory(lightingVs, laserFs);

    cubeModel  = LoadModelFromMesh(GenMeshCube(1.0f, 1.0f, 1.0f));
    cylModel   = LoadModelFromMesh(GenMeshCylinder(1.0f, 1.0f, 24));
    coneModel  = LoadModelFromMesh(GenMeshCone(1.0f, 1.0f, 20));
    planeModel = LoadModelFromMesh(GenMeshPlane(64.0f, 64.0f, 16, 16));

    Mesh tarmacMesh = CreateTarmacMesh(
        TARMAC_WIDTH, TARMAC_DEPTH,
        TARMAC_COLS, TARMAC_ROWS,
        TARMAC_TILE_U, TARMAC_TILE_V);
    tarmacModel = LoadModelFromMesh(tarmacMesh);

    packageModel = LoadModelFromMesh(CreatePackageBoxMesh());
    CreateDroneChassisMeshes(droneBodyBaseModel, droneTopFaceModel, droneRearFaceModel);
    monitorScreenModel = LoadModelFromMesh(CreateMonitorScreenMesh());

    assets.tarmacTex  = CreateTarmacTexture();
    droneTopDecalTex  = CreateDroneTopDecalTexture();
    droneRearDecalTex = CreateDroneRearDecalTexture();

    assets.packageTextures = {
        CreatePackageTexture("R1", (Color){188, 146, 102, 255}, (Color){215, 190, 130, 255}),
        CreatePackageTexture("G1", (Color){196, 152, 106, 255}, (Color){210, 120,  60, 255}),
        CreatePackageTexture("B1", (Color){178, 138,  96, 255}, (Color){195, 175, 125, 255}),
        CreatePackageTexture("Y1", (Color){192, 154, 104, 255}, (Color){185, 140,  70, 255}),
        CreatePackageTexture("Y2", (Color){176, 132,  92, 255}, (Color){165,  70,  60, 255}),
        CreatePackageTexture("G2", (Color){168, 126,  88, 255}, (Color){130,  95,  60, 255})
    };

    assets.orthoTarget = LoadRenderTexture(ORTHO_VIEW_SIZE, ORTHO_VIEW_SIZE);
    return assets;
}

// Frees all models, textures, render targets, and shaders created at startup
void UnloadSceneAssets(SceneAssets &assets)
{
    UnloadTexture(assets.tarmacTex);
    UnloadTexture(droneTopDecalTex);
    UnloadTexture(droneRearDecalTex);
    for (auto &tex : assets.packageTextures) UnloadTexture(tex);

    UnloadRenderTexture(assets.orthoTarget);

    UnloadModel(packageModel);
    UnloadModel(droneBodyBaseModel);
    UnloadModel(droneTopFaceModel);
    UnloadModel(droneRearFaceModel);
    UnloadModel(monitorScreenModel);
    UnloadModel(cubeModel);
    UnloadModel(cylModel);
    UnloadModel(coneModel);
    UnloadModel(planeModel);
    UnloadModel(tarmacModel);

    UnloadShader(lighting);
    UnloadShader(shadows);
    UnloadShader(assets.laserShader);
}

// Looks up all lighting and shadow shader uniform locations once at startup
LightingUniforms LoadLightingUniforms()
{
    LightingUniforms locs;
    locs.lightPosLoc    = GetShaderLocation(lighting, "lightPos");
    locs.viewPosLoc     = GetShaderLocation(lighting, "viewPos");
    locs.ambientLoc     = GetShaderLocation(lighting, "ambientStrength");
    locs.specularLoc    = GetShaderLocation(lighting, "specularStrength");
    locs.shininessLoc   = GetShaderLocation(lighting, "shininess");
    locs.lightColourLoc = GetShaderLocation(lighting, "lightColor");

    locs.spotPosLoc   = GetShaderLocation(lighting, "spotLightPos");
    locs.spotDirLoc   = GetShaderLocation(lighting, "spotLightDir");
    locs.spotColorLoc = GetShaderLocation(lighting, "spotLightColor");
    locs.spotInnerLoc = GetShaderLocation(lighting, "spotLightInnerCutOff");
    locs.spotOuterLoc = GetShaderLocation(lighting, "spotLightOuterCutOff");

    locs.lightPosShadowLoc = GetShaderLocation(shadows, "lightPos");
    return locs;
}

// Looks up all laser scanner shader uniform locations once at startup
LaserUniforms LoadLaserUniforms(Shader laserShader)
{
    LaserUniforms locs;
    locs.pkgCenterLoc     = GetShaderLocation(laserShader, "pkgCenter");
    locs.pkgHalfSizeLoc   = GetShaderLocation(laserShader, "pkgHalfSize");
    locs.pkgAxisXLoc      = GetShaderLocation(laserShader, "pkgAxisX");
    locs.pkgAxisZLoc      = GetShaderLocation(laserShader, "pkgAxisZ");
    locs.scanProgressLoc  = GetShaderLocation(laserShader, "scanProgress");
    locs.bandHalfWidthLoc = GetShaderLocation(laserShader, "bandHalfWidth");
    return locs;
}

// Creates the 8-house neighborhood layout on both sides of the street - Generated by AI (allowed as per assignment instructions)
std::vector<Building> CreateNeighborhood()
{
    return {
        {{-12.0f, 0.0f, 22.0f}, MAROON,    -1.0f},
        {{-24.0f, 0.0f, 22.0f}, DARKBLUE,  -1.0f},
        {{-12.0f, 0.0f,  2.0f}, DARKGREEN,  1.0f},
        {{-24.0f, 0.0f,  2.0f}, ORANGE,     1.0f},

        {{ 12.0f, 0.0f, 22.0f}, ORANGE,    -1.0f},
        {{ 24.0f, 0.0f, 22.0f}, DARKGREEN, -1.0f},
        {{ 12.0f, 0.0f,  2.0f}, DARKBLUE,   1.0f},
        {{ 24.0f, 0.0f,  2.0f}, MAROON,     1.0f}
    };
}

// Spawns the 6 distinct, angled packages across the tarmac yard
std::vector<package> CreateInitialPackages(const std::vector<Texture2D> &packageTextures)
{
    return {
        package({-16.0f, 0.30f, -24.5f}, {0.80f, 0.60f, 0.80f}, packageTextures[0],  30.0f),
        package({ -9.5f, 0.40f, -24.5f}, {1.20f, 0.80f, 0.70f}, packageTextures[1], 170.0f),
        package({ -3.0f, 0.25f, -24.5f}, {0.70f, 0.50f, 1.10f}, packageTextures[2],   0.0f),

        package({-16.0f, 0.35f, -19.5f}, {1.00f, 0.70f, 1.00f}, packageTextures[3],  45.0f),
        package({ -9.5f, 0.45f, -19.5f}, {1.40f, 0.90f, 0.80f}, packageTextures[4], 120.0f),
        package({ -3.0f, 0.28f, -19.5f}, {0.90f, 0.56f, 1.20f}, packageTextures[5], 143.0f)
    };
}

// Builds all non-moving collision boxes (houses, yard walls, warehouse, treeline, and monitor)
std::vector<Collider> BuildStaticColliders(const std::vector<Building> &buildings)
{
    std::vector<Collider> colliders;

    for (const auto &b : buildings)
    {
        colliders.push_back({
            MakeOBBFromCenterSize({b.position.x, 2.5f, b.position.z}, {8.0f, 5.0f, 6.0f}),
            ColliderType::Building,
            true
        });
    }

    // Walls around the tarmac package yard
    colliders.push_back({MakeOBBFromCenterSize({ -8.0f, 0.0f, -29.0f}, {26.2f, 1.5f,  0.2f}), ColliderType::Wall});
    colliders.push_back({MakeOBBFromCenterSize({-21.0f, 0.0f, -22.0f}, { 0.2f, 1.5f, 14.0f}), ColliderType::Wall});
    colliders.push_back({MakeOBBFromCenterSize({-13.1f, 0.0f, -15.0f}, {16.2f, 1.5f,  0.2f}), ColliderType::Wall});
    colliders.push_back({MakeOBBFromCenterSize({  4.9f, 0.0f, -17.0f}, { 0.2f, 1.5f,  4.0f}), ColliderType::Wall});

    // Warehouse body and stepped roof tiers
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 1.5f, -24.0f}, {20.0f, 3.0f, 10.0f}), ColliderType::Warehouse});
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 3.1f, -24.0f}, {20.4f, 0.4f, 10.4f}), ColliderType::Warehouse});
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 3.5f, -24.0f}, {19.0f, 0.6f,  9.0f}), ColliderType::Warehouse});
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 3.9f, -24.0f}, {17.0f, 0.4f,  7.0f}), ColliderType::Warehouse});

    // Border treeline walls (leaves openings where the east-west road exits the map)
    colliders.push_back({MakeOBBFromCenterSize({  0.0f, 3.2f,  31.0f}, {64.0f, 6.4f,  2.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({  0.0f, 3.2f, -31.0f}, {64.0f, 6.4f,  2.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({-31.0f, 3.2f, -12.5f}, { 2.0f, 6.4f, 37.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({-31.0f, 3.2f,  24.5f}, { 2.0f, 6.4f, 13.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({ 31.0f, 3.2f, -12.5f}, { 2.0f, 6.4f, 37.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({ 31.0f, 3.2f,  24.5f}, { 2.0f, 6.4f, 13.0f}), ColliderType::Treeline});

    // In-world monitor stand and display casing
    colliders.push_back({
        MakeOBBFromCenterSize({MONITOR_POS.x, 2.78f, MONITOR_POS.z}, {4.3f, 5.56f, 0.9f}, MONITOR_YAW),
        ColliderType::Wall
    });

    return colliders;
}

// Combines static world colliders with all unattached packages for the current frame
std::vector<Collider> BuildFrameColliders(const std::vector<Collider> &staticColliders,
                                          const std::vector<package> &packages)
{
    std::vector<Collider> frameColliders = staticColliders;
    for (int i = 0; i < (int)packages.size(); ++i)
    {
        if (packages[i].isAttached()) continue;
        frameColliders.push_back({packages[i].getOBB(), ColliderType::Package, false, i});
    }
    return frameColliders;
}

// Starts a laser scan on L when a package is detected and cancels it if the drone moves away
void UpdateLaserScan(const Drone &drone, LaserScanState &laserScan)
{
    int detectedId = drone.getDetectedPackageId();
    bool validDetectState = (!drone.isGrabbing() && drone.getHeldPackageId() == -1 && detectedId != -1);

    if (IsKeyPressed(KEY_L) && validDetectState && !laserScan.active)
    {
        laserScan.active = true;
        laserScan.packageId = detectedId;
        laserScan.startTime = GetTime();
        laserScan.progress = 0.0f;
    }

    if (laserScan.active)
    {
        double elapsed = GetTime() - laserScan.startTime;
        if (!validDetectState || detectedId != laserScan.packageId || elapsed >= LASER_SCAN_DURATION)
        {
            laserScan.active = false;
            laserScan.packageId = -1;
            laserScan.progress = 0.0f;
        }
        else
        {
            laserScan.progress = (float)(elapsed / LASER_SCAN_DURATION);
        }
    }
}

// Sends sun lighting and on-drone spotlight values to the lighting shader for this frame
void UpdateLightingUniforms(const LightingUniforms &locs,
                            const Vector3 &lightPos,
                            Drone &drone,
                            bool isNight,
                            bool spotlightOn)
{
    float ambientIntensity = isNight ? (AMBIENT_STRENGTH * 0.2f) : AMBIENT_STRENGTH;
    Vector3 lightColour = isNight ? LIGHT_COLOUR_NIGHT : LIGHT_COLOUR_DAY;
    activeShadowColour = isNight ? NIGHT_SHADOW : DAY_SHADOW;

    SetShaderValue(lighting, locs.lightPosLoc, &lightPos, SHADER_UNIFORM_VEC3);
    SetShaderValue(lighting, locs.ambientLoc, &ambientIntensity, SHADER_UNIFORM_FLOAT);
    SetShaderValue(lighting, locs.specularLoc, &SPECULAR_STRENGTH, SHADER_UNIFORM_FLOAT);
    SetShaderValue(lighting, locs.shininessLoc, &SHININESS, SHADER_UNIFORM_FLOAT);
    SetShaderValue(lighting, locs.lightColourLoc, &lightColour, SHADER_UNIFORM_VEC3);

    SetShaderValue(lighting, locs.spotInnerLoc, &SPOTLIGHT_INNER_CUTOFF, SHADER_UNIFORM_FLOAT);
    SetShaderValue(lighting, locs.spotOuterLoc, &SPOTLIGHT_OUTER_CUTOFF, SHADER_UNIFORM_FLOAT);

    Vector3 dronePos = drone.getPosition();
    Matrix tiltMatrix  = MatrixRotate(Vector3UnitX, 20.0f * DEG2RAD);
    Matrix yawMatrix   = MatrixRotate(Vector3UnitY, drone.getYawAngle() * DEG2RAD);
    Matrix pitchMatrix = MatrixRotate(Vector3UnitX, drone.getPitchAngle() * DEG2RAD);
    Matrix rollMatrix  = MatrixRotate(Vector3UnitZ, drone.getRollAngle() * DEG2RAD);

    Matrix transform = MatrixMultiply(tiltMatrix, rollMatrix);
    transform = MatrixMultiply(transform, pitchMatrix);
    transform = MatrixMultiply(transform, yawMatrix);
    Vector3 droneForward = Vector3Transform(Vector3UnitZ, transform);

    Vector3 spotCol = spotlightOn ? SPOTLIGHT_COLOUR : Vector3{0.0f, 0.0f, 0.0f};
    SetShaderValue(lighting, locs.spotColorLoc, &spotCol, SHADER_UNIFORM_VEC3);
    SetShaderValue(lighting, locs.spotPosLoc, &dronePos, SHADER_UNIFORM_VEC3);
    SetShaderValue(lighting, locs.spotDirLoc, &droneForward, SHADER_UNIFORM_VEC3);
}

// Draws the roads, 8 houses, package yard walls, and warehouse (used for both normal and shadow passes)
void DrawNeighborhood(const std::vector<Building> &buildings, Model &cube, const Matrix &worldRoot, Shader shader)
{
    // Streets (T-junction)
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.05f, 12.0f}, {0, 1, 0}, 0.0f, {64.0f, 0.1f, 10.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.05f, -4.0f}, {0, 1, 0}, 0.0f, {10.0f, 0.1f, 22.0f})), shader, DARKGRAY);

    // Dashed yellow centerlines
    for (float x = -30.0f; x <= 30.0f; x += 4.0f)
    {
        if (fabs(x) > 4.0f)
        {
            DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({x, 0.06f, 12.0f}, {0, 1, 0}, 0.0f, {2.0f, 0.12f, 0.4f})), shader, YELLOW);
        }
    }

    for (float z = -13.0f; z <= 6.0f; z += 4.0f)
    {
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.06f, z}, {0, 1, 0}, 0.0f, {0.4f, 0.12f, 2.0f})), shader, YELLOW);
    }

    // 8 flat-roofed houses with doors, windows, and driveways
    for (const auto &b : buildings)
    {
        Vector3 bodyPos = {b.position.x, 2.5f, b.position.z};
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(bodyPos, {0, 1, 0}, 0.0f, {8.0f, 5.0f, 6.0f})), shader, b.color);

        Vector3 doorPos = {b.position.x, 1.1f, b.position.z + (3.05f * b.faceDirZ)};
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(doorPos, {0, 1, 0}, 0.0f, {1.5f, 2.2f, 0.2f})), shader, DARKBROWN);

        Vector3 win1Pos = {b.position.x - 2.5f, 3.2f, b.position.z + (3.05f * b.faceDirZ)};
        Vector3 win2Pos = {b.position.x + 2.5f, 3.2f, b.position.z + (3.05f * b.faceDirZ)};
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(win1Pos, {0, 1, 0}, 0.0f, {1.5f, 1.5f, 0.2f})), shader, SKYBLUE);
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(win2Pos, {0, 1, 0}, 0.0f, {1.5f, 1.5f, 0.2f})), shader, SKYBLUE);

        Vector3 padPos = {b.position.x, 0.055f, b.position.z + (4.0f * b.faceDirZ)};
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(padPos, {0, 1, 0}, 0.0f, {6.0f, 0.1f, 2.2f})), shader, LIGHTGRAY);
    }

    // Package yard walls
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({ -8.0f, 0, -29.0f}, {0, 1, 0}, 0.0f, {26.2f, 1.5f,  0.2f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({-21.0f, 0, -22.0f}, {0, 1, 0}, 0.0f, { 0.2f, 1.5f, 14.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({-13.1f, 0, -15.0f}, {0, 1, 0}, 0.0f, {16.2f, 1.5f,  0.2f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({  4.9f, 0, -17.0f}, {0, 1, 0}, 0.0f, { 0.2f, 1.5f,  4.0f})), shader, DARKGRAY);

    // Warehouse building, stepped roof, garage door, and windows
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({ 9.9f, 0.045f, -17.0f}, {0, 1, 0}, 0.0f, {10.2f, 0.1f,  4.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 1.5f,   -24.0f}, {0, 1, 0}, 0.0f, {20.0f, 3.0f, 10.0f})), shader, LIGHTGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.1f,   -24.0f}, {0, 1, 0}, 0.0f, {20.4f, 0.4f, 10.4f})), shader, DARKBLUE);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.5f,   -24.0f}, {0, 1, 0}, 0.0f, {19.0f, 0.6f,  9.0f})), shader, DARKBLUE);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.9f,   -24.0f}, {0, 1, 0}, 0.0f, {17.0f, 0.4f,  7.0f})), shader, DARKBLUE);

    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({10.0f, 1.25f, -18.85f}, {0, 1, 0}, 0.0f, {6.0f, 2.5f, 0.2f})), shader, GRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({16.0f, 1.5f,  -18.85f}, {0, 1, 0}, 0.0f, {3.0f, 1.5f, 0.2f})), shader, SKYBLUE);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({21.0f, 1.5f,  -18.85f}, {0, 1, 0}, 0.0f, {3.0f, 1.5f, 0.2f})), shader, SKYBLUE);
}

// Draws varied trees around the edges of the 64x64 map
void DrawTreeline(Model &cyl, Model &cone, const Matrix &worldRoot, Shader shader)
{
    auto DrawTree = [&](float x, float z)
    {
        float sizeMod = 0.85f + 0.3f * fabs(sin(x * 9.1f + z * 13.7f));
        float heightMod = 0.9f + 0.4f * fabs(cos(x * 7.3f - z * 11.2f));

        float trunkHeight = 2.0f * heightMod;
        float leafHeight = 3.0f * heightMod;

        Matrix trunkLocal = TRS({x, 0.0f, z}, {0, 1, 0}, 0.0f, {0.3f * sizeMod, trunkHeight, 0.3f * sizeMod});
        DrawModelWithWorldMatrix(cyl, ParentChild(worldRoot, trunkLocal), shader, DARKBROWN);

        Matrix leafLocal = TRS({x, trunkHeight - 0.2f, z}, {0, 1, 0}, 0.0f, {1.6f * sizeMod, leafHeight, 1.6f * sizeMod});
        DrawModelWithWorldMatrix(cone, ParentChild(worldRoot, leafLocal), shader, DARKGREEN);
    };

    for (float i = -31.0f; i <= 31.0f; i += 2.5f)
    {
        DrawTree(i, 31.0f);
        DrawTree(i, -31.0f);
        if (i < 6.0f || i > 18.0f)
        {
            DrawTree(-31.0f, i);
            DrawTree( 31.0f, i);
        }
    }
}

// Draws a bold double-line highlight around a detected (RED) or carried (GREEN) package
void DrawPackageOutline(const package &pkg, Color color)
{
    Vector3 baseHalf = Vector3Scale(pkg.getSize(), 0.5f);
    Matrix rot = pkg.getRotationMatrix();
    for (float pad : {0.02f, 0.035f})
    {
        DrawRotatedBoxWireframe(pkg.getPosition(), Vector3Add(baseHalf, {pad, pad, pad}), rot, color);
    }
}

// Draws the moving red laser scan across the top of the detected package using the laser shader
void DrawLaserScanOverlay(const package &pkg,
                          float scanProgress,
                          float droneYawDeg,
                          const Matrix &worldRoot,
                          Shader laserShader,
                          const LaserUniforms &locs)
{
    Vector3 pkgPos  = pkg.getPosition();
    Vector3 pkgSize = pkg.getSize();

    float pkgRad = pkg.getYawAngle() * DEG2RAD;
    Vector2 pkgX = {cosf(pkgRad), -sinf(pkgRad)};
    Vector2 pkgZ = {sinf(pkgRad),  cosf(pkgRad)};

    float droneRad = droneYawDeg * DEG2RAD;
    Vector2 camRight = {-cosf(droneRad), sinf(droneRad)};

    // Pick whichever box axis points closest to screen-right so the laser always moves left-to-right
    Vector2 sweepAxis = pkgX;
    Vector2 depthAxis = pkgZ;
    Vector2 halfSize  = {pkgSize.x * 0.5f, pkgSize.z * 0.5f};

    if (fabsf(Dot2D(pkgZ, camRight)) > fabsf(Dot2D(pkgX, camRight)))
    {
        sweepAxis = pkgZ;
        depthAxis = pkgX;
        halfSize  = {pkgSize.z * 0.5f, pkgSize.x * 0.5f};
    }

    if (Dot2D(sweepAxis, camRight) < 0.0f)
    {
        sweepAxis = {-sweepAxis.x, -sweepAxis.y};
    }

    float bandHalf = LASER_BAND_HALF_WIDTH;
    SetShaderValue(laserShader, locs.pkgCenterLoc, &pkgPos, SHADER_UNIFORM_VEC3);
    SetShaderValue(laserShader, locs.pkgHalfSizeLoc, &halfSize, SHADER_UNIFORM_VEC2);
    SetShaderValue(laserShader, locs.pkgAxisXLoc, &sweepAxis, SHADER_UNIFORM_VEC2);
    SetShaderValue(laserShader, locs.pkgAxisZLoc, &depthAxis, SHADER_UNIFORM_VEC2);
    SetShaderValue(laserShader, locs.scanProgressLoc, &scanProgress, SHADER_UNIFORM_FLOAT);
    SetShaderValue(laserShader, locs.bandHalfWidthLoc, &bandHalf, SHADER_UNIFORM_FLOAT);

    // Lift slightly above the top face to avoid flickering against the package surface
    Matrix S = MatrixScale(pkgSize.x, pkgSize.y, pkgSize.z);
    Matrix R = pkg.getRotationMatrix();
    Matrix T = MatrixTranslate(pkgPos.x, pkgPos.y + 0.002f, pkgPos.z);
    Matrix pkgWorld = ParentChild(worldRoot, MatrixMultiply(MatrixMultiply(S, R), T));

    Matrix prevTransform = cubeModel.transform;
    Shader prevShader = cubeModel.materials[0].shader;
    cubeModel.transform = pkgWorld;
    cubeModel.materials[0].shader = laserShader;

    BeginBlendMode(BLEND_ADDITIVE);
    rlDisableDepthMask();
    DrawModel(cubeModel, Vector3Zero(), 1.0f, WHITE);
    rlEnableDepthMask();
    EndBlendMode();

    cubeModel.transform = prevTransform;
    cubeModel.materials[0].shader = prevShader;
}

// Draws the in-world display stand and maps the live pickup camera feed onto its screen.
// Pass nullptr for screenTex during the ortho render pass to avoid reading and writing the same texture.
void DrawInWorldMonitor(const Matrix &worldRoot, Shader shader, const Texture2D *screenTex)
{
    Matrix monitorRoot = ParentChild(worldRoot, TRS(MONITOR_POS, Vector3UnitY, MONITOR_YAW * DEG2RAD, UNIT_VECTOR));

    DrawModelWithWorldMatrix(cubeModel, ParentChild(monitorRoot, TRS({0.0f, 0.10f, 0.0f}, Vector3UnitY, 0.0f, {3.2f, 0.20f, 1.20f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cubeModel, ParentChild(monitorRoot, TRS({0.0f, 0.80f, 0.0f}, Vector3UnitY, 0.0f, {0.45f, 1.20f, 0.35f})), shader, COLOUR_MECHANICAL);
    DrawModelWithWorldMatrix(cubeModel, ParentChild(monitorRoot, TRS({0.0f, 3.40f, 0.0f}, Vector3UnitY, 0.0f, {4.30f, 4.30f, 0.36f})), shader, DARKGRAY);

    if (SHADOW_RENDER) return;

    // Draw screen slightly in front of the bezel using Raylib's unlit default shader so it stays self-lit
    Matrix screenWorld = ParentChild(monitorRoot, TRS({0.0f, 3.40f, 0.19f}, Vector3UnitY, 0.0f, {3.90f, 3.90f, 1.0f}));
    Color screenTint = (screenTex != nullptr) ? WHITE : (Color){25, 28, 32, 255};
    DrawModelWithWorldMatrix(monitorScreenModel, screenWorld, monitorScreenModel.materials[0].shader, screenTint, screenTex);
}

// Draws the entire 3D world (models, shadows, active laser scan, and optional overlays) for one camera
void DrawWorldScene(Drone &drone,
                    const std::vector<package> &packages,
                    const std::vector<Building> &neighborhood,
                    const std::vector<Collider> &frameColliders,
                    const LaserScanState &laserScan,
                    const SceneAssets &assets,
                    const LightingUniforms &lightLocs,
                    const LaserUniforms &laserLocs,
                    const Vector3 &lightPos,
                    const Texture2D *monitorFeedTex,
                    bool showPackageOutlines,
                    bool showColliders)
{
    /* Model pass */
    Matrix worldRoot = MatrixIdentity();

    Matrix planeLocal = TRS({0, -0.01f, 0}, Vector3UnitY, 0, UNIT_VECTOR);
    DrawModelWithWorldMatrix(planeModel, ParentChild(worldRoot, planeLocal), lighting, COLOUR_GROUND);

    drone.Draw(showPackageOutlines);
    for (const auto &pkg : packages) pkg.Draw(worldRoot);

    DrawNeighborhood(neighborhood, cubeModel, worldRoot, lighting);
    DrawTreeline(cylModel, coneModel, worldRoot, lighting);

    Matrix tarmacLocal = TRS({TARMAC_POS.x, -0.002f, TARMAC_POS.z}, Vector3UnitY, 0.0f, UNIT_VECTOR);
    DrawModelWithWorldMatrix(tarmacModel, ParentChild(worldRoot, tarmacLocal), lighting, WHITE, &assets.tarmacTex);

    DrawInWorldMonitor(worldRoot, lighting, monitorFeedTex);

    /* Shadow pass */
    SetShaderValue(shadows, lightLocs.lightPosShadowLoc, &lightPos, SHADER_UNIFORM_VEC3);

    SHADOW_RENDER = true;
    rlDisableDepthMask();
    rlDisableBackfaceCulling();

    drone.Draw();
    for (const auto &pkg : packages) pkg.Draw(worldRoot);
    DrawNeighborhood(neighborhood, cubeModel, worldRoot, lighting);
    DrawTreeline(cylModel, coneModel, worldRoot, lighting);
    DrawInWorldMonitor(worldRoot, lighting, nullptr);

    SHADOW_RENDER = false;
    rlEnableBackfaceCulling();
    rlEnableDepthMask();

    /* Laser scanner pass */
    if (laserScan.active && laserScan.packageId >= 0 && laserScan.packageId < (int)packages.size())
    {
        DrawLaserScanOverlay(packages[laserScan.packageId],
                             laserScan.progress,
                             drone.getYawAngle(),
                             worldRoot,
                             assets.laserShader,
                             laserLocs);
    }

    // Show RED/GREEN package outlines only inside the downward pickup camera
    if (showPackageOutlines)
    {
        int highlightRedId = drone.isGrabbing() ? drone.getTargetPackageId() : drone.getDetectedPackageId();
        if (highlightRedId >= 0 && highlightRedId < (int)packages.size())
        {
            DrawPackageOutline(packages[highlightRedId], RED);
        }
        int heldId = drone.getHeldPackageId();
        if (heldId >= 0 && heldId < (int)packages.size())
        {
            DrawPackageOutline(packages[heldId], GREEN);
        }
    }

    // Optional debug wireframes for tarmac subdivisions and all collision boxes
    if (showColliders)
    {
        rlEnableWireMode();
        Matrix tarmacWireLocal = TRS({TARMAC_POS.x, 0.005f, TARMAC_POS.z}, Vector3UnitY, 0.0f, UNIT_VECTOR);
        DrawModelWithWorldMatrix(tarmacModel, ParentChild(worldRoot, tarmacWireLocal), lighting, LIME);
        rlDisableWireMode();

        for (const auto &c : frameColliders)
        {
            Color col = (c.type == ColliderType::Package) ? SKYBLUE
                      : (c.isDeliveryRoof ? YELLOW : RED);
            DrawOBBWireframe(c.obb, col);
        }
        DrawOBBWireframe(MakeDroneOuterOBB(drone.getPosition(), drone.getYawAngle()), LIME);
        for (const auto &p : MakeDronePackageOBBs(drone.getPosition(), drone.getYawAngle(), drone.getGrabberExtension()))
        {
            DrawOBBWireframe(p, MAGENTA);
        }
    }
}

// Draws the top-left orthographic pickup viewport with its status header and foldable controls drawer
void DrawOrthoViewportAndControls(const RenderTexture2D &orthoTarget,
                                  const Drone &drone,
                                  const LaserScanState &laserScan,
                                  bool showControls)
{
    const int margin  = 16;
    const int headerH = 28;
    const int viewW   = orthoTarget.texture.width;
    const int viewH   = orthoTarget.texture.height;
    const int panelX  = margin;
    const int headerY = margin;
    const int viewY   = headerY + headerH;

    const char *badgeText = nullptr;
    Color badgeColor = RAYWHITE;
    if (drone.isGrabbing())
    {
        badgeText = "GRABBING";
        badgeColor = ORANGE;
    }
    else if (laserScan.active)
    {
        badgeText = "SCANNING";
        badgeColor = RED;
    }
    else if (drone.getHeldPackageId() != -1)
    {
        badgeText = "SECURED";
        badgeColor = GREEN;
    }
    else if (drone.getDetectedPackageId() != -1)
    {
        badgeText = "DETECTED";
        badgeColor = RED;
    }

    // Viewport title bar
    DrawRectangle(panelX, headerY, viewW, headerH, Fade(BLACK, 0.90f));
    DrawText("PICKUP CAM (ORTHO)", panelX + 10, headerY + 6, 16, RAYWHITE);
    if (badgeText)
    {
        int bw = MeasureText(badgeText, 15);
        DrawText(badgeText, panelX + viewW - bw - 10, headerY + 7, 15, badgeColor);
    }

    // Rendered orthographic camera image (negative height flips it right-side up)
    Rectangle srcRect = {0.0f, 0.0f, (float)viewW, -(float)viewH};
    DrawTextureRec(orthoTarget.texture, srcRect, {(float)panelX, (float)viewY}, WHITE);

    // Center crosshair to help line up the drone over a package
    int cx = panelX + viewW / 2;
    int cy = viewY + viewH / 2;
    DrawLine(cx - 10, cy, cx + 10, cy, Fade(RAYWHITE, 0.55f));
    DrawLine(cx, cy - 10, cx, cy + 10, Fade(RAYWHITE, 0.55f));

    // Foldable controls panel attached below the viewport
    const int drawerY = viewY + viewH;
    int drawerH = 30;

    if (showControls)
    {
        const int pad = 12;
        const int lineH = 22;
        const int headSize = 16;
        const int textSize = 15;

        const char *lines[] = {
            "W/S/A/D : Move Horizontal",
            "R / F   : Ascend / Descend",
            "Q / E   : Yaw Left / Right",
            "Z / X   : Widen / Narrow Gripper",
            "L       : Laser Scan (RED Outline)",
            "G       : Auto-Grab (RED Outline)",
            "V       : Drop Package on Roof",
            "Space   : Rotors On / Off",
            "F1/Home : Reset Drone",
            "N / M   : Day-Night / Spotlight",
            "B       : Toggle OBB Wireframes"
        };
        const int lineCount = (int)(sizeof(lines) / sizeof(lines[0]));
        drawerH = pad * 2 + 24 + lineCount * lineH;

        DrawRectangle(panelX, drawerY, viewW, drawerH, Fade(BLACK, 0.85f));
        DrawText("CONTROLS  (Press 'H' to fold)", panelX + pad, drawerY + pad, headSize, YELLOW);

        int y = drawerY + pad + 26;
        for (int i = 0; i < lineCount; ++i)
        {
            DrawText(lines[i], panelX + pad + 6, y, textSize, LIGHTGRAY);
            y += lineH;
        }
    }
    else
    {
        DrawRectangle(panelX, drawerY, viewW, drawerH, Fade(BLACK, 0.85f));
        DrawText("Press 'H' to unfold controls", panelX + 12, drawerY + 7, 15, YELLOW);
    }

    // Outer border and section divider lines
    Color borderCol = badgeText ? badgeColor : RAYWHITE;
    DrawLine(panelX, viewY, panelX + viewW, viewY, RAYWHITE);
    DrawLine(panelX, drawerY, panelX + viewW, drawerY, RAYWHITE);
    DrawRectangleLinesEx({(float)panelX, (float)headerY, (float)viewW, (float)(headerH + viewH + drawerH)}, 2.0f, borderCol);
}

// Draws the bottom status prompt telling the user what pickup, scan, or drop action is ready
void DrawStatusBanner(const Drone &drone,
                      const LaserScanState &laserScan,
                      const std::vector<package> &packages,
                      const std::vector<Collider> &staticColliders)
{
    const char *statusText = nullptr;
    Color statusColor = RAYWHITE;

    if (drone.isGrabbing())
    {
        statusText = "AUTO-GRABBING PACKAGE...";
        statusColor = ORANGE;
    }
    else if (laserScan.active)
    {
        statusText = "SCANNING PACKAGE TOP...";
        statusColor = RED;
    }
    else if (drone.getHeldPackageId() != -1)
    {
        DropStatus ds = drone.getDropStatus(packages, staticColliders);
        if (ds == DropStatus::Ready)
        {
            statusText = "OVER DELIVERY ROOF - PRESS [V] TO DROP";
            statusColor = LIME;
        }
        else if (ds == DropStatus::TooLow)
        {
            statusText = "ASCEND SLIGHTLY ABOVE ROOF TO DROP [V]";
            statusColor = YELLOW;
        }
        else
        {
            statusText = "PACKAGE SECURED - FLY OVER A HOUSE ROOF";
            statusColor = GREEN;
        }
    }
    else if (drone.getDetectedPackageId() != -1)
    {
        statusText = "PACKAGE DETECTED - [L] LASER SCAN | [G] AUTO-GRAB";
        statusColor = RED;
    }

    if (!statusText) return;

    int fontSize = 20;
    int textW = MeasureText(statusText, fontSize);
    int boxW = textW + 30;
    int boxX = (SCREEN_WIDTH - boxW) / 2;
    int boxY = SCREEN_HEIGHT - 55;
    DrawRectangle(boxX, boxY, boxW, 38, Fade(BLACK, 0.8f));
    DrawRectangleLines(boxX, boxY, boxW, 38, statusColor);
    DrawText(statusText, boxX + 15, boxY + 9, fontSize, statusColor);
}

int main()
{
    InitWindow(SCREEN_WIDTH, SCREEN_HEIGHT, "CPS511 - Drone Simulator");
    SetTargetFPS(60);

    // Load shaders, models, textures, and cache shader uniform locations
    SceneAssets assets         = InitSceneAssets();
    LightingUniforms lightLocs = LoadLightingUniforms();
    LaserUniforms laserLocs    = LoadLaserUniforms(assets.laserShader);

    // Set up scene objects, cameras, and static collision volumes
    CameraManager thirdPersonCamera(THIRD_PERSON_OFFSET, THIRD_PERSON_TARGET, THIRD_PERSON_FOV, CAMERA_PERSPECTIVE);
    CameraManager orthoPickupCamera(ORTHO_CAM_OFFSET, ORTHO_CAM_TARGET, ORTHO_CAM_FOVY, CAMERA_ORTHOGRAPHIC);

    Drone drone(DRONE_SPAWN_POS);
    std::vector<package> packages          = CreateInitialPackages(assets.packageTextures);
    std::vector<Building> neighborhood     = CreateNeighborhood();
    std::vector<Collider> staticColliders  = BuildStaticColliders(neighborhood);

    Vector3 lightPos = {10.0f, 40.0f, 15.0f};
    LaserScanState laserScan;

    bool isNight       = false;
    bool spotlightOn   = false;
    bool showControls  = true;
    bool showColliders = false;

    while (!WindowShouldClose())
    {
        /* Input Toggles */
        if (IsKeyPressed(KEY_N)) isNight = !isNight;
        if (IsKeyPressed(KEY_M)) spotlightOn = !spotlightOn;
        if (IsKeyPressed(KEY_H)) showControls = !showControls;
        if (IsKeyPressed(KEY_B)) showColliders = !showColliders;

        Color skyColour = isNight ? DARKBLUE : SKYBLUE;

        /* Simulation & Camera Updates */
        std::vector<Collider> frameColliders = BuildFrameColliders(staticColliders, packages);
        drone.update(packages, frameColliders);

        float dt = std::min(GetFrameTime(), 0.05f);
        for (int i = 0; i < (int)packages.size(); ++i)
        {
            if (packages[i].isFalling())
                packages[i].updateFall(dt, frameColliders, i);
        }

        UpdateLaserScan(drone, laserScan);

        thirdPersonCamera.update(drone.getPosition(), drone.getYawAngle());
        orthoPickupCamera.update(drone.getPosition(), drone.getYawAngle());
        UpdateLightingUniforms(lightLocs, lightPos, drone, isNight, spotlightOn);

        /* Render Pass 1: Downward Orthographic Pickup Camera -> RenderTexture2D */
        Vector3 orthoCamPos = orthoPickupCamera.getCamera().position;
        SetShaderValue(lighting, lightLocs.viewPosLoc, &orthoCamPos, SHADER_UNIFORM_VEC3);

        BeginTextureMode(assets.orthoTarget);
            ClearBackground(skyColour);
            BeginMode3D(orthoPickupCamera.getCamera());
                DrawWorldScene(drone, packages, neighborhood, frameColliders,
                               laserScan, assets, lightLocs, laserLocs, lightPos,
                               nullptr, true, showColliders);
            EndMode3D();
        EndTextureMode();

        /* Render Pass 2: Main Third-Person View + HUD */
        Vector3 mainCamPos = thirdPersonCamera.getCamera().position;
        SetShaderValue(lighting, lightLocs.viewPosLoc, &mainCamPos, SHADER_UNIFORM_VEC3);

        BeginDrawing();
            ClearBackground(skyColour);
            BeginMode3D(thirdPersonCamera.getCamera());
                DrawWorldScene(drone, packages, neighborhood, frameColliders,
                               laserScan, assets, lightLocs, laserLocs, lightPos,
                               &assets.orthoTarget.texture, false, showColliders);
            EndMode3D();

            DrawOrthoViewportAndControls(assets.orthoTarget, drone, laserScan, showControls);
            DrawStatusBanner(drone, laserScan, packages, staticColliders);
        EndDrawing();
    }

    UnloadSceneAssets(assets);
    CloseWindow();
    return 0;
}