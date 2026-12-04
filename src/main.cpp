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

struct Building
{
    Vector3 position;
    Color color;
    float faceDirZ; // 1.0f means faces +Z (down), -1.0f means faces -Z (up)
};

struct LaserScanState
{
    bool active = false;
    int packageId = -1;
    double startTime = 0.0;
    float progress = 0.0f;
};

struct LaserUniforms
{
    int pkgCenterLoc = -1;
    int pkgHalfSizeLoc = -1;
    int pkgAxisXLoc = -1;
    int pkgAxisZLoc = -1;
    int scanProgressLoc = -1;
    int bandHalfWidthLoc = -1;
};

std::vector<Collider> BuildStaticColliders(const std::vector<Building> &buildings)
{
    std::vector<Collider> colliders;

    // 1. The 8 Houses (sides + flat delivery roofs at y = 5.0)
    for (const auto &b : buildings)
    {
        colliders.push_back({
            MakeOBBFromCenterSize({b.position.x, 2.5f, b.position.z}, {8.0f, 5.0f, 6.0f}),
            ColliderType::Building,
            true
        });
    }

    // 2. Package Yard Walls
    colliders.push_back({MakeOBBFromCenterSize({ -8.0f, 0.0f, -29.0f}, {26.2f, 1.5f,  0.2f}), ColliderType::Wall});
    colliders.push_back({MakeOBBFromCenterSize({-21.0f, 0.0f, -22.0f}, { 0.2f, 1.5f, 14.0f}), ColliderType::Wall});
    colliders.push_back({MakeOBBFromCenterSize({-13.1f, 0.0f, -15.0f}, {16.2f, 1.5f,  0.2f}), ColliderType::Wall});
    colliders.push_back({MakeOBBFromCenterSize({  4.9f, 0.0f, -17.0f}, { 0.2f, 1.5f,  4.0f}), ColliderType::Wall});

    // 3. Warehouse Body + Stepped Roof Tiers
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 1.5f, -24.0f}, {20.0f, 3.0f, 10.0f}), ColliderType::Warehouse});
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 3.1f, -24.0f}, {20.4f, 0.4f, 10.4f}), ColliderType::Warehouse});
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 3.5f, -24.0f}, {19.0f, 0.6f,  9.0f}), ColliderType::Warehouse});
    colliders.push_back({MakeOBBFromCenterSize({15.0f, 3.9f, -24.0f}, {17.0f, 0.4f,  7.0f}), ColliderType::Warehouse});

    // 4. Perimeter Treeline (matches DrawTreeline edges, leaving road gaps at z in [6, 18])
    colliders.push_back({MakeOBBFromCenterSize({  0.0f, 3.2f,  31.0f}, {64.0f, 6.4f,  2.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({  0.0f, 3.2f, -31.0f}, {64.0f, 6.4f,  2.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({-31.0f, 3.2f, -12.5f}, { 2.0f, 6.4f, 37.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({-31.0f, 3.2f,  24.5f}, { 2.0f, 6.4f, 13.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({ 31.0f, 3.2f, -12.5f}, { 2.0f, 6.4f, 37.0f}), ColliderType::Treeline});
    colliders.push_back({MakeOBBFromCenterSize({ 31.0f, 3.2f,  24.5f}, { 2.0f, 6.4f, 13.0f}), ColliderType::Treeline});

    return colliders;
}

// Reusable drawing function for both Model and Shadow passes
void DrawNeighborhood(const std::vector<Building> &buildings, Model &cube, const Matrix &worldRoot, Shader shader)
{
    // --- 1. Streets (T-Junction) ---
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.05f, 12.0f}, {0, 1, 0}, 0.0f, {64.0f, 0.1f, 10.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.05f, -4.0f}, {0, 1, 0}, 0.0f, {10.0f, 0.1f, 22.0f})), shader, DARKGRAY);

    // Dashed Centerlines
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

    // --- 2. The 8 Houses ---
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

    // --- 3. Package Yard ---
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({ -8.0f, 0, -29.0f}, {0, 1, 0}, 0.0f, {26.2f, 1.5f,  0.2f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({-21.0f, 0, -22.0f}, {0, 1, 0}, 0.0f, { 0.2f, 1.5f, 14.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({-13.1f, 0, -15.0f}, {0, 1, 0}, 0.0f, {16.2f, 1.5f,  0.2f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({  4.9f, 0, -17.0f}, {0, 1, 0}, 0.0f, { 0.2f, 1.5f,  4.0f})), shader, DARKGRAY);

    // --- 4. Warehouse ---
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({ 9.9f, 0.045f, -17.0f}, {0, 1, 0}, 0.0f, {10.2f, 0.1f,  4.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 1.5f,   -24.0f}, {0, 1, 0}, 0.0f, {20.0f, 3.0f, 10.0f})), shader, LIGHTGRAY);

    // Tier 1: The Eaves
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.1f, -24.0f}, {0, 1, 0}, 0.0f, {20.4f, 0.4f, 10.4f})), shader, DARKBLUE);
    // Tier 2: The Mid-Slope
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.5f, -24.0f}, {0, 1, 0}, 0.0f, {19.0f, 0.6f,  9.0f})), shader, DARKBLUE);
    // Tier 3: The Flat Top
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.9f, -24.0f}, {0, 1, 0}, 0.0f, {17.0f, 0.4f,  7.0f})), shader, DARKBLUE);

    // Large Garage Door & Windows
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({10.0f, 1.25f, -18.85f}, {0, 1, 0}, 0.0f, {6.0f, 2.5f, 0.2f})), shader, GRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({16.0f, 1.5f,  -18.85f}, {0, 1, 0}, 0.0f, {3.0f, 1.5f, 0.2f})), shader, SKYBLUE);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({21.0f, 1.5f,  -18.85f}, {0, 1, 0}, 0.0f, {3.0f, 1.5f, 0.2f})), shader, SKYBLUE);
}

// Dense, randomized treeline along the 64x64 perimeter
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

void DrawPackageOutline(const package &pkg, Color color)
{
    Vector3 baseHalf = Vector3Scale(pkg.getSize(), 0.5f);
    Matrix rot = pkg.getRotationMatrix();
    for (float pad : {0.02f, 0.035f})
    {
        DrawRotatedBoxWireframe(pkg.getPosition(), Vector3Add(baseHalf, {pad, pad, pad}), rot, color);
    }
}

// Renders the animated laser band across the detected package top using the GLSL fragment shader
void DrawLaserScanOverlay(const package &pkg,
                          float scanProgress,
                          float droneYawDeg,
                          const Matrix &worldRoot,
                          Shader laserShader,
                          const LaserUniforms &locs)
{
    Vector3 pkgPos  = pkg.getPosition();
    Vector3 pkgSize = pkg.getSize();

    // Package horizontal unit axes in world XZ
    float pkgRad = pkg.getYawAngle() * DEG2RAD;
    Vector2 pkgX = {cosf(pkgRad), -sinf(pkgRad)};
    Vector2 pkgZ = {sinf(pkgRad),  cosf(pkgRad)};

    // Ortho pickup camera screen-right vector: cross((0, -1, 0), (sin(yaw), 0, cos(yaw)))
    float droneRad = droneYawDeg * DEG2RAD;
    Vector2 camRight = {-cosf(droneRad), sinf(droneRad)};

    // Choose whichever package axis aligns closest to screen-right so scan always runs left-to-right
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

    // Slight +Y lift avoids Z-fighting against the lit package top drawn in the model pass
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

// Shared 3D scene pass used by both the orthographic inset camera and the main perspective camera
void DrawWorldScene(Drone &drone,
                    const std::vector<package> &packages,
                    const std::vector<Building> &neighborhood,
                    const std::vector<Collider> &frameColliders,
                    const LaserScanState &laserScan,
                    Shader laserShader,
                    const LaserUniforms &laserLocs,
                    const Vector3 &lightPos,
                    int lightPosShadowLoc,
                    const Texture2D &tarmacTex,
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
    DrawModelWithWorldMatrix(tarmacModel, ParentChild(worldRoot, tarmacLocal), lighting, WHITE, &tarmacTex);

    /* Shadow pass */
    SetShaderValue(shadows, lightPosShadowLoc, &lightPos, SHADER_UNIFORM_VEC3);

    SHADOW_RENDER = true;
    rlDisableDepthMask();
    rlDisableBackfaceCulling();

    drone.Draw();
    for (const auto &pkg : packages) pkg.Draw(worldRoot);
    DrawNeighborhood(neighborhood, cubeModel, worldRoot, lighting);
    DrawTreeline(cylModel, coneModel, worldRoot, lighting);

    SHADOW_RENDER = false;
    rlEnableBackfaceCulling();
    rlEnableDepthMask();

    /* Laser scanner overlay pass (active only while detected package remains valid) */
    if (laserScan.active && laserScan.packageId >= 0 && laserScan.packageId < (int)packages.size())
    {
        DrawLaserScanOverlay(packages[laserScan.packageId],
                             laserScan.progress,
                             drone.getYawAngle(),
                             worldRoot,
                             laserShader,
                             laserLocs);
    }

    // RED/GREEN package outlines render only in the orthographic pickup camera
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

// Unified top-left panel: orthographic pickup camera viewport + collapsible controls drawer beneath it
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

    // Determine pickup indicator badge for the viewport header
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

    // 1. Header bar
    DrawRectangle(panelX, headerY, viewW, headerH, Fade(BLACK, 0.90f));
    DrawText("PICKUP CAM (ORTHO)", panelX + 10, headerY + 6, 16, RAYWHITE);
    if (badgeText)
    {
        int bw = MeasureText(badgeText, 15);
        DrawText(badgeText, panelX + viewW - bw - 10, headerY + 7, 15, badgeColor);
    }

    // 2. Orthographic camera feed (negative source height flips OpenGL framebuffer Y)
    Rectangle srcRect = {0.0f, 0.0f, (float)viewW, -(float)viewH};
    DrawTextureRec(orthoTarget.texture, srcRect, {(float)panelX, (float)viewY}, WHITE);

    // Subtle center crosshair to assist horizontal alignment over packages
    int cx = panelX + viewW / 2;
    int cy = viewY + viewH / 2;
    DrawLine(cx - 10, cy, cx + 10, cy, Fade(RAYWHITE, 0.55f));
    DrawLine(cx, cy - 10, cx, cy + 10, Fade(RAYWHITE, 0.55f));

    // 3. Collapsible controls drawer docked directly under the viewport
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

    // 4. Unified outer border + internal dividers
    Color borderCol = badgeText ? badgeColor : RAYWHITE;
    DrawLine(panelX, viewY, panelX + viewW, viewY, RAYWHITE);
    DrawLine(panelX, drawerY, panelX + viewW, drawerY, RAYWHITE);
    DrawRectangleLinesEx({(float)panelX, (float)headerY, (float)viewW, (float)(headerH + viewH + drawerH)}, 2.0f, borderCol);
}

int main()
{
    InitWindow(SCREEN_WIDTH, SCREEN_HEIGHT, "CPS511 - Drone Simulator");
    SetTargetFPS(60);

    lighting = LoadShaderFromMemory(lightingVs, lightingFs);
    shadows  = LoadShaderFromMemory(shadowVs, shadowFs);
    Shader laserShader = LoadShaderFromMemory(lightingVs, laserFs);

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
    packageModel.materials[0].shader = lighting;

    CreateDroneChassisMeshes(droneBodyBaseModel, droneTopFaceModel, droneRearFaceModel);

    Texture2D tarmacTex = CreateTarmacTexture();
    droneTopDecalTex    = CreateDroneTopDecalTexture();
    droneRearDecalTex   = CreateDroneRearDecalTexture();

    std::vector<Texture2D> packageTextures = {
        CreatePackageTexture("R1", (Color){188, 146, 102, 255}, (Color){215, 190, 130, 255}),
        CreatePackageTexture("G2", (Color){196, 152, 106, 255}, (Color){210, 120,  60, 255}),
        CreatePackageTexture("B1",   (Color){178, 138,  96, 255}, (Color){195, 175, 125, 255}),
        CreatePackageTexture("Y1",   (Color){192, 154, 104, 255}, (Color){185, 140,  70, 255}),
        CreatePackageTexture("Y2",  (Color){176, 132,  92, 255}, (Color){165,  70,  60, 255}),
        CreatePackageTexture("G2",  (Color){168, 126,  88, 255}, (Color){130,  95,  60, 255})
    };

    // Offscreen render target for the on-drone orthographic camera
    RenderTexture2D orthoTarget = LoadRenderTexture(ORTHO_VIEW_SIZE, ORTHO_VIEW_SIZE);

    // ---- Lighting uniforms ----
    Vector3 lightPos = {10.0f, 40.0f, 15.0f};

    int lightPosLoc    = GetShaderLocation(lighting, "lightPos");
    int viewPosLoc     = GetShaderLocation(lighting, "viewPos");
    int ambientLoc     = GetShaderLocation(lighting, "ambientStrength");
    int specularLoc    = GetShaderLocation(lighting, "specularStrength");
    int shininessLoc   = GetShaderLocation(lighting, "shininess");
    int lightColourLoc = GetShaderLocation(lighting, "lightColor");

    int spotPosLoc   = GetShaderLocation(lighting, "spotLightPos");
    int spotDirLoc   = GetShaderLocation(lighting, "spotLightDir");
    int spotColorLoc = GetShaderLocation(lighting, "spotLightColor");
    int spotInnerLoc = GetShaderLocation(lighting, "spotLightInnerCutOff");
    int spotOuterLoc = GetShaderLocation(lighting, "spotLightOuterCutOff");

    int lightPosShadowLoc = GetShaderLocation(shadows, "lightPos");

    // ---- Laser shader uniforms ----
    LaserUniforms laserLocs;
    laserLocs.pkgCenterLoc     = GetShaderLocation(laserShader, "pkgCenter");
    laserLocs.pkgHalfSizeLoc   = GetShaderLocation(laserShader, "pkgHalfSize");
    laserLocs.pkgAxisXLoc      = GetShaderLocation(laserShader, "pkgAxisX");
    laserLocs.pkgAxisZLoc      = GetShaderLocation(laserShader, "pkgAxisZ");
    laserLocs.scanProgressLoc  = GetShaderLocation(laserShader, "scanProgress");
    laserLocs.bandHalfWidthLoc = GetShaderLocation(laserShader, "bandHalfWidth");

    LaserScanState laserScan;

    bool isNight = false;
    bool spotlightOn = false;
    bool showControls = true;
    bool showColliders = false;

    float ambientIntensity = AMBIENT_STRENGTH;
    Color skyColour = SKYBLUE;
    Vector3 currentLightColour = LIGHT_COLOUR_DAY;

    // Main third-person chase camera + always-active on-drone orthographic pickup camera
    CameraManager thirdPersonCamera(THIRD_PERSON_OFFSET, THIRD_PERSON_TARGET, THIRD_PERSON_FOV, CAMERA_PERSPECTIVE);
    CameraManager orthoPickupCamera(ORTHO_CAM_OFFSET, ORTHO_CAM_TARGET, ORTHO_CAM_FOVY, CAMERA_ORTHOGRAPHIC);

    // Initialize drone on the tarmac beside the packages
    Drone drone(DRONE_SPAWN_POS);

    std::vector<package> packages = {
        // Back row (Z = -24.5)
        package({-16.0f, 0.30f, -24.5f}, {0.80f, 0.60f, 0.80f}, packageTextures[0], 30.0f),
        package({ -9.5f, 0.40f, -24.5f}, {1.20f, 0.80f, 0.70f}, packageTextures[1], 170.0f),
        package({ -3.0f, 0.25f, -24.5f}, {0.70f, 0.50f, 1.10f}, packageTextures[2], 0.0f),

        // Front row (Z = -19.5)
        package({-16.0f, 0.35f, -19.5f}, {1.00f, 0.70f, 1.00f}, packageTextures[3], 45.0f),
        package({ -9.5f, 0.45f, -19.5f}, {1.40f, 0.90f, 0.80f}, packageTextures[4], 120.0f),
        package({ -3.0f, 0.28f, -19.5f}, {0.90f, 0.56f, 1.20f}, packageTextures[5], 143.0f)
    };

    std::vector<Building> neighborhood = {
        // Left Side of T-Junction (X < 0)
        {{-12.0f, 0.0f, 22.0f}, MAROON,    -1.0f},
        {{-24.0f, 0.0f, 22.0f}, DARKBLUE,  -1.0f},
        {{-12.0f, 0.0f,  2.0f}, DARKGREEN,  1.0f},
        {{-24.0f, 0.0f,  2.0f}, ORANGE,     1.0f},

        // Right Side of T-Junction (X > 0)
        {{ 12.0f, 0.0f, 22.0f}, ORANGE,    -1.0f},
        {{ 24.0f, 0.0f, 22.0f}, DARKGREEN, -1.0f},
        {{ 12.0f, 0.0f,  2.0f}, DARKBLUE,   1.0f},
        {{ 24.0f, 0.0f,  2.0f}, MAROON,     1.0f}
    };

    std::vector<Collider> staticColliders = BuildStaticColliders(neighborhood);

    while (!WindowShouldClose())
    {
        /* Update Variables */
        if (IsKeyPressed(KEY_N)) isNight = !isNight;
        if (IsKeyPressed(KEY_M)) spotlightOn = !spotlightOn;
        if (IsKeyPressed(KEY_H)) showControls = !showControls;
        if (IsKeyPressed(KEY_B)) showColliders = !showColliders;

        ambientIntensity   = isNight ? (AMBIENT_STRENGTH * 0.2f) : AMBIENT_STRENGTH;
        skyColour          = isNight ? DARKBLUE : SKYBLUE;
        activeShadowColour = isNight ? NIGHT_SHADOW : DAY_SHADOW;
        currentLightColour = isNight ? LIGHT_COLOUR_NIGHT : LIGHT_COLOUR_DAY;

        std::vector<Collider> frameColliders = staticColliders;
        for (int i = 0; i < (int)packages.size(); ++i)
        {
            if (packages[i].isAttached()) continue;
            frameColliders.push_back({packages[i].getOBB(), ColliderType::Package, false, i});
        }

        drone.update(packages, frameColliders);

        float dt = std::min(GetFrameTime(), 0.05f);
        for (int i = 0; i < (int)packages.size(); ++i)
        {
            if (packages[i].isFalling())
                packages[i].updateFall(dt, frameColliders, i);
        }

        // Update laser scan state: trigger on L when a package is detected, cancel if state breaks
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

        // Update both cameras from the drone's current position and yaw
        Vector3 dronePos = drone.getPosition();
        float droneYaw = drone.getYawAngle();
        thirdPersonCamera.update(dronePos, droneYaw);
        orthoPickupCamera.update(dronePos, droneYaw);

        // Update shared lighting uniforms
        SetShaderValue(lighting, lightPosLoc, &lightPos, SHADER_UNIFORM_VEC3);
        SetShaderValue(lighting, ambientLoc, &ambientIntensity, SHADER_UNIFORM_FLOAT);
        SetShaderValue(lighting, specularLoc, &SPECULAR_STRENGTH, SHADER_UNIFORM_FLOAT);
        SetShaderValue(lighting, shininessLoc, &SHININESS, SHADER_UNIFORM_FLOAT);
        SetShaderValue(lighting, lightColourLoc, &currentLightColour, SHADER_UNIFORM_VEC3);

        SetShaderValue(lighting, spotInnerLoc, &SPOTLIGHT_INNER_CUTOFF, SHADER_UNIFORM_FLOAT);
        SetShaderValue(lighting, spotOuterLoc, &SPOTLIGHT_OUTER_CUTOFF, SHADER_UNIFORM_FLOAT);

        Matrix tiltMatrix  = MatrixRotate(Vector3UnitX, 20.0f * DEG2RAD);
        Matrix yawMatrix   = MatrixRotate(Vector3UnitY, droneYaw * DEG2RAD);
        Matrix pitchMatrix = MatrixRotate(Vector3UnitX, drone.getPitchAngle() * DEG2RAD);
        Matrix rollMatrix  = MatrixRotate(Vector3UnitZ, drone.getRollAngle() * DEG2RAD);

        Matrix transform = MatrixMultiply(tiltMatrix, rollMatrix);
        transform = MatrixMultiply(transform, pitchMatrix);
        transform = MatrixMultiply(transform, yawMatrix);
        Vector3 droneForward = Vector3Transform(Vector3UnitZ, transform);

        if (!spotlightOn)
        {
            Vector3 black = {0.0f, 0.0f, 0.0f};
            SetShaderValue(lighting, spotColorLoc, &black, SHADER_UNIFORM_VEC3);
        }
        else
        {
            SetShaderValue(lighting, spotColorLoc, &SPOTLIGHT_COLOUR, SHADER_UNIFORM_VEC3);
        }

        SetShaderValue(lighting, spotPosLoc, &dronePos, SHADER_UNIFORM_VEC3);
        SetShaderValue(lighting, spotDirLoc, &droneForward, SHADER_UNIFORM_VEC3);

        /* Render Pass 1: On-Drone Orthographic Camera -> RenderTexture2D (with RED/GREEN outlines) */
        Vector3 orthoCamPos = orthoPickupCamera.getCamera().position;
        SetShaderValue(lighting, viewPosLoc, &orthoCamPos, SHADER_UNIFORM_VEC3);

        BeginTextureMode(orthoTarget);
            ClearBackground(skyColour);
            BeginMode3D(orthoPickupCamera.getCamera());
                DrawWorldScene(drone, packages, neighborhood, frameColliders,
                               laserScan, laserShader, laserLocs,
                               lightPos, lightPosShadowLoc, tarmacTex,
                               true, showColliders);
            EndMode3D();
        EndTextureMode();

        /* Render Pass 2: Main Window Third-Person View (no package outlines) */
        Vector3 mainCamPos = thirdPersonCamera.getCamera().position;
        SetShaderValue(lighting, viewPosLoc, &mainCamPos, SHADER_UNIFORM_VEC3);

        BeginDrawing();
            ClearBackground(skyColour);
            BeginMode3D(thirdPersonCamera.getCamera());
                DrawWorldScene(drone, packages, neighborhood, frameColliders,
                               laserScan, laserShader, laserLocs,
                               lightPos, lightPosShadowLoc, tarmacTex,
                               false, showColliders);
            EndMode3D();

            /* HUD: Ortho Inset Viewport + Folded Controls Drawer */
            DrawOrthoViewportAndControls(orthoTarget, drone, laserScan, showControls);

            /* Bottom Status Banner */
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

            if (statusText)
            {
                int fontSize = 20;
                int textW = MeasureText(statusText, fontSize);
                int boxW = textW + 30;
                int boxX = (SCREEN_WIDTH - boxW) / 2;
                int boxY = SCREEN_HEIGHT - 55;
                DrawRectangle(boxX, boxY, boxW, 38, Fade(BLACK, 0.8f));
                DrawRectangleLines(boxX, boxY, boxW, 38, statusColor);
                DrawText(statusText, boxX + 15, boxY + 9, fontSize, statusColor);
            }
        EndDrawing();
    }

    UnloadTexture(tarmacTex);
    UnloadTexture(droneTopDecalTex);
    UnloadTexture(droneRearDecalTex);
    for (auto &tex : packageTextures) UnloadTexture(tex);

    UnloadModel(packageModel);
    UnloadModel(droneBodyBaseModel);
    UnloadModel(droneTopFaceModel);
    UnloadModel(droneRearFaceModel);

    UnloadRenderTexture(orthoTarget);
    UnloadModel(cubeModel);
    UnloadModel(cylModel);
    UnloadModel(coneModel);
    UnloadModel(planeModel);
    UnloadModel(tarmacModel);
    UnloadShader(lighting);
    UnloadShader(shadows);
    UnloadShader(laserShader);

    CloseWindow();
    return 0;
}