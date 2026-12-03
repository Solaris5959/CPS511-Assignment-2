#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <vector>

#include "drone.h"
#include "tarmac.h"
#include "collision.h"
#include "camera_manager.h"
#include "config.h"
#include "renderer.h"
#include "package.h"

using namespace Config;

Shader lighting;
Shader shadows;
Model cubeModel;
Model cylModel;
Model coneModel;
Model planeModel;
Model tarmacModel;

struct Building {
    Vector3 position;
    Color color;
    float faceDirZ; // 1.0f means faces +Z (down), -1.0f means faces -Z (up)
};

std::vector<Collider> BuildStaticColliders(const std::vector<Building> &buildings)
{
    std::vector<Collider> colliders;

    // 1. The 8 Houses (sides + flat delivery roofs at y = 5.0)
    for (const auto &b : buildings)
    {
        colliders.push_back({
            MakeBoxFromCenterSize({b.position.x, 2.5f, b.position.z}, {8.0f, 5.0f, 6.0f}),
            ColliderType::Building,
            true // isDeliveryRoof
        });
    }

    // 2. Package Yard Walls
    colliders.push_back({ MakeBoxFromCenterSize({-8.0f,  0.0f, -29.0f}, {26.2f, 1.5f,  0.2f}), ColliderType::Wall });
    colliders.push_back({ MakeBoxFromCenterSize({-21.0f, 0.0f, -22.0f}, { 0.2f, 1.5f, 14.0f}), ColliderType::Wall });
    colliders.push_back({ MakeBoxFromCenterSize({-13.1f, 0.0f, -15.0f}, {16.2f, 1.5f,  0.2f}), ColliderType::Wall });
    colliders.push_back({ MakeBoxFromCenterSize({  4.9f, 0.0f, -17.0f}, { 0.2f, 1.5f,  4.0f}), ColliderType::Wall });

    // 3. Warehouse Body + Stepped Roof Tiers
    colliders.push_back({ MakeBoxFromCenterSize({15.0f, 1.5f, -24.0f}, {20.0f, 3.0f, 10.0f}), ColliderType::Warehouse });
    colliders.push_back({ MakeBoxFromCenterSize({15.0f, 3.1f, -24.0f}, {20.4f, 0.4f, 10.4f}), ColliderType::Warehouse });
    colliders.push_back({ MakeBoxFromCenterSize({15.0f, 3.5f, -24.0f}, {19.0f, 0.6f,  9.0f}), ColliderType::Warehouse });
    colliders.push_back({ MakeBoxFromCenterSize({15.0f, 3.9f, -24.0f}, {17.0f, 0.4f,  7.0f}), ColliderType::Warehouse });

    // 4. Perimeter Treeline (matches DrawTreeline edges, leaving road gaps at z in [6, 18])
    colliders.push_back({ MakeBoxFromCenterSize({  0.0f, 3.2f,  31.0f}, {64.0f, 6.4f,  2.0f}), ColliderType::Treeline });
    colliders.push_back({ MakeBoxFromCenterSize({  0.0f, 3.2f, -31.0f}, {64.0f, 6.4f,  2.0f}), ColliderType::Treeline });
    colliders.push_back({ MakeBoxFromCenterSize({-31.0f, 3.2f, -12.5f}, { 2.0f, 6.4f, 37.0f}), ColliderType::Treeline });
    colliders.push_back({ MakeBoxFromCenterSize({-31.0f, 3.2f,  24.5f}, { 2.0f, 6.4f, 13.0f}), ColliderType::Treeline });
    colliders.push_back({ MakeBoxFromCenterSize({ 31.0f, 3.2f, -12.5f}, { 2.0f, 6.4f, 37.0f}), ColliderType::Treeline });
    colliders.push_back({ MakeBoxFromCenterSize({ 31.0f, 3.2f,  24.5f}, { 2.0f, 6.4f, 13.0f}), ColliderType::Treeline });

    return colliders;
}

// Reusable drawing function for both Model and Shadow passes
void DrawNeighborhood(const std::vector<Building>& buildings, Model& cube, const Matrix& worldRoot, Shader shader)
{
    // --- 1. Streets (T-Junction) ---
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.05f, 12.0f}, {0, 1, 0}, 0.0f, {64.0f, 0.1f, 10.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.05f, -4.0f}, {0, 1, 0}, 0.0f, {10.0f, 0.1f, 22.0f})), shader, DARKGRAY);
    
    // Dashed Centerlines
    for (float x = -30.0f; x <= 30.0f; x += 4.0f) {
        if (fabs(x) > 4.0f) {
            DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({x, 0.06f, 12.0f}, {0, 1, 0}, 0.0f, {2.0f, 0.12f, 0.4f})), shader, YELLOW);
        }
    }
    
    for (float z = -13.0f; z <= 6.0f; z += 4.0f) {
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({0.0f, 0.06f, z}, {0, 1, 0}, 0.0f, {0.4f, 0.12f, 2.0f})), shader, YELLOW);
    }

    // --- 2. The 8 Houses ---
    for (const auto& b : buildings)
    {
        Vector3 bodyPos = { b.position.x, 2.5f, b.position.z };
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(bodyPos, {0, 1, 0}, 0.0f, {8.0f, 5.0f, 6.0f})), shader, b.color);
        
        Vector3 doorPos = { b.position.x, 1.1f, b.position.z + (3.05f * b.faceDirZ) };
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(doorPos, {0, 1, 0}, 0.0f, {1.5f, 2.2f, 0.2f})), shader, DARKBROWN);

        Vector3 win1Pos = { b.position.x - 2.5f, 3.2f, b.position.z + (3.05f * b.faceDirZ) };
        Vector3 win2Pos = { b.position.x + 2.5f, 3.2f, b.position.z + (3.05f * b.faceDirZ) };
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(win1Pos, {0, 1, 0}, 0.0f, {1.5f, 1.5f, 0.2f})), shader, SKYBLUE);
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(win2Pos, {0, 1, 0}, 0.0f, {1.5f, 1.5f, 0.2f})), shader, SKYBLUE);

        Vector3 padPos = { b.position.x, 0.055f, b.position.z + (4.0f * b.faceDirZ) };
        DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS(padPos, {0, 1, 0}, 0.0f, {6.0f, 0.1f, 2.2f})), shader, LIGHTGRAY);
    }

    // --- 3. Package Yard ---
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({-8.0f,  0, -29.0f}, {0, 1, 0}, 0.0f, {26.2f, 1.5f,  0.2f})), shader, DARKGRAY); 
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({-21.0f, 0, -22.0f}, {0, 1, 0}, 0.0f, { 0.2f, 1.5f, 14.0f})), shader, DARKGRAY); 
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({-13.1f, 0, -15.0f}, {0, 1, 0}, 0.0f, {16.2f, 1.5f,  0.2f})), shader, DARKGRAY); 
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({ 4.9f,  0, -17.0f}, {0, 1, 0}, 0.0f, { 0.2f, 1.5f,  4.0f})), shader, DARKGRAY);

    // --- 4. Warehouse ---
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({ 9.9f, 0.045f, -17.0f}, {0, 1, 0}, 0.0f, {10.2f, 0.1f, 4.0f})), shader, DARKGRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 1.5f, -24.0f}, {0, 1, 0}, 0.0f, {20.0f, 3.0f, 10.0f})), shader, LIGHTGRAY);

    // Tier 1: The Eaves (slightly wider/deeper than the building, sitting right on top)
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.1f, -24.0f}, {0, 1, 0}, 0.0f, {20.4f, 0.4f, 10.4f})), shader, DARKBLUE);
    // Tier 2: The Mid-Slope
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.5f, -24.0f}, {0, 1, 0}, 0.0f, {19.0f, 0.6f,  9.0f})), shader, DARKBLUE);
    // Tier 3: The Flat Top
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({15.0f, 3.9f, -24.0f}, {0, 1, 0}, 0.0f, {17.0f, 0.4f,  7.0f})), shader, DARKBLUE);

    // Large Garage Door & Windows
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({10.0f, 1.25f, -18.85f}, {0, 1, 0}, 0.0f, {6.0f, 2.5f, 0.2f})), shader, GRAY);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({16.0f, 1.5f, -18.85f}, {0, 1, 0}, 0.0f, {3.0f, 1.5f, 0.2f})), shader, SKYBLUE);
    DrawModelWithWorldMatrix(cube, ParentChild(worldRoot, TRS({21.0f, 1.5f, -18.85f}, {0, 1, 0}, 0.0f, {3.0f, 1.5f, 0.2f})), shader, SKYBLUE);
}

// Dense, randomized treeline along the 64x64 perimeter
void DrawTreeline(Model& cyl, Model& cone, const Matrix& worldRoot, Shader shader) 
{
    auto DrawTree = [&](float x, float z) {
        // Size ranges [0.85, 1.15], height ranges [0.9, 1.3]
        float sizeMod = 0.85f + 0.3f * fabs(sin(x * 9.1f + z * 13.7f)); 
        float heightMod = 0.9f + 0.4f * fabs(cos(x * 7.3f - z * 11.2f));
        
        float trunkHeight = 2.0f * heightMod;
        float leafHeight = 3.0f * heightMod;

        Matrix trunkLocal = TRS({x, 0.0f, z}, {0,1,0}, 0.0f, {0.3f * sizeMod, trunkHeight, 0.3f * sizeMod});
        DrawModelWithWorldMatrix(cyl, ParentChild(worldRoot, trunkLocal), shader, DARKBROWN);
        
        Matrix leafLocal = TRS({x, trunkHeight - 0.2f, z}, {0,1,0}, 0.0f, {1.6f * sizeMod, leafHeight, 1.6f * sizeMod});
        DrawModelWithWorldMatrix(cone, ParentChild(worldRoot, leafLocal), shader, DARKGREEN);
    };

    for (float i = -31.0f; i <= 31.0f; i += 2.5f) {
        DrawTree(i, 31.0f);   // Top edge
        DrawTree(i, -31.0f);  // Bottom edge
        if (i < 6.0f || i > 18.0f) {
            DrawTree(-31.0f, i); // Left edge
            DrawTree( 31.0f, i); // Right edge
        }
    }
}

// Drawing on screen controls scaling with screen size
void DrawControls(bool show)
{
    float scale = (float)SCREEN_HEIGHT / 1080.0f;
    if (scale < 1.0f)
        scale = 1.0f;

    // Dynamically scaled UI elements
    int headingSize = (int)(24 * scale);
    int textSize = (int)(18 * scale);
    int lineSpacing = (int)(26 * scale);
    int sectionSpacing = (int)(36 * scale);
    int padding = (int)(20 * scale);
    int margin = (int)(15 * scale);

    // Controls window, ripped from readme. Size scales on window size.
    if (show)
    {
        // Proportional dimensions with a scaled minimum width
        int minWidth = (int)(350 * scale);
        int panelWidth = (SCREEN_WIDTH * 0.25f > minWidth) ? (int)(SCREEN_WIDTH * 0.25f) : minWidth;
        int panelHeight = (int)(SCREEN_HEIGHT * 0.85f);

        // Higher Contrast Background: Dark gray/black with high opacity
        DrawRectangle(margin, margin, panelWidth, panelHeight, Fade(BLACK, 0.85f));
        DrawRectangleLines(margin, margin, panelWidth, panelHeight, RAYWHITE);

        int startX = margin + padding;
        int currentY = margin + padding;

        // Title
        DrawText("DRONE CONTROLS\n(Press 'H' to hide)", startX, currentY, headingSize, YELLOW);
        currentY += sectionSpacing + lineSpacing;

        // Movement
        DrawText("Movement", startX, currentY, headingSize, RAYWHITE);
        currentY += (headingSize + 5);
        DrawText("- W: Move Drone Forward", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- S: Move Drone Backward", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- A: Move Drone Left", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- D: Move Drone Right", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- R: Move Drone Up", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- F: Move Drone Down", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += sectionSpacing;

        // Rotation
        DrawText("Rotation", startX, currentY, headingSize, RAYWHITE);
        currentY += (headingSize + 5);
        DrawText("- Q: Yaw Drone Left", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- E: Yaw Drone Right", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += sectionSpacing;

        // Camera
        DrawText("Camera", startX, currentY, headingSize, RAYWHITE);
        currentY += (headingSize + 5);
        DrawText("- C: Switch to First Person", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- V: Switch to Third Person", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += sectionSpacing;

        // Environment & Toggles
        DrawText("Environment & Toggles", startX, currentY, headingSize, RAYWHITE);
        currentY += (headingSize + 5);
        DrawText("- Z: Switch Day/Night", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- X: Toggle Spotlight", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- Spacebar: Turn Drone On/Off", startX + padding, currentY, textSize, LIGHTGRAY);
        currentY += lineSpacing;
        DrawText("- Home: Reset Position", startX + padding, currentY, textSize, LIGHTGRAY);
    }
    else
    {
        // Show a scaled hint when hidden
        int hintWidth = (int)(260 * scale);
        int hintHeight = (int)(40 * scale);
        DrawRectangle(margin, margin, hintWidth, hintHeight, Fade(BLACK, 0.85f));
        DrawRectangleLines(margin, margin, hintWidth, hintHeight, RAYWHITE);
        DrawText("Press 'H' to show controls", margin + (int)(15 * scale), margin + (int)(12 * scale), textSize, YELLOW);
    }
}

int main()
{
    // Initialization
    InitWindow(SCREEN_WIDTH, SCREEN_HEIGHT, "CPS511 - Drone Simulator");
    SetTargetFPS(60);

    lighting = LoadShaderFromMemory(lightingVs, lightingFs);    // Initialize lighting shader

    cubeModel = LoadModelFromMesh(GenMeshCube(1.0f, 1.0f, 1.0f));       // Init primitive cube mesh
    cylModel = LoadModelFromMesh(GenMeshCylinder(1.0f, 1.0f, 24));      // Init primitive cylinder mesh
    coneModel = LoadModelFromMesh(GenMeshCone(1.0f, 1.0f, 20));         // Init primitive cone mesh
    planeModel = LoadModelFromMesh(GenMeshPlane(64.0f, 64.0f, 16, 16)); // Init primitive plane mesh

    Mesh tarmacMesh = CreateTarmacMesh(
        TARMAC_WIDTH, TARMAC_DEPTH,
        TARMAC_COLS, TARMAC_ROWS,
        TARMAC_TILE_U, TARMAC_TILE_V
    );

    tarmacModel = LoadModelFromMesh(tarmacMesh);

    // Render meshes with lighting shader
    cubeModel.materials[0].shader = lighting; 
    cylModel.materials[0].shader = lighting;  
    coneModel.materials[0].shader = lighting; 
    planeModel.materials[0].shader = lighting;
    tarmacModel.materials[0].shader = lighting;

    shadows = LoadShaderFromMemory(shadowVs, shadowFs); // Initialize shadow shader

    // ---- Lighting uniforms ----
    Vector3 lightPos = {10.0f, 40.0f, 15.0f};   // Point Light

    int lightPosLoc = GetShaderLocation(lighting, "lightPos");          // Pass point light position to lighting shader
    int viewPosLoc = GetShaderLocation(lighting, "viewPos");            // Pass viewing position to lighting shader
    int ambientLoc = GetShaderLocation(lighting, "ambientStrength");    // Pass baseline ambient lighting to lighting shader
    int specularLoc = GetShaderLocation(lighting, "specularStrength");  // Pass strength of specular highlights to lighting shader
    int shininessLoc = GetShaderLocation(lighting, "shininess");        // Pass baseline material shininess to lighting shader
    int lightColourLoc = GetShaderLocation(lighting, "lightColor");     // Pass colour of sunlight to lighting shader

    int spotPosLoc = GetShaderLocation(lighting, "spotLightPos");       // Pass spotlight position in global coords to lighting shader
    int spotDirLoc = GetShaderLocation(lighting, "spotLightDir");       // Pass spotlight direction in global coords to lighting shader
    int spotColorLoc = GetShaderLocation(lighting, "spotLightColor");   // Pass spotlight colour to lighting shader
    int spotInnerLoc = GetShaderLocation(lighting, "spotLightInnerCutOff"); // Pass inner spotlight cosine threshold to lighting shader
    int spotOuterLoc = GetShaderLocation(lighting, "spotLightOuterCutOff"); // Pass outer spotlight cosine threshold to lighting shader

    int lightPosShadowLoc = GetShaderLocation(shadows, "lightPos");     // Pass global sunlight vector to shadow shader

    int debugUVLoc = GetShaderLocation(lighting, "debugUV");

    bool isNight = false;       // Flag for nighttime scene
    bool spotlightOn = false;   // Flag for spotlight
    bool showControls = true;   // Flag for controls overlay
    bool showColliders = false;

    // Set scene defaults
    float ambientIntensity = AMBIENT_STRENGTH;
    Color skyColour = SKYBLUE;
    Vector3 currentLightColour = LIGHT_COLOUR_DAY;

    // Initialize Cameras, set active to third person
    CameraManager thirdPersonCamera(THIRD_PERSON_OFFSET, THIRD_PERSON_TARGET, THIRD_PERSON_FOV, CAMERA_PERSPECTIVE);
    CameraManager firstPersonCamera(FIRST_PERSON_OFFSET, FIRST_PERSON_TARGET, FIRST_PERSON_WIDTH, CAMERA_ORTHOGRAPHIC);
    CameraManager *camera = &thirdPersonCamera;

    // Initialize drone at world origin
    Drone drone(DRONE_SPAWN_POS);

    std::vector<package> packages = {
        // Back row (Z = -24.5)
        package({-16.0f, 0.30f, -24.5f}, {0.80f, 0.60f, 0.80f}, BROWN),
        package({ -9.5f, 0.40f, -24.5f}, {1.20f, 0.80f, 0.70f}, ORANGE),
        package({ -3.0f, 0.25f, -24.5f}, {0.70f, 0.50f, 1.10f}, BEIGE),

        // Front row (Z = -19.5)
        package({-16.0f, 0.35f, -19.5f}, {1.00f, 0.70f, 1.00f}, GOLD),
        package({ -9.5f, 0.45f, -19.5f}, {1.40f, 0.90f, 0.80f}, MAROON),
        package({ -3.0f, 0.28f, -19.5f}, {0.90f, 0.56f, 1.20f}, DARKBROWN)
    };
    int heldPackageId = -1;

    // Define the 8-house neighborhood layout (Scaled for 64x64 grid)
    std::vector<Building> neighborhood = {
        // Left Side of T-Junction (X < 0)
        {{-12.0f, 0.0f, 22.0f}, MAROON,   -1.0f}, // Top row, faces down (-Z)
        {{-24.0f, 0.0f, 22.0f}, DARKBLUE, -1.0f},
        {{-12.0f, 0.0f,  2.0f}, DARKGREEN, 1.0f}, // Bottom row, faces up (+Z)
        {{-24.0f, 0.0f,  2.0f}, ORANGE,    1.0f},

        // Right Side of T-Junction (X > 0)
        {{ 12.0f, 0.0f, 22.0f}, ORANGE,   -1.0f}, // Top row, faces down (-Z)
        {{ 24.0f, 0.0f, 22.0f}, DARKGREEN,-1.0f},
        {{ 12.0f, 0.0f,  2.0f}, DARKBLUE,  1.0f}, // Bottom row, faces up (+Z)
        {{ 24.0f, 0.0f,  2.0f}, MAROON,    1.0f}
    };

    std::vector<Collider> staticColliders = BuildStaticColliders(neighborhood);

    // Main Game Loop
    while (!WindowShouldClose())
    {
        /* Update Variables */

        // First Person Camera, Position: slightly up from center, Target: directly down
        if (IsKeyPressed(KEY_C)) camera = &firstPersonCamera;
        // Third Person Camera, Position: up and back, Target: looking directly at the drone
        if (IsKeyPressed(KEY_V)) camera = &thirdPersonCamera;
        // Nighttime/Daytime scene toggle
        if (IsKeyPressed(KEY_Z)) isNight = !isNight;
        // Spotlight enable/disable toggle
        if (IsKeyPressed(KEY_X)) spotlightOn = !spotlightOn;
        // Controls visibility toggle
        if (IsKeyPressed(KEY_H)) showControls = !showControls;

        if (IsKeyPressed(KEY_B)) showColliders = !showColliders;

        // Set scene variables depending on night vs. day scene
        ambientIntensity   = isNight ? (AMBIENT_STRENGTH * 0.2f) : AMBIENT_STRENGTH; 
        skyColour          = isNight ? DARKBLUE : SKYBLUE;
        activeShadowColour = isNight ? NIGHT_SHADOW : DAY_SHADOW;
        currentLightColour = isNight ? LIGHT_COLOUR_NIGHT : LIGHT_COLOUR_DAY;

        std::vector<Collider> frameColliders = staticColliders;
        for (int i = 0; i < (int)packages.size(); ++i)
        {
            if (packages[i].isAttached()) continue;
            frameColliders.push_back({ packages[i].getBoundingBox(), ColliderType::Package, false, i });
        }

        drone.update(frameColliders, heldPackageId);

        float dt = std::min(GetFrameTime(), 0.05f);
        for (int i = 0; i < (int)packages.size(); ++i)
        {
            if (packages[i].isAttached())
                packages[i].followDrone(drone.getPosition(), drone.getYawAngle());
            else if (packages[i].isFalling())
                packages[i].updateFall(dt, frameColliders, i);
        }
        
        camera->update(drone.getPosition(), drone.getYawAngle());  // Update camera position relative to drone
        Vector3 currentCamPosition = camera->getCamera().position; // Get camera position for this frame

        // Update information in lighting shader
        SetShaderValue(lighting, lightPosLoc, &lightPos, SHADER_UNIFORM_VEC3);          // Set uniform point light position in lighting shader
        SetShaderValue(lighting, viewPosLoc, &currentCamPosition, SHADER_UNIFORM_VEC3); // Set uniform view position in lighting shader
        SetShaderValue(lighting, ambientLoc, &ambientIntensity, SHADER_UNIFORM_FLOAT);  // Set uniform baseline ambient light in lighting shader
        SetShaderValue(lighting, specularLoc, &SPECULAR_STRENGTH, SHADER_UNIFORM_FLOAT); // Set uniform specular highlight strength in lighting shader
        SetShaderValue(lighting, shininessLoc, &SHININESS, SHADER_UNIFORM_FLOAT);       // Set uniform material shininess in lighting shader
        SetShaderValue(lighting, lightColourLoc, &currentLightColour, SHADER_UNIFORM_VEC3); // Set uniform point light colour in lighting shader

        SetShaderValue(lighting, spotColorLoc, &SPOTLIGHT_COLOUR, SHADER_UNIFORM_VEC3); // Set uniform spotlight colour in lighting shader
        SetShaderValue(lighting, spotInnerLoc, &SPOTLIGHT_INNER_CUTOFF, SHADER_UNIFORM_FLOAT);  // Set spotlight inner angle cutoff in lighting shader
        SetShaderValue(lighting, spotOuterLoc, &SPOTLIGHT_OUTER_CUTOFF, SHADER_UNIFORM_FLOAT);  // Set spotlight outer angle cutoff in lighting shader

        // Variable for drone's current position (to pass to shader for spotlight)
        Vector3 dronePos = drone.getPosition();

        // Matrices for the drone's current orientation
        Matrix tiltMatrix = MatrixRotate(Vector3UnitX, 20.0f * DEG2RAD);
        Matrix yawMatrix = MatrixRotate(Vector3UnitY, drone.getYawAngle() * DEG2RAD);
        Matrix pitchMatrix = MatrixRotate(Vector3UnitX, drone.getPitchAngle() * DEG2RAD);
        Matrix rollMatrix = MatrixRotate(Vector3UnitZ, drone.getRollAngle() * DEG2RAD);

        // Combine individual orientation matrices into a sum transform
        Matrix transform = MatrixMultiply(tiltMatrix, rollMatrix);
        transform = MatrixMultiply(transform, pitchMatrix);
        transform = MatrixMultiply(transform, yawMatrix);

        // Transform base spotlight direction by drone orientation
        Vector3 droneForward = Vector3Transform(Vector3UnitZ, transform);
        
        // Set spotlight colour depending on enable/disable flag
        if (!spotlightOn) {
            Vector3 black = {0.0f, 0.0f, 0.0f};
            SetShaderValue(lighting, spotColorLoc, &black, SHADER_UNIFORM_VEC3);
        } else {
            SetShaderValue(lighting, spotColorLoc, &SPOTLIGHT_COLOUR, SHADER_UNIFORM_VEC3);
        }

        SetShaderValue(lighting, spotPosLoc, &dronePos, SHADER_UNIFORM_VEC3);       // Set spotlight position in lighting shader
        SetShaderValue(lighting, spotDirLoc, &droneForward, SHADER_UNIFORM_VEC3);   // Set spotlight direction/target in lighting shader

        /* Draw */
        BeginDrawing();
            ClearBackground(skyColour);          // Set world colour
            BeginMode3D(camera->getCamera());    // Set camera in 3D world
                
                /* Model pass */
                Matrix worldRoot = MatrixIdentity();    // Baseline world coordinate system (identity matrix)

                Matrix planeLocal = TRS({0, -0.01f, 0}, Vector3UnitY, 0, UNIT_VECTOR);  // Move plane slightly below y=0 (prevents z-fighting with grid)
                DrawModelWithWorldMatrix(planeModel, ParentChild(worldRoot, planeLocal), lighting, COLOUR_GROUND);  // Draw plane in world with lighting shader
                DrawGrid(64, 1.0f);                                                                                 // Draw grid at y=0

                drone.Draw();   // Draw drone (with lighting shader)

                for (const auto &pkg : packages) pkg.Draw(worldRoot);   // Draw packages

                // Draw Buildings, Boxes, and border treeline
                DrawNeighborhood(neighborhood, cubeModel, worldRoot, lighting);
                DrawTreeline(cylModel, coneModel, worldRoot, lighting);

                int uvMode = 1; // 0 = normal, 1 = UV gradient, 2 = checkerboard
                SetShaderValue(lighting, debugUVLoc, &uvMode, SHADER_UNIFORM_INT);
                
                Matrix tarmacLocal = TRS({TARMAC_POS.x, -0.002f, TARMAC_POS.z}, Vector3UnitY, 0.0f, UNIT_VECTOR);
                DrawModelWithWorldMatrix(tarmacModel, ParentChild(worldRoot, tarmacLocal), lighting, COLOUR_TARMAC);

                uvMode = 0;
                SetShaderValue(lighting, debugUVLoc, &uvMode, SHADER_UNIFORM_INT);

                // Debug wireframe overlay (lifted slightly in +Y to prevent z-fighting)
                rlEnableWireMode();
                Matrix tarmacWireLocal = TRS({TARMAC_POS.x, 0.005f, TARMAC_POS.z}, Vector3UnitY, 0.0f, UNIT_VECTOR);
                DrawModelWithWorldMatrix(tarmacModel, ParentChild(worldRoot, tarmacWireLocal), lighting, LIME);
                rlDisableWireMode();

                // Drone Bounding Box: DrawCube(Vector3Zero(), 3.7f, 2.6f, 5.0f, WHITE);

                /* Shadow pass */
                SetShaderValue(shadows, lightPosShadowLoc, &lightPos, SHADER_UNIFORM_VEC3);   // Set uniform sunlight direction in shadow shader

                // Render meshes with shadow shader
                cubeModel.materials[0].shader = shadows;
                cylModel.materials[0].shader = shadows;
                coneModel.materials[0].shader = shadows;
                planeModel.materials[0].shader = shadows;

                SHADOW_RENDER = true;   // Set shadow pass flag
                rlDisableDepthMask();   // Projecting to y=0 plane, prevents z-fighting with grid
                rlDisableBackfaceCulling();

                drone.Draw();           // Draw drone model as a shadow projected onto ground plane

                for (const auto &pkg : packages) pkg.Draw(worldRoot); // Draw shadows of packages

                // Draw shadows for buildings and boxes, maybe shadowmap?
                // Draw Buildings, Boxes, and border treeline
                DrawNeighborhood(neighborhood, cubeModel, worldRoot, lighting);
                DrawTreeline(cylModel, coneModel, worldRoot, lighting);

                SHADOW_RENDER = false;  // Reset shadow pass flag
                rlEnableBackfaceCulling();
                rlEnableDepthMask();    // Re-enable depth writing/masking so model on next render pass samples depth
                
                // Reset back to lighting shader for the meshes
                cubeModel.materials[0].shader = lighting;
                cylModel.materials[0].shader = lighting;
                coneModel.materials[0].shader = lighting;
                planeModel.materials[0].shader = lighting;

                if (showColliders)
                {
                    for (const auto &c : frameColliders)
                    {
                        Color col = (c.type == ColliderType::Package) ? SKYBLUE
                                : (c.isDeliveryRoof ? YELLOW : RED);
                        DrawBoundingBox(c.box, col);
                    }
                    DrawBoundingBox(MakeDroneBox(drone.getPosition(), drone.getYawAngle()), LIME);

                    auto parts = MakeDronePackageParts(drone.getYawAngle(), drone.getGrabberExtension());
                    for (const auto &p : parts)
                    {
                        DrawBoundingBox(ToWorldBox(drone.getPosition(), p), MAGENTA);
                    }
                }

            EndMode3D();

            /* Draw on-screen controls */
            DrawControls(showControls);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
