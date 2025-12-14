#pragma once

#include <SDL3/SDL.h>
#include <functional>
#include <optional>
#include <vector>

#include "App.hpp"

namespace Renderer
{
    struct WorkspaceView
    {
        SDL_FRect workspaceRect;
        SDL_FPoint originScreen;
        const std::vector<App::Obstacle> &obstacles;
        bool dragging;
        SDL_FPoint dragStart;
        const std::vector<Robot::Pose> &lastSolutions;
        int selectedSolution;
        const std::optional<Robot::Pose> &activePose;
        const std::optional<Robot::Pose> &startPose;
        const std::optional<Robot::Pose> &goalPose;
        std::function<SDL_FPoint(const SDL_FPoint &)> worldToScreen;
    };

    struct ConfigView
    {
        SDL_FRect configRect;
        SDL_Texture *configTexture;
        int gridSize;
        const std::vector<uint8_t> &configGrid;
        const std::vector<int> &distanceGrid;
        int configMaxDistance;
        const std::optional<App::Config> &startConfig;
        const std::optional<App::Config> &goalConfig;
        const std::vector<App::Config> &path;
    };

    struct UiState
    {
        float &link1;
        float &link2;
        App::Mode &mode;
        bool &configDirty;
        const std::optional<App::Config> &startConfig;
        const std::optional<App::Config> &goalConfig;
        const std::vector<App::Config> &path;
        bool &animating;
        size_t &pathIndex;
        const SDL_FRect *selectedObstacle;
        std::function<void(float, float)> onResizeSelectedObstacle;
        std::function<void(float, float)> onLengthsChanged;
        std::function<void()> onToggleMode;
        std::function<void()> onRebuildConfig;
        std::function<void()> onRunFloodFill;
        std::function<void()> onResetPath;
    };

    struct RenderFrame
    {
        SDL_Renderer *renderer;
        WorkspaceView workspace;
        ConfigView config;
        UiState ui;
    };

    void render(RenderFrame &frame);
    void renderWorkspace(SDL_Renderer *renderer, const WorkspaceView &view);
    void renderConfigSpace(SDL_Renderer *renderer, const ConfigView &view);
    void renderUI(UiState &ui);
    void updateConfigTexture(SDL_Texture *texture, int gridSize, const std::vector<uint8_t> &configGrid,
                             const std::vector<int> &distanceGrid, int configMaxDistance);
}
