#pragma once

#include <SDL3/SDL.h>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "Robot.hpp"

class App
{
public:
    enum class Mode
    {
        Edit,
        Search
    };

    struct Obstacle
    {
        SDL_FRect rect{};
    };

    struct Config
    {
        int a1{0};
        int a2{0};
    };

    App(const std::string &title, int width, int height);
    ~App();

    bool init();
    void run();
    bool isRunning() const;
    void stop();

    // Planning triggers
    void rebuildConfigSpace();
    void runFloodFill();
    void resetPath();

    // Geometry helpers
    SDL_FPoint screenToWorld(float sx, float sy) const;
    SDL_FPoint worldToScreen(const SDL_FPoint &pt) const;
    bool pointInWorkspace(float sx, float sy) const;
    bool poseCollides(const Robot::Pose &pose) const;
    bool configurationCollides(float a1Rad, float a2Rad) const;

    int radToIndex(float rad) const;
    float indexToRad(int idx) const;

    void updateConfigTexture();

private:
    // Event flow and updates
    void handleEvents(float dt);
    void updateAnimation(float dt);
    void updateHoverSolutions();

    // Interaction and logic
    void handleLeftClick(float sx, float sy);
    void handleRightClickDown(float sx, float sy);
    void handleRightClickUp(float sx, float sy);

    void updateSolutionsForWorld(const SDL_FPoint &world);

    void setStartFromSelection();
    void setGoalFromSelection();

    void render();
    void cleanup();

    // Data
    std::string m_title;
    int m_width;
    int m_height;

    SDL_Window *m_window;
    SDL_Renderer *m_sdlRenderer;
    bool m_running;

    // ImGui state
    float m_uiL1;
    float m_uiL2;

    Mode m_mode;
    Robot m_robot;
    std::vector<Obstacle> m_obstacles;
    std::optional<size_t> m_selectedObstacle;

    std::vector<uint8_t> m_configGrid; // 1 = blocked, 0 = free
    std::vector<int> m_distanceGrid;
    std::vector<int> m_parent;
    int m_configMaxDistance;
    SDL_Texture *m_configTexture;
    const int m_gridSize;
    bool m_configDirty;

    std::vector<Robot::Pose> m_lastSolutions;
    int m_selectedSolution;
    std::optional<Robot::Pose> m_activePose;
    std::optional<Robot::Pose> m_startPose;
    std::optional<Robot::Pose> m_goalPose;
    std::optional<Config> m_startConfig;
    std::optional<Config> m_goalConfig;
    SDL_FPoint m_lastMousePos;

    bool m_dragging;
    SDL_FPoint m_dragStart;

    std::vector<Config> m_path;
    size_t m_pathIndex;
    float m_stepTimer;
    bool m_animating;

    SDL_FRect m_workspaceRect;
    SDL_FRect m_configRect;
    SDL_FPoint m_originScreen;

    Uint64 m_lastTick;
};