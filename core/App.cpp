#include "App.hpp"
#include "GeometryUtils.hpp"
#include "PathPlanner.hpp"
#include "Renderer.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_sdlrenderer3.h"

namespace
{
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kStepDuration = 0.05f;
}

App::App(const std::string &title, int width, int height)
    : m_title(title), m_width(width), m_height(height),
    m_window(nullptr), m_sdlRenderer(nullptr), m_running(false),
    m_uiL1(200.0f), m_uiL2(150.0f),
      m_mode(Mode::Edit), m_configMaxDistance(0), m_configTexture(nullptr),
    m_gridSize(360), m_configDirty(true), m_selectedSolution(0), m_activePose(std::nullopt),
      m_selectedObstacle(std::nullopt), m_lastMousePos({-1.0f, -1.0f}),
      m_dragging(false), m_pathIndex(0), m_stepTimer(0.0f), m_animating(false), m_lastTick(0)
{
    m_workspaceRect = {10.0f, 10.0f, static_cast<float>(width) - 380.0f, static_cast<float>(height) - 20.0f};
    m_configRect = {m_workspaceRect.x + m_workspaceRect.w + 10.0f, 10.0f, 360.0f, 360.0f};
    m_originScreen = {m_workspaceRect.x + m_workspaceRect.w * 0.5f, m_workspaceRect.y + m_workspaceRect.h * 0.5f};
}

App::~App()
{
    cleanup();
}

bool App::init()
{
    if (!SDL_Init(SDL_INIT_VIDEO))
    {
        std::cerr << "SDL initialization failed: " << SDL_GetError() << std::endl;
        return false;
    }

    m_window = SDL_CreateWindow(m_title.c_str(), m_width, m_height, SDL_WINDOW_RESIZABLE);
    if (!m_window)
    {
        std::cerr << "Window creation failed: " << SDL_GetError() << std::endl;
        SDL_Quit();
        return false;
    }

    m_sdlRenderer = SDL_CreateRenderer(m_window, nullptr);
    if (!m_sdlRenderer)
    {
        std::cerr << "Renderer creation failed: " << SDL_GetError() << std::endl;
        SDL_DestroyWindow(m_window);
        SDL_Quit();
        return false;
    }

    m_configGrid.assign(m_gridSize * m_gridSize, 1);
    m_distanceGrid.assign(m_gridSize * m_gridSize, -1);
    m_parent.assign(m_gridSize * m_gridSize, -1);

    m_configTexture = SDL_CreateTexture(m_sdlRenderer, SDL_PIXELFORMAT_RGBA8888, SDL_TEXTUREACCESS_STREAMING, m_gridSize, m_gridSize);
    if (!m_configTexture)
    {
        std::cerr << "Failed to create config texture: " << SDL_GetError() << std::endl;
    }
    else
    {
        SDL_SetTextureBlendMode(m_configTexture, SDL_BLENDMODE_BLEND);
    }

    // Setup ImGui
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    ImGui::StyleColorsDark();

    ImGui_ImplSDL3_InitForSDLRenderer(m_window, m_sdlRenderer);
    ImGui_ImplSDLRenderer3_Init(m_sdlRenderer);

    m_lastTick = SDL_GetTicks();
    m_running = true;
    return true;
}

void App::run()
{
    while (m_running)
    {
        Uint64 now = SDL_GetTicks();
        float dt = static_cast<float>(now - m_lastTick) / 1000.0f;
        m_lastTick = now;

        handleEvents(dt);
        updateHoverSolutions();
        updateAnimation(dt);
        render();
    }
}

bool App::isRunning() const
{
    return m_running;
}

void App::stop()
{
    m_running = false;
}

void App::handleEvents(float dt)
{
    SDL_Event event;

    while (SDL_PollEvent(&event))
    {
        ImGui_ImplSDL3_ProcessEvent(&event);
        ImGuiIO &io = ImGui::GetIO();

        if (io.WantCaptureMouse && (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN || event.type == SDL_EVENT_MOUSE_BUTTON_UP))
            continue;
        if (io.WantCaptureKeyboard && (event.type == SDL_EVENT_KEY_DOWN || event.type == SDL_EVENT_KEY_UP))
            continue;

        if (event.type == SDL_EVENT_QUIT)
        {
            m_running = false;
        }
        else if (event.type == SDL_EVENT_KEY_DOWN)
        {
            switch (event.key.key)
            {
            case SDLK_ESCAPE:
                m_running = false;
                break;
            case SDLK_1:
                if (m_mode == Mode::Search && !m_lastSolutions.empty())
                {
                    m_selectedSolution = 0;
                    m_activePose = m_lastSolutions[0];
                }
                break;
            case SDLK_2:
                if (m_mode == Mode::Search && m_lastSolutions.size() > 1)
                {
                    m_selectedSolution = 1;
                    m_activePose = m_lastSolutions[1];
                }
                break;
            case SDLK_S:
                setStartFromSelection();
                break;
            case SDLK_G:
                setGoalFromSelection();
                break;
            default:
                break;
            }
        }
        else if (event.type == SDL_EVENT_MOUSE_BUTTON_DOWN)
        {
            if (event.button.button == SDL_BUTTON_LEFT)
            {
                handleLeftClick(static_cast<float>(event.button.x), static_cast<float>(event.button.y));
            }
            else if (event.button.button == SDL_BUTTON_RIGHT)
            {
                handleRightClickDown(static_cast<float>(event.button.x), static_cast<float>(event.button.y));
            }
        }
        else if (event.type == SDL_EVENT_MOUSE_BUTTON_UP)
        {
            if (event.button.button == SDL_BUTTON_RIGHT)
            {
                handleRightClickUp(static_cast<float>(event.button.x), static_cast<float>(event.button.y));
            }
        }
    }
}

void App::updateAnimation(float dt)
{
    if (!m_animating || m_path.empty())
        return;

    m_stepTimer += dt;
    if (m_stepTimer >= kStepDuration)
    {
        m_stepTimer = 0.0f;
        if (m_pathIndex + 1 < m_path.size())
        {
            m_pathIndex++;
        }
        else
        {
            m_animating = false;
        }
    }

    if (m_pathIndex < m_path.size())
    {
        const Config &cfg = m_path[m_pathIndex];
        float a1 = indexToRad(cfg.a1);
        float a2 = indexToRad(cfg.a2);
        m_activePose = m_robot.forward(a1, a2);
    }
}

void App::handleLeftClick(float sx, float sy)
{
    if (!pointInWorkspace(sx, sy))
        return;

    SDL_FPoint world = screenToWorld(sx, sy);

    if (m_mode == Mode::Edit)
    {
        std::optional<size_t> hit;
        for (size_t i = 0; i < m_obstacles.size(); ++i)
        {
            const auto &rect = m_obstacles[i].rect;
            if (world.x >= rect.x && world.x <= rect.x + rect.w &&
                world.y >= rect.y && world.y <= rect.y + rect.h)
            {
                hit = i;
                break;
            }
        }
        m_selectedObstacle = hit;
        return;
    }

    updateSolutionsForWorld(world);
}

void App::handleRightClickDown(float sx, float sy)
{
    if (!pointInWorkspace(sx, sy))
        return;
    m_dragging = true;
    m_dragStart = screenToWorld(sx, sy);
}

void App::handleRightClickUp(float sx, float sy)
{
    if (!m_dragging)
        return;
    m_dragging = false;

    SDL_FPoint end = screenToWorld(sx, sy);
    float dx = std::fabs(end.x - m_dragStart.x);
    float dy = std::fabs(end.y - m_dragStart.y);

    if (dx < 2.0f && dy < 2.0f)
    {
        // Treat as delete click
        auto it = std::find_if(m_obstacles.begin(), m_obstacles.end(), [&](const Obstacle &o) {
            return end.x >= o.rect.x && end.x <= o.rect.x + o.rect.w && end.y >= o.rect.y && end.y <= o.rect.y + o.rect.h;
        });
        if (it != m_obstacles.end())
        {
            m_obstacles.erase(it);
            m_configDirty = true;
            resetPath();
        }
        return;
    }

    SDL_FRect rect;
    rect.x = std::min(m_dragStart.x, end.x);
    rect.y = std::min(m_dragStart.y, end.y);
    rect.w = std::max(2.0f, dx);
    rect.h = std::max(2.0f, dy);
    m_obstacles.push_back({rect});
    m_configDirty = true;
    resetPath();
}

bool App::poseCollides(const Robot::Pose &pose) const
{
    for (const auto &o : m_obstacles)
    {
        if (GeometryUtils::segmentIntersectsRect({0.0f, 0.0f}, pose.joint, o.rect))
            return true;
        if (GeometryUtils::segmentIntersectsRect(pose.joint, pose.end, o.rect))
            return true;
    }
    return false;
}

bool App::configurationCollides(float a1Rad, float a2Rad) const
{
    Robot::Pose p = m_robot.forward(a1Rad, a2Rad);
    return poseCollides(p);
}

int App::radToIndex(float rad) const
{
    float deg = rad * 180.0f / kPi;
    int idx = static_cast<int>(std::round(deg));
    idx %= m_gridSize;
    if (idx < 0)
        idx += m_gridSize;
    return idx;
}

float App::indexToRad(int idx) const
{
    float deg = static_cast<float>(idx);
    return deg * kPi / 180.0f;
}

void App::setStartFromSelection()
{
    if (m_lastSolutions.empty())
        return;
    if (m_selectedSolution >= static_cast<int>(m_lastSolutions.size()))
        return;

    const auto &pose = m_lastSolutions[m_selectedSolution];
    m_startPose = pose;
    m_startConfig = Config{radToIndex(pose.a1), radToIndex(pose.a2)};
    resetPath();
}

void App::setGoalFromSelection()
{
    if (m_lastSolutions.empty())
        return;
    if (m_selectedSolution >= static_cast<int>(m_lastSolutions.size()))
        return;

    const auto &pose = m_lastSolutions[m_selectedSolution];
    m_goalPose = pose;
    m_goalConfig = Config{radToIndex(pose.a1), radToIndex(pose.a2)};
    resetPath();
}

void App::updateHoverSolutions()
{
    if (m_mode != Mode::Search)
        return;
    if (m_animating)
        return;

    ImGuiIO &io = ImGui::GetIO();
    if (io.WantCaptureMouse)
        return;

    float mx = 0.0f, my = 0.0f;
    SDL_GetMouseState(&mx, &my);
    
    // Only update if mouse has moved
    if (mx == m_lastMousePos.x && my == m_lastMousePos.y)
        return;
    
    m_lastMousePos = {mx, my};
    
    if (!pointInWorkspace(mx, my))
        return;

    SDL_FPoint world = screenToWorld(mx, my);
    updateSolutionsForWorld(world);
}

void App::updateSolutionsForWorld(const SDL_FPoint &world)
{
    m_lastSolutions.clear();
    m_selectedSolution = 0;

    auto sols = m_robot.inverse(world);
    for (auto &s : sols)
    {
        if (!poseCollides(s))
        {
            m_lastSolutions.push_back(s);
        }
    }

    if (!m_lastSolutions.empty())
    {
        m_activePose = m_lastSolutions[0];
    }
    else
    {
        m_activePose.reset();
    }
}

SDL_FPoint App::screenToWorld(float sx, float sy) const
{
    float x = sx - m_originScreen.x;
    float y = -(sy - m_originScreen.y);
    return {x, y};
}

SDL_FPoint App::worldToScreen(const SDL_FPoint &pt) const
{
    float sx = m_originScreen.x + pt.x;
    float sy = m_originScreen.y - pt.y;
    return {sx, sy};
}

bool App::pointInWorkspace(float sx, float sy) const
{
    return sx >= m_workspaceRect.x && sx <= m_workspaceRect.x + m_workspaceRect.w &&
           sy >= m_workspaceRect.y && sy <= m_workspaceRect.y + m_workspaceRect.h;
}

void App::updateConfigTexture()
{
    Renderer::updateConfigTexture(m_configTexture, m_gridSize, m_configGrid, m_distanceGrid, m_configMaxDistance);
}

void App::rebuildConfigSpace()
{
    PathPlanner::PlanningGrid grid{m_gridSize, m_configGrid, m_distanceGrid, m_parent, m_configMaxDistance, m_configDirty, m_configTexture != nullptr};
    PathPlanner::PlanningHooks hooks{
        [this](int idx) { return indexToRad(idx); },
        [this](float a1, float a2) { return configurationCollides(a1, a2); },
        [this]() { updateConfigTexture(); }
    };

    PathPlanner::rebuildConfigSpace(grid, hooks);
}

void App::runFloodFill()
{
    PathPlanner::PlanningGrid grid{m_gridSize, m_configGrid, m_distanceGrid, m_parent, m_configMaxDistance, m_configDirty, m_configTexture != nullptr};
    PathPlanner::PlanningTargets targets{m_startConfig, m_goalConfig, m_path, m_pathIndex, m_stepTimer, m_animating};
    PathPlanner::PlanningHooks hooks{
        [this](int idx) { return indexToRad(idx); },
        [this](float a1, float a2) { return configurationCollides(a1, a2); },
        [this]() { updateConfigTexture(); }
    };

    PathPlanner::runFloodFill(grid, targets, hooks);
}

void App::resetPath()
{
    PathPlanner::PlanningTargets targets{m_startConfig, m_goalConfig, m_path, m_pathIndex, m_stepTimer, m_animating};
    PathPlanner::resetPath(targets);
}

void App::render()
{
    const SDL_FRect *selectedRect = nullptr;
    if (m_selectedObstacle && *m_selectedObstacle < m_obstacles.size())
    {
        selectedRect = &m_obstacles[*m_selectedObstacle].rect;
    }

    Renderer::RenderFrame frame{
        m_sdlRenderer,
        Renderer::WorkspaceView{m_workspaceRect, m_originScreen, m_obstacles, m_dragging, m_dragStart, m_lastSolutions, m_selectedSolution, m_activePose, m_startPose, m_goalPose, [this](const SDL_FPoint &p) { return worldToScreen(p); }},
        Renderer::ConfigView{m_configRect, m_configTexture, m_gridSize, m_configGrid, m_distanceGrid, m_configMaxDistance, m_startConfig, m_goalConfig, m_path},
        Renderer::UiState{m_uiL1, m_uiL2, m_mode, m_configDirty, m_startConfig, m_goalConfig, m_path, m_animating, m_pathIndex, selectedRect,
                          [this](float w, float h) {
                              if (!m_selectedObstacle || *m_selectedObstacle >= m_obstacles.size())
                                  return;
                              auto &rect = m_obstacles[*m_selectedObstacle].rect;
                              rect.w = std::max(1.0f, w);
                              rect.h = std::max(1.0f, h);
                              m_configDirty = true;
                              resetPath();
                          },
                          [this](float l1, float l2) {
                              m_robot.setLengths(l1, l2);
                              m_configDirty = true;
                              resetPath();
                          },
                          [this]() {
                              m_mode = (m_mode == Mode::Edit) ? Mode::Search : Mode::Edit;
                              resetPath();
                          },
                          [this]() { rebuildConfigSpace(); },
                          [this]() { runFloodFill(); },
                          [this]() { resetPath(); }}
    };

    Renderer::render(frame);
}

void App::cleanup()
{
    ImGui_ImplSDLRenderer3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();

    if (m_configTexture)
    {
        SDL_DestroyTexture(m_configTexture);
        m_configTexture = nullptr;
    }

    if (m_sdlRenderer)
    {
        SDL_DestroyRenderer(m_sdlRenderer);
        m_sdlRenderer = nullptr;
    }

    if (m_window)
    {
        SDL_DestroyWindow(m_window);
        m_window = nullptr;
    }

    SDL_Quit();
}
