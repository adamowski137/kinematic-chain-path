#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "App.hpp"

namespace PathPlanner
{
    struct PlanningGrid
    {
        int gridSize;
        std::vector<uint8_t> &configGrid;
        std::vector<int> &distanceGrid;
        std::vector<int> &parent;
        int &configMaxDistance;
        bool &configDirty;
        bool hasConfigTexture;
    };

    struct PlanningTargets
    {
        std::optional<App::Config> &startConfig;
        std::optional<App::Config> &goalConfig;
        std::vector<App::Config> &path;
        size_t &pathIndex;
        float &stepTimer;
        bool &animating;
    };

    struct PlanningHooks
    {
        std::function<float(int)> indexToRad;
        std::function<bool(float, float)> configurationCollides;
        std::function<void()> updateConfigTexture;
    };

    void rebuildConfigSpace(const PlanningGrid &grid, const PlanningHooks &hooks);
    void runFloodFill(const PlanningGrid &grid, PlanningTargets &targets, const PlanningHooks &hooks);
    void resetPath(PlanningTargets &targets);
}
