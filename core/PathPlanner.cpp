#include "PathPlanner.hpp"
#include "App.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <queue>

namespace PathPlanner
{
    void rebuildConfigSpace(const PlanningGrid &grid, const PlanningHooks &hooks)
    {
        if (!grid.hasConfigTexture)
            return;

        int gridSize = grid.gridSize;
        grid.configGrid.assign(gridSize * gridSize, 1);
        grid.distanceGrid.assign(gridSize * gridSize, -1);
        grid.parent.assign(gridSize * gridSize, -1);
        grid.configMaxDistance = 0;

        for (int a1 = 0; a1 < gridSize; ++a1)
        {
            float a1Rad = hooks.indexToRad(a1);
            for (int a2 = 0; a2 < gridSize; ++a2)
            {
                float a2Rad = hooks.indexToRad(a2);
                bool collides = hooks.configurationCollides(a1Rad, a2Rad);
                grid.configGrid[a1 * gridSize + a2] = collides ? 1 : 0;
            }
        }

        grid.configDirty = false;
        hooks.updateConfigTexture();
    }

    void runFloodFill(const PlanningGrid &grid, PlanningTargets &targets, const PlanningHooks &hooks)
    {
        if (!targets.startConfig || !targets.goalConfig)
            return;

        if (grid.configDirty)
            rebuildConfigSpace(grid, hooks);

        int gridSize = grid.gridSize;
        int total = gridSize * gridSize;
        grid.distanceGrid.assign(total, -1);
        grid.parent.assign(total, -1);
        grid.configMaxDistance = 0;

        auto idx = [&](int a1, int a2) { return a1 * gridSize + a2; };
        auto wrap = [&](int v) {
            if (v < 0) return gridSize - 1;
            if (v >= gridSize) return 0;
            return v;
        };

        int startIdx = idx(targets.startConfig->a1, targets.startConfig->a2);
        int goalIdx = idx(targets.goalConfig->a1, targets.goalConfig->a2);

        if (grid.configGrid[startIdx] || grid.configGrid[goalIdx])
        {
            return;
        }

        std::queue<int> q;
        q.push(startIdx);
        grid.distanceGrid[startIdx] = 0;

        const int da[4] = {1, -1, 0, 0};
        const int db[4] = {0, 0, 1, -1};

        while (!q.empty())
        {
            int cur = q.front();
            q.pop();
            int a1 = cur / gridSize;
            int a2 = cur % gridSize;

            for (int k = 0; k < 4; ++k)
            {
                int na1 = wrap(a1 + da[k]);
                int na2 = wrap(a2 + db[k]);
                int nIdx = idx(na1, na2);
                if (grid.configGrid[nIdx])
                    continue;
                if (grid.distanceGrid[nIdx] != -1)
                    continue;
                grid.distanceGrid[nIdx] = grid.distanceGrid[cur] + 1;
                grid.parent[nIdx] = cur;
                grid.configMaxDistance = std::max(grid.configMaxDistance, grid.distanceGrid[nIdx]);
                q.push(nIdx);
            }
        }

        resetPath(targets);
        if (grid.distanceGrid[goalIdx] != -1)
        {
            int cur = goalIdx;
            while (cur != -1)
            {
                int a1 = cur / gridSize;
                int a2 = cur % gridSize;
                targets.path.push_back({a1, a2});
                cur = grid.parent[cur];
            }
            std::reverse(targets.path.begin(), targets.path.end());
            targets.animating = true;
        }

        hooks.updateConfigTexture();
    }

    void resetPath(PlanningTargets &targets)
    {
        targets.path.clear();
        targets.animating = false;
        targets.pathIndex = 0;
        targets.stepTimer = 0.0f;
    }
}
