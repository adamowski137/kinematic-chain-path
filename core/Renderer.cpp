#include "Renderer.hpp"
#include "App.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>

#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_sdlrenderer3.h"

namespace Renderer
{
    void render(RenderFrame &frame)
    {
        SDL_SetRenderDrawColor(frame.renderer, 20, 20, 25, 255);
        SDL_RenderClear(frame.renderer);

        renderWorkspace(frame.renderer, frame.workspace);
        renderConfigSpace(frame.renderer, frame.config);

        ImGui_ImplSDLRenderer3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ImGui::NewFrame();

        renderUI(frame.ui);

        ImGui::Render();
        ImGui_ImplSDLRenderer3_RenderDrawData(ImGui::GetDrawData(), frame.renderer);

        SDL_RenderPresent(frame.renderer);
    }

    void renderWorkspace(SDL_Renderer *renderer, const WorkspaceView &view)
    {
        SDL_SetRenderDrawColor(renderer, 30, 35, 40, 255);
        SDL_RenderFillRect(renderer, &view.workspaceRect);

        SDL_SetRenderDrawColor(renderer, 90, 90, 110, 255);
        for (const auto &o : view.obstacles)
        {
            SDL_FPoint tl = view.worldToScreen({o.rect.x, o.rect.y});
            SDL_FRect rect{tl.x, tl.y - o.rect.h, o.rect.w, o.rect.h};
            SDL_RenderFillRect(renderer, &rect);
        }

        if (view.dragging)
        {
            SDL_FPoint start = view.worldToScreen(view.dragStart);
            float mx, my;
            SDL_GetMouseState(&mx, &my);
            SDL_FPoint end = {mx, my};
            SDL_FRect rect;
            rect.x = std::min(start.x, end.x);
            rect.y = std::min(start.y, end.y);
            rect.w = std::fabs(end.x - start.x);
            rect.h = std::fabs(end.y - start.y);
            SDL_SetRenderDrawColor(renderer, 120, 120, 200, 120);
            SDL_RenderRect(renderer, &rect);
        }

        auto drawPose = [&](const Robot::Pose &pose, SDL_Color color, int thickness)
        {
            SDL_FPoint j = view.worldToScreen(pose.joint);
            SDL_FPoint e = view.worldToScreen(pose.end);
            SDL_FPoint base = view.originScreen;
            SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
            for (int i = -thickness / 2; i <= thickness / 2; ++i)
            {
                SDL_RenderLine(renderer, base.x, base.y + i, j.x, j.y + i);
                SDL_RenderLine(renderer, j.x, j.y + i, e.x, e.y + i);
            }
            SDL_FRect tip{e.x - 3.0f, e.y - 3.0f, 6.0f, 6.0f};
            SDL_RenderFillRect(renderer, &tip);
        };

        if (view.startPose)
        {
            SDL_FPoint s = view.worldToScreen(view.startPose->end);
            SDL_SetRenderDrawColor(renderer, 0, 200, 80, 200);
            SDL_FRect rc{s.x - 4.0f, s.y - 4.0f, 8.0f, 8.0f};
            SDL_RenderFillRect(renderer, &rc);
        }
        if (view.goalPose)
        {
            SDL_FPoint g = view.worldToScreen(view.goalPose->end);
            SDL_SetRenderDrawColor(renderer, 220, 200, 0, 200);
            SDL_FRect rc{g.x - 4.0f, g.y - 4.0f, 8.0f, 8.0f};
            SDL_RenderFillRect(renderer, &rc);
        }

        if (view.lastSolutions.size() > 1)
        {
            SDL_Color other{120, 120, 200, 160};
            int altIndex = view.selectedSolution == 0 ? 1 : 0;
            if (altIndex < static_cast<int>(view.lastSolutions.size()))
            {
                drawPose(view.lastSolutions[altIndex], other, 1);
            }
        }

        if (view.activePose)
        {
            SDL_Color active{20, 220, 220, 255};
            drawPose(*view.activePose, active, 3);
        }
    }

    void renderConfigSpace(SDL_Renderer *renderer, const ConfigView &view)
    {
        SDL_SetRenderDrawColor(renderer, 25, 25, 30, 255);
        SDL_RenderFillRect(renderer, &view.configRect);

        if (view.configTexture)
        {
            SDL_RenderTexture(renderer, view.configTexture, nullptr, &view.configRect);
        }

        float scale = view.configRect.w / static_cast<float>(view.gridSize);

        auto drawMarker = [&](const App::Config &cfg, SDL_Color c)
        {
            SDL_FRect r;
            r.x = view.configRect.x + cfg.a2 * scale;
            r.y = view.configRect.y + cfg.a1 * scale;
            r.w = scale;
            r.h = scale;
            SDL_SetRenderDrawColor(renderer, c.r, c.g, c.b, c.a);
            SDL_RenderFillRect(renderer, &r);
        };

        if (view.startConfig)
        {
            drawMarker(*view.startConfig, SDL_Color{0, 200, 80, 220});
        }
        if (view.goalConfig)
        {
            drawMarker(*view.goalConfig, SDL_Color{220, 200, 0, 220});
        }

        if (!view.path.empty())
        {
            SDL_SetRenderDrawColor(renderer, 40, 220, 220, 200);
            for (const auto &p : view.path)
            {
                SDL_FRect r{view.configRect.x + p.a2 * scale, view.configRect.y + p.a1 * scale, scale, scale};
                SDL_RenderFillRect(renderer, &r);
            }
        }
    }

    void renderUI(UiState &ui)
    {
        ImGui::SetNextWindowPos(ImVec2(10, 390), ImGuiCond_FirstUseEver);
        ImGui::SetNextWindowSize(ImVec2(350, 300), ImGuiCond_FirstUseEver);
        ImGui::Begin("Control Panel");

        ImGui::Text("Kinematic Chain Path Planner");
        ImGui::Separator();

        ImGui::Text("Robot Configuration");
        bool lengthChanged = false;
        lengthChanged |= ImGui::SliderFloat("Link 1 (L1)", &ui.link1, 10.0f, 400.0f, "%.1f");
        lengthChanged |= ImGui::SliderFloat("Link 2 (L2)", &ui.link2, 10.0f, 400.0f, "%.1f");

        if (lengthChanged && ui.onLengthsChanged)
        {
            ui.onLengthsChanged(ui.link1, ui.link2);
        }

        ImGui::Separator();

        ImGui::Text("Mode");
        const char *modeStr = (ui.mode == App::Mode::Edit) ? "Edit" : "Search";
        ImGui::Text("Current: %s", modeStr);

        if (ImGui::Button(ui.mode == App::Mode::Edit ? "Switch to Search" : "Switch to Edit", ImVec2(-1, 0)))
        {
            if (ui.onToggleMode)
            {
                ui.onToggleMode();
            }
        }

        ImGui::Separator();

        ImGui::Text("Configuration Space");
        if (ImGui::Button("Rebuild Config Space", ImVec2(-1, 0)))
        {
            if (ui.onRebuildConfig)
            {
                ui.onRebuildConfig();
            }
        }

        if (ui.configDirty)
        {
            ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "Config space needs rebuild");
        }

        ImGui::Separator();

        ImGui::Text("Path Planning");

        bool hasStart = ui.startConfig.has_value();
        bool hasGoal = ui.goalConfig.has_value();

        if (hasStart)
            ImGui::TextColored(ImVec4(0.0f, 0.8f, 0.3f, 1.0f), "Start: Set");
        else
            ImGui::Text("Start: Not set (click + press S)");

        if (hasGoal)
            ImGui::TextColored(ImVec4(0.9f, 0.8f, 0.0f, 1.0f), "Goal: Set");
        else
            ImGui::Text("Goal: Not set (click + press G)");

        ImGui::BeginDisabled(!hasStart || !hasGoal || ui.configDirty);
        if (ImGui::Button("Find Path", ImVec2(-1, 0)))
        {
            if (ui.onRunFloodFill)
            {
                ui.onRunFloodFill();
            }
        }
        ImGui::EndDisabled();

        if (ImGui::Button("Reset Path", ImVec2(-1, 0)))
        {
            if (ui.onResetPath)
            {
                ui.onResetPath();
            }
        }

        if (!ui.path.empty())
        {
            ImGui::Text("Path found: %zu steps", ui.path.size());
            if (ui.animating)
            {
                ImGui::TextColored(ImVec4(0.3f, 0.8f, 1.0f, 1.0f),
                                   "Animating: %zu/%zu", ui.pathIndex + 1, ui.path.size());
            }
        }

        ImGui::Separator();
        ImGui::Text("Controls:");
        ImGui::BulletText("Left Click: Set robot pose");
        ImGui::BulletText("Right Drag: Add obstacle");
        ImGui::BulletText("Right Click: Remove obstacle");
        ImGui::BulletText("1/2: Select IK solution");
        ImGui::BulletText("S: Set start, G: Set goal");

        if (ui.mode == App::Mode::Edit && ui.selectedObstacle)
        {
            ImGui::Separator();
            ImGui::Text("Selected obstacle");
            float w = ui.selectedObstacle->w;
            float h = ui.selectedObstacle->h;
            if (ImGui::InputFloat("Width", &w, 1.0f, 5.0f, "%.1f") |
                ImGui::InputFloat("Height", &h, 1.0f, 5.0f, "%.1f"))
            {
                if (ui.onResizeSelectedObstacle)
                {
                    ui.onResizeSelectedObstacle(w, h);
                }
            }
            ImGui::Text("(x: %.1f, y: %.1f)", ui.selectedObstacle->x, ui.selectedObstacle->y);
        }

        ImGui::End();
    }

    void updateConfigTexture(SDL_Texture *texture, int gridSize, const std::vector<uint8_t> &configGrid,
                             const std::vector<int> &distanceGrid, int configMaxDistance)
    {
        if (!texture)
            return;

        void *pixels = nullptr;
        int pitch = 0;
        if (!SDL_LockTexture(texture, nullptr, &pixels, &pitch))
        {
            std::cerr << "Failed to lock texture: " << SDL_GetError() << std::endl;
            return;
        }

        auto *row = static_cast<std::uint8_t *>(pixels);

        for (int y = 0; y < gridSize; ++y)
        {
            auto *px = reinterpret_cast<std::uint32_t *>(row + y * pitch);
            for (int x = 0; x < gridSize; ++x)
            {
                int idx = y * gridSize + x;
                Uint8 r = 80, g = 80, b = 80, a = 255;

                if (configGrid[idx])
                {
                    r = 180; g = 40; b = 40;
                }
                else
                {
                    int dist = (idx < static_cast<int>(distanceGrid.size())) ? distanceGrid[idx] : -1;
                    if (dist >= 0 && configMaxDistance > 0)
                    {
                        float t = static_cast<float>(dist) / static_cast<float>(configMaxDistance);
                        r = static_cast<Uint8>(40 + 200 * t);
                        g = static_cast<Uint8>(200 - 150 * t);
                        b = static_cast<Uint8>(80 + 150 * t);
                    }
                    else
                    {
                        r = g = b = 100;
                    }
                }
                px[x] = static_cast<std::uint32_t>(r) << 24 | (static_cast<std::uint32_t>(g) << 16) | 
                        (static_cast<std::uint32_t>(b) << 8) | (static_cast<std::uint32_t>(a) << 0);
            }
        }

        SDL_UnlockTexture(texture);
    }
}
