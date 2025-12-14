#pragma once

#include <SDL3/SDL.h>
#include <vector>

class Robot
{
public:
    struct Pose
    {
        SDL_FPoint joint{};  // elbow position in world space
        SDL_FPoint end{};    // end-effector position in world space
        float a1{0.0f};      // joint 1 angle (radians)
        float a2{0.0f};      // joint 2 angle (radians)
        bool valid{false};
    };

    Robot();

    void setLengths(float l1, float l2);
    float length1() const { return m_l1; }
    float length2() const { return m_l2; }

    // Forward kinematics for given joint angles (radians)
    Pose forward(float a1, float a2) const;

    // Two possible IK solutions (if reachable); empty if unreachable
    std::vector<Pose> inverse(const SDL_FPoint &target) const;

    bool withinReach(const SDL_FPoint &target) const;

private:
    float m_l1;
    float m_l2;
};