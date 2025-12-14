#include "Robot.hpp"
#include <algorithm>
#include <cmath>

namespace
{
    constexpr float kPi = 3.14159265358979323846f;
}

Robot::Robot()
    : m_l1(200.0f), m_l2(150.0f)
{
}

void Robot::setLengths(float l1, float l2)
{
    m_l1 = std::max(10.0f, l1);
    m_l2 = std::max(10.0f, l2);
}

Robot::Pose Robot::forward(float a1, float a2) const
{
    Robot::Pose pose;
    pose.a1 = a1;
    pose.a2 = a2;

    float c1 = std::cos(a1);
    float s1 = std::sin(a1);
    float c12 = std::cos(a1 + a2);
    float s12 = std::sin(a1 + a2);

    pose.joint = {m_l1 * c1, m_l1 * s1};
    pose.end = {pose.joint.x + m_l2 * c12, pose.joint.y + m_l2 * s12};
    pose.valid = true;
    return pose;
}

bool Robot::withinReach(const SDL_FPoint &target) const
{
    float r2 = target.x * target.x + target.y * target.y;
    float r = std::sqrt(r2);
    return (r <= (m_l1 + m_l2)) && (r >= std::fabs(m_l1 - m_l2));
}

std::vector<Robot::Pose> Robot::inverse(const SDL_FPoint &target) const
{
    std::vector<Pose> solutions;

    if (!withinReach(target))
    {
        return solutions;
    }

    float r2 = target.x * target.x + target.y * target.y;
    float r = std::sqrt(r2);

    float cosA2 = (r2 - m_l1 * m_l1 - m_l2 * m_l2) / (2.0f * m_l1 * m_l2);
    cosA2 = std::clamp(cosA2, -1.0f, 1.0f);
    float sinA2 = std::sqrt(std::max(0.0f, 1.0f - cosA2 * cosA2));

    float a2_elbow_up = std::atan2(sinA2, cosA2);
    float a2_elbow_down = std::atan2(-sinA2, cosA2);

    auto solveA1 = [&](float a2) {
        float k1 = m_l1 + m_l2 * std::cos(a2);
        float k2 = m_l2 * std::sin(a2);
        return std::atan2(target.y, target.x) - std::atan2(k2, k1);
    };

    Pose up = forward(solveA1(a2_elbow_up), a2_elbow_up);
    Pose down = forward(solveA1(a2_elbow_down), a2_elbow_down);

    solutions.push_back(up);
    solutions.push_back(down);
    return solutions;
}