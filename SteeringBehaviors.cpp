// FILE: steering behaviour hierarchy (implementation) - AA1, task 2.
// FITS IN: see SteeringBehaviors.hpp for the contracts; this file is the "how".
#include "SteeringBehaviors.h"
#include "Engine/Agent.hpp"
#include "Engine/World.hpp"
#include <algorithm>
#include <cmath>

namespace {

    // How hard a velocity error is corrected, in 1/second: force = error * gain.
    // 4 means "close the gap in about a quarter of a second" - responsive enough
    // for soldiers but not a snap. The result is always clamped to maxForce.
    const float kVelocityGain = 4.0f;

    // Steering that makes the agent's velocity approach `desiredVelocity`.
    Steering velocityMatch(const Agent& agent, const Vector2& desiredVelocity)
    {
        return Steering(((desiredVelocity - agent.velocity) * kVelocityGain).truncated(agent.maxForce));
    }

} // namespace

// ---------------------------------------------------------------------------
// Leaves
// ---------------------------------------------------------------------------

Steering Seek::GetSteering(const Agent& agent, const World&) const
{
    if (!agent.hasTarget) {
        return Steering();
    }
    Vector2 desired = (agent.target - agent.position).normalized() * (agent.maxSpeed * speedFactor_);
    return velocityMatch(agent, desired);
}

Steering Arrive::GetSteering(const Agent& agent, const World&) const
{
    if (!agent.hasTarget) {
        return Steering();
    }
    Vector2 toTarget = agent.target - agent.position;
    float   dist = toTarget.length();

    // 0 at stopRadius (or closer), 1 at slowRadius (or farther), linear between.
    float span = std::max(slowRadius_ - stopRadius_, 1e-3f);
    float scale = std::min(std::max((dist - stopRadius_) / span, 0.0f), 1.0f);

    Vector2 desired = toTarget.normalized() * (agent.maxSpeed * speedFactor_ * scale);
    return velocityMatch(agent, desired);
}

Steering Separation::GetSteering(const Agent& agent, const World& world) const
{
    Vector2 push(0.0f, 0.0f);
    for (const Agent& other : world.agents) {
        if (&other == &agent || !other.recruited) {
            continue;
        }
        Vector2 offset = agent.position - other.position;
        float   dist = offset.length();
        if (dist >= radius_) {
            continue;
        }
        Vector2 away;
        if (dist > 1e-4f) {
            away = offset / dist;
        }
        else {
            // Exactly on top of each other: no direction exists, so pick
            // opposite ones deterministically (by address) so the pair splits.
            away = (&agent < &other) ? Vector2(1.0f, 0.0f) : Vector2(-1.0f, 0.0f);
        }
        push += away * ((radius_ - dist) / radius_);
    }
    return Steering(push.truncated(1.0f) * agent.maxForce);
}

Steering Alignment::GetSteering(const Agent& agent, const World& world) const
{
    Vector2 sum(0.0f, 0.0f);
    int     count = 0;
    for (const Agent& other : world.agents) {
        if (&other == &agent || !other.recruited) {
            continue;
        }
        if (distance(agent.position, other.position) < radius_) {
            sum += other.velocity;
            ++count;
        }
    }
    if (count == 0) {
        return Steering();
    }
    return velocityMatch(agent, sum / (float)count);
}

Steering Cohesion::GetSteering(const Agent& agent, const World& world) const
{
    Vector2 sum(0.0f, 0.0f);
    int     count = 0;
    for (const Agent& other : world.agents) {
        if (&other == &agent || !other.recruited) {
            continue;
        }
        if (distance(agent.position, other.position) < radius_) {
            sum += other.position;
            ++count;
        }
    }
    if (count == 0) {
        return Steering();
    }
    Vector2 toCentre = sum / (float)count - agent.position;
    // Proportional pull: full force at `radius_` from the centre, none on it.
    return Steering((toCentre / radius_).truncated(1.0f) * agent.maxForce);
}

namespace {

    bool isBlockedAt(const World& world, const Vector2& p)
    {
        int tx, ty;
        world.worldToTile(p, tx, ty);
        return !world.isWalkable(tx, ty);   // out of bounds counts as blocked
    }

    // Unit vector pointing away from the blocked tiles the agent's body is
    // touching (8 probes just outside its radius, diagonals included so tile
    // corners count), or (0,0) when it touches nothing.
    Vector2 wallPush(const World& world, const Agent& agent)
    {
        float   reach = agent.radius + world.tileSize * 0.15f;
        float   diag = reach * 0.7071f;
        const Vector2 probes[8] = {
            Vector2(reach, 0.0f), Vector2(-reach, 0.0f), Vector2(0.0f, reach), Vector2(0.0f, -reach),
            Vector2(diag, diag), Vector2(diag, -diag), Vector2(-diag, diag), Vector2(-diag, -diag),
        };
        Vector2 off(0.0f, 0.0f);
        for (const Vector2& p : probes) {
            if (isBlockedAt(world, agent.position + p)) {
                off -= p;
            }
        }
        return off.normalized();
    }

} // namespace

Steering ObstacleAvoidance::GetSteering(const Agent& agent, const World& world) const
{
    if (world.tileSize <= 0) {
        return Steering();
    }

    // Look towards the TARGET (not along the velocity): while the agent slides
    // sideways along a wall its velocity points somewhere free, which would
    // switch the avoidance off and let Seek pull it straight back into the
    // wall. Looking at the target keeps it on until the wall is really cleared.
    // No target (or already there): fall back to the velocity.
    Vector2 dir;
    if (agent.hasTarget && distance(agent.position, agent.target) > world.tileSize * 0.5f) {
        dir = (agent.target - agent.position).normalized();
    }
    else if (agent.velocity.length() > agent.maxSpeed * 0.1f) {
        dir = agent.velocity.normalized();
    }
    else {
        return Steering();
    }
    Vector2 side(-dir.y, dir.x);   // perpendicular to dir

    // 1. Is something in the way? Sample a few points ahead with three whiskers:
    // the centre and both shoulders (+-radius sideways), so a corner that only
    // the body's edge would clip is also seen.
    const int kSamples = 4;
    int  hitX = 0, hitY = 0;   // the blocked tile that was found
    bool blocked = false;
    for (int i = 1; i <= kSamples && !blocked; ++i) {
        Vector2 ahead = agent.position + dir * (agent.radius + lookAhead_ * i / kSamples);
        for (float s : { 0.0f, 1.0f, -1.0f }) {
            Vector2 p = ahead + side * (agent.radius * s);
            if (isBlockedAt(world, p)) {
                world.worldToTile(p, hitX, hitY);
                blocked = true;
                break;
            }
        }
    }
    if (!blocked) {
        // 1b. Nothing ahead, but already rubbing a wall (the crowd pushed us
        // there)? Push straight off it; the velocity along the wall is kept,
        // so the agent slides on instead of grinding along it.
        Vector2 away = wallPush(world, agent);
        if (away.lengthSquared() < 1e-6f) {
            return Steering();
        }
        return Steering(away * (agent.maxForce * 0.5f));
    }

    // 2. Which way round? Pick a detour point built from fixed tiles, so the
    // choice doesn't flicker frame to frame (that used to leave agents
    // shaking on the spot against long walls).
    //  - Wall (blocked neighbours in a row): go to one of its two ends (first
    //    free tile each way), whichever makes the shorter trip to the target.
    //    Once standing on that end, aim one tile further, past the corner on
    //    the target's side, so the body clears the corner too.
    //  - Single tile (a tree), or a wall hit end-on (walking along its line):
    //    go round it to one side, 1.5 tiles out so the body clears it too.
    Vector2 goal = agent.hasTarget ? agent.target : agent.position + dir * lookAhead_;
    float   tile = (float)world.tileSize;
    Vector2 centre = world.tileCenter(hitX, hitY);
    bool    alongX = !world.isWalkable(hitX - 1, hitY) || !world.isWalkable(hitX + 1, hitY);
    bool    alongY = !world.isWalkable(hitX, hitY - 1) || !world.isWalkable(hitX, hitY + 1);
    Vector2 axis = alongX ? Vector2(1.0f, 0.0f) : Vector2(0.0f, 1.0f);
    Vector2 across = alongX ? Vector2(0.0f, 1.0f) : Vector2(1.0f, 0.0f);
    int     ax = (int)axis.x, ay = (int)axis.y;
    int     a = 1, b = 1;   // tiles from the hit tile to the first free one, each way
    while (a < 10 && !world.isWalkable(hitX + ax * a, hitY + ay * a)) ++a;
    while (b < 10 && !world.isWalkable(hitX - ax * b, hitY - ay * b)) ++b;
    // End-on = we are already past one end of the wall (our position along
    // its line is outside it), so its ends are behind us.
    Vector2 rel = agent.position - centre;
    float   t = (rel.x * axis.x + rel.y * axis.y) / tile;
    bool    endOn = t > a - 0.5f || t < -(b - 0.5f);
    Vector2 endA, endB, cornerA, cornerB;
    if ((alongX || alongY) && !endOn) {
        endA = world.tileCenter(hitX + ax * a, hitY + ay * a);
        endB = world.tileCenter(hitX - ax * b, hitY - ay * b);
        Vector2 toGoal = goal - centre;
        float   sign = (toGoal.x * across.x + toGoal.y * across.y >= 0.0f) ? 1.0f : -1.0f;
        cornerA = endA + across * (tile * sign);
        cornerB = endB + across * (tile * sign);
    }
    else {
        Vector2 offset = (alongX || alongY) ? across : side;
        endA = cornerA = centre + offset * (tile * 1.5f);
        endB = cornerB = centre - offset * (tile * 1.5f);
    }
    float   costA = distance(agent.position, endA) + distance(endA, goal);
    float   costB = distance(agent.position, endB) + distance(endB, goal);
    Vector2 end = (costA <= costB) ? endA : endB;
    Vector2 corner = (costA <= costB) ? cornerA : cornerB;
    Vector2 detour = (distance(agent.position, end) < tile * 0.75f) ? corner : end;

    // 3. Head for that end at marching speed; once past it the way to the
    // target is clear again and Seek/Arrive take over.
    // Plus a push off any wall we are touching: the engine's collision checks
    // 4 points of the body, so an agent can get wedged in a corner where every
    // move towards the obstacle is refused; it has to step away from it first.
    Vector2  away = wallPush(world, agent);
    Vector2  desired = ((detour - agent.position).normalized() + away).normalized() * agent.maxSpeed * 0.7f;
    Steering s = velocityMatch(agent, desired);
    // Already moving the right way -> tiny force, and the PrioritizedList would
    // skip us and let Seek pull the agent back into the wall. Keep a small push
    // so this behaviour stays in charge until the obstacle is cleared.
    float minForce = agent.maxForce * 0.1f;
    if (s.linear.length() < minForce) {
        s.linear = desired.normalized() * minForce;
    }
    return s;
}

// ---------------------------------------------------------------------------
// Composite
// ---------------------------------------------------------------------------

void CompositeBehavior::Add(SteeringPtr behavior, float weight)
{
    if (!behavior || behavior.get() == this) {
        return;   // null, or a composite containing itself (infinite recursion)
    }
    children_.push_back({ std::move(behavior), weight });
}

bool CompositeBehavior::Remove(const SteeringPtr& behavior)
{
    auto newEnd = std::remove_if(children_.begin(), children_.end(),
        [&](const Child& c) { return c.behavior == behavior; });
    bool removed = newEnd != children_.end();
    children_.erase(newEnd, children_.end());
    return removed;
}

bool CompositeBehavior::SetWeight(const SteeringPtr& behavior, float weight)
{
    bool found = false;
    for (Child& c : children_) {
        if (c.behavior == behavior) {
            c.weight = weight;
            found = true;
        }
    }
    return found;
}

Steering WeightedBlending::GetSteering(const Agent& agent, const World& world) const
{
    Steering result;
    for (const Child& c : children_) {
        result += c.behavior->GetSteering(agent, world) * c.weight;
    }
    result.linear = result.linear.truncated(agent.maxForce);
    return result;
}

Steering PrioritizedList::GetSteering(const Agent& agent, const World& world) const
{
    for (const Child& c : children_) {
        Steering s = c.behavior->GetSteering(agent, world);
        if (!s.isZero(epsilon_)) {
            return s;
        }
    }
    return Steering();
}