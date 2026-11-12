// ARCHIVO: jerarquia de steering behaviors (implementacion) - AA1, tarea 2.
// ENCAJE: los contratos estan en SteeringBehaviors.h; este archivo es el "como".
#include "SteeringBehaviors.h"
#include "Engine/Agent.hpp"
#include "Engine/World.hpp"
#include <algorithm>
#include <cmath>

namespace {

    // Con que fuerza se corrige un error de velocidad, en 1/segundo:
    // fuerza = error * ganancia. 4 = "cerrar la diferencia en un cuarto de
    // segundo", suficiente para soldados sin ser brusco. El resultado siempre
    // se recorta a maxForce.
    const float kVelocityGain = 4.0f;

    // Steering que hace que la velocidad del agente se acerque a `desiredVelocity`.
    Steering velocityMatch(const Agent& agent, const Vector2& desiredVelocity)
    {
        return Steering(((desiredVelocity - agent.velocity) * kVelocityGain).truncated(agent.maxForce));
    }

} // namespace

// ---------------------------------------------------------------------------
// Hojas
// ---------------------------------------------------------------------------

Steering Seek::GetSteering(const Agent& agent, const World&) const
{
    if (!agent.hasTarget) {
        return Steering();
    }
    // Velocidad deseada: directo al objetivo a velocidad de crucero.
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

    // Clave del Arrive: la velocidad deseada baja con la distancia.
    // 0 en stopRadius (o mas cerca), 1 en slowRadius (o mas lejos), lineal entre medias.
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
            // Justo uno encima del otro: no hay direccion, asi que se elige
            // una opuesta para cada uno (segun su direccion de memoria) y se separan.
            away = (&agent < &other) ? Vector2(1.0f, 0.0f) : Vector2(-1.0f, 0.0f);
        }
        // Cuanto mas cerca esta el vecino, mas fuerte el empuje.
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
    // Copia la velocidad media de los vecinos.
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
    // Va hacia el centro de masas de los vecinos.
    Vector2 toCentre = sum / (float)count - agent.position;
    // Fuerza proporcional: maxima a `radius_` del centro, cero en el centro.
    return Steering((toCentre / radius_).truncated(1.0f) * agent.maxForce);
}

namespace {

    bool isBlockedAt(const World& world, const Vector2& p)
    {
        int tx, ty;
        world.worldToTile(p, tx, ty);
        return !world.isWalkable(tx, ty);   // fuera del mapa cuenta como bloqueado
    }

    // Vector unitario que se aleja de las casillas bloqueadas que toca el cuerpo
    // del agente (8 puntos justo fuera de su radio, diagonales incluidas para
    // que cuenten las esquinas), o (0,0) si no toca nada.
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

// [Tarea 4] Pasos: 1) mirar si hay un obstaculo delante, 2) elegir por donde
// rodearlo (extremo del muro o lado del arbol), 3) ir hacia ese punto.
Steering ObstacleAvoidance::GetSteering(const Agent& agent, const World& world) const
{
    if (world.tileSize <= 0) {
        return Steering();
    }

    // Mirar hacia el OBJETIVO (no segun la velocidad): mientras el agente se
    // desliza de lado a lo largo de un muro, su velocidad apunta a un sitio
    // libre, lo que apagaria el esquive y el Seek lo devolveria contra el muro.
    // Mirando al objetivo sigue activo hasta que de verdad ha pasado el muro.
    // Sin objetivo (o ya en el): se usa la velocidad.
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
    Vector2 side(-dir.y, dir.x);   // perpendicular a dir

    // 1. Hay algo en medio? Se comprueban varios puntos por delante con tres
    // bigotes: el centro y los dos hombros (+-radio de lado), asi tambien se ve
    // una esquina que solo rozaria el borde del cuerpo.
    const int kSamples = 4;
    int  hitX = 0, hitY = 0;   // la casilla bloqueada encontrada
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
        // 1b. No hay nada delante, pero ya esta rozando un muro (lo ha empujado
        // el grupo)? Se le aparta del muro; conserva la velocidad a lo largo
        // del muro, asi sigue deslizando en vez de frenarse contra el.
        Vector2 away = wallPush(world, agent);
        if (away.lengthSquared() < 1e-6f) {
            return Steering();
        }
        return Steering(away * (agent.maxForce * 0.5f));
    }

    // 2. Por donde rodear? Se elige un punto de rodeo hecho con casillas fijas,
    // asi la decision no cambia de un frame a otro (antes los agentes se
    // quedaban temblando contra los muros largos).
    //  - Muro (casillas bloqueadas en fila): ir a uno de sus dos extremos
    //    (primera casilla libre a cada lado), el que haga mas corto el camino
    //    al objetivo. Al llegar al extremo, apuntar una casilla mas alla, pasada
    //    la esquina por el lado del objetivo, para que el cuerpo tambien la pase.
    //  - Casilla suelta (un arbol), o muro alcanzado de punta (caminando en su
    //    misma direccion): rodearlo por un lado, a 1.5 casillas para que el
    //    cuerpo tambien lo libre.
    Vector2 goal = agent.hasTarget ? agent.target : agent.position + dir * lookAhead_;
    float   tile = (float)world.tileSize;
    Vector2 centre = world.tileCenter(hitX, hitY);
    bool    alongX = !world.isWalkable(hitX - 1, hitY) || !world.isWalkable(hitX + 1, hitY);
    bool    alongY = !world.isWalkable(hitX, hitY - 1) || !world.isWalkable(hitX, hitY + 1);
    Vector2 axis = alongX ? Vector2(1.0f, 0.0f) : Vector2(0.0f, 1.0f);
    Vector2 across = alongX ? Vector2(0.0f, 1.0f) : Vector2(1.0f, 0.0f);
    int     ax = (int)axis.x, ay = (int)axis.y;
    int     a = 1, b = 1;   // casillas desde la bloqueada hasta la primera libre, a cada lado
    while (a < 10 && !world.isWalkable(hitX + ax * a, hitY + ay * a)) ++a;
    while (b < 10 && !world.isWalkable(hitX - ax * b, hitY - ay * b)) ++b;
    // De punta = ya hemos pasado uno de los extremos del muro (nuestra posicion
    // a lo largo de su linea queda fuera de el), asi que sus extremos estan detras.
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

    // 3. Ir hacia ese punto a velocidad de marcha; una vez pasado, el camino
    // al objetivo vuelve a estar libre y Seek/Arrive toman el control.
    // Mas un empujon para apartarse de cualquier muro que toque: la colision
    // del motor comprueba 4 puntos del cuerpo, asi que un agente se puede quedar
    // encajado en una esquina donde cualquier movimiento hacia el obstaculo se
    // rechaza; primero tiene que alejarse de el.
    Vector2  away = wallPush(world, agent);
    Vector2  desired = ((detour - agent.position).normalized() + away).normalized() * agent.maxSpeed * 0.7f;
    Steering s = velocityMatch(agent, desired);
    // Si ya va en la direccion correcta la fuerza es minima, y la PrioritizedList
    // se lo saltaria y el Seek volveria a llevar al agente contra el muro. Se
    // mantiene un empuje pequeno para que este comportamiento siga mandando
    // hasta pasar el obstaculo.
    float minForce = agent.maxForce * 0.1f;
    if (s.linear.length() < minForce) {
        s.linear = desired.normalized() * minForce;
    }
    return s;
}

// ---------------------------------------------------------------------------
// Composites
// ---------------------------------------------------------------------------

void CompositeBehavior::Add(SteeringPtr behavior, float weight)
{
    if (!behavior || behavior.get() == this) {
        return;   // null, o un composite que se contiene a si mismo (recursion infinita)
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
    // Suma ponderada de todos los hijos (pueden ser hojas u otros composites).
    for (const Child& c : children_) {
        result += c.behavior->GetSteering(agent, world) * c.weight;
    }
    result.linear = result.linear.truncated(agent.maxForce);
    return result;
}

Steering PrioritizedList::GetSteering(const Agent& agent, const World& world) const
{
    // En orden de prioridad: el primero que no devuelve ~0 gana y no se mira el resto.
    for (const Child& c : children_) {
        Steering s = c.behavior->GetSteering(agent, world);
        if (!s.isZero(epsilon_)) {
            return s;
        }
    }
    return Steering();
}