#ifndef ENGINE_STEERING_BEHAVIORS_HPP
#define ENGINE_STEERING_BEHAVIORS_HPP
#include <cstddef>
#include <memory>
#include <vector>
#include "Engine/Vector2.hpp"

class Agent;   // declaraciones adelantadas: Agent.hpp incluye este header
class World;

// ARCHIVO: jerarquia de steering behaviors (patron Composite) - AA1, tarea 2.
// ENCAJE: cada Agent tiene un SteeringPtr y, cada frame, le pide un Steering
// (World::update -> Agent::computeSteering). Las hojas (Seek, Arrive,
// Separation, Alignment, Cohesion, ObstacleAvoidance) y los composites
// (WeightedBlending, PrioritizedList) comparten UNA misma interfaz, asi que un
// composite puede contener hojas u otros composites, y cualquiera de ellos se
// puede cambiar en un agente en tiempo de ejecucion
// (Agent::steering = std::make_shared<Arrive>(...)).
// IMPORTANTE: GetSteering es const y no guarda estado del agente, asi que UN
// mismo objeto de comportamiento se puede compartir entre todo el ejercito
// (ver Flocking.h). Las fuerzas son aceleraciones (unidades / segundo^2) y
// cada hoja devuelve como maximo agent.maxForce.
// AMPLIAR: un comportamiento nuevo = una hoja nueva que herede de
// SteeringBehavior; se puede meter en cualquier composite sin tocar el resto.

// Resultado de un comportamiento. Solo aceleracion lineal: la orientacion la
// saca Agent de la velocidad, asi que no hace falta parte angular.
struct Steering
{
    Vector2 linear;   // aceleracion deseada, unidades / segundo^2

    Steering() = default;
    explicit Steering(const Vector2& linear) : linear(linear) {}

    Steering  operator+(const Steering& o) const { return Steering(linear + o.linear); }
    Steering& operator+=(const Steering& o) { linear += o.linear; return *this; }
    Steering  operator*(float s) const { return Steering(linear * s); }
    bool      isZero(float epsilon) const { return linear.lengthSquared() <= epsilon * epsilon; }
};

// [Tarea 2] Component del patron Composite (UML: SteeringBehavior): interfaz
// comun, hojas y composites se usan igual.
class SteeringBehavior
{
public:
    virtual ~SteeringBehavior() = default;
    // La aceleracion que este comportamiento quiere ahora para `agent`.
    // Entrada: el agente que se mueve y el mundo (solo lectura: vecinos,
    // obstaculos). Salida: un Steering, sin efectos secundarios. Si no tiene
    // nada que hacer (sin objetivo, sin vecinos) devuelve un Steering nulo.
    virtual Steering GetSteering(const Agent& agent, const World& world) const = 0;
};
using SteeringPtr = std::shared_ptr<SteeringBehavior>;

// ---------------------------------------------------------------------------
// Hojas
// ---------------------------------------------------------------------------

// [Tarea 2/4] Seek: ir a toda velocidad directo a agent.target (el ejercito
// marcha hacia el punto del raton). speedFactor escala la velocidad de
// crucero (1 = agent.maxSpeed). Nulo si no hay objetivo.
class Seek final : public SteeringBehavior
{
public:
    explicit Seek(float speedFactor = 1.0f) : speedFactor_(speedFactor) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float speedFactor_;
};

// [Tarea 2/4] Arrive: como Seek, pero la velocidad deseada baja linealmente
// hasta cero entre slowRadius y stopRadius, asi el agente para en el objetivo
// en vez de pasarse. Seek -> Arrive se cambia en Agent::selectSteering.
// Nulo si no hay objetivo.
class Arrive final : public SteeringBehavior
{
public:
    Arrive(float slowRadius, float stopRadius = 0.0f, float speedFactor = 1.0f)
        : slowRadius_(slowRadius), stopRadius_(stopRadius), speedFactor_(speedFactor) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float slowRadius_;
    float stopRadius_;
    float speedFactor_;
};

// [Tarea 3] Flocking - Separacion: alejarse de cada vecino a menos de
// `radius`; cuanto mas cerca, mas fuerte (fuerza maxima si se solapan).
class Separation final : public SteeringBehavior
{
public:
    explicit Separation(float radius) : radius_(radius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float radius_;
};

// [Tarea 3] Flocking - Alineamiento: igualar la velocidad media de los
// vecinos a menos de `radius` (ir en la misma direccion). Nulo si esta solo.
class Alignment final : public SteeringBehavior
{
public:
    explicit Alignment(float radius) : radius_(radius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float radius_;
};

// [Tarea 3] Flocking - Cohesion: ir hacia el centro de masas de los vecinos a
// menos de `radius` (no separarse del grupo). La fuerza crece con la
// distancia a ese centro y es cero en el centro (asi no oscila). Nulo si esta
// solo.
class Cohesion final : public SteeringBehavior
{
public:
    explicit Cohesion(float radius) : radius_(radius) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float radius_;
};

// [Tarea 4] Esquivar obstaculos (arboles, bloques, muros, borde del mapa):
// interaccion con el entorno. Mira `lookAhead` unidades por delante hacia el
// objetivo (o segun la velocidad si no hay objetivo). Si hay una casilla
// bloqueada en medio, lo RODEA en vez de empujar contra ella. Mira con tres
// "bigotes" (centro y los dos hombros) para que el borde del cuerpo no se
// enganche en las esquinas, y si el agente ya esta rozando un muro (empujado
// por el grupo) lo aparta. Nulo en otro caso, pensado para ir el primero en
// una PrioritizedList.
class ObstacleAvoidance final : public SteeringBehavior
{
public:
    explicit ObstacleAvoidance(float lookAhead) : lookAhead_(lookAhead) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float lookAhead_;
};

// ---------------------------------------------------------------------------
// Composites
// ---------------------------------------------------------------------------

// [Tarea 2] Composite del patron (UML: CompositeBehavior): guarda los hijos
// (hojas u otros composites) con su peso y los Add/Remove. Como se combinan
// sus resultados lo decide cada una de las dos subclases.
class CompositeBehavior : public SteeringBehavior
{
public:
    struct Child
    {
        SteeringPtr behavior;
        float       weight;   // lo usa WeightedBlending; PrioritizedList lo ignora
    };

    // Anade un hijo (se ignoran null y el propio composite). Orden = orden de insercion.
    void Add(SteeringPtr behavior, float weight = 1.0f);
    // Quita todas las apariciones de `behavior`. Devuelve true si quito alguno.
    bool Remove(const SteeringPtr& behavior);
    // Cambia el peso de un hijo en tiempo de ejecucion. false si no es hijo.
    bool SetWeight(const SteeringPtr& behavior, float weight);
    void   Clear() { children_.clear(); }
    size_t Size() const { return children_.size(); }

protected:
    std::vector<Child> children_;
};

// [Tarea 2] Weighted Blending: suma del steering de cada hijo por su peso,
// recortada a agent.maxForce para que un composite anidado tambien quede
// acotado.
class WeightedBlending final : public CompositeBehavior
{
public:
    Steering GetSteering(const Agent& agent, const World& world) const override;
};

// [Tarea 2] Prioritized List: se pregunta a los hijos en orden de insercion
// (el primero anadido = maxima prioridad); manda el primero cuyo steering
// supere `epsilon` (unidades / segundo^2) y el resto ni se evalua. Sirve para
// "primero la emergencia, si no, el movimiento normal".
class PrioritizedList final : public CompositeBehavior
{
public:
    explicit PrioritizedList(float epsilon = 1.0f) : epsilon_(epsilon) {}
    Steering GetSteering(const Agent& agent, const World& world) const override;
private:
    float epsilon_;
};

#endif // ENGINE_STEERING_BEHAVIORS_HPP
