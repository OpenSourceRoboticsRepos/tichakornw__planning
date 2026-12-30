// Runs the authors' planners on small instances and dumps instance + answer,
// one JSON object per line, for the independent check in oracle_check.py.
// usage: oracle_dump <kind> <count> <seed>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>

#include "RulebookPlanner.h"
#include "ScenarioAvoidance.h"
#include "ScenarioGrid.h"
#include "ScenarioRandom.h"

using Path = std::vector<std::shared_ptr<WeightedEdge<RulebookCost>>>;

// Own seeded instance on a bidirectional grid (integer costs give ties).
class Custom : public ScenarioDiscrete<DiscreteState2D> {
  public:
    Custom(size_t nx, size_t ny, size_t nr, bool chain, bool use_max,
           bool integer, std::mt19937 &gen)
        : nx(nx), ny(ny), nr(nr), chain(chain), use_max(use_max),
          integer(integer), gen(gen) {
        init_vid = pick(0, nx * ny - 1);
        goal_vid = pick(0, nx * ny - 1);
        setup();
    }

  private:
    size_t nx, ny, nr;
    bool chain, use_max, integer;
    std::mt19937 &gen;
    size_t pick(size_t a, size_t b) {
        return std::uniform_int_distribution<size_t>(a, b)(gen);
    }
    void defineRulebook() override {
        // one rule is always additive, so that every cycle has a positive cost
        const size_t sure_sum = pick(0, nr - 1);
        for (size_t i = 0; i < nr; ++i) {
            if (use_max && i != sure_sum && pick(0, 1))
                rulebook.addRule(RuleMax("m"));
            else
                rulebook.addRule(RuleSum("s"));
        }
        std::vector<size_t> order(nr);
        for (size_t i = 0; i < nr; ++i)
            order[i] = i;
        std::shuffle(order.begin(), order.end(), gen);
        for (size_t i = 0; i < nr; ++i)
            for (size_t j = i + 1; j < nr; ++j)
                if (chain ? j == i + 1 : pick(0, 2) == 0)
                    rulebook.addGTRelation(order[i], order[j]);
    }
    void link(size_t a, size_t b) {
        RulebookCost c;
        for (size_t i = 0; i < nr; ++i)
            c.setRuleCost(i, integer ? static_cast<double>(pick(1, 4))
                                     : std::uniform_real_distribution<double>(
                                           0.01, 10)(gen));
        graph.addEdge(a, b, c);
    }
    void buildGraph() override {
        for (size_t v = 0; v < nx * ny; ++v)
            graph.addVertex(v);
        for (size_t v = 0; v < nx * ny; ++v) {
            if (v % nx + 1 < nx) {
                link(v, v + 1);
                link(v + 1, v);
            }
            if (v + nx < nx * ny) {
                link(v, v + nx);
                link(v + nx, v);
            }
        }
    }
};

void printPath(const Path &path, size_t init) {
    std::cout << "[" << init;
    for (const auto &e : path)
        std::cout << "," << e->to->vid;
    std::cout << "]";
}

template <typename S>
void dump(const std::string &kind, S &sc, bool single, bool complete) {
    const auto &rb = sc.getRulebook();
    std::ostringstream text;
    auto *old = std::cout.rdbuf(text.rdbuf());
    rb.display();
    std::cout.rdbuf(old);
    std::string line, eq, rel;
    std::istringstream in(text.str());
    while (std::getline(in, line)) {
        if (line.rfind("Equivalent class:", 0) == 0)
            eq = line;
        if (line.rfind("Edges:", 0) == 0)
            rel = line;
    }
    const size_t a = sc.getInit(), b = sc.getGoal();
    std::cout << "{\"kind\":\"" << kind << "\",\"n\":" << sc.getGraphSize()
              << ",\"init\":" << a << ",\"goal\":" << b << ",\"classes\":\""
              << eq << "\",\"relations\":\"" << rel << "\",\"max\":[";
    for (size_t i = 0; i < rb.getNumRules(); ++i)
        std::cout << (i ? "," : "")
                  << (dynamic_cast<const RuleMax *>(&rb.getRule(i)) ? 1 : 0);
    std::cout << "],\"edges\":[";
    bool first = true;
    for (const auto &[vid, v] : sc.getGraph().getVertices())
        for (const auto &e : v->out_edges) {
            auto w = std::dynamic_pointer_cast<WeightedEdge<RulebookCost>>(e);
            std::cout << (first ? "" : ",") << "[" << vid << "," << e->to->vid;
            for (size_t i = 0; i < rb.getNumRules(); ++i)
                std::cout << "," << w->cost.getRuleCost(i);
            std::cout << "]";
            first = false;
        }
    std::cout << "]";
    RulebookPlanner planner(sc);
    if (single) {
        std::cout << ",\"single\":";
        printPath(planner.getOptimalPlan(a, b), a);
    }
    if (complete) {
        std::cout << ",\"complete\":[";
        const auto set = planner.getOptimalPlans();
        first = true;
        for (auto id : set.getAllElementIDs()) {
            std::cout << (first ? "" : ",");
            printPath(set.getElement(id).element, a);
            first = false;
        }
        std::cout << "]";
    }
    std::cout << ",\"dijkstra\":";
    try {
        const auto p = planner.getDijkstraPlan(a, b);
        printPath(p, a);
    } catch (const std::runtime_error &e) {
        std::cout << "\"" << e.what() << "\"";
    }
    std::cout << "}" << std::endl;
}

int main(int argc, char **argv) {
    if (argc < 4)
        return 2;
    const std::string kind = argv[1];
    const size_t count = std::stoul(argv[2]);
    std::mt19937 gen(std::stoul(argv[3]));
    std::cout << std::setprecision(17);
    const std::vector<std::pair<size_t, size_t>> dims = {
        {3, 3}, {4, 3}, {4, 4}, {5, 4}, {5, 5}};
    for (size_t i = 0; i < count; ++i) {
        const auto [nx, ny] = dims[i % dims.size()];
        const size_t nr = 1 + (i / dims.size()) % 6;
        if (kind == "random") { // authors' generator (not seedable)
            std::ostringstream mute;
            auto *old = std::cout.rdbuf(mute.rdbuf());
            ScenarioRandom sc(nx, ny, nr);
            std::cout.rdbuf(old);
            dump(kind, sc, sc.getRulebook().isTotallyOrdered(), true);
        } else if (kind == "grid") { // authors' grid, sizes 5, 6, ...
            const int g = 5 + static_cast<int>(i);
            ScenarioGrid sc(g, g);
            dump(kind, sc, true, false);
        } else if (kind == "avoidance") { // refinement 0, 1, 2
            ScenarioAvoidance sc(i % 3);
            dump(kind, sc, sc.getRulebook().isTotallyOrdered(), true);
        } else if (kind == "assertcheck") { // must abort: rules not ordered
            Custom sc(3, 3, 1, true, false, false, gen);
            ScenarioAvoidance bad(0);
            dump(kind, bad, true, false);
        } else {
            const bool chain = kind.find("chain") != std::string::npos;
            const bool mx = kind.find("max") != std::string::npos;
            Custom sc(nx, ny, nr, chain, mx, (i / 30) % 2 == 0, gen);
            dump(kind, sc, chain, !chain);
        }
    }
    return 0;
}
