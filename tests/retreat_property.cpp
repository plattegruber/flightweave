// The certificate of a way out against densely sampled truth, for as many random situations as
// asked for. Its own program, so that it can be run for an hour.
//
//   flightweave_retreat_property [--cases N] [--from SEED] [--calm | --belief NAME]
//       single plans (retreat_truth.h): random owners, spins, arms, axes, abilities, latencies;
//       everything the certificate allows for is used up. --calm: no allowances, the funnel as
//       narrow as the certificate lets it be. --belief: the certificate is told something better
//       than the truth.
//   flightweave_retreat_property --flights N [--from SEED] [--lost SHARE] [--push FACTOR]
//                                [--delay SECONDS] [--uneven]
//       whole approaches (approach_rig.h), out again, and orders cut at random moments. --lost:
//       that share of the ticks never happens. --push, --delay: more than was declared. --uneven:
//       bodies that brake up to six times as hard as they accelerate, some with a box of limits in
//       their own axes, some with less authority than one.
//
// A flight that leaves both regions is a failure, exit code 1. With --belief, --push or --delay it
// is a failure if nobody notices.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "approach_rig.h"
#include "retreat_truth.h"

namespace {

using retreat_truth::Belief;

struct Named {
    const char* name;
    Belief belief;
};
constexpr Named beliefs[] = {
        {"less-uncertainty", Belief::LessUncertainty}, {"no-tilt", Belief::NoTilt},
        {"prompt-pilot", Belief::PromptPilot},         {"no-spin", Belief::NoSpin},
        {"wider-funnel", Belief::WiderFunnel},         {"stronger-brake", Belief::StrongerBrake},
        {"brake-as-push", Belief::BrakeAsPush},        {"steady-brake", Belief::SteadyBrake},
};

struct Asked {
    long cases = 2000;
    long flights = 0;
    long from = 0;
    bool calm = false;
    Belief belief = Belief::Honest;
    const char* name = "honest";
    double lost = 0;
    double push = 1;
    double delay = 0;
    bool uneven = false;
};

bool parse(int argc, char** argv, Asked& asked) {
    for (int k = 1; k < argc; ++k) {
        const auto is = [&](const char* name) { return std::strcmp(argv[k], name) == 0; };
        if (is("--calm")) {
            asked.calm = true;
            asked.name = "calm";
            continue;
        }
        if (is("--uneven")) {
            asked.uneven = true;
            continue;
        }
        if (k + 1 >= argc) {
            return false;
        }
        const char* value = argv[k + 1];
        if (is("--cases")) {
            asked.cases = std::atol(value);
        } else if (is("--flights")) {
            asked.flights = std::atol(value);
        } else if (is("--from")) {
            asked.from = std::atol(value);
        } else if (is("--lost")) {
            asked.lost = std::atof(value);
        } else if (is("--push")) {
            asked.push = std::atof(value);
        } else if (is("--delay")) {
            asked.delay = std::atof(value);
        } else if (is("--belief")) {
            for (const Named& known : beliefs) {
                if (std::strcmp(known.name, value) == 0) {
                    asked.belief = known.belief;
                    asked.name = known.name;
                }
            }
            if (asked.belief == Belief::Honest) {
                return false;
            }
        } else {
            return false;
        }
        ++k;
    }
    return true;
}

int judge_plans(const Asked& asked) {
    retreat_truth::Tally tally;
    for (long k = 0; k < asked.cases; ++k) {
        const std::uint64_t seed = static_cast<std::uint64_t>(asked.from + k);
        if (asked.calm) {
            retreat_truth::judge_calm_case(seed, tally);
        } else {
            retreat_truth::judge_case(seed, asked.belief, 12, tally);
        }
    }
    std::printf("%s: %d situations, %d certified, %d flights; left both regions %d (between the "
                "two delays %d, within 50 ms %d), not outside at the end %d; worst %.6f m, "
                "nearest to the limit %.6f m\n",
                asked.name, tally.cases, tally.certified, tally.flights, tally.left, tally.between,
                tally.in_first, tally.not_outside, tally.worst, tally.nearest);
    const bool found = tally.left > 0 || tally.not_outside > 0;
    return tally.flights > 0 && found == (asked.belief != Belief::Honest) ? 0 : 1;
}

int judge_flights(const Asked& asked) {
    int entered = 0;
    int arrived = 0;
    int left = 0;
    int uncertified = 0;
    long ticks = 0;
    long cuts = 0;
    int bad = 0;
    double least = std::numeric_limits<double>::infinity();
    double least_cut = std::numeric_limits<double>::infinity();
    for (long k = 0; k < asked.flights; ++k) {
        approach_rig::Trial trial;
        trial.seed = static_cast<std::uint64_t>(asked.from + k);
        trial.lost_share = asked.lost;
        trial.exaggerate = asked.push;
        trial.undeclared_delay = asked.delay;
        trial.bodies = asked.uneven ? approach_rig::Bodies::Uneven : approach_rig::Bodies::Even;
        const approach_rig::Flight flight = approach_rig::fly_trial(trial);
        entered += flight.entered;
        arrived += flight.arrived;
        left += flight.left;
        uncertified += flight.uncertified;
        ticks += flight.ticks_inside;
        cuts += flight.cuts;
        least = std::min(least, flight.least);
        least_cut = std::min(least_cut, flight.least_cut);
        if (flight.least < 0 || flight.least_cut < 0 || flight.not_outside > 0) {
            ++bad;
            if (bad <= 5) {
                std::printf("  seed %llu: least room %.4f m, after a cut %.4f m, not outside %d\n",
                            static_cast<unsigned long long>(trial.seed), flight.least,
                            flight.least_cut, flight.not_outside);
            }
        }
    }
    std::printf("%ld flights, %d let in, %d arrived, %d out again, %ld ticks in the corridor (%d "
                "without a certificate), orders cut %ld times; %d left both regions; least room "
                "%.4f m, after a cut %.4f m\n",
                asked.flights, entered, arrived, left, ticks, uncertified, cuts, bad, least,
                least_cut);
    const bool wrong = asked.push > 1 || asked.delay > 0;
    // With most orders lost there are plans that say themselves that they are not certified.
    const bool certain = wrong || asked.lost > 0.25 || uncertified == 0;
    return cuts > 0 && (bad > 0) == wrong && certain ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    Asked asked;
    if (!parse(argc, argv, asked)) {
        std::fprintf(stderr, "see the head of retreat_property.cpp\n");
        return 2;
    }
    return asked.flights > 0 ? judge_flights(asked) : judge_plans(asked);
}
