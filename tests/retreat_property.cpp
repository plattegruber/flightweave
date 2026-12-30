// The certificate of a way out against densely sampled truth, for as many random situations as
// asked for (retreat_truth.h). Its own program, so that it can be run for an hour.
//
//   flightweave_retreat_property [--cases N] [--from SEED] [--belief NAME | --calm]
//
// Without --belief the certificate is the library's own, and one flight that leaves both regions is
// a failure (exit code 1). With it the certificate is told something better than the truth, and it
// is a failure if nobody notices. --calm: no allowances, the funnel as narrow as the certificate
// lets it be.
#include <cstdio>
#include <cstdlib>
#include <cstring>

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
};

}  // namespace

int main(int argc, char** argv) {
    long cases = 2000;
    long from = 0;
    bool calm = false;
    Belief belief = Belief::Honest;
    const char* name = "honest";
    for (int k = 1; k < argc; ++k) {
        if (std::strcmp(argv[k], "--cases") == 0 && k + 1 < argc) {
            cases = std::atol(argv[++k]);
        } else if (std::strcmp(argv[k], "--from") == 0 && k + 1 < argc) {
            from = std::atol(argv[++k]);
        } else if (std::strcmp(argv[k], "--calm") == 0) {
            calm = true;
            name = "calm";
        } else if (std::strcmp(argv[k], "--belief") == 0 && k + 1 < argc) {
            name = argv[++k];
            for (const Named& known : beliefs) {
                belief = std::strcmp(known.name, name) == 0 ? known.belief : belief;
            }
            if (belief == Belief::Honest) {
                std::fprintf(stderr, "unknown belief %s\n", name);
                return 2;
            }
        } else {
            std::fprintf(stderr, "unknown argument %s\n", argv[k]);
            return 2;
        }
    }
    retreat_truth::Tally tally;
    for (long k = 0; k < cases; ++k) {
        const std::uint64_t seed = static_cast<std::uint64_t>(from + k);
        if (calm) {
            retreat_truth::judge_calm_case(seed, tally);
        } else {
            retreat_truth::judge_case(seed, belief, 12, tally);
        }
    }
    std::printf("%s: %d situations, %d certified, %d flights; left both regions %d (between the two "
                "delays %d, within 50 ms %d), not outside at the end %d; worst %.6f m, nearest to "
                "the limit %.6f m\n",
                name, tally.cases, tally.certified, tally.flights, tally.left, tally.between,
                tally.in_first, tally.not_outside, tally.worst, tally.nearest);
    const bool found = tally.left > 0 || tally.not_outside > 0;
    if (tally.flights == 0) {
        std::printf("nothing was flown\n");
        return 1;
    }
    return found == (belief != Belief::Honest) ? 0 : 1;
}
