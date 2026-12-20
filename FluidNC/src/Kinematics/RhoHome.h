// Use of this source code is governed by a GPLv3 license in the LICENSE file.
#pragma once

#include <cmath>

namespace Kinematics {
    // Each relative Y jog must finish before the next one. Only the caller
    // relabels zero, and only after the whole sequence succeeds.
    template <typename Jog>
    bool runRhoHome(float seekRho, float rhoMm, float pulloffMm, Jog jog) {
        if (!std::isfinite(seekRho) || seekRho <= 0 || !std::isfinite(rhoMm) || rhoMm <= 0 ||
            !std::isfinite(pulloffMm) || pulloffMm < 0 || pulloffMm >= rhoMm) {
            return false;
        }
        // $J passes through ThetaRho. A pure Y jog has no theta coupling.
        return jog(-seekRho) && (pulloffMm == 0 || jog(pulloffMm / rhoMm));
    }
}
