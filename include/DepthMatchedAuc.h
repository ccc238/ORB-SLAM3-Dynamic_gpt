#ifndef ORB_SLAM3_DEPTH_MATCHED_AUC_H
#define ORB_SLAM3_DEPTH_MATCHED_AUC_H
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace ORB_SLAM3 {
struct DepthMatchedAucConfig {
    bool enable = false; // Shadow collection when the decision method is background_mad.
    double maxDepthDifference = .10;
    int minLocalBackground = 10;
    double minCoverage = .90;
    double minEffectiveBackground = 10;
    // No invented static baseline: negative thresholds mean not calibrated.
    double staticAuc = -1, movingAuc = -1;
    double staticDelta = -1, movingDelta = -1;
    bool Calibrated() const {
        return std::isfinite(staticAuc) && std::isfinite(movingAuc) &&
            staticAuc >= 0 && staticAuc < movingAuc && movingAuc <= 1 &&
            std::isfinite(staticDelta) && std::isfinite(movingDelta) && staticDelta < movingDelta;
    }
};
inline void ValidateDepthMatchedAuc(const DepthMatchedAucConfig& c) {
    if (!std::isfinite(c.maxDepthDifference) || c.maxDepthDifference <= 0 ||
        c.minLocalBackground < 2 || !std::isfinite(c.minCoverage) || c.minCoverage <= 0 ||
        c.minCoverage > 1 || !std::isfinite(c.minEffectiveBackground) || c.minEffectiveBackground < 2)
        throw std::runtime_error("Invalid B2.Geometry.AUC depth matching parameters");
}
struct DepthResidual { double depth, residual; };
struct DepthMatchedAucResult {
    double auc = -1, delta = std::numeric_limits<double>::quiet_NaN();
    double coverage = 0, effectiveBackground = 0;
    int matched = 0, uniqueBackground = 0;
    bool reliable = false;
};
inline double AucMedian(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    const size_t n = values.size();
    return n % 2 ? values[n/2] : (values[n/2-1] + values[n/2]) * .5;
}
// Each covered instance point has equal mass. Background neighbors receive
// triangular depth weights. Reuse contributes to aggregate weights, not to
// the number of independent background observations. ESS is a weight diagnostic,
// not a correction for spatial/temporal dependence or a U-test p value.
inline DepthMatchedAucResult ComputeDepthMatchedAuc(const std::vector<DepthResidual>& instance,
    const std::vector<DepthResidual>& background, const DepthMatchedAucConfig& c) {
    ValidateDepthMatchedAuc(c);
    DepthMatchedAucResult out;
    if (instance.empty() || background.empty()) return out;
    auto valid=[](const DepthResidual& p) {
        return std::isfinite(p.depth) && p.depth > 0 && std::isfinite(p.residual) && p.residual >= 0;
    };
    for (const auto& p:instance) if (!valid(p)) return out;
    for (const auto& p:background) if (!valid(p)) return out;
    std::vector<double> aggregate(background.size(),0), deltas;
    double aucSum=0;
    for (const auto& x:instance) {
        std::vector<std::pair<double,size_t>> neighbors;
        double total=0;
        for (size_t j=0;j<background.size();++j) {
            const double w=1-std::abs(x.depth-background[j].depth)/c.maxDepthDifference;
            if (w>0) { neighbors.emplace_back(w,j); total+=w; }
        }
        if (neighbors.size()<static_cast<size_t>(c.minLocalBackground)) continue;
        double score=0;
        for (const auto& neighbor:neighbors) {
            const double w=neighbor.first/total, y=background[neighbor.second].residual;
            score+=w*(x.residual>y ? 1. : x.residual==y ? .5 : 0.);
            aggregate[neighbor.second]+=w;
        }
        std::sort(neighbors.begin(),neighbors.end(),[&](const auto& a,const auto& b) {
            return background[a.second].residual<background[b.second].residual;
        });
        double mass=0, median=0;
        for (const auto& neighbor:neighbors) {
            mass+=neighbor.first;
            median=background[neighbor.second].residual;
            if (mass>=total*.5) break;
        }
        deltas.push_back(x.residual-median);
        aucSum+=score;
        ++out.matched;
    }
    out.coverage=double(out.matched)/instance.size();
    if (!out.matched) return out;
    double squareMass=0;
    for (double mass:aggregate) if (mass>0) {
        ++out.uniqueBackground;
        squareMass+=std::pow(mass/out.matched,2);
    }
    out.effectiveBackground=1/squareMass;
    out.auc=std::max(0.,std::min(1.,aucSum/out.matched));
    out.delta=AucMedian(deltas);
    out.reliable=out.coverage>=c.minCoverage && out.effectiveBackground+1e-9>=c.minEffectiveBackground;
    return out;
}
} // namespace ORB_SLAM3
#endif
